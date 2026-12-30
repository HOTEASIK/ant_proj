"""스크립트 2. drive.py: 목표를 받아 달리는 노드.

무엇을 할지 정하는 순서는 drive_logic.py에 있다. 여기서는 ROS와 주고받는 일만 한다.
  Robot     센서를 받고, 관제·tracker·기체에 보낸다
  DriveNode 액션(drive, solo/dock, solo/undock)을 받아 순서를 0.05초마다 한 걸음씩 진행한다
"""
import subprocess
import uuid

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from irobot_create_msgs.action import Dock, Undock
from irobot_create_msgs.msg import AudioNote, AudioNoteVector, DockStatus
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from ant_interfaces.action import Drive
from ant_interfaces.msg import (FleetAck, FleetPlan, FleetPlanRequest, FleetProgress, ObstacleInfo,
                                TrackCommand, TrackStatus)

from .dock import dock
from .drive_logic import drive
from .params import from_node
from .ros_robot import RosRobot
from .ros_util import LATCHED, Canceler, pose3, sec, to_grid, to_plan, to_pose, transform, yaw_of
from .undock import undock

SCAN_MIN_M = 0.17           # 이보다 가까운 LiDAR 점은 로봇 자신이다
SCAN_MAX_M = 4.0            # 둘레 확인에는 이 안의 점만 쓴다
KEEP_PLANS = 5              # 기억해 두는 경로 수
PROGRESS_PERIOD_S = 0.2     # 관제에 진행 상태를 보내는 간격
FEEDBACK_PERIOD_S = 1.0     # 목표를 준 쪽에 남은 거리를 알리는 간격
CLOCK_CHECK_PERIOD_S = 10.0


def read_clock_offset():
    """이 PC와 시각 서버의 차이 (s). chrony가 없으면 None"""
    try:
        result = subprocess.run(['chronyc', '-c', 'tracking'], capture_output=True, text=True, timeout=2)
        return float(result.stdout.split(',')[4])
    except (OSError, IndexError, ValueError, subprocess.TimeoutExpired):
        return None


class Robot(RosRobot):
    """drive_logic이 보는 실제 로봇"""

    def __init__(self, node, p):
        super().__init__(node, p)
        self.status = None              # tracker의 마지막 상태
        self.replies = {}               # 요청 번호 → 받은 경로
        self.pushed = None              # 관제가 먼저 보낸 새 경로
        self.plan_msgs = {}             # 경로 번호 → 받은 메시지 (tracker에 그대로 넘긴다)
        self.progress_time = -1e9
        self.position = Point()         # 막은 물체의 위치
        self.docking = False            # 도킹이나 언독 중인가

        # TF: 센서 → 로봇 → 지도의 관계
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)

        # 구독: 지도와 센서
        node.create_subscription(OccupancyGrid, 'map', self.map_callback, LATCHED)
        node.create_subscription(LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)
        node.create_subscription(PointCloud2, 'obstacle_cloud', self.cloud_callback, qos_profile_sensor_data)
        node.create_subscription(DockStatus, 'dock_status', self.dock_status_callback, qos_profile_sensor_data)

        # 구독: 관제와 tracker
        node.create_subscription(Bool, 'fleet/hold', self.hold_callback, LATCHED)
        node.create_subscription(FleetPlan, 'fleet/plan', self.plan_callback, 10)
        node.create_subscription(TrackStatus, 'tracker/status', self.status_callback, 10)

        # 발행: 관제와 임무 노드
        self.request_pub = node.create_publisher(FleetPlanRequest, 'fleet/plan_request', 10)
        self.ack_pub = node.create_publisher(FleetAck, 'fleet/ack', 10)
        self.progress_pub = node.create_publisher(FleetProgress, 'fleet/progress', 10)
        self.obstacle_pub = node.create_publisher(ObstacleInfo, 'mission/obstacle', 10)

        # 발행: tracker와 알림음
        self.track_plan_pub = node.create_publisher(FleetPlan, 'tracker/plan', 1)
        self.track_command_pub = node.create_publisher(TrackCommand, 'tracker/command', 1)
        self.audio_pub = node.create_publisher(AudioNoteVector, 'cmd_audio', 10)

        # 기체의 설정과 도킹
        self.reflex_client = node.create_client(SetParameters, 'motion_control/set_parameters')
        self.dock_client = ActionClient(node, Dock, 'dock')
        self.undock_client = ActionClient(node, Undock, 'undock')
        self.dock_canceler = Canceler(node, ('dock', 'undock'))

    # ---------- 센서 받기 ----------

    def map_callback(self, msg):
        self.grid = to_grid(msg)

    def dock_status_callback(self, msg):
        self.docked = msg.is_docked

    def hold_callback(self, msg):
        self.hold = msg.data

    def status_callback(self, msg):
        self.status = msg

    def scan_callback(self, msg):
        """LiDAR의 거리와 각도를 지도 위의 점으로 바꾼다."""
        ranges = np.array(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges > max(msg.range_min, SCAN_MIN_M)) & (ranges < SCAN_MAX_M)
        x = ranges[valid] * np.cos(angles[valid])
        y = ranges[valid] * np.sin(angles[valid])
        points = self.to_map(np.c_[x, y, np.zeros(len(x))], msg.header)
        if points is not None:
            self.scan = points
            self.scan_t = sec(msg.header.stamp)

    def cloud_callback(self, msg):
        """깊이 카메라 점을 지도 위의 점으로 바꾼다."""
        xyz = read_points_numpy(msg, ('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)
        points = self.to_map(xyz, msg.header)
        if points is not None:
            self.cloud = points
            self.cloud_t = sec(msg.header.stamp)

    def to_map(self, xyz, header):
        """센서 좌표의 점을 map 좌표로 옮긴다. 못 옮기면 None

        센서가 잰 그 시각의 위치를 써야 한다. 지금 위치를 쓰면 달리는 만큼 어긋난다.
        그 시각의 tf가 아직 없으면 가장 새 값(Time())을 쓴다.
        """
        for stamp in (Time.from_msg(header.stamp), Time()):
            try:
                tf = self.tf_buffer.lookup_transform('map', header.frame_id, stamp)
                return transform(xyz, tf.transform)
            except TransformException:
                continue
        return None

    def pose(self):
        """지금 자세 (x, y, yaw). 모르거나 오래된 값이면 None"""
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        if self.now() - sec(tf.header.stamp) > self.p.pose_timeout_s:
            return None
        position = tf.transform.translation
        return position.x, position.y, yaw_of(tf.transform.rotation)

    def obstacle(self, plan):
        """경로 위의 장애물. 새로 계산했을 때는 임무 노드에도 알린다."""
        seen_before = self._seen
        obs = super().obstacle(plan)
        if self._seen != seen_before:
            msg = ObstacleInfo()  # 장애물이 없으면 kind는 0이다
            msg.header.frame_id = 'map'
            msg.header.stamp = self.node.get_clock().now().to_msg()
            if obs:
                msg.kind = obs.kind
                msg.gap_width = float(obs.gap_width)
                msg.position.x = obs.x
                msg.position.y = obs.y
            self.obstacle_pub.publish(msg)
        return obs

    # ---------- 관제와 주고받기 ----------

    def fill_header(self, msg):
        """관제에 보내는 메시지에 시각과 로봇 이름을 넣는다."""
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.robot = self.p.robot
        return msg

    def request_plan(self, goal, group, obs, check, remaining):
        """경로를 요청한다. 답을 찾을 때 쓸 요청 번호를 돌려준다."""
        request_id = uuid.uuid4().hex[:8]
        msg = self.fill_header(FleetPlanRequest())
        msg.request_id = request_id
        msg.start = to_pose(self.pose() or goal)
        msg.goal = to_pose(goal)
        msg.group = list(group)
        msg.check_only = check
        msg.remaining_m = float(remaining)
        if obs:
            msg.has_blocked = True
            msg.blocked.x = obs.x
            msg.blocked.y = obs.y
            msg.blocked_radius = float(obs.radius)

        self.replies = {request_id: None}  # 옛 요청의 답은 버린다
        self.request_pub.publish(msg)
        return request_id

    def reply(self, request_id):
        """요청의 답. 아직 없으면 None"""
        return self.replies.get(request_id)

    def plan_callback(self, msg):
        """관제의 경로를 받는다."""
        if msg.robot != self.p.robot:
            return
        plan = to_plan(msg)

        # tracker에 넘길 수 있게 기억한다. 오래된 것부터 지운다
        self.plan_msgs[msg.plan_id] = msg
        while len(self.plan_msgs) > KEEP_PLANS:
            oldest = next(iter(self.plan_msgs))
            self.plan_msgs.pop(oldest)

        if msg.request_id in self.replies:
            self.replies[msg.request_id] = plan     # 내가 요청한 경로
        elif not msg.request_id and msg.ok:
            self.pushed = plan                      # 관제가 먼저 보낸 새 경로

    def pushed_plan(self):
        """관제가 먼저 보낸 경로를 한 번만 꺼내 쓴다."""
        plan = self.pushed
        self.pushed = None
        return plan

    def ack(self, plan):
        """경로를 받았다고 답한다."""
        msg = self.fill_header(FleetAck())
        msg.plan_id = plan.plan_id
        self.ack_pub.publish(msg)

    def state(self, drive_state, reason='', position=None):
        """주행 상태를 바꾸고 바로 알린다. 같은 상태면 다시 알리지 않는다."""
        same = (drive_state, reason) == (self.last_state, self.reason)
        if same and position is None:
            return
        self.last_state = drive_state
        self.reason = reason
        self.position = Point()
        if position:
            self.position.x = float(position[0])
            self.position.y = float(position[1])
        self.node.get_logger().info(f'{drive_state} {reason}')
        self.progress(self.track_status(), now=True)

    def progress(self, status, now=False):
        """관제에 위치와 진행 상태를 보낸다. now=True면 간격을 기다리지 않는다."""
        if not now and self.now() - self.progress_time < PROGRESS_PERIOD_S:
            return
        self.progress_time = self.now()

        msg = self.fill_header(FleetProgress())
        msg.plan_id = self.plan.plan_id if self.plan else ''
        msg.drive_state = self.last_state
        msg.reason = self.reason
        msg.position = self.position
        msg.blocked_count = self.blocked_count
        pose = self.pose()
        if pose:
            msg.pose = to_pose(pose)
        if status:
            msg.e_x = status.e_x
            msg.e_y = status.e_y
            msg.e_yaw = status.e_yaw
            msg.lag_s = max(0.0, -status.e_x) / self.p.plan_vel  # 뒤처진 거리를 시간으로
        self.progress_pub.publish(msg)

    # ---------- tracker에 시키기 ----------

    def track(self, plan):
        """따라갈 경로를 준다."""
        self.plan = plan
        self.status = None
        self.track_plan_pub.publish(self.plan_msgs[plan.plan_id])

    def track_status(self):
        """지금 경로에 대한 tracker의 상태. 옛 경로의 상태면 None"""
        if self.status and self.plan and self.status.plan_id == self.plan.plan_id:
            return self.status
        return None

    def send_track_command(self, active, ratio=0.0):
        if self.plan:
            self.track_command_pub.publish(
                TrackCommand(plan_id=self.plan.plan_id, active=active, ratio=float(ratio)))

    def run(self, ratio):
        """달린다. ratio 1은 보통, 0.5는 절반 속도, 0은 제자리"""
        self.send_track_command(True, ratio)

    def pause(self):
        """멈춘다. 경로는 버리지 않는다."""
        self.run(0.0)

    def release(self):
        """경로를 버리고 tracker를 쉬게 한다."""
        self.send_track_command(False)
        self.plan = None

    # ---------- 로봇 기체 ----------

    def bumper_reflex(self):
        """부딪히면 기체가 스스로 물러나는 동작을 켠다."""
        if not self.reflex_client.service_is_ready():
            return
        value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True)
        parameter = Parameter(name='reflexes.REFLEX_BUMP', value=value)
        self.reflex_client.call_async(SetParameters.Request(parameters=[parameter]))

    def beep(self):
        """비켜 달라는 알림음 (높은 음, 낮은 음)"""
        length = Duration(nanosec=200_000_000)  # 0.2초
        notes = [AudioNote(frequency=880, max_runtime=length), AudioNote(frequency=660, max_runtime=length)]
        self.audio_pub.publish(AudioNoteVector(notes=notes))

    def send_dock(self, name):
        """도킹('dock')이나 언독('undock')을 시킨다. 끝나기를 기다리지 않는다."""
        if name == 'dock':
            client, goal = self.dock_client, Dock.Goal()
        else:
            client, goal = self.undock_client, Undock.Goal()

        if not client.server_is_ready():
            self.docking = False
            return
        self.docking = True
        client.send_goal_async(goal).add_done_callback(self.dock_accepted_callback)

    def dock_accepted_callback(self, future):
        """기체가 도킹 목표를 받았는지 답이 왔다."""
        goal_handle = future.result()
        if goal_handle.accepted:
            goal_handle.get_result_async().add_done_callback(self.dock_done_callback)
        else:
            self.docking = False

    def dock_done_callback(self, future):
        self.docking = False

    def dock_busy(self):
        return self.docking

    def cancel_dock(self):
        if self.docking:
            self.dock_canceler.cancel()
            self.docking = False


class DriveNode(Node):
    def __init__(self):
        super().__init__('drive')
        self.p = from_node(self)
        self.robot = Robot(self, self.p)

        # 한 번에 한 가지 일만 한다
        self.job = None             # 진행 중인 순서 (generator)
        self.job_done = None        # 일이 끝나면 결과가 들어온다 (Future)
        self.goal_handle = None     # 지금 처리하는 목표
        self.feedback_time = -1e9

        # 액션 서버: 달리기, 도킹, 언독
        self.drive_server = self.make_server(Drive, 'drive', self.execute_drive)
        self.dock_server = self.make_server(Dock, 'solo/dock', self.execute_dock)
        self.undock_server = self.make_server(Undock, 'solo/undock', self.execute_undock)

        self.timer = self.create_timer(self.p.safety_timer_s, self.timer_callback)
        self.clock_timer = self.create_timer(CLOCK_CHECK_PERIOD_S, self.clock_callback)
        self.clock_callback()
        self.get_logger().info('주행 노드를 시작했습니다.')

    def make_server(self, action_type, name, execute):
        return ActionServer(self, action_type, name, execute,
                            goal_callback=self.goal_callback, cancel_callback=self.cancel_callback)

    def clock_callback(self):
        self.robot.clock_offset = read_clock_offset()

    # ---------- 목표 받기 ----------

    def goal_callback(self, goal_request):
        """이미 하는 일이 있으면 새 목표를 거절한다."""
        if self.job is not None or self.job_done is not None:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        """취소는 언제나 받아들인다."""
        return CancelResponse.ACCEPT

    # 주의: 액션이 부르는 함수는 async def여야 한다. 다른 함수로 감싸면 rclpy가 끝나기를
    # 기다리지 않아 노드가 죽는다 (시뮬레이션에서 확인한 오류)

    async def execute_drive(self, goal_handle):
        goal = pose3(goal_handle.request.goal.pose)
        group = tuple(goal_handle.request.group)
        self.robot.pushed = None
        success, reason = await self.run_job(goal_handle, drive(self.robot, goal, group))
        self.set_goal_state(goal_handle, success, reason)
        return Drive.Result(success=success, reason=reason, blocked_count=self.robot.blocked_count)

    async def execute_dock(self, goal_handle):
        await self.run_dock_job(goal_handle, dock)
        return Dock.Result(is_docked=bool(self.robot.docked))

    async def execute_undock(self, goal_handle):
        await self.run_dock_job(goal_handle, undock)
        return Undock.Result(is_docked=bool(self.robot.docked))

    async def run_dock_job(self, goal_handle, function):
        """도킹이나 언독을 한다. 잠겨 있으면 시작하지 않는다."""
        if self.robot.locked is False:
            job = function(self.robot)
        else:
            job = iter(())  # 아무것도 하지 않고 바로 끝나는 일. 결과는 STOP_CMD가 된다
        success, reason = await self.run_job(goal_handle, job)
        self.set_goal_state(goal_handle, success, reason)

    async def run_job(self, goal_handle, job):
        """일을 맡기고 끝날 때까지 기다린다. 실제 진행은 timer_callback이 한다."""
        self.job_done = Future()
        self.goal_handle = goal_handle
        self.job = job
        result = await self.job_done
        self.job_done = None
        self.goal_handle = None
        return result

    def set_goal_state(self, goal_handle, success, reason):
        """목표를 준 쪽에 취소, 성공, 실패 가운데 무엇인지 알린다."""
        if reason == 'CANCELED':
            goal_handle.canceled()
        elif success:
            goal_handle.succeed()
        else:
            goal_handle.abort()

    # ---------- 0.05초마다 한 걸음 ----------

    def timer_callback(self):
        if self.job is None:
            return

        # 취소가 왔으면 바로 멈춘다
        if self.goal_handle.is_cancel_requested:
            if hasattr(self.job, 'close'):
                self.job.close()
            self.finish((False, 'CANCELED'))
            return

        try:
            next(self.job)  # 다음 yield까지 진행한다
        except StopIteration as end:
            # 순서가 끝났다. return한 값이 end.value에 들어 있다
            self.finish(end.value or (False, 'STOP_CMD'))
            return
        except Exception as error:
            # 예상 못 한 오류여도 반드시 멈추고 알린다
            self.get_logger().error(f'주행 오류: {error!r}')
            self.finish((False, 'ERROR'))
            return

        self.send_feedback()

    def finish(self, result):
        """어떻게 끝났든 로봇을 멈춘다."""
        self.job = None
        self.robot.pause()
        self.robot.release()
        self.robot.cancel_dock()
        if self.robot.last_state != '사람 호출':
            self.robot.state('대기', result[1])
        self.job_done.set_result(result)

    def send_feedback(self):
        """1초마다 상태와 남은 거리를 알린다."""
        if not isinstance(self.goal_handle.request, Drive.Goal):
            return
        now = self.robot.now()
        if now - self.feedback_time < FEEDBACK_PERIOD_S:
            return
        self.feedback_time = now

        distance = 0.0
        if self.robot.plan:
            status = self.robot.track_status()
            distance = self.robot.plan.remaining(status.t if status else 0.0)
        self.goal_handle.publish_feedback(
            Drive.Feedback(drive_state=self.robot.last_state, distance_remaining=distance))


def main(args=None):
    rclpy.init(args=args)
    node = DriveNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

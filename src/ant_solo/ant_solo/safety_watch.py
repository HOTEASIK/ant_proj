"""스크립트 4. safety_watch.py: 주행과 따로 계속 도는 안전 감시 노드.

감시하는 순서는 safety_logic.py에 있다. 여기서는 ROS와 주고받는 일만 한다.

safety/event로 알리는 값
  STOP_CMD, COMM_LOST_OR_STOP  잠김       LOST, LOC_OK  위치 잃음, 다시 찾음
  RESUMED, RESUME_FAILED:이유   재개       TIMEOUT       한 구간이 너무 오래 걸림
  LOW_BATTERY                  배터리 부족  CANCELED      임무 취소
"""
import sqlite3

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from ant_interfaces.msg import FleetProgress
from ant_interfaces.srv import CancelMission, ResumeMission

from .params import from_node
from .ros_robot import RosRobot
from .ros_util import Canceler
from .safety_logic import watch

IDLE_STATES = ('대기', '사람 호출')     # 달리지 않는 상태
OPERATOR_PREFIX = 'OP:'                # 관제 담당자의 번호는 이것으로 시작한다
UNLOCK_REPLY_S = 2.0                   # 잠금 풀기의 답을 기다리는 시간
UNLOCK_CONFIRM_S = 3.0                 # 정말 풀렸는지 확인하는 시간
STOP_BUTTON_S = 2.0                    # 잠기기 전 이 안에 정지 버튼이 있었으면 버튼 때문으로 본다

# 취소할 수 있는 모든 이동 액션
MOVE_ACTIONS = ('drive', 'solo/dock', 'solo/undock', 'dock', 'undock', 'follow_and_verify')


def may_cancel(db, mission_id, who):
    """임무를 취소할 수 있는 사람인가. 된다면 '', 안 되면 이유를 돌려준다.

    호출한 작업자 본인과 관제 담당자(OP:)만 취소할 수 있다.
    """
    try:
        # mode=ro: 읽기 전용. DB를 바꾸지 않는다
        connection = sqlite3.connect(f'file:{db}?mode=ro', uri=True, timeout=1.0)
        try:
            # ?를 쓰면 값에 이상한 글자가 있어도 SQL 명령으로 실행되지 않는다
            row = connection.execute(
                'SELECT worker_id, result FROM mission WHERE mission_id=?', (mission_id,)).fetchone()
        finally:
            connection.close()
    except sqlite3.Error:
        return 'NOT_FOUND'

    if row is None:
        return 'NOT_FOUND'
    worker_id, result = row
    if not who.startswith(OPERATOR_PREFIX) and str(worker_id) != who:
        return 'NOT_OWNER'
    if result:
        return 'ALREADY_FINISHED'
    return ''


class Robot(RosRobot):
    """안전 감시가 보는 로봇"""

    def __init__(self, node, p):
        super().__init__(node, p)
        self.drive_state = '대기'
        self.drive_since = None         # 달리기 시작한 시각
        self.resume_by = ''             # 재개를 승인한 사람
        self.cancel_requested = False
        self.stop_button_time = -1e9

        node.create_subscription(FleetProgress, 'fleet/progress', self.progress_callback, 10)
        node.create_subscription(String, 'safety/stop_by', self.stop_by_callback, 10)
        self.event_pub = node.create_publisher(String, 'safety/event', 10)

        self.stop_client = node.create_client(Trigger, 'safety/stop')
        self.unlock_client = node.create_client(Trigger, 'safety/unlock')
        self.canceler = Canceler(node, MOVE_ACTIONS)

    def progress_callback(self, msg):
        """drive.py의 상태를 보고 언제부터 달렸는지 적는다."""
        if msg.robot != self.p.robot:
            return
        if msg.drive_state in IDLE_STATES:
            self.drive_since = None
        elif self.drive_since is None:
            self.drive_since = self.now()
        self.drive_state = msg.drive_state

    def stop_by_callback(self, msg):
        self.stop_button_time = self.now()

    def pose(self):
        """위치를 알고 있는가만 알려 준다. 일치율은 위치가 있어야 나온다."""
        return None if self.match_stale() else (0.0, 0.0, 0.0)

    def driving_for(self):
        """달린 시간 (s)"""
        return self.now() - self.drive_since if self.drive_since else 0.0

    def lock_reason(self):
        if self.now() - self.stop_button_time < STOP_BUTTON_S:
            return 'STOP_CMD'
        return 'COMM_LOST_OR_STOP'

    def event(self, text):
        self.node.get_logger().info(text)
        self.event_pub.publish(String(data=text))

    def cancel_all(self):
        self.canceler.cancel()

    def goals_active(self):
        """아직 끝나지 않은 목표가 있는가"""
        return not self.canceler.done() or self.drive_state not in IDLE_STATES

    def take_resume(self):
        """재개 승인을 한 번만 꺼내 쓴다."""
        value = self.resume_by
        self.resume_by = ''
        return value

    def take_cancel(self):
        """취소 요청을 한 번만 꺼내 쓴다."""
        value = self.cancel_requested
        self.cancel_requested = False
        return value

    def lock(self, reason):
        if self.stop_client.service_is_ready():
            self.stop_client.call_async(Trigger.Request())
        self.event(reason + ':LOCKED')

    def unlock(self):
        """잠금을 푼다. 풀렸다는 답과 실제 상태를 모두 확인한다."""
        if not self.unlock_client.service_is_ready():
            return False
        future = self.unlock_client.call_async(Trigger.Request())
        start_time = self.now()
        while not future.done() and self.now() - start_time < UNLOCK_REPLY_S:
            yield
        if not future.done() or not future.result().success:
            return False

        while self.locked is not False and self.now() - start_time < UNLOCK_CONFIRM_S:
            yield
        return self.locked is False


class SafetyWatch(Node):
    def __init__(self):
        super().__init__('safety_watch')
        self.p = from_node(self)
        self.db = self.declare_parameter('db', '').value
        self.robot = Robot(self, self.p)
        self.job = watch(self.robot)

        self.create_service(ResumeMission, 'mission/resume', self.resume_callback)
        self.create_service(CancelMission, 'mission/cancel', self.cancel_callback)
        self.timer = self.create_timer(self.p.safety_timer_s, self.timer_callback)
        self.get_logger().info('안전 감시를 시작했습니다.')

    def timer_callback(self):
        next(self.job)  # 감시를 한 걸음 진행한다

    def resume_callback(self, request, response):
        """재개 승인. 관제 담당자만 할 수 있다."""
        if not request.approved_by.startswith(OPERATOR_PREFIX):
            response.reason = 'NOT_ALLOWED'
        elif self.robot.match_stale() or (self.robot.match or 0.0) < self.p.loc_match_resume:
            response.reason = 'LOST'
        else:
            response.accepted = True
            self.robot.resume_by = request.approved_by  # 실제로 푸는 일은 감시 순서에서 한다
        return response

    def cancel_callback(self, request, response):
        """임무 취소 요청"""
        response.reason = may_cancel(self.db, request.mission_id, request.requester_id)
        if not response.reason:
            response.accepted = True
            self.robot.cancel_requested = True
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SafetyWatch()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

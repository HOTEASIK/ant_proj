"""임시 경로 생성 노드. 관제의 fleet_planner.py(스크립트 9)가 생길 때까지 한 대의 경로를 만든다.

관제와 같은 토픽을 쓰므로, 관제가 준비되면 이 노드만 끄면 된다 (solo_planner:=false).
두 대가 함께 달릴 때는 쓰지 않는다. 다른 로봇을 피하는 계산이 없다.

주고받는 순서
  drive.py → fleet/plan_request (경로 요청)
  이 노드  → fleet/hold = true (출발 막기), fleet/plan (경로)
  drive.py → fleet/ack (받았다는 답)
  이 노드  → fleet/hold = false (출발 허락)
"""
import uuid

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool

from ant_interfaces.msg import FleetAck, FleetPlan, FleetPlanRequest

from .params import from_node
from .path_core import make_plan
from .ros_util import LATCHED, pose3, to_grid

RESEND_AFTER = 2    # 답이 없으면 이 초 뒤부터 다시 보낸다
GIVE_UP_AFTER = 4   # 이 초가 지나면 포기한다


class SoloPlanner(Node):
    def __init__(self):
        super().__init__('solo_planner')
        self.p = from_node(self)

        self.grid = None            # 지도
        self.blocked = []           # (알린 시각, (x, y, 반경)): 막혔다고 들은 곳
        self.waiting_plan = None    # 받았다는 답을 기다리는 경로
        self.waited_s = 0

        # 발행
        self.plan_pub = self.create_publisher(FleetPlan, 'fleet/plan', 10)
        self.hold_pub = self.create_publisher(Bool, 'fleet/hold', LATCHED)
        self.hold_pub.publish(Bool(data=False))

        # 구독
        self.create_subscription(OccupancyGrid, 'map', self.map_callback, LATCHED)
        self.create_subscription(FleetPlanRequest, 'fleet/plan_request', self.request_callback, 10)
        self.create_subscription(FleetAck, 'fleet/ack', self.ack_callback, 10)

        self.timer = self.create_timer(1.0, self.timer_callback)
        self.get_logger().info('임시 경로 생성기를 시작했습니다.')

    def map_callback(self, msg):
        self.grid = to_grid(msg)

    def request_callback(self, request):
        """경로 요청을 받으면 경로를 만들어 보낸다."""
        if request.robot != self.p.robot:
            return
        self.remember_blocked(request)

        plan_msg = FleetPlan()
        plan_msg.header.frame_id = 'map'
        plan_msg.header.stamp = self.get_clock().now().to_msg()
        plan_msg.robot = request.robot
        plan_msg.request_id = request.request_id
        plan_msg.plan_id = uuid.uuid4().hex[:8]  # 겹치지 않는 번호

        if self.grid is None:
            plan_msg.reason = 'NO_MAP'
            self.plan_pub.publish(plan_msg)
            return

        discs = [disc for _, disc in self.blocked]
        plan = make_plan(self.grid, pose3(request.start), pose3(request.goal), self.p, discs, request.remaining_m)
        plan_msg.ok = plan.ok
        plan_msg.reason = plan.reason
        plan_msg.length_m = plan.length

        # 길이 있는지만 물은 것이면 경로는 보내지 않는다
        if plan.ok and not request.check_only:
            self.fill_points(plan_msg, plan)
            self.waiting_plan = plan_msg
            self.waited_s = 0
            self.hold_pub.publish(Bool(data=True))  # 받았다는 답이 올 때까지 출발을 막는다
            self.set_start_time(plan_msg)
        self.plan_pub.publish(plan_msg)

        kind = '확인' if request.check_only else '경로'
        result = f'{plan.length:.1f} m, {plan.duration:.0f}초' if plan.ok else plan.reason
        self.get_logger().info(f'{kind} {plan_msg.plan_id}: {result}')

    def remember_blocked(self, request):
        """막힌 곳을 30초 동안 기억한다. 오래된 것은 지운다."""
        now = self.get_clock().now().nanoseconds / 1e9
        self.blocked = [b for b in self.blocked if now - b[0] < self.p.obstacle_expire_s]
        if request.has_blocked:
            disc = (request.blocked.x, request.blocked.y, request.blocked_radius)
            self.blocked.append((now, disc))

    def fill_points(self, plan_msg, plan):
        """계산한 경로를 메시지에 옮긴다."""
        plan_msg.step_s = plan.step
        plan_msg.x = plan.xyt[:, 0].tolist()
        plan_msg.y = plan.xyt[:, 1].tolist()
        plan_msg.yaw = plan.xyt[:, 2].tolist()
        plan_msg.v = plan.vw[:, 0].tolist()
        plan_msg.w = plan.vw[:, 1].tolist()

    def set_start_time(self, plan_msg):
        """출발 시각을 조금 뒤로 정한다. 경로를 받을 시간을 준다."""
        now = self.get_clock().now().nanoseconds
        start = now + int(self.p.plan_send_s * 1e9)
        plan_msg.start_time = Time(nanoseconds=start).to_msg()

    def timer_callback(self):
        """1초마다: 받았다는 답이 없으면 다시 보낸다."""
        if self.waiting_plan is None:
            return
        self.waited_s += 1
        if self.waited_s < RESEND_AFTER:
            return
        if self.waited_s > GIVE_UP_AFTER:
            self.waiting_plan = None
            self.hold_pub.publish(Bool(data=False))
            self.get_logger().warning('경로를 받았다는 답이 없음')
            return
        self.set_start_time(self.waiting_plan)
        self.plan_pub.publish(self.waiting_plan)

    def ack_callback(self, msg):
        """drive.py가 경로를 받았으면 출발을 허락한다."""
        if self.waiting_plan is not None and msg.plan_id == self.waiting_plan.plan_id:
            self.waiting_plan = None
            self.hold_pub.publish(Bool(data=False))


def main(args=None):
    rclpy.init(args=args)
    node = SoloPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

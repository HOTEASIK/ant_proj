"""정지 잠금 노드. 로봇 안의 라즈베리 파이에서 돈다.

바퀴로 가는 마지막 문이다. cmd_vel은 이 노드만 보낸다.
  cmd_vel_checked (충돌 방지를 거친 속도) → [잠금] → cmd_vel (바퀴)

지켜야 할 것
  - 표준 메시지만 쓴다. 파이에는 ant_interfaces를 설치하지 않는다 (2026-12-30 결정)
  - 켜면 잠긴 채로 시작한다
  - 시간은 '받은 때'부터 센다. PC와 시계가 달라도 맞게 하기 위해서다
"""
import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import TwistStamped
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Header
from std_srvs.srv import Trigger

PERIOD_S = 0.05
ZERO_AFTER_LOCK_S = 1.0     # 잠근 뒤 이만큼 0을 계속 보낸다. 한 번만 보내면 놓칠 수 있다
ZERO_AFTER_SILENCE_S = 0.2  # 속도 명령이 끊겼을 때 0을 보내는 시간


class SafetyLock(Node):
    def __init__(self):
        super().__init__('safety_lock')
        self.heartbeat_timeout = self.declare_parameter('heartbeat_timeout_s', 1.5).value
        self.command_timeout = self.declare_parameter('cmd_vel_timeout_s', 0.5).value

        self.locked = True
        self.heartbeat_time = -1e9  # PC 신호를 마지막으로 받은 때
        self.command_time = -1e9    # 속도 명령을 마지막으로 받은 때
        self.zero_until = 0.0       # 이때까지 0을 보낸다

        # 발행. 잠금 상태는 늦게 켜진 노드도 알아야 하므로 마지막 값을 남겨 둔다
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.velocity_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.locked_pub = self.create_publisher(Bool, 'safety/locked', latched)

        # 구독
        self.create_subscription(TwistStamped, 'cmd_vel_checked', self.velocity_callback, 1)
        self.create_subscription(Header, 'safety/heartbeat', self.heartbeat_callback, qos_profile_sensor_data)

        # 서비스: 멈추기와 풀기
        self.create_service(Trigger, 'safety/stop', self.stop_callback)
        self.create_service(Trigger, 'safety/unlock', self.unlock_callback)

        # 도킹은 cmd_vel을 거치지 않고 기체가 직접 움직인다. 그래서 따로 취소한다
        self.cancel_clients = [self.create_client(CancelGoal, f'{name}/_action/cancel_goal')
                               for name in ('dock', 'undock')]

        # 시계가 바뀌거나 시뮬레이션이 멈춰도 도는 타이머
        steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(PERIOD_S, self.timer_callback, clock=steady_clock)

        self.locked_pub.publish(Bool(data=True))
        self.get_logger().info('정지 잠금을 시작했습니다. 지금은 잠겨 있습니다.')

    def heartbeat_callback(self, msg):
        """PC가 살아 있다는 신호. 내용은 보지 않고 받은 때만 적는다."""
        self.heartbeat_time = time.monotonic()

    def velocity_callback(self, msg):
        """풀려 있을 때만 속도를 바퀴로 넘긴다."""
        if not self.locked:
            self.command_time = time.monotonic()
            self.velocity_pub.publish(msg)

    def send_zero(self):
        msg = TwistStamped()  # 새로 만들면 속도가 모두 0이다
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        self.velocity_pub.publish(msg)

    def lock(self, reason):
        # 멈추는 일을 가장 먼저 한다
        self.send_zero()
        self.zero_until = time.monotonic() + ZERO_AFTER_LOCK_S

        for client in self.cancel_clients:
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())

        if not self.locked:
            self.locked = True
            self.locked_pub.publish(Bool(data=True))
            self.get_logger().warning(f'정지 잠금: {reason}')

    def timer_callback(self):
        now = time.monotonic()

        # PC 신호가 끊기면 스스로 잠근다
        if not self.locked and now - self.heartbeat_time > self.heartbeat_timeout:
            self.lock('PC 신호 끊김')

        # 잠근 직후에는 0을 되풀이해 보낸다
        if now < self.zero_until:
            self.send_zero()
            return

        # 속도 명령이 끊겼으면 0을 보낸다. 옛 속도로 계속 가지 않게 한다
        silence = now - self.command_time - self.command_timeout
        if not self.locked and 0 < silence < ZERO_AFTER_SILENCE_S:
            self.send_zero()

    def stop_callback(self, request, response):
        self.lock('정지 요청')
        response.success = True
        return response

    def unlock_callback(self, request, response):
        """PC 신호가 살아 있을 때만 푼다."""
        response.success = time.monotonic() - self.heartbeat_time < self.heartbeat_timeout
        if not response.success:
            response.message = 'COMM_LOST'
        elif self.locked:
            self.locked = False
            self.zero_until = 0.0
            self.locked_pub.publish(Bool(data=False))
            self.get_logger().info('잠금을 풀었습니다.')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SafetyLock()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

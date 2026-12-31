"""시뮬레이션의 바퀴를 실물 robot4처럼 만든다. 충돌 방지를 거친 속도(cmd_vel_raw)를 늦추고 비율을 곱해 cmd_vel로 보낸다.
값: 2026-12-31 실물 rosbag에서 잰 것. 반응 0.20초 (시뮬레이션 자체가 약 0.06초라 0.14초를 더한다), 직진 0.95배, 회전 1.05배"""
import collections

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException

DELAY, FORWARD, TURN = 0.14, 0.95, 1.05


def main():
    rclpy.init()
    node = rclpy.create_node('robot_like')
    out, queue = node.create_publisher(TwistStamped, 'cmd_vel', 10), collections.deque()
    now = lambda: node.get_clock().now().nanoseconds / 1e9

    def on_command(msg):
        msg.twist.linear.x *= FORWARD
        msg.twist.angular.z *= TURN
        queue.append((now() + DELAY, msg))

    def tick():
        while queue and queue[0][0] <= now():
            msg = queue.popleft()[1]
            msg.header.stamp = node.get_clock().now().to_msg()
            out.publish(msg)

    node.create_subscription(TwistStamped, 'cmd_vel_raw', on_command, 10)
    node.create_timer(0.01, tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

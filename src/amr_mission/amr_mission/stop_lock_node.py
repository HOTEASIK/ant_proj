import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from amr_interfaces.srv import EmergencyStop


class StopLockNode(Node):
    """Independent safety gate: sole publisher of /<ns>/cmd_vel (20 Hz), e-stop lock & dock/undock cancel."""

    def __init__(self) -> None:
        super().__init__('stop_lock_node')
        self._locked = False
        self._latest_cmd = Twist()

        # Relative topic names so namespace (/robot4 or /robot5) scopes them automatically
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.raw_cmd_sub = self.create_subscription(
            Twist, 'cmd_vel_nav', self._on_nav_cmd, 10
        )
        self.estop_srv = self.create_service(
            EmergencyStop, 'stop_lock', self._on_emergency_stop
        )
        self.timer = self.create_timer(0.05, self._publish_cmd)  # 20 Hz
        self.get_logger().info('stop_lock_node initialized (skeleton, 20 Hz gate)')

    def _on_nav_cmd(self, msg: Twist) -> None:
        self._latest_cmd = msg

    def _on_emergency_stop(self, req: EmergencyStop.Request, res: EmergencyStop.Response) -> EmergencyStop.Response:
        self._locked = req.lock
        if self._locked:
            self._latest_cmd = Twist()
            # TODO: Cancel active Create 3 dock/undock actions
        res.success = True
        res.message = f'stop_lock set to {self._locked} ({req.reason})'
        return res

    def _publish_cmd(self) -> None:
        out = Twist() if self._locked else self._latest_cmd
        self.cmd_pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StopLockNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

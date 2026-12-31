import rclpy
from rclpy.node import Node
from amr_interfaces.msg import FleetCommand, MissionStatus, ZonePeople


class MissionNode(Node):
    """AMR mission_node: call-load-deliver-return sequence, 62 Hz bumper double-tap, standalone nav & health monitor."""

    def __init__(self) -> None:
        super().__init__('mission_node')
        self.declare_parameter('robot_id', 'robot4')

        self.status_pub = self.create_publisher(MissionStatus, '/mission/status', 10)
        self.fleet_cmd_sub = self.create_subscription(
            FleetCommand, '/fleet/command', self._on_fleet_command, 10
        )
        self.zone_sub = self.create_subscription(
            ZonePeople, '/cctv/zone_people', self._on_zone_people, 10
        )
        # TODO: Subscribe to hazard_detection (62 Hz front bumper), battery_state, AMCL pose
        # TODO: Integrate Nav2 action client & ArUco/marker verification
        self.get_logger().info('mission_node initialized (skeleton)')

    def _on_fleet_command(self, msg: FleetCommand) -> None:
        _ = msg

    def _on_zone_people(self, msg: ZonePeople) -> None:
        _ = msg


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

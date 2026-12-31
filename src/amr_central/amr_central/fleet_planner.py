import rclpy
from rclpy.node import Node
from amr_interfaces.msg import FleetCommand, MissionStatus


class FleetPlannerNode(Node):
    """PC4 fleet_planner: A* + TIMESTAMP fleet path planning, yield (B2), and dual-AMR stop (B4)."""

    def __init__(self) -> None:
        super().__init__('fleet_planner')
        self.declare_parameter('robots', ['robot4', 'robot5'])

        self.cmd_pub = self.create_publisher(FleetCommand, 'fleet/command', 10)
        self.status_sub = self.create_subscription(
            MissionStatus, 'mission/status', self._on_mission_status, 10
        )
        self.get_logger().info('fleet_planner initialized (skeleton)')

    def _on_mission_status(self, msg: MissionStatus) -> None:
        # TODO: Update AMR states, run A* + TIMESTAMP planning, handle B2 yield & B4 simultaneous stop
        self.get_logger().debug(f'Received status from {msg.robot_id}: {msg.state}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FleetPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

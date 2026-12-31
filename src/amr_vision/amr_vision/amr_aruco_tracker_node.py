import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class AmrArucoTrackerNode(Node):
    """PC1/PC2 amr_aruco_tracker_node: ArUco marker detection for caller identity verification."""

    def __init__(self) -> None:
        super().__init__('amr_aruco_tracker_node')
        self.image_sub = self.create_subscription(
            Image, 'oakd/rgb/image_raw', self._on_image, 10
        )
        self.aruco_pub = self.create_publisher(String, 'aruco_id', 10)
        self.get_logger().info('amr_aruco_tracker_node initialized (skeleton)')

    def _on_image(self, msg: Image) -> None:
        # TODO: Detect ArUco markers and publish verified ID
        _ = msg


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AmrArucoTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

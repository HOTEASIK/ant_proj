import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class MarkerNode(Node):
    """PC1/PC2 marker_node: worker leg/gaiter YOLO Pose tracking."""

    def __init__(self) -> None:
        super().__init__('marker_node')
        self.image_sub = self.create_subscription(
            Image, 'oakd/rgb/image_raw', self._on_image, 10
        )
        self.get_logger().info('marker_node initialized (skeleton)')

    def _on_image(self, msg: Image) -> None:
        # TODO: Run YOLO Pose tracking on OAK-D stream
        _ = msg


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

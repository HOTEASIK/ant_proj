import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from amr_interfaces.msg import ZonePeople


class WebcamNode(Node):
    """PC4 webcam_node: YOLO26s + homography + ByteTrack -> publishes cctv/zone_people."""

    def __init__(self) -> None:
        super().__init__('webcam_node')
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.image_sub = self.create_subscription(
            CompressedImage, 'cctv/image_raw/compressed', self._on_image, sensor_qos
        )
        self.zone_pub = self.create_publisher(ZonePeople, 'cctv/zone_people', 10)
        self.get_logger().info('webcam_node initialized (skeleton)')

    def _on_image(self, msg: CompressedImage) -> None:
        # TODO: Decode MJPEG, run YOLO26s + homography + ByteTrack, publish ZonePeople
        _ = msg


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WebcamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

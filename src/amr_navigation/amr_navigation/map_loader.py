import rclpy
from rclpy.node import Node


class MapLoaderNode(Node):
    """PC1/PC2 map_loader: fetches .yaml + .pgm once from PC3 GET /api/map and loads local map_server."""

    def __init__(self) -> None:
        super().__init__('map_loader')
        self.declare_parameter('map_api_url', 'http://192.168.0.3:8000/api/map')
        self.declare_parameter('local_map_dir', '/tmp/amr_maps')

        # TODO: HTTP GET /api/map -> save .yaml + .pgm -> call map_server load_map service
        self.get_logger().info('map_loader initialized (skeleton)')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MapLoaderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

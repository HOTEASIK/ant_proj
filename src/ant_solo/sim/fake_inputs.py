"""시뮬레이션에서만 쓴다. 아직 없는 두 노드를 흉내 낸다.

  1) obstacle_cloud: LiDAR 점 가운데 깊이 카메라가 볼 수 있는 것만 보낸다.
     진짜 깊이 영상이 아니므로, 이걸로 통과해도 실제 카메라에서 다시 확인해야 한다.
     obstacle_clear_cloud: 같은 시야의 점을 먼 것까지 보낸다. 코스트맵이 치운 물체를 지울 때 쓴다.
  2) safety/heartbeat: 임무 노드가 보내는 '살아 있다' 신호
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from ant_solo.ros_util import transform

PERIOD_S = 0.2                          # 5 Hz
RANGE_MIN_M = 0.8                       # 깊이 카메라가 보는 거리
RANGE_MAX_M = 2.5
CLEAR_MAX_M = 3.0                       # 지우기용 점은 이 거리까지. 더 먼 점은 여기로 당긴다
HALF_VIEW = math.radians(19.95)         # 좌우로 보는 각도의 절반
POINT_HEIGHT_M = 0.19


class FakeInputs(Node):
    def __init__(self):
        super().__init__('fake_inputs')
        self.scan = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cloud_pub = self.create_publisher(PointCloud2, 'obstacle_cloud', qos_profile_sensor_data)
        self.clear_pub = self.create_publisher(PointCloud2, 'obstacle_clear_cloud', 1)
        self.heartbeat_pub = self.create_publisher(Header, 'safety/heartbeat', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)

        self.cloud_timer = self.create_timer(PERIOD_S, self.publish_cloud)
        self.heartbeat_timer = self.create_timer(PERIOD_S, self.publish_heartbeat)

    def scan_callback(self, msg):
        self.scan = msg

    def publish_heartbeat(self):
        self.heartbeat_pub.publish(Header(stamp=self.get_clock().now().to_msg()))

    def publish_cloud(self):
        # 같은 scan을 두 번 보내지 않는다
        scan = self.scan
        self.scan = None
        if scan is None:
            return
        try:
            tf = self.tf_buffer.lookup_transform('base_link', scan.header.frame_id, Time())
        except TransformException:
            return

        # 거리와 각도 → 로봇 기준의 점
        ranges = np.array(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        valid = np.isfinite(ranges)
        x = ranges[valid] * np.cos(angles[valid])
        y = ranges[valid] * np.sin(angles[valid])
        points = transform(np.c_[x, y, np.zeros(len(x))], tf.transform)

        # 깊이 카메라가 볼 수 있는 점만 남긴다
        distance = np.hypot(points[:, 0], points[:, 1])
        angle = np.arctan2(points[:, 1], points[:, 0])
        seen = (distance > RANGE_MIN_M) & (np.abs(angle) < HALF_VIEW)
        points, distance = points[seen], distance[seen]

        # 지우기용 점: 먼 점은 같은 방향의 CLEAR_MAX_M 자리로 당긴다
        clear = points * np.minimum(1.0, CLEAR_MAX_M / distance)[:, None]
        self.publish_points(self.clear_pub, scan.header.stamp, clear)
        self.publish_points(self.cloud_pub, scan.header.stamp, points[distance < RANGE_MAX_M])

    def publish_points(self, publisher, stamp, points):
        header = Header(stamp=stamp, frame_id='base_link')
        xyz = np.c_[points, np.full(len(points), POINT_HEIGHT_M)].astype(np.float32)
        publisher.publish(create_cloud_xyz32(header, xyz))


def main(args=None):
    rclpy.init(args=args)
    node = FakeInputs()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

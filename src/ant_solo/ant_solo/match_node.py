"""일치율 노드. AMCL이 위치를 맞게 찾았는지 따로 확인한다.

일치율 = LiDAR 점 가운데 지도의 벽에서 0.2 m 안에 들어온 비율 (0~1)
위치가 맞으면 점이 벽 위에 놓이고, 틀리면 엉뚱한 곳에 놓인다.
"""
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener

WALL_VALUE = 65             # 지도 칸의 값이 이 이상이면 벽
MIN_POINTS = 50             # 점이 이보다 적으면 계산하지 않는다
SCAN_INTERVAL_NS = 1e8      # scan은 0.1초에 하나만 둔다
OUTSIDE_M = 9.0             # 지도 밖의 점은 벽에서 아주 멀다고 본다


class Match(Node):
    def __init__(self):
        super().__init__('match_node')
        self.near = self.declare_parameter('near_m', 0.2).value
        self.far = self.declare_parameter('max_range_m', 8.0).value

        self.wall_distance = None   # 칸마다 가장 가까운 벽까지의 거리
        self.map_info = None
        self.scans = deque(maxlen=10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)

        self.match_pub = self.create_publisher(Float32, 'localization/match', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.map_callback, latched)
        self.create_subscription(LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)
        self.timer = self.create_timer(0.2, self.timer_callback)

    def map_callback(self, msg):
        """지도를 받으면 칸마다 벽까지의 거리를 미리 계산해 둔다."""
        data = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        occupied = data >= WALL_VALUE
        self.map_info = msg.info
        self.wall_distance = None
        if occupied.any():
            self.wall_distance = distance_transform_edt(~occupied) * msg.info.resolution

    def scan_callback(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        if self.scans:
            last_stamp = Time.from_msg(self.scans[-1].header.stamp)
            if abs((stamp - last_stamp).nanoseconds) < SCAN_INTERVAL_NS:
                return
        self.scans.append(msg)

    def latest_scan(self):
        """잰 시각의 위치(tf)가 이미 온 scan 가운데 가장 새것. 없으면 (None, None)

        옛 위치로 계산하면 달리는 동안 일치율이 잘못 낮게 나온다.
        """
        for scan in reversed(self.scans):
            try:
                stamp = Time.from_msg(scan.header.stamp)
                tf = self.tf_buffer.lookup_transform('map', scan.header.frame_id, stamp)
            except TransformException:
                continue
            # 쓴 scan과 그보다 오래된 것은 버린다
            while self.scans and self.scans[0] is not scan:
                self.scans.popleft()
            self.scans.popleft()
            return scan, tf.transform
        return None, None

    def timer_callback(self):
        if self.wall_distance is None:
            return
        scan, tf = self.latest_scan()
        if scan is None:
            return

        # 1) 거리와 각도 → LiDAR 기준의 점
        ranges = np.array(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        valid = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < self.far)
        if valid.sum() < MIN_POINTS:
            return
        x = ranges[valid] * np.cos(angles[valid])
        y = ranges[valid] * np.sin(angles[valid])

        # 2) 지도 기준의 점. LiDAR가 뒤집혀 달려 있어도 맞게 회전 전체를 계산한다
        q = tf.rotation
        map_x = (1 - 2 * (q.y**2 + q.z**2)) * x + 2 * (q.x * q.y - q.z * q.w) * y + tf.translation.x
        map_y = 2 * (q.x * q.y + q.z * q.w) * x + (1 - 2 * (q.x**2 + q.z**2)) * y + tf.translation.y

        # 3) 점이 들어간 칸의 '벽까지 거리'를 읽는다
        info = self.map_info
        cols = np.floor((map_x - info.origin.position.x) / info.resolution).astype(int)
        rows = np.floor((map_y - info.origin.position.y) / info.resolution).astype(int)
        inside = (cols >= 0) & (rows >= 0) & (cols < info.width) & (rows < info.height)
        distance = np.full(len(cols), OUTSIDE_M)
        distance[inside] = self.wall_distance[rows[inside], cols[inside]]

        # 4) 벽 가까이에 있는 점의 비율이 일치율이다
        match = float((distance < self.near).mean())
        self.match_pub.publish(Float32(data=match))


def main(args=None):
    rclpy.init(args=args)
    node = Match()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

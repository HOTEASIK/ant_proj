"""지도 불러오기 노드. DB의 지도를 Nav2에 넣고, 충전독에 있으면 처음 위치를 알려 준다.

상태 (map/status): LOADING → LOCALIZING → READY
실패하면 NO_MAP (DB에 쓸 지도가 없음), LOAD_FAILED (Nav2가 못 읽음). 1초마다 다시 해 본다.
"""
import math
import os
import sqlite3
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from irobot_create_msgs.msg import DockStatus
from nav2_msgs.srv import LoadMap
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Float32, String

from ant_solo import map_db

RESEND_POSE_S = 5.0     # AMCL이 늦게 켜져도 받도록 이 간격으로 다시 보낸다
REPLY_TIMEOUT_S = 5.0   # map_server의 답을 이만큼 기다린다. 넘으면 다시 요청한다
FAILED_STATES = ('NO_MAP', 'LOAD_FAILED')


class MapLoader(Node):
    def __init__(self):
        super().__init__('map_loader')
        self.db = self.declare_parameter('db', '').value
        self.cache = os.path.expanduser(self.declare_parameter('cache', '~/.cache/ant_maps').value)
        self.match_ok = self.declare_parameter('match_ok', 0.8).value
        self.match_time = self.declare_parameter('match_time_s', 1.0).value

        self.state = ''
        self.map_row = None         # DB에서 읽은 지도 한 줄
        self.docked = False
        self.request = None         # 답을 기다리는 요청 (Future). 없으면 None
        self.request_time = 0.0     # 그 요청을 보낸 때
        self.pose_sent_time = None  # 처음 위치를 보낸 시각
        self.good_since = None      # 일치율이 좋아진 시각

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, 'map/status', latched)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)

        self.create_subscription(DockStatus, 'dock_status', self.dock_status_callback, qos_profile_sensor_data)
        self.create_subscription(Float32, 'localization/match', self.match_callback, 10)
        self.load_client = self.create_client(LoadMap, 'map_server/load_map')

        self.set_state('LOADING')
        self.timer = self.create_timer(1.0, self.timer_callback)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def set_state(self, state, detail=''):
        """상태가 바뀌었을 때만 알린다."""
        if state == self.state:
            return
        self.state = state
        self.status_pub.publish(String(data=state))
        if state in FAILED_STATES:
            self.get_logger().error(f'{state} {detail}')
        else:
            self.get_logger().info(f'{state} {detail}')

    def dock_status_callback(self, msg):
        self.docked = msg.is_docked

    def timer_callback(self):
        if self.state == 'LOADING' or self.state in FAILED_STATES:
            self.load_map()
        elif self.state == 'LOCALIZING' and self.docked:
            # 충전독에 있을 때만 자리를 확실히 안다
            if self.pose_sent_time is None or self.now() - self.pose_sent_time > RESEND_POSE_S:
                self.send_initial_pose()

    def load_map(self):
        """DB에서 지도를 꺼내 파일로 쓰고, map_server에 읽으라고 한다."""
        if self.request is not None:
            if time.monotonic() - self.request_time < REPLY_TIMEOUT_S:
                return
            # map_server가 켜지는 중이면 답이 아예 안 올 수 있다. 버리고 다시 보낸다
            self.get_logger().warning('map_server의 답이 없어 다시 요청합니다.')
            self.load_client.remove_pending_request(self.request)
            self.request = None

        if not self.load_client.service_is_ready():
            return
        try:
            connection = map_db.connect(self.db)
            try:
                self.map_row = map_db.load_active(connection)
            finally:
                connection.close()
            map_file = map_db.export(self.map_row, self.cache)
        except (map_db.MapError, sqlite3.Error, OSError) as error:
            self.set_state('NO_MAP', str(error))
            return

        self.request = self.load_client.call_async(LoadMap.Request(map_url=map_file))
        self.request_time = time.monotonic()
        self.request.add_done_callback(self.loaded_callback)

    def loaded_callback(self, future):
        """map_server의 답을 확인한다."""
        if future is not self.request:
            return  # 이미 포기한 요청의 늦은 답
        self.request = None
        if future.exception() or future.result().result != LoadMap.Response.RESULT_SUCCESS:
            self.set_state('LOAD_FAILED', str(future.exception() or future.result().result))
            return

        # 다른 지도가 들어가지 않았는지 크기로 한 번 더 본다
        info = future.result().map.info
        if (info.width, info.height) != (self.map_row['width'], self.map_row['height']):
            self.set_state('LOAD_FAILED', '크기가 다름')
            return
        self.set_state('LOCALIZING', f"{self.map_row['map_id']} {info.width}×{info.height}칸")

    def send_initial_pose(self):
        """충전독의 자리를 AMCL에 처음 위치로 준다."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        pose = msg.pose.pose
        pose.position.x = self.map_row['dock_x']
        pose.position.y = self.map_row['dock_y']
        pose.orientation.z = math.sin(self.map_row['dock_yaw'] / 2)
        pose.orientation.w = math.cos(self.map_row['dock_yaw'] / 2)

        # 얼마나 확실한지 (분산). 0번은 x, 7번은 y, 35번은 yaw
        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.03

        self.pose_pub.publish(msg)
        self.pose_sent_time = self.now()
        self.good_since = None

    def match_callback(self, msg):
        """일치율이 1초 동안 좋으면 준비가 끝난 것이다."""
        if self.state != 'LOCALIZING':
            return
        if msg.data < self.match_ok:
            self.good_since = None
            return
        if self.good_since is None:
            self.good_since = self.now()
        if self.now() - self.good_since >= self.match_time:
            self.set_state('READY', f'일치율 {msg.data:.2f}')


def main(args=None):
    rclpy.init(args=args)
    node = MapLoader()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

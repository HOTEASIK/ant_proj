"""ROS 토픽을 받아 RobotBase의 값을 채운다. drive.py와 safety_watch.py가 함께 쓴다."""
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Empty

from .robot_base import RobotBase
from .ros_util import LATCHED


class RosRobot(RobotBase):
    def __init__(self, node, p):
        super().__init__(p)
        self.node = node

        # 구독: 로봇의 상태
        node.create_subscription(BatteryState, 'battery_state', self.battery_callback, qos_profile_sensor_data)
        node.create_subscription(String, 'map/status', self.map_status_callback, LATCHED)
        node.create_subscription(Bool, 'safety/locked', self.locked_callback, LATCHED)
        node.create_subscription(Float32, 'localization/match', self.match_callback, 10)

        # 멈춰 있는 AMCL에 다시 추정하라고 요청하는 서비스
        self.nomotion_client = node.create_client(Empty, 'request_nomotion_update')

    def now(self):
        """지금 시각 (s). 시뮬레이션에서는 시뮬레이션 시간이다."""
        return self.node.get_clock().now().nanoseconds / 1e9

    def battery_callback(self, msg):
        self.battery = float(msg.percentage)

    def map_status_callback(self, msg):
        self.map_status = msg.data

    def locked_callback(self, msg):
        self.locked = msg.data

    def match_callback(self, msg):
        self.set_match(msg.data)

    def nomotion_update(self):
        """멈춘 채로 위치를 다시 추정하게 한다."""
        if self.nomotion_client.service_is_ready():
            self.nomotion_client.call_async(Empty.Request())

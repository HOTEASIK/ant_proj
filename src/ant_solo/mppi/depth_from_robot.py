"""로봇의 압축된 깊이 영상(compressedDepth)을 받아 이 PC에서 푼다. 로봇에는 아무것도 설치하지 않는다.

  oakd/stereo/image_raw/compressedDepth (카메라 노드가 원래 내보냄, 와이파이) → pc/depth (Image 16UC1, 이 PC 안에서만 씀)
pc_sensors.launch.py가 켠다. 5초마다 받은 장수와 와이파이로 온 양을 알린다. 원본(image_raw)은 약 10 MB/s라 받지 않는다.
"""
from array import array

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

HEADER = 12             # compressedDepth는 PNG 앞에 12바이트 머리말이 붙는다


# 압축을 푸는 계산만 한다 (ROS 통신 없음)
def decode(msg):
    """16비트 mm 배열. 풀 수 없으면 None"""
    # 16UC1 = 16비트 정수, 단위 mm. RVL은 PNG와 다른 압축이라 여기서 풀지 못한다
    if '16UC1' not in msg.format or 'rvl' in msg.format.lower():
        return None
    # UNCHANGED가 없으면 OpenCV가 8비트로 줄여 거리가 망가진다
    depth = cv2.imdecode(np.frombuffer(msg.data, np.uint8)[HEADER:], cv2.IMREAD_UNCHANGED)
    return depth if depth is not None and depth.dtype == np.uint16 and depth.ndim == 2 else None


# 받기 → 풀기 → 내보내기만 하는 노드
class DepthFromRobot(Node):
    def __init__(self):
        super().__init__('depth_from_robot')
        # 5초 동안 받은 장수와 바이트 수. report가 알린 뒤 0으로 되돌린다
        self.count, self.size = 0, 0
        # sensor_data 방식은 늦은 것을 다시 보내지 않는다. 옛 영상보다 새 영상이 중요하기 때문이다
        self.pub = self.create_publisher(Image, 'pc/depth', qos_profile_sensor_data)
        self.create_subscription(CompressedImage, 'oakd/stereo/image_raw/compressedDepth', self.on_image, qos_profile_sensor_data)
        self.create_timer(5.0, self.report)

    # 영상이 올 때마다 불린다
    def on_image(self, msg):
        depth = decode(msg)
        if depth is None:
            self.get_logger().warning(f'풀 수 없는 형식: {msg.format}', throttle_duration_sec=5.0)
            return
        self.count, self.size = self.count + 1, self.size + len(msg.data)
        # 찍은 시각과 좌표계(header)를 그대로 넘긴다. 바꾸면 점이 엉뚱한 자리에 찍힌다. step은 한 줄의 바이트 수(픽셀당 2바이트)
        out = Image(header=msg.header, height=depth.shape[0], width=depth.shape[1], encoding='16UC1', step=2 * depth.shape[1])
        # <u2 = 작은 자리가 앞에 오는 16비트. array로 넣으면 리스트보다 훨씬 빠르다
        out.data = array('B', depth.astype('<u2').tobytes())
        self.pub.publish(out)

    # 5초마다 불린다. 여기 숫자가 보이면 카메라와 와이파이가 살아 있는 것이다
    def report(self):
        if self.count:
            self.get_logger().info(f'깊이 {self.count / 5:.1f} Hz, 와이파이 {self.size / 5e6:.2f} MB/s')
        else:
            self.get_logger().warning('깊이 영상이 오지 않음 (충전독에 있으면 카메라가 꺼진다)')
        self.count, self.size = 0, 0


def main():
    rclpy.init()
    try:
        rclpy.spin(DepthFromRobot())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

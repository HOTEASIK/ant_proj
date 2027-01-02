#!/usr/bin/env python3
"""깊이 이미지를 PNG로 저장한다. drive.py가 이 PC에서 켠다 (<기록>_depth 폴더). 로봇에는 아무것도 설치하지 않는다.
파일 이름이 찍은 시각(ns)이다. 16비트, mm, 크기는 절반. 초당 2장 (ROS 파라미터 hz)
"""
import os
import sys

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


# 깊이 영상을 초당 2장만 골라 PNG로 남긴다. 나중에 make_video.py가 쓴다
class DepthSnap(Node):
    def __init__(self, folder):
        super().__init__('depth_snap')
        # last는 마지막으로 저장한 영상의 시각(ns)
        self.folder, self.last, self.count = folder, 0, 0
        # 저장 간격 (ns)
        self.gap = int(1e9 / self.declare_parameter('hz', 2.0).value)
        self.create_subscription(Image, 'oakd/stereo/image_raw', self.on_image, qos_profile_sensor_data)

    def on_image(self, m):
        # 받은 시각이 아니라 찍은 시각을 쓴다. 다른 기록과 맞추기 위해서다
        now = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        # 영상 간격이 조금 흔들려도 한 장을 통째로 건너뛰지 않게 5% 여유를 둔다
        if now - self.last < self.gap * 0.95:
            return
        if m.encoding not in ('16UC1', 'mono16'):
            self.get_logger().warning(f'깊이 형식이 아님: {m.encoding}', throttle_duration_sec=5.0)
            return
        # 바이트를 16비트 배열로 읽고, 가로세로 한 칸씩 건너뛰어 절반으로 줄인다
        depth = np.frombuffer(m.data, '>u2' if m.is_bigendian else '<u2').reshape(m.height, m.step // 2)[::2, :m.width:2].astype(np.uint16)
        # 압축은 가장 약하게(1). 주행 중 CPU를 덜 쓴다
        if cv2.imwrite(os.path.join(self.folder, f'{now}.png'), depth, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
            self.last, self.count = now, self.count + 1


def main():
    if len(sys.argv) < 2 or sys.argv[1].startswith('-'):
        sys.exit(__doc__)
    folder = os.path.expanduser(sys.argv[1])
    os.makedirs(folder)                     # 이미 있으면 멈춘다. 다른 주행과 섞이지 않게
    rclpy.init()
    node = DepthSnap(folder)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    print(f'{node.count}장 저장: {folder}')


if __name__ == '__main__':
    main()

"""노드들이 함께 쓰는 변환 함수."""
import math

import numpy as np
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Pose
from rclpy.qos import DurabilityPolicy, QoSProfile

from .path_core import Grid, Plan

# 늦게 켜진 노드도 마지막 값을 받는 통신 설정 (지도, 상태처럼 가끔 보내는 값에 쓴다)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

OCCUPIED = 50  # 지도 칸의 값이 이 이상이면 벽 (0: 빈 곳, 100: 벽, -1: 모름)


def sec(stamp):
    """ROS 시각을 초로 바꾼다."""
    return stamp.sec + stamp.nanosec / 1e9


def yaw_of(q):
    """쿼터니언(x, y, z, w)에서 바라보는 방향(yaw)만 꺼낸다."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def pose3(pose):
    """ROS Pose → (x, y, yaw)"""
    return pose.position.x, pose.position.y, yaw_of(pose.orientation)


def to_pose(q):
    """(x, y, yaw) → ROS Pose"""
    pose = Pose()
    pose.position.x = float(q[0])
    pose.position.y = float(q[1])
    # 바닥에서만 도는 로봇이라 z축 회전만 있다
    pose.orientation.z = math.sin(q[2] / 2)
    pose.orientation.w = math.cos(q[2] / 2)
    return pose


def to_grid(msg):
    """OccupancyGrid → Grid. 모르는 칸(-1)도 막힌 것으로 본다."""
    data = np.array(msg.data, np.int16).reshape(msg.info.height, msg.info.width)
    occupied = (data < 0) | (data >= OCCUPIED)
    origin = msg.info.origin.position
    return Grid(occupied, msg.info.resolution, (origin.x, origin.y))


def to_plan(msg):
    """FleetPlan → Plan"""
    return Plan(plan_id=msg.plan_id, step=msg.step_s, start=sec(msg.start_time),
                xyt=np.c_[msg.x, msg.y, msg.yaw].astype(float),
                vw=np.c_[msg.v, msg.w].astype(float),
                request_id=msg.request_id, ok=msg.ok, reason=msg.reason)


def transform(xyz, t):
    """점들(N×3)을 tf로 옮긴 뒤 xy만 돌려준다.

    yaw만이 아니라 회전 전체를 계산한다. 센서가 뒤집혀 달려 있어도 맞게 하기 위해서다.
    """
    q = t.rotation
    x, y, z = np.asarray(xyz, float).T
    new_x = ((1 - 2 * (q.y ** 2 + q.z ** 2)) * x
             + 2 * (q.x * q.y - q.z * q.w) * y
             + 2 * (q.x * q.z + q.y * q.w) * z + t.translation.x)
    new_y = (2 * (q.x * q.y + q.z * q.w) * x
             + (1 - 2 * (q.x ** 2 + q.z ** 2)) * y
             + 2 * (q.y * q.z - q.x * q.w) * z + t.translation.y)
    return np.c_[new_x, new_y]


class Canceler:
    """여러 액션의 목표를 한 번에 취소한다.

    누가 보낸 목표인지 몰라도 취소할 수 있도록 액션의 취소 서비스를 직접 부른다.
    """

    def __init__(self, node, action_names):
        self.cancel_clients = [node.create_client(CancelGoal, f'{name}/_action/cancel_goal')
                               for name in action_names]
        self.futures = []

    def cancel(self):
        """취소를 요청한다. 답을 기다리지 않는다."""
        self.futures = []
        for client in self.cancel_clients:
            if client.service_is_ready():
                # 목표 번호를 비워 보내면 '모든 목표'라는 뜻이다
                self.futures.append(client.call_async(CancelGoal.Request()))

    def done(self):
        """모든 액션이 취소 요청에 답했는가"""
        return all(future.done() for future in self.futures)

"""경로 추종 계산 (A3). ROS 없이 계산만 하므로 따로 시험할 수 있다."""
import math

from .path_core import wrap

TURN_FIRST_ANGLE = math.radians(45)  # 방향이 이보다 틀리면 앞으로 가지 않고 먼저 돈다


def errors(pose, ref):
    """있어야 할 자세(ref)에서 지금 자세(pose)가 얼마나 벗어났는지 계산한다.

    돌려주는 값: (앞뒤 오차, 옆 오차, 방향 오차)
      앞뒤: 앞서 있으면 +, 뒤처졌으면 -
      옆:   왼쪽으로 벗어났으면 +
    """
    dx = pose[0] - ref[0]
    dy = pose[1] - ref[1]
    cos_yaw = math.cos(ref[2])
    sin_yaw = math.sin(ref[2])

    # 지도 기준의 차이를, 있어야 할 자세가 보는 방향 기준으로 돌린다
    e_x = cos_yaw * dx + sin_yaw * dy
    e_y = -sin_yaw * dx + cos_yaw * dy
    e_yaw = wrap(pose[2] - ref[2])
    return e_x, e_y, e_yaw


def command(pose, ref, ratio, p):
    """보낼 속도를 계산한다. 돌려주는 값: (v m/s, w rad/s)

    ratio: 속도 비율. 1이면 그대로, 0.5면 절반
    """
    e_x, e_y, e_yaw = errors(pose, ref)
    v_ref = ref[3] * ratio
    w_ref = ref[4] * ratio

    # 속도 = 목표 속도 + 오차를 줄이는 보정
    v = v_ref * math.cos(e_yaw) - p.track_kx * e_x
    w = w_ref - p.track_ky * v_ref * e_y - p.track_kyaw * math.sin(e_yaw)

    if abs(e_yaw) > TURN_FIRST_ANGLE:
        v = 0.0

    # 한도 안으로 자른다. v의 아래쪽이 0이므로 후진하지 않는다
    v = min(max(v, 0.0), p.max_vel)
    w = min(max(w, -p.max_vel_theta), p.max_vel_theta)
    return v, w


class Clock:
    """경로 안의 시각. 로봇이 멈추면 함께 멈춘다."""

    def __init__(self):
        self.t = 0.0

    def step(self, dt, ratio, e_x, p):
        """dt초만큼 시각을 흐르게 한다. 로봇이 많이 뒤처졌으면 기다려 준다."""
        if e_x > -p.cross_err_max_m:
            self.t += dt * ratio
        return self.t

"""공통 1. 출발 전 확인."""
import math

import numpy as np

from .obstacle import not_wall

ALL_CHECKS = ('battery', 'map', 'lock', 'loc', 'clear')
BEEP_PERIOD_S = 3.0      # 둘레가 막혔을 때 알림음 간격
MIN_SCAN_POINTS = 3      # LiDAR 점이 이만큼 있으면 물체로 본다
DETOUR_FACTOR = 1.5      # 길은 직선이 아니므로 직선거리보다 길게 잡는다


def around(r):
    """둘레가 비었는지 본다. 비었으면 '', 아니면 이유를 돌려준다.

    앞쪽은 깊이 카메라, 사방은 LiDAR로 본다.
    LiDAR로 장애물을 보는 것은 멈춰 있을 때뿐이다.
    """
    p = r.p
    pose = r.pose()

    # 센서가 끊겼으면 비었다고 말할 수 없다
    if not r.cloud_fresh() or not r.scan_fresh():
        return 'SENSOR_LOST'
    if pose is None:
        return 'LOST'

    # 지도에 있는 벽은 장애물이 아니므로 뺀다
    scan_points = not_wall(r.scan, r.grid, p)
    cloud_points = not_wall(r.cloud, r.grid, p)

    # 1) 사방: 가까운 LiDAR 점이 있는가
    if len(scan_points):
        distance = np.hypot(*(scan_points - pose[:2]).T)
        if (distance < p.depart_clear_scan_m).sum() >= MIN_SCAN_POINTS:
            return 'OBSTACLE'

    # 2) 앞쪽: 로봇이 지나갈 폭 안에 깊이 카메라 점이 있는가
    if len(cloud_points):
        offset = cloud_points - pose[:2]
        yaw = pose[2]
        # 지도 좌표를 로봇이 보는 좌표로 바꾼다 (forward: 앞, left: 왼쪽)
        forward = offset @ (math.cos(yaw), math.sin(yaw))
        left = offset @ (-math.sin(yaw), math.cos(yaw))
        half_width = p.robot_radius + p.path_margin_m
        inside = (forward > 0) & (forward < p.depart_clear_m) & (np.abs(left) < half_width)
        if inside.sum() >= p.min_points:
            return 'OBSTACLE'

    return ''


def depart_check(r, checks=ALL_CHECKS, goal=None, group=()):
    """출발해도 되는지 확인한다. 돌려주는 값: (출발 가능, 이유)

    checks: 확인할 항목. 필요한 것만 골라서 볼 수 있다
    goal:   목표 자세. 배터리가 얼마나 필요한지 계산할 때 쓴다
    group:  함께 달리는 로봇 이름. 혼자면 비어 있다
    """
    p = r.p
    together = len(group) > 1

    # 1) 배터리: 목표까지 갈 만큼 있는가
    if 'battery' in checks:
        pose = r.pose()
        distance = 0.0
        if goal is not None and pose is not None:
            distance = DETOUR_FACTOR * math.dist(pose[:2], goal[:2])
        # 값을 아직 못 받았어도(None) 출발하지 않는다
        if r.battery is None or r.battery < p.battery_min(distance / p.plan_vel):
            return False, 'LOW_BATTERY'

    # 2) 지도: 불러오기와 처음 위치 잡기가 끝났는가
    if 'map' in checks:
        if r.map_status != 'READY' or r.grid is None:
            return False, 'NO_MAP'
        # 함께 달릴 때는 시계도 맞아야 한다. 혼자면 맞출 상대가 없다
        if together:
            offset = r.clock_offset
            if offset is None or abs(offset) > p.clock_offset_max_s:
                return False, 'CLOCK'

    # 3) 정지 잠금: 확실히 풀려 있는가 (모르면 잠긴 것으로 본다)
    if 'lock' in checks and r.locked is not False:
        return False, 'STOP_CMD'

    # 4) 위치: 지금 내 자리를 믿을 수 있는가
    if 'loc' in checks:
        if r.pose() is None or r.match is None or r.match < p.loc_match_resume:
            return False, 'LOST'

    # 5) 둘레: 비어 있는가. 막혔으면 소리를 내며 기다린다
    if 'clear' not in checks:
        return True, ''

    start_time = r.now()
    last_beep = -1e9
    human_called = False

    while why := around(r):
        if r.now() - last_beep >= BEEP_PERIOD_S:
            r.beep()
            last_beep = r.now()

        if r.now() - start_time >= p.depart_clear_timeout_s:
            # 함께 달릴 때는 상대가 기다리고 있으므로 실패로 끝낸다
            if together:
                return False, why
            # 혼자면 사람을 한 번 부르고 계속 기다린다
            if not human_called:
                r.state('사람 호출', why)
                human_called = True
        yield

    return True, ''

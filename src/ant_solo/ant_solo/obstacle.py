"""장애물 분류. 깊이 카메라의 점을 '무엇이, 얼마나 빨리, 틈은 얼마나'로 바꾼다.

순서: 벽 빼기 → 경로 위인지 보기 → 점 묶기 → 속도 재기 → 틈 재기
ROS 없이 계산만 한다.
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

# 장애물의 종류. ant_interfaces/ObstacleInfo.kind와 같은 번호다
# 0은 '없음'. 코드에서는 None으로 나타낸다
PASSABLE = 1    # 멈춰 있고, 옆으로 지나갈 수 있음
MOVING = 2      # 움직임
BLOCKED = 3     # 멈춰 있고, 지나갈 틈이 없음

GAP_SEARCH_M = 3.0   # 틈을 찾는 범위 (경로 좌우)
GAP_STEP_M = 0.02    # 틈을 재는 간격
SAME_OBJECT_M = 1.0  # 이보다 멀리 옮겨 갔으면 다른 물체로 본다


@dataclass
class Obstacle:
    kind: int          # 위의 종류
    x: float           # 물체를 감싸는 원의 가운데 (m)
    y: float
    radius: float      # 감싸는 원의 반경 (m)
    gap_width: float   # 옆에 남은 틈 (m)
    speed: float       # 속도 (m/s)
    sure: bool         # 움직이는지 판단할 만큼 지켜봤는가


def on_path(points, path, p):
    """점마다, 로봇이 경로를 지날 때 닿는지 (True/False)"""
    if len(points) == 0 or len(path) == 0:
        return np.zeros(len(points), bool)
    # cKDTree: 가장 가까운 점을 빨리 찾아 주는 도구
    distance, _ = cKDTree(path).query(points)
    return distance <= p.robot_radius + p.path_margin_m


def not_wall(points, grid, p):
    """지도에 있는 벽 가까이의 점을 뺀다. 남은 점이 장애물 후보다."""
    if len(points) == 0:
        return points
    return points[grid.at(points) > p.map_wall_tol_m]


def clusters(points, gap):
    """gap보다 가까운 점끼리 묶는다. 점마다 묶음 번호를 돌려준다."""
    pairs = cKDTree(points).query_pairs(gap, output_type='ndarray')
    count = len(points)
    links = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(count, count))
    _, labels = connected_components(links, directed=False)
    return labels


def side_gap(grid, path, index, points):
    """물체 옆에 남은 가장 넓은 틈 (m). 경로에 수직인 선 위에서 잰다."""
    # 경로의 방향과, 그에 수직인 방향을 구한다
    before = path[max(0, index - 2)]
    after = path[min(len(path) - 1, index + 2)]
    direction = after - before
    length = np.hypot(*direction)
    unit = direction / length if length > 1e-6 else np.array([1.0, 0.0])
    side = np.array([-unit[1], unit[0]])

    # 수직인 선 위의 점마다 벽이 없는지 본다
    offsets = np.arange(-GAP_SEARCH_M, GAP_SEARCH_M + 0.001, GAP_STEP_M)
    line = path[index] + offsets[:, None] * side
    free = grid.at(line) > grid.res

    # 물체가 차지한 구간은 막힌 것으로 한다
    object_side = (points - path[index]) @ side
    if len(object_side):
        left_of_object = offsets < object_side.min() - GAP_STEP_M
        right_of_object = offsets > object_side.max() + GAP_STEP_M
        free &= left_of_object | right_of_object

    # 이어서 비어 있는 가장 긴 구간이 틈의 폭이다
    widest = 0.0
    run = 0
    for is_free in free:
        run = run + 1 if is_free else 0
        widest = max(widest, run * GAP_STEP_M)
    return widest


class Watcher:
    """경로 위의 물체를 지켜본다. 카메라 점이 새로 올 때마다 update를 부른다."""

    def __init__(self, p):
        self.p = p
        self.hist = deque()  # (시각, 물체의 가운데) 기록. 속도를 잴 때 쓴다

    def update(self, t, points, path, robot, grid):
        """경로 위에서 가장 가까운 물체를 Obstacle로 돌려준다. 없으면 None"""
        p = self.p
        points = np.asarray(points, float).reshape(-1, 2)
        points = not_wall(points, grid, p)
        hit = on_path(points, path, p)

        # 오래된 기록을 버린다
        while self.hist and t - self.hist[0][0] > 2 * p.track_window_s:
            self.hist.popleft()

        # 점이 너무 적으면 잡음으로 본다
        if hit.sum() < p.min_points:
            return None

        # 경로 위의 점 가운데 로봇과 가장 가까운 점이 속한 묶음을 고른다
        labels = clusters(points, p.cluster_gap_m)
        distance = np.hypot(*(points[hit] - robot[:2]).T)
        nearest_label = labels[hit][distance.argmin()]
        cluster = points[labels == nearest_label]
        center = cluster.mean(0)

        # 약 0.5초 전의 위치와 비교해 속도를 잰다
        old = [h for h in self.hist
               if t - h[0] >= 0.8 * p.track_window_s and math.dist(h[1], center) < SAME_OBJECT_M]
        speed = 0.0
        if old:
            old_time, old_center = old[-1]
            speed = math.dist(old_center, center) / (t - old_time)
        self.hist.append((t, center))

        # 물체 옆에 남은 틈을 잰다
        index = int(cKDTree(path).query(center)[1])
        gap = side_gap(grid, path, index, cluster)

        # 카메라는 앞면만 본다. 뒤로 폭의 절반만큼 더 있다고 보고 원의 가운데를 민다
        width = float(np.hypot(*(cluster.max(0) - cluster.min(0))))
        away = center - np.asarray(robot[:2])
        circle = center + away / max(np.hypot(*away), 1e-6) * width / 2

        # 종류를 정한다: 움직임 → 지나갈 수 있음 → 막힘
        if speed >= p.moving_speed_min:
            kind = MOVING
        elif gap >= p.min_gap_width:
            kind = PASSABLE
        else:
            kind = BLOCKED

        return Obstacle(kind=kind, x=float(circle[0]), y=float(circle[1]),
                        radius=0.71 * width + 0.05,  # 0.71 ≈ 정사각형을 감싸는 원 (√2 ÷ 2)
                        gap_width=gap, speed=speed, sure=bool(old))


def visible(robot, xy, p):
    """깊이 카메라가 지금 그 자리를 볼 수 있는가. 못 보면 '비었다'고 말할 수 없다."""
    dx = xy[0] - robot[0]
    dy = xy[1] - robot[1]
    distance = math.hypot(dx, dy)
    angle = math.remainder(math.atan2(dy, dx) - robot[2], 2 * math.pi)

    in_range = p.cloud_range_min <= distance <= p.cloud_range_max
    in_view = abs(angle) <= math.radians(p.cloud_fov_deg / 2)
    return in_range and in_view

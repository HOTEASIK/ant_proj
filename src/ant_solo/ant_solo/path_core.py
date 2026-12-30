"""경로 찾기와 시각 붙이기. ROS 없이 계산만 한다.

자세는 (x, y, yaw)이고 map 좌표다.
순서: 지도(Grid) → 길 찾기(search, A*) → 시각 붙이기(timed) → 경로(Plan)
"""
import heapq
import math
from dataclasses import dataclass, field

import numpy as np
from scipy.ndimage import distance_transform_edt

START_RELAX_M = 0.5     # 좁은 곳에서 출발할 때 여유를 줄여 주는 범위
WALL_COST = 3           # 벽에 가까운 칸에 더하는 비용의 크기
SKIP_SHORT_M = 0.03     # 이보다 짧은 구간은 건너뛴다


def wrap(angle):
    """각도를 -π ~ π 사이로 바꾼다. 예: 270° → -90°"""
    return math.remainder(angle, 2 * math.pi)


class Grid:
    """칸마다 벽까지의 거리를 아는 지도. 모르는 칸은 벽으로 본다."""

    def __init__(self, occ, res, origin):
        """occ: 막힌 칸이 True인 배열, res: 한 칸의 크기 (m), origin: 왼쪽 아래 구석 (x, y)"""
        self.occ = np.asarray(occ, bool)
        self.res = float(res)
        self.origin = (float(origin[0]), float(origin[1]))

        # 칸마다 가장 가까운 벽까지의 거리. 둘레에 한 칸을 덧대 지도 밖도 막힌 것으로 센다
        padded = np.pad(~self.occ, 1)
        self.clear = distance_transform_edt(padded)[1:-1, 1:-1] * self.res

    def cell(self, x, y):
        """좌표 → 칸 번호 (행, 열)"""
        row = int(math.floor((y - self.origin[1]) / self.res))
        col = int(math.floor((x - self.origin[0]) / self.res))
        return row, col

    def center(self, cell):
        """칸 번호 → 칸 가운데의 좌표"""
        row, col = cell
        return self.origin[0] + (col + 0.5) * self.res, self.origin[1] + (row + 0.5) * self.res

    def at(self, xy):
        """점마다 벽까지의 거리 (m). 지도 밖은 0"""
        points = np.atleast_2d(np.asarray(xy, float))[:, :2]
        cols, rows = np.floor((points - self.origin) / self.res).astype(int).T
        height, width = self.occ.shape
        inside = (rows >= 0) & (cols >= 0) & (rows < height) & (cols < width)

        distance = np.zeros(len(points))
        distance[inside] = self.clear[rows[inside], cols[inside]]
        return distance

    def blocked_by(self, discs):
        """물체 (x, y, 반경)을 벽처럼 더한 새 지도"""
        if not discs:
            return self
        rows, cols = np.indices(self.occ.shape)
        cell_x = self.origin[0] + (cols + 0.5) * self.res
        cell_y = self.origin[1] + (rows + 0.5) * self.res
        occ = self.occ.copy()
        for x, y, radius in discs:
            occ |= np.hypot(cell_x - x, cell_y - y) <= radius
        return Grid(occ, self.res, self.origin)


def line_clear(grid, a, b):
    """a에서 b까지 곧게 갈 때 벽과 가장 가까운 거리"""
    count = max(2, int(math.dist(a, b) / (grid.res / 2)) + 1)
    return float(grid.at(np.linspace(a, b, count)).min())


def search(grid, start, goal, hard, soft):
    """A*로 길을 찾는다.

    hard: 벽에서 반드시 띄울 거리
    soft: 되도록 띄울 거리. 이보다 가까우면 비용이 커져 피하게 된다
    돌려주는 값: (꺾이는 점들, '') 또는 (None, 이유)
    """
    start_cell = grid.cell(*start[:2])
    goal_cell = grid.cell(*goal[:2])

    if grid.at(goal)[0] < hard:
        return None, 'GOAL_BLOCKED'
    start_clear = grid.at(start)[0]
    if start_clear <= 0:
        return None, 'NO_PATH'

    # 칸마다 필요한 여유. 좁은 곳에 서 있으면 그 둘레에서만 지금 여유까지 허용한다
    height, width = grid.occ.shape
    need = np.full((height, width), hard)
    if start_clear < hard:
        rows, cols = np.indices((height, width))
        near_start = np.hypot(rows - start_cell[0], cols - start_cell[1]) * grid.res <= START_RELAX_M
        need[near_start] = max(start_clear - grid.res, grid.res)
    free = grid.clear >= need
    free[start_cell] = True

    # 칸 하나를 지나는 비용: 넓은 곳은 1, 벽에 가까울수록 커진다
    cost = 1 + WALL_COST * np.clip((soft - grid.clear) / soft, 0, 1)

    came_from = a_star(free, cost, start_cell, goal_cell)
    if came_from is None:
        return None, 'NO_PATH'

    # 목표에서 거꾸로 따라가 칸의 순서를 만든다
    cells = [goal_cell]
    while cells[-1] != start_cell:
        cells.append(came_from[cells[-1]])
    cells.reverse()

    points = [tuple(start[:2])]
    points += [grid.center(cell) for cell in cells[1:-1]]
    points += [tuple(goal[:2])]
    return straighten(grid, points, soft), ''


def a_star(free, cost, start, goal):
    """A*. 칸마다 '어디에서 왔는지'를 돌려준다. 길이 없으면 None

    살펴볼 순서 = 지금까지 든 비용 + 목표까지 남은 직선거리
    """
    height, width = free.shape
    best = {start: 0.0}     # 칸까지 오는 데 든 가장 작은 비용
    came_from = {}
    done = set()
    queue = [(0.0, start)]  # heapq: 가장 작은 값이 먼저 나오는 줄

    while queue:
        _, current = heapq.heappop(queue)
        if current == goal:
            return came_from
        if current in done:
            continue
        done.add(current)

        # 둘레의 8칸을 살핀다
        for d_row in (-1, 0, 1):
            for d_col in (-1, 0, 1):
                following = (current[0] + d_row, current[1] + d_col)
                if following == current:
                    continue
                if not (0 <= following[0] < height and 0 <= following[1] < width):
                    continue
                if not free[following]:
                    continue

                # 대각선은 √2칸이다
                new_cost = best[current] + math.hypot(d_row, d_col) * cost[following]
                if new_cost < best.get(following, math.inf):
                    best[following] = new_cost
                    came_from[following] = current
                    remaining = math.hypot(following[0] - goal[0], following[1] - goal[1])
                    heapq.heappush(queue, (new_cost + remaining, following))

    return None


def straighten(grid, points, soft):
    """계단처럼 꺾인 길을 펴서, 꼭 필요한 꺾이는 점만 남긴다."""
    clearance = grid.at(points)
    result = [points[0]]
    i = 0
    while i < len(points) - 1:
        # 원래 길만큼 벽에서 떨어진 채 곧게 이을 수 있는 가장 먼 점을 찾는다
        j = len(points) - 1
        while j > i + 1:
            allowed = min(soft, clearance[i:j + 1].min())
            if line_clear(grid, points[i], points[j]) >= allowed - 1e-9:
                break
            j -= 1
        result.append(points[j])
        i = j
    return result


@dataclass
class Plan:
    """TIMESTAMP 경로: step초마다 있어야 할 자세와 속도"""
    plan_id: str = ''
    step: float = 0.02
    start: float = 0.0                                                  # 출발 시각 (s)
    xyt: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))   # 자세 (x, y, yaw)
    vw: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))    # 속도 (v, w)
    request_id: str = ''
    ok: bool = True
    reason: str = ''                                                    # 실패한 이유

    @property
    def duration(self):
        """끝까지 걸리는 시간 (s)"""
        return max(0, len(self.xyt) - 1) * self.step

    @property
    def length(self):
        """전체 거리 (m)"""
        return path_length(self.xyt[:, :2])

    def index(self, t):
        """시각 t에 해당하는 점의 번호"""
        return int(np.clip(round(t / self.step), 0, len(self.xyt) - 1))

    def ref(self, t):
        """시각 t에 있어야 할 (x, y, yaw, v, w). 끝난 뒤에는 속도가 0이다."""
        i = self.index(t)
        v, w = self.vw[i] if 0 <= t < self.duration else (0.0, 0.0)
        x, y, yaw = self.xyt[i]
        return x, y, yaw, float(v), float(w)

    def ahead(self, t, dist=math.inf, gap=0.05):
        """시각 t부터 앞으로 dist까지의 점들. 간격은 gap"""
        points = self.xyt[self.index(t):, :2]
        if len(points) > 1:
            steps = np.hypot(*np.diff(points, axis=0).T)
            travelled = np.r_[0, np.cumsum(steps)]  # 점마다 지나온 거리
        else:
            travelled = np.zeros(1)
        wanted = np.arange(0, min(travelled[-1], dist) + 1e-9, gap)
        return np.c_[np.interp(wanted, travelled, points[:, 0]),
                     np.interp(wanted, travelled, points[:, 1])]

    def remaining(self, t):
        """시각 t부터 남은 거리 (m)"""
        return path_length(self.xyt[self.index(t):, :2])


def path_length(points):
    """점들을 이은 길이"""
    if len(points) < 2:
        return 0.0
    return float(np.hypot(*np.diff(points, axis=0).T).sum())


def ramp(dist, v, a, step):
    """dist를 가는 사다리꼴 속도를 만든다: 빨라짐 → 일정함 → 느려짐

    돌려주는 값: (시각마다 지나온 거리, 시각마다 속도)
    """
    if dist < 1e-6:
        return np.zeros(1), np.zeros(1)

    # 거리가 짧으면 최고 속도에 닿기 전에 줄여야 한다 (삼각형)
    v = min(v, math.sqrt(a * dist))
    accel_time = v / a
    total_time = dist / v + accel_time

    # 끝 시각이 step의 배수가 되도록 전체를 아주 조금 늘린다
    count = max(1, math.ceil(total_time / step))
    scale = total_time / (count * step)
    t = np.arange(count + 1) * step * scale

    speeding_up = t < accel_time
    slowing_down = t > total_time - accel_time
    distance = np.where(speeding_up, a * t * t / 2,
                        np.where(slowing_down, dist - a * (total_time - t) ** 2 / 2,
                                 v * (t - accel_time / 2)))
    speed = np.where(speeding_up, a * t,
                     np.where(slowing_down, a * (total_time - t), v))
    return distance, speed * scale


def timed(points, yaw0, yaw1, p):
    """꺾이는 점들에 시각을 붙인다. 점마다 멈춰서 돌고, 곧게 간다. 후진은 없다.

    yaw0: 출발할 때의 방향, yaw1: 도착할 때의 방향
    """
    poses = []
    speeds = []
    yaw = yaw0
    here = points[0]

    for target in list(points[1:]) + [None]:
        if target is None:
            next_yaw = yaw1  # 마지막: 목표 방향으로 돈다
        else:
            distance = math.dist(here, target)
            if distance < SKIP_SHORT_M:
                continue
            next_yaw = math.atan2(target[1] - here[1], target[0] - here[0])

        # 1) 제자리에서 돈다
        turn = wrap(next_yaw - yaw)
        sign = math.copysign(1, turn)
        angle, w = ramp(abs(turn), p.plan_vel_theta, p.plan_accel_theta, p.plan_step_s)
        count = len(angle)
        poses.append(np.c_[np.full(count, here[0]), np.full(count, here[1]), yaw + sign * angle])
        speeds.append(np.c_[np.zeros(count), sign * w])
        if target is None:
            break

        # 2) 곧게 간다
        yaw = next_yaw
        s, v = ramp(distance, p.plan_vel, p.plan_accel, p.plan_step_s)
        count = len(s)
        poses.append(np.c_[here[0] + s * math.cos(yaw), here[1] + s * math.sin(yaw), np.full(count, yaw)])
        speeds.append(np.c_[v, np.zeros(count)])
        here = target

    xyt = np.vstack(poses)
    xyt[:, 2] = (xyt[:, 2] + math.pi) % (2 * math.pi) - math.pi  # 각도를 -π ~ π로
    return Plan(step=p.plan_step_s, xyt=xyt, vw=np.vstack(speeds))


def make_plan(grid, start, goal, p, discs=(), remaining=0.0):
    """경로를 찾고 시각을 붙인다. 못 찾으면 ok=False인 Plan을 돌려준다.

    discs:     피해야 할 물체 (x, y, 반경)
    remaining: 원래 남아 있던 거리. 돌아가는 길이 너무 길면 거절한다 (0이면 보지 않음)
    """
    points, reason = search(grid.blocked_by(discs), start, goal, p.path_clear_m, p.path_clear_soft_m)
    if points is None:
        return Plan(ok=False, reason=reason)

    plan = timed(points, start[2], goal[2], p)
    if remaining > 1.0 and plan.length > p.max_detour_ratio * remaining:
        return Plan(ok=False, reason='DETOUR_TOO_LONG')
    return plan

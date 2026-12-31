"""구역의 중점(정차 위치)에 물체가 있을 때, 물체를 감싸는 삼각형의 꼭짓점 세 곳을 정한다. ROS를 쓰지 않는다. 규칙은 설계.md, 그림은 플로우차트 5쪽.

여기서는 "어느 점으로 갈지"만 정한다. 가는 길과 속도는 기존 Nav2와 MPPI가 정하고, 꼭짓점에서 360도 돌며 표식을 찾는 일은 ArUco 인식(담당 b)이 한다.

1 중점 둘레 0.5 m 안에 지도에 없는 물체가 있으면 삼각형을 그린다. 물체가 중점에서 r까지 뻗어 있으면 꼭짓점은 중점에서 2r (물체가 삼각형 안에 꽉 찬다)
2 작은 물체는 2r이면 꼭짓점이 물체에 너무 가까워 다시 출발하지 못한다. 그래서 r + 0.65 m보다 가깝게 두지 않는다
3 꼭짓점에도 물체가 있으면 그 꼭짓점만 바깥으로, 그 물체를 지날 때까지 늘린다. 구역을 벗어나면 그 꼭짓점은 건너뛴다
4 늘린 꼭짓점으로 가다 막히면, 중점의 물체와 꼭짓점의 물체 사이 가운데를 먼저 지나서 다시 간다(경유점). 그래도 막히면 건너뛴다

부르는 순서 (mission.py): blocked() 중점이 막혔나 → open() 삼각형과 갈 순서 → at() 꼭짓점의 좌표 → 가는 동안 fix() 꼭짓점도 막혔나
                         막히면 middle() 경유점, 좁은 틈 앞에서 멈추면 step() 징검다리
좌표는 모두 지도 기준 m, 각도는 rad다.
"""
import heapq
import math

import numpy as np

# 아래 값은 모두 [제안]. 시뮬레이션에서만 써 봤다
# ---- 물체가 있는지 볼 때 ----
NEAR_M = .5                     # 정차할 자리에서 이 안에 물체가 있으면 막힌 것. 출발 검사의 둘레(depart_clear_scan_m)와 같다
SEE_M = 2.5                     # 이보다 멀면 물체의 크기를 재지 않는다. 멀수록 LiDAR 점이 적어 부정확하다
STEADY_S = .6                   # 이만큼 이어서 보여야 물체로 친다. 지나가는 사람을 거른다
MIN_POINTS, LINK_M = 3, .2      # 물체로 보는 가장 적은 점의 수, 한 물체로 묶는 점 사이의 간격
# ---- 꼭짓점을 놓을 때 ----
ROOM_M = .65                    # 물체 겉에서 꼭짓점까지. NEAR_M에 도착 오차 0.15 m를 더함
EDGE_M = .35                    # 구역 경계와 벽에서 꼭짓점까지
# ---- 좁은 틈을 지날 때 ----
TIGHT_M, STEP_M = .29, .7       # 징검다리 길이 물체에서 떨어질 가장 작은 거리(로봇 반경 0.19 + 0.1), 징검다리까지의 길이. Nav2가 돌아가는 만큼 더해도 MPPI의 near_goal_distance(1.0 m)보다 짧아야 한다
MIDDLE_M = .25                  # 경유점에서 물체까지 가장 작은 거리. 사람이 확인하고 출발할 때의 PASS_M과 같다. 로봇 반경 0.19 m
BODY_M = .4                     # 사람의 가운데에서 이만큼은 몸으로 보고 비운다. 여기에 TIGHT_M이 더해진다


# [플로우차트 5쪽] "다음 꼭짓점으로 간다"의 징검다리
def step(grid, points, robot, target):
    """좁은 틈 앞에서 멈췄을 때 먼저 갈 곳 (x, y, 방향). 물체에서 멀리 지나는 길을 찾아 그 위 STEP_M 안쪽의 점을 고른다. 길이 없으면 None.

    왜 필요한가: 목표가 멀면 MPPI는 물체 근처의 비용을 크게 봐서 약 0.7 m 틈에 들어가지 못한다.
    목표까지 남은 길이 1 m보다 짧으면 그 비용을 거의 보지 않는다. 그래서 가까운 목표를 하나 주면 MPPI 값을 바꾸지 않고도 틈을 지난다.
    또 좌우 중 어느 쪽으로 갈지 여기서 정하므로, 길이 번갈아 바뀌어 왔다 갔다 하지 않는다.

    grid: 칸마다 벽까지의 거리를 아는 지도, points: 지도에 없는 물체의 점, robot과 target: (x, y, ...)"""
    # 1) 로봇과 목표를 둘러싼 네모(둘레 1.5 m 더)만 잘라 쓴다. 지도 전체를 보면 느리다. (c0, r0)부터 (c1, r1) 앞까지의 칸
    lo = np.floor((np.minimum(robot[:2], target[:2]) - 1.5 - grid.origin) / grid.res).astype(int)
    hi = np.ceil((np.maximum(robot[:2], target[:2]) + 1.5 - grid.origin) / grid.res).astype(int)
    (c0, r0), (c1, r1) = np.maximum(lo, 0), np.minimum(hi, grid.clear.shape[::-1])
    # 2) room: 칸마다 가장 가까운 벽이나 물체까지의 거리. 지도의 벽에서 시작해, 지금 LiDAR에 보이는 물체로 더 줄인다
    room = grid.clear[r0:r1, c0:c1].copy()
    xs, ys = (np.arange(c0, c1) + .5) * grid.res + grid.origin[0], (np.arange(r0, r1) + .5) * grid.res + grid.origin[1]
    for i, y in enumerate(ys):
        if len(points): room[i] = np.minimum(room[i], np.sqrt((xs[:, None] - points[:, 0]) ** 2 + (y - points[:, 1]) ** 2).min(1))
    # 3) 로봇의 칸 a에서 목표의 칸 b까지 가장 싼 길을 찾는다 (다익스트라). best: 칸까지의 비용, back: 어느 칸에서 왔는지
    cell = lambda q: (min(max(int((q[1] - grid.origin[1]) / grid.res) - r0, 0), len(ys) - 1), min(max(int((q[0] - grid.origin[0]) / grid.res) - c0, 0), len(xs) - 1))
    a, b = cell(robot), cell(target)
    best, back, todo = {a: 0.}, {}, [(0., a)]
    while todo:
        d, k = heapq.heappop(todo)
        if k == b: break
        if d > best[k]: continue                                                 # 더 싼 길로 이미 지나간 칸
        for i, j in ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)):
            q = k[0] + i, k[1] + j
            # 네모 밖이거나 로봇이 지나기에 좁은 칸은 뺀다. 로봇 둘레 0.15 m는 봐준다: 이미 물체 가까이에 서 있으면 첫 칸부터 막히기 때문
            if not (0 <= q[0] < len(ys) and 0 <= q[1] < len(xs)) or room[q] < TIGHT_M and math.dist(q, a) * grid.res > .15: continue
            e = d + math.hypot(i, j) * (1 + (max(.6 - room[q], 0) / .3) ** 2)    # 물체에서 0.6 m보다 가까운 곳은 비싸게. 틈에서는 한가운데로, 넓은 길이 있으면 그쪽으로 간다
            if e < best.get(q, math.inf):
                best[q], back[q] = e, k
                heapq.heappush(todo, (e, q))
    if b not in back: return None                                                # 로봇이 지나갈 길이 없음
    # 4) 목표에서 거꾸로 따라가 길을 만들고, 로봇에서 STEP_M만큼 간 점을 고른다
    way = [b]
    while way[-1] != a: way.append(back[way[-1]])
    xy = [(float(xs[j]), float(ys[i])) for i, j in way[::-1]]
    far, k = 0., 0
    while k + 1 < len(xy) and far < STEP_M:
        far += math.dist(xy[k], xy[k + 1])
        k += 1
    if k < 2: return None                                                        # 목표가 바로 앞이라 줄 것이 없음
    # 방향은 길을 따라가는 쪽. 한 칸만 보면 45도씩 튀므로 네 칸 앞과 견준다
    p = xy[max(k - 4, 0)]
    return *xy[k], math.atan2(xy[k][1] - p[1], xy[k][0] - p[0])


# 점마다 xy까지의 거리
def dist(points, xy): return np.hypot(points[:, 0] - xy[0], points[:, 1] - xy[1])


# [플로우차트 5쪽] "물체를 감싸는 삼각형을 그린다"에 쓰는 물체의 크기
def circle(points, at, robot):
    """at 둘레의 물체를 감싸는 원 (가운데, 반지름). LiDAR는 앞면만 보므로 뒤로도 보이는 폭의 절반만큼 있다고 본다."""
    # at에서 NEAR_M 안의 점에서 시작해, LINK_M 안의 이웃 점을 더 붙지 않을 때까지 붙인다. 물체가 NEAR_M 밖까지 뻗어 있어도 통째로 잡는다
    mine = dist(points, at) < NEAR_M
    while True:
        more = mine | (np.hypot(*(points[:, None] - points[mine][None]).transpose(2, 0, 1)).min(1) < LINK_M)
        if more.sum() == mine.sum(): break
        mine = more
    p = points[mine]
    # away: 로봇에서 물체 쪽(깊이 방향), side: 그에 수직인 방향의 위치. half: 보이는 폭의 절반
    away = p.mean(0) - robot[:2]
    away = away / max(np.hypot(*away), 1e-6)
    side = p @ (-away[1], away[0])
    half = (side.max() - side.min()) / 2
    # 원의 가운데 = 깊이는 가장 가까운 면에서 half만큼 뒤, 옆으로는 보이는 폭의 가운데
    c = away * ((p @ away).min() + half) + np.array((-away[1], away[0])) * (side.max() + side.min()) / 2
    return c, max(half, dist(p, c).max()) + .05                                  # 보이는 점이 모두 들어가게 하고 여유 5 cm


class Corners:
    """배송 한 건 동안 쓰는 삼각형. 꼭짓점의 번호 i는 0, 1, 2다 (화면과 인식 요청에서는 1, 2, 3).

    angle[i]: 중점에서 본 꼭짓점의 방향, far[i]: 중점에서 꼭짓점까지의 거리. 늘릴 때는 far[i]만 커진다
    state[i]: '' 아직 안 감, 'LONGER' 늘림, 'SEEN' 찾아봄, 'BLOCKED' 막혀서 건너뜀, 'OUT' 처음부터 구역 밖
    order: 갈 순서, box[i]: 꼭짓점에 있던 물체의 원, found: 중점에 있는 물체의 원, r: 중점에서 그 물체의 끝까지"""

    def __init__(self, zones, look, room, grid=None):
        """look(): (지도에 없는 점들 N×2, 로봇 x, y, 방향). 지금 잴 수 없으면 None. room(xy): 지도 벽까지의 거리 m. grid(): 칸마다 벽까지의 거리를 아는 지도 (path_core.Grid)"""
        self.grid = grid
        self.zones, self.look, self.room = {z.name: z for z in zones}, look, room
        self.clear()

    # 새 배송을 시작할 때 앞의 삼각형을 지운다
    def clear(self): self.zone, self.angle, self.far, self.state, self.since, self.found, self.order, self.box = None, [], [], [], {}, None, [], {}

    # 같은 자리(key)에 물체가 STEADY_S 동안 이어서 보였는지. since에는 처음 보인 시각을 적고, 한 번이라도 안 보이면 지운다
    def _steady(self, key, hit, t):
        if not hit:
            self.since.pop(key, None)
            return False
        return t - self.since.setdefault(key, t) >= STEADY_S

    # [플로우차트 5쪽] "중점에 물체가 있는가?"
    def blocked(self, zone, t, wait=True):
        """그 구역의 중점에 물체가 있는가. 중점으로 가는 동안 계속 부른다. wait=False면 이어서 보였는지 따지지 않는다(Nav2가 이미 길이 없다고 했을 때)"""
        s = self.zones[zone].stop
        v = self.look()
        if v is None or math.dist(v[1][:2], s[:2]) > SEE_M: return False
        hit = (dist(v[0], s) < NEAR_M).sum() >= MIN_POINTS if len(v[0]) else False
        if self._steady(('center', zone), hit, t) or hit and not wait:
            self.found = circle(v[0], s, v[1])                                   # open()이 쓸 물체의 자리와 크기
            return True
        return False

    # 꼭짓점 i의 x, y. far를 주면 그 거리로 옮겼을 때의 x, y
    def _xy(self, i, far=None):
        s = self.zones[self.zone].stop
        far = self.far[i] if far is None else far
        return s[0] + far * math.cos(self.angle[i]), s[1] + far * math.sin(self.angle[i])

    # 구역 안이고 벽에서 떨어져 있는가
    def _fits(self, xy):
        b = self.zones[self.zone].box
        return b[0] + EDGE_M <= xy[0] <= b[2] - EDGE_M and b[1] + EDGE_M <= xy[1] <= b[3] - EDGE_M and self.room(xy) >= EDGE_M

    # [플로우차트 5쪽] "물체를 감싸는 삼각형을 그린다"
    def open(self, zone, who, person=False):
        """삼각형을 그리고 갈 순서를 돌려준다. who: 먼저 가까이 갈 곳(추적 중인 후보나 로봇)의 x, y. person: who가 사람인가"""
        c, rad = self.found
        self.zone = zone
        # r: 중점에서 물체 끝까지. 물체가 중점에서 비켜나 있으면 그만큼 더한다
        self.r = math.dist(c, self.zones[zone].stop[:2]) + rad
        # 정삼각형은 가운데에서 변까지가 꼭짓점까지의 절반이다. 그래서 2r이면 반지름 r인 물체가 꽉 찬다
        far = max(2 * self.r, self.r + ROOM_M)
        best = None
        # 놓는 방향을 5도씩 돌려 보며 가장 점수가 높은 것을 고른다. 120도를 돌리면 같은 삼각형이라 그 앞까지만 본다
        # 점수: 구역에 들어가는 꼭짓점의 수 → 나중에 늘릴 자리가 있는 꼭짓점의 수 → who에 가까운 정도
        # 사람이 선 자리는 늘릴 자리로 치지 않는다. 그 위로 늘리면 호출자를 물체로 보고 그 꼭짓점을 버린다 (2026-12-31 시뮬레이션에서 그랬음)
        free = lambda q: self._fits(q) and not (person and math.dist(q, who[:2]) < ROOM_M)
        for a in range(0, 120, 5):
            self.angle, self.far = [math.radians(a + 120 * k) for k in range(3)], [far] * 3
            xy = [self._xy(i) for i in range(3)]
            ok = [self._fits(q) for q in xy]
            score = sum(ok), sum(free(xy[i]) and free(self._xy(i, far + ROOM_M + .25)) for i in range(3) if ok[i]), -round(min((math.dist(q, who[:2]) for q, k in zip(xy, ok) if k), default=9.), 2)
            if best is None or score > best[0]: best = score, self.angle, ok
        self.angle, ok = best[1:]
        self.state = ['' if k else 'OUT' for k in ok]
        # 갈 순서: who에서 가장 가까운 꼭짓점부터, 그다음은 방금 고른 꼭짓점에서 가까운 순
        order = []
        at = who
        left = [i for i in range(3) if ok[i]]
        while left:
            i = min(left, key=lambda i: math.dist(self._xy(i), at[:2]))
            left.remove(i)
            order.append(i)
            at = self._xy(i)
        self.order = order
        return order

    def at(self, i, robot):
        """꼭짓점 i의 (x, y, 방향). 쓸 수 없으면 None. 방향은 가는 쪽 그대로다(도착하면 인식이 360도 돈다)."""
        if self.state[i] in ('OUT', 'BLOCKED'): return None
        x, y = self._xy(i)
        return x, y, math.atan2(y - robot[1], x - robot[0])

    # [플로우차트 5쪽] "꼭짓점에도 물체가 있는가?" → "그 꼭짓점만 바깥으로 늘린다"
    def fix(self, i, t):
        """가는 동안 계속 부른다. 꼭짓점에 물체가 보이면 늘리고 CORNER_MOVED, 늘릴 자리가 없으면 CORNER_BLOCKED, 그대로면 ''"""
        v = self.look()
        xy = self._xy(i)
        if v is None or not len(v[0]) or math.dist(v[1][:2], xy) > SEE_M: return ''
        if not self._steady(i, (dist(v[0], xy) < NEAR_M).sum() >= MIN_POINTS, t): return ''
        self.since.pop(i)                                                        # 늘린 자리는 처음부터 다시 센다
        c, rad = circle(v[0], xy, v[1])
        far = self.far[i]
        self.box.setdefault(i, (c, rad))                                         # 경유점에 쓸, 처음 막은 물체만 적는다
        # 방향은 그대로 두고 5 cm씩 바깥으로 옮긴다. 물체에서 충분히 떨어지면 그곳으로, 그 전에 구역을 벗어나면 포기
        while True:
            far += .05
            q = self._xy(i, far)
            if not self._fits(q):
                self.state[i] = 'BLOCKED'
                return 'CORNER_BLOCKED'
            # 앞의 조건은 LiDAR에 안 보이는 물체의 뒤까지, 뒤의 조건은 둘레의 다른 물체까지 본다
            if math.dist(q, c) >= rad + ROOM_M and dist(v[0], q).min() >= NEAR_M:
                self.far[i], self.state[i] = far, 'LONGER'
                return 'CORNER_MOVED'

    # [플로우차트 5쪽] "두 물체 사이의 경유점을 지난다"
    def middle(self, i, robot):
        """늘린 꼭짓점 i로 갈 때의 경유점 (x, y, 방향): 중점의 물체와 꼭짓점의 물체 사이 가운데. 늘린 적이 없거나 로봇이 지나갈 폭이 안 되면 None"""
        if i not in self.box or self.state[i] != 'LONGER': return None
        c, _ = self.box[i]
        v = self.look()
        # 중점 0.2 m 앞에서 꼭짓점의 물체까지, 2 cm마다 점을 놓고 보이는 물체와 벽에서 가장 먼 점을 고른다
        far = np.arange(.2, math.dist(c, self.zones[self.zone].stop[:2]), .02)
        if not v or not len(v[0]) or not len(far): return None
        room = [min(dist(v[0], q).min(), self.room(q)) for q in (self._xy(i, k) for k in far)]
        k = int(np.argmax(room))
        x, y = self._xy(i, far[k])
        if room[k] < MIDDLE_M: return None                                       # 이보다 좁으면 닿을 수 있다
        return x, y, math.atan2(y - robot[1], x - robot[0])

    def step(self, target, people=()):
        """징검다리 (x, y, 방향). people: 웹캠이 보는 사람들의 자리. 물건보다 더 멀리 돌아간다"""
        v = self.look()
        if not v or not self.grid: return None
        # 사람마다 반지름 BODY_M인 원 위에 점 16개를 더해, 그만큼 큰 물체가 있는 것처럼 길을 찾는다
        a = np.linspace(0, 2 * math.pi, 16, endpoint=False)
        return step(self.grid(), np.concatenate([v[0].reshape(-1, 2), *[np.c_[x + BODY_M * np.cos(a), y + BODY_M * np.sin(a)] for x, y in people]]), v[1], target)

    def tight(self):
        """지금 틈 안에 있는가 (둘레 NEAR_M 안에 물체가 있음). 여기서 멈추면 출발 검사에 걸려 다시 떠나지 못한다"""
        v = self.look()
        return bool(v and len(v[0]) and dist(v[0], v[1]).min() < NEAR_M)

    # mission.py가 결과를 적는 곳: 찾아봤다 / 못 가서 건너뛴다
    def seen(self, i): self.state[i] = 'SEEN'
    def drop(self, i): self.state[i] = 'BLOCKED'

    # 화면과 RViz에 보낼 [[x, y, 상태], ...]
    def info(self): return [[*map(lambda k: round(k, 2), self._xy(i)), self.state[i]] for i in range(len(self.angle))]

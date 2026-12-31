"""가림 시험 장면과 정답.  좌표는 mdf_arena 지도 (m). 가림은 대부분 1번 웹캠이 보는 위쪽 방에서 만든다."""
import math

import numpy as np

VICTIM_R, R, H = 0.22, 0.15, 1.72                       # 정답 계산용 원기둥 m: 보이는지 따지는 사람의 반경, 가리는 사람의 반경(옆모습이 얇다), 키
CART = (0.5, 0.03, 1.95)                                # 카트(이름이 cart인 것): 폭의 절반, 두께의 절반, 높이 m. 넓은 면이 늘 1번 웹캠을 향한다
WALLS = [(0.0, 1.88, 4.84, 4.86, 2.5), (0.0, 0.24, 4.0, 4.84, 2.5)]     # x1, x2, y1, y2, 높이: 높은 가벽, 기둥
SPOT = np.array([0.80, 6.60])                           # 작업자 자리
TO_CAM = np.array([2.13, 2.18]) / math.hypot(2.13, 2.18)                # 작업자 → 1번 웹캠
SIDE = np.array([-TO_CAM[1], TO_CAM[0]])                # 시선에 수직 (왼쪽 벽 위쪽)
SCENES = {'clear': '가림 없음', 'cross': '행인 2명이 앞을 지나감', 'walk': '걷는 작업자와 엇갈림', 'block': '행인이 바로 앞에 6초 멈춤', 'move': '가려진 사이 작업자가 옮겨 감',
          'room': '가벽을 지나 다른 방으로 (웹캠 1 → 2)', 'crate': '상자에 발이 가려짐', 'crowd': '3명이 모두 돌아다님',
          'similar': '같은 옷의 행인이 앞을 지나감', 'decoy': '카트에 가려진 사이 다른 사람이 나타남', 'long': '카트에 13초 가려진 뒤 표식 확인',
          'up': '아래쪽 방에서 위쪽 방으로', 'round': '아래쪽 방에 갔다가 돌아옴', 'swap': '통로에서 반대로 가는 사람과 엇갈림', 'follow': '다른 사람이 바로 뒤따라 넘어감',
          'blind': '통로를 넘는 동안 두 웹캠 모두에서 안 보임', 'twin': '넘어간 방에 같은 옷의 사람이 있음'}          # 새 장면은 끝에만 더한다. 순서가 난수에 쓰인다


ZONE = ['room', 'up', 'round', 'swap', 'follow', 'blind', 'twin']           # 작업자가 구역(위쪽 방, 아래쪽 방)을 옮기는 장면
LOW = [n for n in SCENES if n not in ZONE]                # 아래쪽 방에서도 할 수 있는 장면. 이름은 'low-block'처럼 쓴다
LOWER = np.array([0.0, 4.35 - 8.78])                    # 1번 → 2번 웹캠의 자리 차이. 방향이 같아 장면을 그대로 옮기면 된다


# path는 (시각, x, y)의 목록이고 그 사이는 곧게 걷는다
def position(person, t):
    """그 시각의 (x, y, 보는 방향). 걷지 않으면 마지막으로 걷던 쪽을 본다."""
    path = person['path']; yaw = person.get('yaw', 0.0); x, y = path[0][1:]
    for (t0, x0, y0), (t1, x1, y1) in zip(path, path[1:]):
        if t < t0:
            break
        k = min(1.0, (t - t0) / (t1 - t0)); x, y = x0 + k * (x1 - x0), y0 + k * (y1 - y0)
        if math.hypot(x1 - x0, y1 - y0) > 0.05 and not person.get('slide'):
            yaw = math.atan2(y1 - y0, x1 - x0)
    return x, y, yaw


def visible_fraction(cam, who, positions, boxes):
    """who의 몸 중 이 카메라에 보이는 비율. 다른 사람(원기둥), 벽, 상자에 막히거나 화면 밖이면 안 보임."""
    x, y = positions[who]; eye = np.array([cam.x, cam.y, cam.z])
    d = np.array([x - cam.x, y - cam.y]); d /= np.linalg.norm(d); s = np.array([-d[1], d[0]])
    pts = np.array([(x + a * VICTIM_R * s[0], y + a * VICTIM_R * s[1], z) for a in (-1, -0.6, -0.2, 0.2, 0.6, 1) for z in np.linspace(0.05, H - 0.05, 12)])
    px = cam.project(pts); ok = (px[:, 0] >= 0) & (px[:, 0] < cam.w) & (px[:, 1] >= 0) & (px[:, 1] < cam.h)
    k = np.linspace(0.02, 0.98, 160)[:, None, None]; ray = eye + k * (pts - eye)                    # (160, 점, 3)
    for n, (ox, oy) in positions.items():
        if n == 'cart':
            q = ray[..., :2] - (ox, oy); ok &= ~((abs(q @ SIDE) < CART[0]) & (abs(q @ TO_CAM) < CART[1]) & (ray[..., 2] < CART[2])).any(0)
        elif n != who:
            ok &= ~((np.hypot(ray[..., 0] - ox, ray[..., 1] - oy) < R) & (ray[..., 2] < H)).any(0)
    for x1, x2, y1, y2, h in WALLS + list(boxes):
        ok &= ~((ray[..., 0] > x1 - .015) & (ray[..., 0] < x2 + .015) & (ray[..., 1] > y1 - .015) & (ray[..., 1] < y2 + .015) & (ray[..., 2] < h)).any(0)
    return float(ok.mean())


def make(name, seed=0):
    """장면 하나. seed마다 자리, 속도, 시작 시각이 조금씩 다르다. 'low-'가 붙으면 같은 장면을 아래쪽 방(2번 웹캠 앞)에서 한다."""
    # 아래쪽 방의 장면은 위쪽 방의 장면을 두 웹캠의 자리 차이만큼 옮긴 것이다
    if name.startswith('low-'):
        s = make(name[4:], seed); d = LOWER; s['name'] = name
        for p in s['people'].values():
            p['path'] = [(t, float(x + d[0]), float(y + d[1])) for t, x, y in p['path']]
        s['boxes'] = [(a + d[0], b + d[0], e + d[1], f + d[1], h) for a, b, e, f, h in s['boxes']]
        return s
    g = np.random.default_rng([seed, list(SCENES).index(name)]); u = g.uniform
    w = SPOT + u(-.1, .1, 2); front = u(.62, .75); at = lambda along, side: tuple(w + along * TO_CAM + side * SIDE)
    stand = [(0, *w)]; t0 = 4 + u(0, 1); boxes = []; confirm = None; length = 16
    A, B = -1.1, 0.95                                    # 시선 옆으로 비켜난 자리 (통로 쪽, 왼쪽 벽 쪽)

    def across(t, v, a=A, b=B, along=front):
        return [(0, *at(along, a)), (t, *at(along, a)), (t + abs(b - a) / v, *at(along, b))]
    # P: 이름 → (옷, 움직임). worker가 작업자, a와 b가 다른 사람, cart는 카트
    P = {}
    if name == 'clear':
        P['worker'] = ('orange', [(0, .7, 8.0), (3, .7, 8.0), (3 + 2.6 / u(.5, .8), 1.9, 5.7)])
        P['a'] = ('purple', [(0, .5, 6.3), (4, .5, 6.3), (6, .5, 5.5)]); P['b'] = ('green', [(0, 2.6, 5.4), (16, 2.6, 5.4)])
    elif name in ('cross', 'similar'):
        P['worker'] = ('orange', stand); v = u(.6, .9)
        P['a'] = ('orange' if name == 'similar' else 'purple', across(t0, v))
        P['b'] = ('female', across(t0 + 5, v, .95, -1.1, front + .5))
    elif name == 'walk':
        v = u(.4, .6); a, b = (.55, 7.6), (1.75, 5.7); T = math.dist(a, b) / v
        P['worker'] = ('orange', [(0, *a), (3, *a), (3 + T, *b)])
        P['a'] = ('purple', [(0, 2.35, 6.35), (3, 2.35, 6.35), (3 + T, 1.15, 8.25)])
        P['b'] = ('green', [(0, 2.55, 5.5), (5, 2.55, 5.5), (5 + T, 1.75, 8.2)])
    elif name == 'block':
        P['worker'] = ('orange', stand)
        P['a'] = ('purple', [(0, *at(front, A)), (t0, *at(front, A)), (t0 + 1.5, *at(front, 0)), (t0 + 7.5, *at(front, 0)), (t0 + 9, *at(front, A))])
        P['b'] = ('female', [(0, 2.5, 5.4), (5, 2.5, 5.4), (7, 1.4, 5.4)])
    elif name == 'move':
        P['worker'] = ('orange', [(0, *w), (t0 + 2, *w), (t0 + 4.5, *at(0, -1.25))])
        P['a'] = ('purple', [(0, *at(front, .95)), (t0, *at(front, .95)), (t0 + 1.3, *at(front, 0))])
        P['b'] = ('female', [(0, *at(front, -1.5)), (t0 - 1.5, *at(front, -1.5)), (t0, *at(front, -.45))])
        length = 14
    elif name == 'room':
        v = u(.6, .9); path = [(1.2, 6.6), (2.45, 5.7), (2.45, 4.0), (1.9, 3.0), (1.1, 2.3)]; t = 3; q = [(0, *path[0]), (3, *path[0])]
        for a, b in zip(path, path[1:]):
            t += math.dist(a, b) / v; q.append((t, *b))
        P['worker'] = ('orange', q); P['a'] = ('purple', [(0, .6, 7.8), (4, .6, 7.8), (9, 1.0, 6.2)]); P['b'] = ('green', [(0, .5, 3.6), (6, .5, 3.6), (10, .5, 1.3)]); length = t + 3
    elif name == 'crate':
        P['worker'] = ('orange', [(0, *at(0, -1.2)), (3, *at(0, -1.2)), (5.5, *w), (11.5, *w), (14, *at(0, -1.2))])
        c = w + .42 * TO_CAM; h = u(.5, .7); boxes = [(c[0] - .22, c[0] + .22, c[1] - .22, c[1] + .22, h)]
        P['a'] = ('purple', [(0, 2.55, 5.4), (6, 2.55, 5.4), (7.5, 2.55, 6.2)]); P['b'] = ('green', [(0, .55, 8.0), (8, .55, 8.0), (9, .55, 7.6)])
    elif name == 'crowd':
        spots = [np.array(p) for p in ((.55, 8.1), (1.4, 7.3), (.6, 6.6), (1.6, 6.2), (.7, 5.6), (2.3, 5.6), (2.4, 6.9))]
        length = 30
        for _ in range(4000):                            # 서로 부딪히지 않는 움직임을 찾을 때까지 다시 뽑는다
            order = [g.permutation(len(spots))[:3]]; Q = {n: [(0, *spots[order[0][i]])] for i, n in enumerate(('worker', 'a', 'b'))}; t = 2.0
            while t < length - 3:
                n = str(g.choice(list(Q))); here = {m: q[-1][1:] for m, q in Q.items()}
                free = [s for s in spots if all(math.dist(s, h) > .3 for h in here.values())]
                for s in g.permutation(len(free)):
                    e = free[s]; a = np.array(here[n]); k = np.linspace(0, 1, 25)[:, None]; line = a + k * (e - a)
                    if all(np.linalg.norm(line - here[m], axis=1).min() > .5 for m in Q if m != n):
                        T = math.dist(a, e) / u(.6, .9); Q[n] += [(t, *a), (t + T, *e)]; t += T; break
                t += .3
            if len(Q['worker']) > 3:
                break
        for (n, q), look in zip(Q.items(), ('orange', 'purple', 'green')):
            P[n] = (look, q)
    elif name == 'decoy':
        P['worker'] = ('orange', stand)
        P['cart'] = ('cart', [(0, *at(front, .95)), (t0, *at(front, .95)), (t0 + 1.3, *at(front, 0)), (t0 + 9, *at(front, 0)), (t0 + 10.3, *at(front, .95))])
        P['b'] = ('green', [(0, 2.45, 5.3), (t0 + 3, 2.45, 5.3), (t0 + 6, *at(0, -1.0))])
        P['a'] = ('purple', [(0, .6, 5.4), (6, .6, 5.4), (7, 1.0, 5.3)])
        length = 18
    elif name == 'long':
        P['worker'] = ('orange', stand)
        P['cart'] = ('cart', [(0, *at(front, A)), (3, *at(front, A)), (4.5, *at(front, 0)), (17.5, *at(front, 0)), (19, *at(front, A))])
        P['a'] = ('purple', [(0, .5, 8.1), (8, .5, 8.1), (9.5, .5, 7.5)]); P['b'] = ('green', [(0, 1.8, 5.4), (10, 1.8, 5.4), (12, .9, 5.4)])
        length, confirm = 25, 21.0
    elif name in ZONE:
        v = u(.6, .9); j = lambda: u(-.06, .06)
        def walk(path, t, speed=v):                      # t초에 떠나 path를 따라 걷는다
            q = [(0, *path[0]), (t, *path[0])]
            for a, b in zip(path, path[1:]): t += math.dist(a, b) / speed; q.append((t, *b))
            return q
        down = [(1.0 + j(), 6.6 + j()), (2.3 + j(), 5.6), (2.3, 4.1), (1.7, 3.1), (1.2 + j(), 2.3 + j())]
        if name == 'up':
            q = walk(down[::-1], 3); P['a'] = ('purple', [(0, .55, 7.9), (5, .55, 7.9), (8, .9, 7.5)]); P['b'] = ('green', [(0, .5, 3.6), (6, .5, 3.6), (8, .5, 2.9)])
        elif name == 'round':
            q = walk(down, 3); q += [(t + q[-1][0], x, y) for t, x, y in walk(down[::-1], 2)[1:]]
            P['a'] = ('purple', [(0, .55, 7.9), (5, .55, 7.9), (8, .55, 7.4)]); P['b'] = ('green', [(0, .5, 3.6), (6, .5, 3.6), (9, .5, 1.3)])
        elif name == 'swap':
            down = [down[0], (2.18, 5.8), (2.18, 4.0), *down[3:]]; q = walk(down, 3)
            P['a'] = ('purple', walk([(2.3, 2.2), (2.7, 3.4), (2.7, 6.2), (2.2, 7.2)], 3 + u(0, 1))); P['b'] = ('green', [(0, .5, 3.6), (6, .5, 3.6), (8, .5, 2.9)])
        elif name == 'follow':
            q = walk(down, 3); P['a'] = ('purple', walk([(.6, 7.3), *down[:4]], 3.2 + .1 / v)); P['b'] = ('green', [(0, .5, 3.6), (6, .5, 3.6), (9, .5, 1.3)])
        elif name == 'blind':                            # 카트가 1번 웹캠과 통로 사이에 서 있다
            down = [down[0], (1.9, 5.65), (2.25, 5.2), (2.25, 4.1), *down[3:]]; q = walk(down, 3); P['cart'] = ('cart', [(0, 2.62, 6.75), (1, 2.62, 6.75)])
            P['a'] = ('purple', [(0, .55, 7.9), (5, .55, 7.9), (8, .55, 7.4)]); P['b'] = ('green', [(0, .5, 3.6), (6, .5, 3.6), (9, .5, 1.3)])
        elif name == 'twin':
            q = walk(down, 3); P['a'] = ('orange', [(0, .5, 3.5), (8, .5, 3.5), (10, .5, 2.9)]); P['b'] = ('green', [(0, .55, 7.9), (5, .55, 7.9), (8, .55, 7.4)])
        P['worker'] = ('orange', q); length = q[-1][0] + 3
    people = {n: dict(look=look, path=[tuple(map(float, q)) for q in path], yaw=float(u(-3, 3)) if look != 'cart' else math.atan2(TO_CAM[1], TO_CAM[0]), slide=look == 'cart') for n, (look, path) in P.items()}
    return dict(name=name, seed=seed, length=float(length), people=people, boxes=boxes, confirm=confirm)

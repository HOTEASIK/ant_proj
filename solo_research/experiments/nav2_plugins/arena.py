"""경기장의 모양과 실험 조건. ROS 없이 계산만 한다. 좌표는 map (m, rad)."""
import math, os
import xml.etree.ElementTree as ET
import numpy as np
WORLD = os.path.expanduser('~/claude/arena_world/worlds/mdf_arena.sdf')
R_ROBOT, R_PERSON, BOX = 0.189, 0.15, 0.4               # 로봇(footprint)·사람 모형 반경, 상자 한 변
PARKED = (1.11, 8.53)                                    # 세워 둔 robot3 모형
P1, P2 = (0.7, 1.0, -math.pi / 2), (2.3, 7.6, math.pi / 2)
G1, G2 = (0.9, 3.85, math.pi), (0.9, 5.85, math.pi)      # 칸막이 앞뒤 1 m. 틈의 반대쪽을 보고 서므로 틈 앞에서 돌아야 한다
AWAY = {'box': (22., 0.), 'person': (24., 0.)}           # 쓰지 않을 때 두는 곳
SCENES = ('T1', 'T2', 'T3', 'T4')
V = 0.30


def walls():
    """벽 충돌 상자 (중심 x, y, 반폭 x, 반폭 y). 월드 파일에서 직접 읽는다."""
    out = []
    for c in ET.parse(WORLD).getroot().iter('collision'):
        s = c.find('geometry/box/size')
        if s is None: continue
        p = list(map(float, c.find('pose').text.split())); q = list(map(float, s.text.split()))
        out.append((p[0], p[1], q[0] / 2, q[1] / 2))
    return np.array(out)


def gap(xy, rects, circles=()):
    """로봇 겉면과 가장 가까운 물체의 거리. 0 이하면 부딪힘. circles: (x, y, 반경)"""
    r = np.asarray(rects, float); d = np.maximum(np.abs(np.asarray(xy[:2], float) - r[:, :2]) - r[:, 2:], 0.)
    m = float(np.hypot(d[:, 0], d[:, 1]).min())
    for x, y, c in circles: m = min(m, math.hypot(xy[0] - x, xy[1] - y) - c)
    return m - R_ROBOT


def condition(scene, block):
    """(상황, 블록)으로 정해지는 조건. 같은 블록의 모든 방식이 똑같은 조건을 받는다."""
    g = np.random.default_rng([2026, SCENES.index(scene), block]); d = block % 2
    A, B = ((G1, G2) if scene == 'T3' else (P1, P2))[::1 if d == 0 else -1]
    c = dict(dir=d, goal=B, box=None, person=None,
             start=(A[0] + g.uniform(-.1, .1), A[1] + g.uniform(-.1, .1), A[2] + math.radians(g.uniform(-10, 10))))
    if scene == 'T2':                                    # 지나는 길 위에 하나. 한쪽에 0.60 m 이상 남는다
        c['box'] = (g.uniform(1.4, 1.8), g.uniform(2.7, 3.3)) if block // 2 % 2 == 0 else (g.uniform(2.1, 2.4), g.uniform(6.0, 6.4))
    if scene == 'T4':                                    # 안쪽 방을 가로지름. 속도 절반씩
        side = 1 if g.random() < .5 else -1
        c['person'] = dict(y=g.uniform(2.6, 3.0), x0=.35 if side > 0 else 2.70, x1=2.70 if side > 0 else .35,
                           v=(0.5, 1.2)[block // 2 % 2] * side, lead=g.uniform(.5, .9))
    return c


def person_go(p, robot):
    """사람이 출발할 때인가. 로봇이 가로지를 선의 lead(m) 앞에 왔을 때 사람이 로봇 앞을 지나도록 맞춘다."""
    return abs(robot[1] - p['y']) <= V * abs(robot[0] - p['x0']) / abs(p['v']) + p['lead']

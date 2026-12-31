"""크기가 다른 물건 1~3개로 길을 막아 본다. LiDAR에 안 걸리는 물건도 섞는다.

  /usr/bin/python3 objects.py plan 8300 8                       배치만 보기 (시뮬레이션 없음, result/objects_plan.png)
  /usr/bin/python3 objects.py run open_g,slow_open_g 8300 8     달리기 (영상과 rosbag을 함께 남긴다)
  /usr/bin/python3 objects.py report

상황 O1, O2, O3 = 물건 1, 2, 3개. 짝수 블록은 보이는 물건만, 홀수 블록은 안 보이는 물건이 꼭 하나 들어간다.
그래서 개수와 보임 여부가 같은 횟수로 나온다. 실제 이 LiDAR는 바닥에서 19.3 cm 높이 한 줄만 본다.
"""
import csv
import math
import os
import sys

import numpy as np
from scipy.ndimage import binary_dilation, label

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'nav2_plugins')]
import arena        # noqa: E402

LIDAR = 0.193
# 이름: (한글, 가로 x, 세로 y, 아래 높이, 위 높이) m
KINDS = {
    'post': ('기둥 10 cm', .10, .10, 0, .50), 'small': ('작은 상자 25 cm', .25, .25, 0, .35),
    'box40': ('상자 40 cm', .40, .40, 0, .50), 'wide': ('긴 상자 60×30 cm', .60, .30, 0, .50),
    'plank': ('낮은 판 30 cm (높이 8 cm)', .30, .30, 0, .08), 'tool': ('공구함 20×40 cm (높이 12 cm)', .20, .40, 0, .12),
    'pallet': ('팔레트 50×40 cm (높이 15 cm)', .50, .40, 0, .15), 'shelf': ('떠 있는 선반 50×30 cm (높이 24~30 cm)', .50, .30, .24, .30)}
SEEN = [k for k, v in KINDS.items() if v[3] < LIDAR < v[4]]
HIDDEN = [k for k in KINDS if k not in SEEN]
SCENES = ('O1', 'O2', 'O3')
SPOTS = (((0.9, 1.3), (1.9, 2.3)), ((1.4, 1.8), (2.9, 3.3)), ((2.1, 2.4), (6.0, 6.4)))       # 지나는 길 위 세 곳
AWAY = {'obj_' + k: (26., 4. * i) for i, k in enumerate(KINDS)}
FREE = 0.30     # 폭 60 cm가 넘는 길이 반드시 하나는 남는다


def rects(objects):
    return [(x, y, KINDS[k][1] / 2, KINDS[k][2] / 2) for k, x, y in objects]


def passable(objects, start, goal):
    """물건을 모두 알 때, 폭 60 cm 넘는 길로 갈 수 있는가"""
    step = 0.05
    xs, ys = np.arange(0, 3.1, step), np.arange(0, 9.1, step)
    gx, gy = np.meshgrid(xs, ys)
    near = np.full(gx.shape, np.inf)
    for x, y, a, b in [*arena.walls(), *rects(objects)]:
        near = np.minimum(near, np.hypot(np.maximum(abs(gx - x) - a, 0), np.maximum(abs(gy - y) - b, 0)))
    zone, _ = label(near > FREE)
    # 출발점과 목표가 벽 가까이여도 되도록 20 cm 안의 구역을 본다
    at = [set(np.unique(zone[binary_dilation(np.hypot(gx - p[0], gy - p[1]) < 0.2)])) - {0} for p in (start, goal)]
    return bool(at[0] & at[1])


def condition(scene, block):
    count = SCENES.index(scene) + 1
    g = np.random.default_rng([2031, count, block])
    d = block // 2 % 2
    a, b = (arena.P1, arena.P2)[::1 if d == 0 else -1]
    start = (a[0] + g.uniform(-.1, .1), a[1] + g.uniform(-.1, .1), a[2] + math.radians(g.uniform(-10, 10)))
    turn = block // 2 + count
    kinds = [SEEN[(turn + i) % len(SEEN)] for i in range(count)]
    if block % 2:
        kinds[0] = HIDDEN[turn % len(HIDDEN)]
    spots = [SPOTS[(block // 2 + i) % 3] for i in range(count)]     # kinds[0]의 자리도 블록마다 돈다
    for _ in range(500):
        objects = [(k, float(g.uniform(*x)), float(g.uniform(*y))) for k, (x, y) in zip(kinds, spots)]
        clear = all(max(abs(x - p[0]) - w, abs(y - p[1]) - h) > 0.45 for x, y, w, h in rects(objects) for p in (start, b))
        if clear and passable(objects, start, b):
            return dict(dir=d, goal=b, box=None, person=None, objects=objects, start=start)
    raise SystemExit(f'지나갈 길이 남는 배치를 못 찾음: {scene} {block}')


def plan(first, count):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams['font.family'] = 'NanumGothic'
    fig, axes = plt.subplots(len(SCENES), count, figsize=(2.1 * count, 15), constrained_layout=True, squeeze=False)
    for row, s in zip(axes, SCENES):
        for ax, b in zip(row, range(first, first + count)):
            c = condition(s, b)
            for x, y, w, h in arena.walls():
                ax.add_patch(plt.Rectangle((x - w, y - h), 2 * w, 2 * h, color='#17303f'))
            for (k, *_), (x, y, w, h) in zip(c['objects'], rects(c['objects'])):
                ax.add_patch(plt.Rectangle((x - w, y - h), 2 * w, 2 * h, color='#257de0' if k in SEEN else '#c2255c'))
            ax.add_patch(plt.Circle(c['start'][:2], arena.R_ROBOT, fill=False, lw=2))
            ax.plot(*c['goal'][:2], '*k', ms=12)
            ax.set(xlim=(-.1, 3.2), ylim=(-.1, 9.1), aspect='equal', title=f'{s} {b}', xticks=[], yticks=[])
            print(s, b, [KINDS[k][0] + ('' if k in SEEN else ' [안 보임]') for k, *_ in c['objects']])
    fig.savefig(os.path.join(HERE, 'result', 'objects_plan.png'), dpi=60)


def report(name='objects'):
    folder = os.path.join(HERE, 'result')
    with open(os.path.join(folder, name + '.csv'), encoding='utf8') as page:
        rows = list(csv.DictReader(page))
    for r in rows:
        objects = condition(r['scene'], int(r['block']))['objects']
        r['hidden'] = any(k in HIDDEN for k, *_ in objects)
        r['hit'] = ''
        if r['collision'] == '1':
            track = np.load(os.path.join(folder, name + '_raw', f"{r['controller']}_{r['scene']}_{r['block']}.npz"))['rows']
            gaps = {k: min(arena.gap(p[1:3], [q]) for p in track) for (k, *_), q in zip(objects, rects(objects))}
            nearest = min(gaps, key=gaps.get)
            r['hit'] = KINDS[nearest][0] if gaps[nearest] <= 0.01 else '벽이나 세워 둔 로봇'
    print('| 묶음 | 물건 | LiDAR | 도착 | 충돌 | 시간 초과 등 | 시간 s | 최소 거리 m |\n' + '|---' * 8 + '|')
    for c in sorted({r['controller'] for r in rows}):
        for s in (*SCENES, '모두'):
            for hidden in (False, True):
                own = [r for r in rows if r['controller'] == c and s in (r['scene'], '모두') and r['hidden'] == hidden]
                if own:
                    ok, hit = sum(r['success'] == '1' for r in own), sum(r['collision'] == '1' for r in own)
                    print(f"| {c} | {s if s == '모두' else s[1] + '개'} | {'안 보이는 것 1개 포함' if hidden else '모두 보임'} | {ok}/{len(own)} | {hit} | {len(own) - ok - hit} "
                          f"| {np.median([float(r['time_s']) for r in own]):.0f} | {min(float(r['min_gap']) for r in own):.2f} |")
    for r in rows:
        if r['success'] != '1':
            print('실패', r['controller'], r['scene'], r['block'], r['status'], r['hit'])
    return rows


if __name__ == '__main__':
    what = sys.argv[1] if len(sys.argv) > 1 else ''
    if what == 'plan':
        plan(int(sys.argv[2]), int(sys.argv[3]))
    elif what == 'run':
        import signal
        import tune
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
        tune.SCRIPT = 'objects_session.py'
        tune.run(sys.argv[2].split(','), list(SCENES), int(sys.argv[3]), int(sys.argv[4]), sys.argv[5] if len(sys.argv) > 5 else 'objects')
        report(sys.argv[5] if len(sys.argv) > 5 else 'objects')
    elif what == 'report':
        report(*sys.argv[2:3])
    else:
        sys.exit(__doc__)

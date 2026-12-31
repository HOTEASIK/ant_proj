"""웹캠 삼각대를 피해 가는지 본다. 월드: ~/claude/arena_world/worlds/mdf_arena_cctv.sdf (삼각대는 지도에 없다)

  /usr/bin/python3 tripod.py run base,f_ad 6000 10     묶음, 첫 블록, 블록 수. 시뮬레이션을 켜고 달린다
  /usr/bin/python3 tripod.py report                    표와 그림

상황 (블록마다 방향을 바꿔 왕복한다)
  C1 방 전체를 지나기   C2 칸막이 끝을 돌기   C3 곧장 가면 2번 삼각대에 부딪히는 길   C4 1번 삼각대가 있는 도크 앞까지

거리는 LiDAR가 본 점이 아니라 월드 파일의 실제 다리 모양으로 잰다. 다리는 아래로 갈수록 벌어져서,
LiDAR 높이에서 보이는 자리보다 바닥 쪽이 더 튀어나와 있기 때문이다. 범퍼가 눌려도 충돌로 센다.
"""
import math
import os
import signal
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
STUDY = os.path.join(HERE, '..', 'nav2_plugins')
sys.path[:0] = [HERE, STUDY]
import arena            # noqa: E402

WORLD = os.path.expanduser('~/claude/arena_world/worlds/mdf_arena_cctv.sdf')
MAP = 'mdf_arena_cctv'
ROBOT_H = 0.36          # 로봇 높이 m. 이보다 위의 기둥과 팔에는 닿지 않는다
SCENES = ('C1', 'C2', 'C3', 'C4')
ENDS = {'C1': (arena.P1, arena.P2), 'C2': (arena.G1, arena.G2),
        'C3': ((2.65, 3.2, math.pi / 2), (2.65, 5.7, -math.pi / 2)), 'C4': ((2.2, 6.2, math.pi / 2), (2.55, 8.05, -math.pi / 2))}
plain_gap = arena.gap


def tripods():
    """로봇이 닿을 수 있는 막대들을 위에서 본 선분 [이름, 점, 점, 반경]"""
    out = []
    for model in ET.parse(WORLD).getroot().iter('model'):
        if not model.get('name').startswith('webcam'):
            continue
        for c in model.iter('collision'):
            x, y, z, _, pitch, yaw = map(float, c.find('pose').text.split())
            size = c.find('geometry/cylinder')
            r, half = float(size.find('radius').text), float(size.find('length').text) / 2
            way = np.array([math.sin(pitch) * math.cos(yaw), math.sin(pitch) * math.sin(yaw), math.cos(pitch)])
            low, high = np.array([x, y, z]) - half * way, np.array([x, y, z]) + half * way
            if low[2] > ROBOT_H:
                continue
            if high[2] > ROBOT_H:
                high = low + way * (ROBOT_H - low[2]) / way[2]
            out.append((model.get('name'), low[:2], high[:2], r))
    assert len(out) == 8, f'삼각대 막대가 8개가 아님: {len(out)}'
    return out


def tripod_gap(xy, bars, name=None):
    """로봇 겉면에서 가장 가까운 삼각대까지의 거리. 0 이하면 부딪힘"""
    best = math.inf
    for model, a, b, r in bars:
        if name in (None, model):
            d = b - a
            k = np.clip((np.asarray(xy[:2]) - a) @ d / max(d @ d, 1e-12), 0, 1)
            best = min(best, math.dist(xy[:2], a + k * d) - r)
    return best - arena.R_ROBOT


def condition(scene, block):
    g = np.random.default_rng([2028, SCENES.index(scene), block])
    a, b = ENDS[scene][::1 if block % 2 == 0 else -1]
    j = 0.05 if scene in ('C3', 'C4') else 0.1
    return dict(dir=block % 2, goal=b, box=None, person=None, start=(a[0] + g.uniform(-j, j), a[1] + g.uniform(-j, j), a[2] + math.radians(g.uniform(-10, 10))))


def report(name='cctv'):
    import analyze
    out = os.path.join(HERE, 'result', name)
    rows, bars = analyze.load(out + '.csv'), tripods()
    path = {}
    for r in rows:
        a = np.load(f"{out}_raw/{r['controller']}_{r['scene']}_{r['block']}.npz")['rows']
        path[r['controller'], r['scene'], r['block']] = a[:, 1:3]
        for one in ('webcam_1', 'webcam_2'):
            r[one] = min(tripod_gap(p, bars, one) for p in a[:, 1:3])
    sets = sorted({r['controller'] for r in rows}, key=lambda c: (c != 'base', c))
    print(f'# 삼각대 피하기: {len(rows)}회 (시뮬레이션)\n\n| 묶음 | 상황 | 도착 | 충돌 | 삼각대까지 가장 가까운 거리 cm (중앙 / 최악) | 걸린 시간 s | 복구 |\n' + '|---' * 7 + '|')
    for c in sets:
        for s in SCENES:
            own = analyze.of(rows, c, s)
            if own:
                near = [min(r['webcam_1'], r['webcam_2']) * 100 for r in own]
                print(f"| {c} | {s} | {len(own) - analyze.fails(own)}/{len(own)} | {analyze.hits(own)} | {np.median(near):.0f} / {min(near):.0f} | {analyze.med(own, 'time_s'):.1f} | {analyze.num(own, 'recov').sum():.0f} |")
    plot(out + '.png', rows, path, bars, sets)


def plot(target, rows, path, bars, sets):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams['font.family'] = 'NanumGothic'
    figure, axes = plt.subplots(len(sets), 1, figsize=(11, 4.3 * len(sets)), constrained_layout=True, squeeze=False)
    color = dict(zip(SCENES, ('#2a78d6', '#eb6834', '#1baa7d', '#8a5cc9')))
    arena.WORLD = WORLD
    for axis, c in zip(axes[:, 0], sets):
        for x, y, a, b in arena.walls():
            axis.add_patch(plt.Rectangle((y - b, x - a), 2 * b, 2 * a, color='#526974'))
        for i, (_, a, b, r) in enumerate(bars):
            axis.plot([a[1], b[1]], [a[0], b[0]], color='#c02020', lw=3, label='삼각대' if i == 0 else None)
        axis.add_patch(plt.Circle(arena.PARKED[::-1], arena.R_ROBOT, color='#9aa7ad'))
        for s in SCENES:
            own = [r for r in rows if (r['controller'], r['scene']) == (c, s)]
            for i, r in enumerate(own):
                p = path[c, s, r['block']]
                axis.plot(p[:, 1], p[:, 0], color=color[s], lw=1.2, alpha=0.8, label=s if i == 0 else None)
                if r['collision'] == '1':
                    axis.plot(p[-1, 1], p[-1, 0], 'x', color='black', ms=11, mew=3)
        axis.set(aspect='equal', xlim=(-0.1, 9.1), ylim=(3.15, -0.1), title=f'{c}: 로봇 중심이 지나간 길 (검은 X = 충돌)')
        axis.legend(loc='upper left', ncols=5, fontsize=9)
    figure.savefig(target, dpi=110)
    print('그림:', target)


def main():
    if len(sys.argv) == 5 and sys.argv[1] == 'run':
        import tune
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))      # 끄면 시뮬레이션도 함께 끈다
        os.environ['SCENE'] = 'scene_cctv.yaml'
        tune.SCRIPT = 'tripod_session.py'
        tune.run(sys.argv[2].split(','), list(SCENES), int(sys.argv[3]), int(sys.argv[4]), 'cctv')
        report()
    elif len(sys.argv) >= 2 and sys.argv[1] == 'report':
        report()
    else:
        sys.exit(__doc__)


if __name__ == '__main__':
    main()

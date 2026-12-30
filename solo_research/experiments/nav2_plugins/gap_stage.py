"""가림 단계 실험: 한쪽 벽에서 막대를 놓아 남는 틈을 단계로 줄인다. 조건과 판정. ROS 없이 계산만 한다.
같은 블록에서는 모든 방식과 모든 단계가 같은 출발 자세, 같은 방향, 같은 쪽 틈을 받는다. 달라지는 것은 틈의 폭뿐이다."""
import math, os
import numpy as np
import analyze, arena
GAPS = {'G0': None, 'G1': 1.20, 'G2': .90, 'G3': .75, 'G4': .60, 'G5': .45}      # 남는 틈 (m)
SCENES = tuple(GAPS); BLOCKS = 10; X0, X1, Y, THICK, SLIT = .008, 3.05, 2.9, .2, .01      # 방의 안쪽 벽, 막대의 y, 두께, 벽과의 틈새
WIDTH = {s: round(X1 - X0 - g - SLIT, 3) for s, g in GAPS.items() if g}
AWAY = {f'bar_{s}': (22., 4. * (i + 1)) for i, s in enumerate(WIDTH)}
share = lambda s: 0. if GAPS[s] is None else 1 - GAPS[s] / (X1 - X0)


def condition(scene, block):
    g = np.random.default_rng([2027, block]); d = block % 2; A, B = (arena.P1, arena.P2)[::1 if d == 0 else -1]; bar = None
    if GAPS[scene]:
        w = WIDTH[scene]; right = block // 2 % 2 == 0                            # 틈이 오른쪽 벽(+x)에 붙는가
        bar = (X0 + SLIT + w / 2 if right else X1 - SLIT - w / 2, Y, w / 2, THICK / 2)
    return dict(dir=d, goal=B, box=None, person=None, bar=bar, start=(A[0] + g.uniform(-.1, .1), A[1] + g.uniform(-.1, .1), A[2] + math.radians(g.uniform(-10, 10))))


def crossed(xy):
    """막대가 있는 선을 지나갔는가"""
    y = np.asarray(xy)[:, 1]; return bool((y[0] - Y) * (y[-1] - Y) < 0 and abs(y[-1] - Y) > THICK / 2 + arena.R_ROBOT)


def rows(R, raw):
    """기록에 간 거리와 통과 여부를 붙인다."""
    out = []
    for r in R:
        a = np.load(f"{raw}/{r['controller']}_{r['scene']}_{r['block']}.npz")['rows'][:, 1:3]
        out.append(dict(c=r['controller'], s=r['scene'], b=int(r['block']), ok=int(r['success']), hit=int(r['collision']), gap=float(r['min_gap']), t=float(r['time_s']), rough=float(r['wz_rough']), L=float(np.hypot(*np.diff(a, axis=0).T).sum()), crossed=crossed(a)))
    return out


def limit(D, c):
    """성능을 지키는 가장 좁은 틈: G1부터 차례로 보아 충돌 0회, 성공 90% 이상이 이어지는 마지막 단계"""
    best = None
    for s in SCENES[1:]:
        q = [r for r in D if r['c'] == c and r['s'] == s]
        if not q or any(r['hit'] for r in q) or np.mean([r['ok'] for r in q]) < .9: break
        best = s
    return best


def report(R, raw):
    D = rows(R, raw); C = sorted({r['c'] for r in D}); med = lambda v: f'{np.median(v):.2f}' if len(v) else '–'
    print(f'# 가림 단계: {len(D)}회\n\n늘어난 시간·거리는 같은 블록의 G0과 비교한 중앙값 (둘 다 도착한 것만)\n\n| 방식 | 단계 | 남은 틈 m | 막은 비율 | 횟수 | 도착 (95% 구간) | 막대를 지나감 | 지나가지 않고 충돌도 없음 | 충돌 | 최소 거리 m | 시간 배 | 거리 배 | 회전 흔들림 |\n|' + '---|' * 13)
    for c in C:
        z = {r['b']: r for r in D if r['c'] == c and r['s'] == 'G0' and r['ok']}
        for s in SCENES:
            q = [r for r in D if r['c'] == c and r['s'] == s]
            if not q: continue
            k = [r for r in q if r['ok'] and r['b'] in z]; n = sum(r['ok'] for r in q); lo, hi = wilson(n, len(q))
            print(f"| {c} | {s} | {GAPS[s] or X1 - X0:.2f} | {share(s):.0%} | {len(q)} | {n}/{len(q)} ({lo:.0%}–{hi:.0%}) | {sum(r['crossed'] for r in q)} | {sum(not r['crossed'] and not r['hit'] for r in q)} | {sum(r['hit'] for r in q)} | {min(r['gap'] for r in q):.2f} | {med([r['t'] / z[r['b']]['t'] for r in k])} | {med([r['L'] / z[r['b']]['L'] for r in k])} | {med([r['rough'] for r in q])} |")
    print()
    for c in C:
        s = limit(D, c); print(f'{c}: ' + (f'틈 {GAPS[s]:.2f} m까지 충돌 0회, 도착 90% 이상' if s else '가장 넓은 단계(1.20 m)도 기준을 못 지킴'))
    if len(D) < len(C) * len(SCENES) * BLOCKS: print('**아직 횟수를 다 채우지 못했다. 판정이 아니다.**')


def wilson(k, n, z=1.96):
    p = k / n; d = 1 + z * z / n; m = (p + z * z / 2 / n) / d; h = z * math.sqrt(p * (1 - p) / n + z * z / 4 / n / n) / d; return max(0, m - h), min(1, m + h)


if __name__ == '__main__':
    F = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'result', 'gap'); report(analyze.load(F + '.csv'), F + '_raw')

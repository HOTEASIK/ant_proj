"""MDF 경기장 (안쪽 3.05 x 8.96 m). 좌표는 DB의 mdf_arena 지도와 같다. 적재·구역 위치는 임시로 정한 후보."""
import math, os
SPEEDUP = float(os.environ.get('SPEEDUP', 4))          # 시험판 배속
SPEED = 0.30 * SPEEDUP                                  # m/s
DOCK, LOAD = (2.53, 8.53), (0.7, 8.0)
ZONES = {'A-1': ('칸막이 앞 구역', (0.8, 3.2)), 'A-2': ('안쪽 구석 구역', (0.8, 0.8)), 'B-1': ('긴 벽 쪽 구역', (2.3, 1.6))}
DIVIDER, GAP_X = 4.85, 2.47                             # 칸막이 위치, 칸막이 끝(1.88)과 긴 벽(3.05) 사이의 가운데
def path(a, b):
    p = [a, b]
    if (a[1] - DIVIDER) * (b[1] - DIVIDER) < 0:         # 칸막이를 넘을 때는 열린 틈으로
        s = .6 if a[1] > DIVIDER else -.6; p = [a, (GAP_X, DIVIDER + s), (GAP_X, DIVIDER - s), b]
    q = [p[0]]
    for x in p[1:]:
        if math.dist(q[-1], x) > .01: q.append(x)
    return q
def length(p): return sum(math.dist(u, v) for u, v in zip(p, p[1:]))

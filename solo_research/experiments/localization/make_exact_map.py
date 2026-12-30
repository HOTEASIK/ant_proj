"""사후 확인용 지도: 월드의 벽 면(라이다가 맞는 곳)만 5 cm 칸 하나로 그린다. 원래 지도(map.pgm)는 벽이 안쪽으로 약 5 cm 두껍다."""
import os, re, numpy as np
from PIL import Image
H = os.path.dirname(os.path.abspath(__file__)); RES, O, W, L = .05, -3.525, 3.05, 8.96     # O: x=0, y=0 벽 면이 칸 가운데에 온다
s = open(os.path.expanduser('~/claude/arena_world/worlds/mdf_arena.sdf')).read()
B = [tuple(map(float, (*p.split()[:2], *z.split()))) for p, z in re.findall(r'<collision name="\w+"><pose>([^<]+)</pose><geometry><box><size>([^<]+)</size>', s)]
B = [(x - a / 2, y - b / 2, x + a / 2, y + b / 2) for x, y, a, b, h in B if h > .1]        # 걸레받이는 라이다보다 낮다
m = np.full((280, 182), 205, np.uint8); c = lambda v: np.floor((np.asarray(v) - O) / RES + 1e-6).astype(int)
m[c(0):c(L) + 1, c(0):c(W) + 1] = 254
for x0, y0, x1, y1 in B:
    u, v = np.arange(x0, x1 + .001, .005), np.arange(y0, y1 + .001, .005)
    q = np.vstack([np.c_[u, 0 * u + y0], np.c_[u, 0 * u + y1], np.c_[0 * v + x0, v], np.c_[0 * v + x1, v]])
    q = q[(q[:, 0] > -.001) & (q[:, 0] < W + .001) & (q[:, 1] > -.001) & (q[:, 1] < L + .001)]
    for a, b, d, e in B: q = q[~((q[:, 0] > a + .001) & (q[:, 0] < d - .001) & (q[:, 1] > b + .001) & (q[:, 1] < e - .001))]
    m[c(q[:, 1]), c(q[:, 0])] = 0
Image.fromarray(m[::-1]).save(H + '/map/exact.pgm')
open(H + '/map/exact.yaml', 'w').write(f'image: exact.pgm\nmode: trinary\nresolution: {RES}\norigin: [{O}, {O}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
for j in (c(1), c(4.4), c(4.85), c(5.2), c(7)): print('y', round(j * RES + O + .025, 2), '벽 x', np.round(np.flatnonzero(m[j] == 0) * RES + O + .025, 2)[[0, -1]], (m[j] == 0).sum())

#!/usr/bin/env python3
"""실제 조건으로 웹캠 3대(WC720 2대 88도, APC930 1대 72도) 자리를 정한다.
사용: python placement_final.py <map.yaml> <저장 폴더> [카메라 높이, 기본 1.5]

placement_mix.py와 다른 점
- 지도에 찍힌 카메라 삼각대를 지운다.
- MDF 벽은 0.40 m로 낮아서 그 위로 본다. 흰 벽과 기둥만 끝까지 막는다. (arena_world/generate_mdf_arena.py 값)
- 화면 위아래로 몸이 잘리는 것을 계산하고, 자리와 방향마다 가장 넓게 보는 기울기를 고른다.
보인다 = 몸(높이 0.1~1.6 m의 8곳)의 절반 이상과 발이 화면에 있다.
"""
import json, sys
from pathlib import Path
import cv2, numpy as np, torch, yaml

FOV = (88., 72.); NAME = ('WC720', 'APC930'); H = float(sys.argv[3]) if len(sys.argv) > 3 else 1.5
TILTS = (10, 15, 20, 25, 30, 35, 40); RMAX, ANG, DT = 8., 60, .2
PR, PH, LOW = .25, 1.7, .40; Z = np.linspace(.1, 1.6, 8)
y = Path(sys.argv[1]); out = Path(sys.argv[2]); out.mkdir(exist_ok=True, parents=True)
meta = yaml.safe_load(y.read_text()); res = meta['resolution']; ox, oy = meta['origin'][:2]
img = cv2.flip(cv2.imread(str(y.parent / meta['image']), 0), 0)
R_, C_ = np.indices(img.shape); X, Y = ox + (C_ + .5) * res, oy + (R_ + .5) * res
img[(X > 2.7) & (X < 3.0) & (Y > 4.6) & (Y < 5.0)] = 254                    # 삼각대 지우기
wall = img < 90
tall = wall & ((X < .02) | (Y > 8.95) | ((X < .30) & (Y > 3.9) & (Y < 4.85)))  # 흰 벽, 기둥
free = cv2.connectedComponents((((img > 250) & ~wall)).astype(np.uint8), connectivity=4)[1]
free = free == free[int((2 - oy) / res), int((1.5 - ox) / res)]
dist = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * res
def xy(rc): return np.stack([ox + (rc[:, 1] + .5) * res, oy + (rc[:, 0] + .5) * res], 1)
def cells(a, b):
    k = int(np.ceil(np.max(np.linalg.norm(b - a, axis=1)) / (res / 2))) + 1
    t = np.linspace(0, 1, k); p = a + (b[None] - a) * t[:, None, None]
    return t, ((p[..., 1] - oy) / res).astype(int).clip(0, img.shape[0] - 1), ((p[..., 0] - ox) / res).astype(int).clip(0, img.shape[1] - 1)
def path_ok(a, b): _, r, c = cells(a, b); return ~wall[r, c].any(0)
def ray_ok(cam, W):
    """카메라에서 몸 8곳까지 벽에 막히지 않는지: 점 x 8"""
    t, r, c = cells(cam, W); v = np.repeat(~tall[r, c].any(0)[:, None], len(Z), 1); lw = wall[r, c]
    first = lw & (t[:, None] > .02)                                          # 카메라 바로 밑의 벽은 뺀다
    for i, z in enumerate(Z): v[:, i] &= ~(first & ((H + (z - H) * t) < LOW)[:, None]).any(0)
    return v
def frame(cam, yaw, tilt, fov, W):
    """몸 8곳이 화면 안에 있는지 (핀홀, 16:9): 점 x 8"""
    d = W - cam; a, b = np.radians(yaw), np.radians(tilt); f = d @ [np.cos(a), np.sin(a)]; s = d @ [-np.sin(a), np.cos(a)]
    f, s, u = f[:, None], s[:, None], (Z - H)[None]
    z = f * np.cos(b) - u * np.sin(b); v = f * np.sin(b) + u * np.cos(b); th = np.tan(np.radians(fov / 2))
    return (z > .1) & (np.abs(s) <= th * z) & (np.abs(v) <= th * 9 / 16 * z) & (np.hypot(*d.T) <= RMAX)[:, None]
good = lambda v: (v.mean(1) >= .5) & v[:, 0]

rc = np.argwhere(free & (dist >= .2)); P = xy(rc[(rc[:, 0] % 6 == 0) & (rc[:, 1] % 6 == 0)])
C = []
for p in xy(np.argwhere(free & (dist > 0) & (dist <= .11))):
    if all(np.hypot(*(p - q)) >= .5 for q in C): C.append(p)
cams, A = [], []
for i, p in enumerate(C):
    ro = ray_ok(p, P)
    for yaw in range(0, 360, 15):
        for k, fov in enumerate(FOV):
            o = [good(ro & frame(p, yaw, t, fov, P)) for t in TILTS]; b = int(np.argmax([q.sum() for q in o]))
            if o[b].sum() > 10: cams.append((i, *p, yaw, fov, k, TILTS[b])); A.append(o[b])
cams, A = np.array(cams), np.array(A).T; NP = len(P)
bear = np.degrees(np.arctan2(cams[:, 2][None] - P[:, 1][:, None], cams[:, 1][None] - P[:, 0][:, None]))
print(f'목표점 {NP}, 자리 {len(C)}, 후보 {len(cams)}, 높이 {H}', flush=True)

def ratios(sel):
    B = A[:, sel]; f = np.abs((bear[:, sel][:, :, None] - bear[:, sel][:, None] + 180) % 360 - 180) >= ANG
    return (B.any(1).mean(), (B.sum(1) >= 2).mean(), (B[:, :, None] & B[:, None] & f).any((1, 2)).mean())
def search():
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'; B = torch.tensor(A, device=dev); G = torch.tensor(bear, device=dev, dtype=torch.float32); sp = torch.tensor(cams[:, 0], device=dev)
    far = lambda x, q: ((x - q + 180) % 360 - 180).abs() >= ANG
    J = torch.tensor(np.flatnonzero(cams[:, 5] == 0), device=dev); BJ, GJ, SJ = B[:, J], G[:, J], sp[J]
    PJ = torch.stack([BJ[p][:, None] & BJ[p][None] & far(GJ[p][:, None], GJ[p][None]) for p in range(NP)]); UJ = BJ[:, :, None] | BJ[:, None]
    ok = torch.triu(SJ[:, None] != SJ[None], 1); best = {}
    for i in np.flatnonzero(cams[:, 5] == 1):
        vi = B[:, [i]] & BJ & far(G[:, [i]], GJ); c1 = (UJ | B[:, i][:, None, None]).sum(0) / NP; c3 = (PJ | vi[:, :, None] | vi[:, None]).sum(0) / NP
        va = ok & (SJ[:, None] != sp[i]) & (SJ[None] != sp[i])
        for w in (.01, .1, .2, .35, .6, 1, 3):
            m = torch.where(va, c1 + w * c3, -1.); q = int(m.argmax()); v = float(m.flatten()[q])
            if v > best.get(w, (0,))[0]: best[w] = (v, [int(i), int(J[q // len(J)]), int(J[q % len(J)])])
    r = {}
    for w, (_, s) in best.items(): r.setdefault(tuple(s), f'w={w}')
    return {n: list(s) for s, n in r.items()}

FP = xy(np.argwhere(free & (dist >= .3)))
def walk(rng, T, v, stay):
    p = FP[rng.integers(len(FP))]; o = []
    while len(o) < T:
        q = FP[rng.integers(0, len(FP), 40)]; q = q[path_ok(p, q)]
        if not len(q): p = FP[rng.integers(len(FP))]; continue
        q = q[0]; m = max(1, int(np.hypot(*(q - p)) / (v * DT)))
        o += list(p + (q - p) * np.linspace(0, 1, m + 1)[1:, None]); o += [q] * int(rng.uniform(*stay) / DT); p = q
    return np.array(o[:T])
def view(c, W, O):
    cam = c[1:3]; st = ray_ok(cam, W) & frame(cam, c[3], c[6], c[4], W); v = st.copy(); d = W - cam; r = np.hypot(*d.T); L2 = np.maximum(r**2, 1e-6)
    for o in O:
        t = np.clip(((o - cam) * d).sum(1) / L2, 0, 1); off = np.hypot(*(o - (cam + d * t[:, None])).T)
        half = np.sqrt(np.maximum(PR**2 - off**2, 0)) / np.maximum(r, .1); a, b = np.clip(t - half, 0, 1), np.clip(t + half, 0, 1)
        low = np.minimum(H + (Z[None] - H) * a[:, None], H + (Z[None] - H) * b[:, None])
        v &= ~(((off < PR) & (t < 1 - .3 / np.maximum(r, .31)))[:, None] & (low < PH))
    return st, v
def occl(sel, N, runs=10, T=1500):
    un, st, ft, G = [], [], [], []
    for s in range(runs):
        rng = np.random.default_rng(1000 + s); W = walk(rng, T, .5, (5, 30)); O = [walk(rng, T, 1., (0, 2)) for _ in range(N)]
        q = [view(cams[c], W, O) for c in sel]; half = lambda v: v.mean(1) >= .5
        see = np.any([half(b) for _, b in q], 0); cov = np.any([half(a) for a, _ in q], 0)
        un.append(1 - see.mean()); st.append(1 - cov.mean()); ft.append(np.any([good(b) for _, b in q], 0).mean())
        n = 0
        for x in np.r_[see | ~cov, True]:
            if x: G += [n * DT] if n else []; n = 0
            else: n += 1
    G = np.array(G or [0.]); return dict(unseen=np.mean(un) * 100, static=np.mean(st) * 100, located=np.mean(ft) * 100, per_h=len(G) / (runs * T * DT / 3600), p95=float(np.percentile(G, 95)), max=float(G.max()))
def nearest(poses):
    s = []
    for px, py, w, k in poses:
        m = np.where((cams[:, 3] == w) & (cams[:, 5] == k), np.hypot(cams[:, 1] - px, cams[:, 2] - py), 9); s.append(int(m.argmin()))
    return s
L = search(); L['이전 추천'] = nearest([[2.98, 4.88, 240, 1], [2.98, .38, 135, 0], [2.93, 8.83, 225, 0]])
L['이전 사각지대 없음'] = nearest([[.08, 5.03, 60, 1], [.08, .08, 45, 0], [2.93, 7.33, 225, 0]])
R = {}
for num, (n, sel) in enumerate(L.items()):
    c = [round(100 * v, 1) for v in ratios(sel)]; poses = [dict(cam=NAME[int(q[5])], x=round(q[1], 2), y=round(q[2], 2), yaw=int(q[3]), tilt=int(q[6])) for q in cams[sel]]
    R[n] = dict(cover=c, cams=poses, occl={N: occl(sel, N) for N in (2, 4)}); print(f'[{n}] 1대+ {c[0]} 2대+ {c[1]} 60도 {c[2]}', [tuple(q.values()) for q in poses])
    for N, o in R[n]['occl'].items(): print(f'   사람 {N}: ' + ' '.join(f'{a}={b:.1f}' for a, b in o.items()), flush=True)
    s = 6; v = cv2.cvtColor(np.where(tall, 0, np.where(wall, 120, np.where(free, 255, 205))).astype(np.uint8), cv2.COLOR_GRAY2BGR); v = cv2.resize(v, None, fx=s, fy=s, interpolation=0)
    px = lambda q: (int((q[0] - ox) / res * s), int((q[1] - oy) / res * s)); cov = A[:, sel].sum(1)
    for p, k in zip(P, cov): cv2.circle(v, px(p), 5, [(60, 60, 220), (0, 170, 255), (80, 170, 60)][min(int(k), 2)], -1)
    for q in cams[sel]:
        col = [(200, 60, 30), (180, 0, 180)][int(q[5])]
        for a in (-q[4] / 2, q[4] / 2): t = np.radians(q[3] + a); cv2.line(v, px(q[1:3]), px(q[1:3] + .9 * np.array([np.cos(t), np.sin(t)])), col, 3)
        cv2.circle(v, px(q[1:3]), 10, col, -1)
    r0, c0 = np.argwhere(free).min(0) - 4; r1, c1 = np.argwhere(free).max(0) + 5
    cv2.imwrite(str(out / f'final_{num}.png'), cv2.flip(v[r0*s:r1*s, c0*s:c1*s], 0))
(out / 'final.json').write_text(json.dumps(R, ensure_ascii=False, indent=1))

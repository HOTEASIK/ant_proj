#!/usr/bin/env python3
"""미술관 문제로 웹캠 3대의 자리를 정하고, 지나가는 사람에게 얼마나 가려지는지 계산한다.
사용: python3 placement3.py <map.yaml> <저장 폴더> [가로 화각, 기본 70]
후보 자리에서 3대를 고르는 모든 조합을 비교한다.
가정: 벽은 천장까지 막혀 있음, 카메라 높이 2.5 m, 세로 43도, 아래로 35도, 거리 8 m, 사람은 반지름 0.25 m·키 1.7 m 원기둥
"""
import json, sys
from pathlib import Path
import cv2, numpy as np, yaml

HFOV = float(sys.argv[3]) if len(sys.argv) > 3 else 70.0
VFOV = float(2 * np.degrees(np.arctan(np.tan(np.radians(HFOV / 2)) * 9 / 16)))   # 16:9
TILT, H, RMAX = 35, 2.5, 8.0
RMIN = H / np.tan(np.radians(TILT + VFOV / 2))   # 발이 화면 아래로 잘리는 거리
PR, PH = 0.25, 1.7
ANG = 60                                         # 서로 다른 방향으로 인정하는 각도
DT = 0.2                                         # 5 Hz

y = Path(sys.argv[1]); out = Path(sys.argv[2]); out.mkdir(exist_ok=True, parents=True)
meta = yaml.safe_load(y.read_text()); res = meta['resolution']
img = cv2.flip(cv2.imread(str(y.parent / meta['image']), 0), 0)   # 행이 커질수록 y가 커지게
ox, oy = meta['origin'][:2]
wall = img < 90
# 벽으로 둘러싸인 안쪽: 바깥에서 물을 채워 닿지 않는 칸
closed = cv2.morphologyEx(wall.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
free_all = (img > 250) & ~wall
n, lab, st, _ = cv2.connectedComponentsWithStats(free_all.astype(np.uint8), connectivity=4)
border = set(lab[0]) | set(lab[-1]) | set(lab[:, 0]) | set(lab[:, -1])
best = max((i for i in range(1, n) if i not in border), key=lambda i: st[i, 4], default=1 + int(np.argmax(st[1:, 4])))
free = lab == best
print('바닥 넓이 %.1f m2, 크기 %.2f x %.2f m' % (free.sum() * res**2, st[best, 2] * res, st[best, 3] * res))

def xy(rc): return np.stack([ox + (rc[:, 1] + .5) * res, oy + (rc[:, 0] + .5) * res], 1)
def los(a, b):
    """a(점 하나)에서 b(여러 점)까지 벽에 막히지 않는지."""
    k = int(np.ceil(np.max(np.linalg.norm(b - a, axis=1)) / (res / 2))) + 1
    t = np.linspace(0, 1, k)[:, None, None]
    p = a + (b[None] - a) * t
    c = ((p[..., 0] - ox) / res).astype(int); r = ((p[..., 1] - oy) / res).astype(int)
    return ~wall[r.clip(0, wall.shape[0] - 1), c.clip(0, wall.shape[1] - 1)].any(0)

# 목표점 0.3 m 간격(벽에서 0.2 m 이상), 카메라 후보는 벽 옆 0.5 m 간격, 방향 15도 간격
dist = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * res
rc = np.argwhere(free & (dist >= 0.2)); rc = rc[(rc[:, 0] % 6 == 0) & (rc[:, 1] % 6 == 0)]; P = xy(rc)
cc = np.argwhere(free & (dist > 0) & (dist <= 0.11)); C = []
for p in xy(cc):
    if all(np.hypot(*(p - q)) >= 0.5 for q in C): C.append(p)
C = np.array(C); cams, A = [], []
for i, p in enumerate(C):
    d = P - p; r = np.hypot(*d.T); a = np.degrees(np.arctan2(d[:, 1], d[:, 0])); s = los(p, P)
    for yaw in range(0, 360, 15):
        ok = s & (r >= RMIN) & (r <= RMAX) & (np.abs((a - yaw + 180) % 360 - 180) <= HFOV / 2)
        if ok.sum() > 5: cams.append((i, p[0], p[1], yaw)); A.append(ok)
A = np.array(A).T.astype(float); cams = np.array(cams); NP, NC = A.shape
print('목표점', NP, '카메라 후보', NC, '최소 거리 %.2f m' % RMIN)
bear = np.degrees(np.arctan2(cams[:, 2][None] - P[:, 1][:, None], cams[:, 1][None] - P[:, 0][:, None]))

def search():
    """모든 3대 조합의 [1대 이상, 2대 이상, 60도 이상 다른 2대] 바닥 비율에서 목적별 최고를 찾는다."""
    B = A > 0; F = A.astype(np.float32); best = {}
    apart = lambda i: np.abs((bear - bear[:, i][:, None] + 180) % 360 - 180) >= ANG
    PW = np.stack([B & B[:, [i]] & apart(i) for i in range(NC)])          # i, 점, j
    S = F.sum(0); I2 = F.T @ F; spot = cams[:, 0]
    for i in range(NC):
        J = np.arange(i + 1, NC); J = J[spot[J] != spot[i]]
        if len(J) < 2: continue
        Fi = F[:, J] * F[:, [i]]; T = Fi.T @ F[:, J]
        pair = I2[i, J][:, None] + I2[i, J][None] + I2[np.ix_(J, J)]
        c1 = (S[i] + S[J][:, None] + S[J][None] - pair + T) / NP; c2 = (pair - 2 * T) / NP
        valid = np.triu(spot[J][:, None] != spot[J][None], 1)
        vi = PW[i][:, J]; n = np.zeros((len(J), len(J)), np.int32)
        for p in np.flatnonzero(B[:, J].any(1)): n += vi[p][:, None] | vi[p][None] | PW[J, p][:, J]
        c3 = n / NP
        for key, score in (('넓게 보기', c1 + 1e-3 * c2), ('겹쳐 보기', c2 + 1e-3 * c1), ('다른 방향에서 겹쳐 보기', c3 + 1e-3 * c1),
                           ('절충 (1대 이상 95%)', np.where(c1 >= .95, c3, -1))):
            m = np.where(valid, score, -1); u, v = np.unravel_index(m.argmax(), m.shape)
            if m[u, v] > best.get(key, (0,))[0]: best[key] = (m[u, v], [i, J[u], J[v]], c1[u, v], c2[u, v], c3[u, v])
    return best

rng0 = np.random.default_rng(0)
FP = xy(np.argwhere(free & (dist >= 0.3)))
def walk(rng, T, v, stay):
    """직선으로 갈 수 있는 무작위 지점을 차례로 걷는다."""
    p = FP[rng.integers(len(FP))]; o = []
    while len(o) < T:
        q = FP[rng.integers(0, len(FP), 40)]; q = q[los(p, q)]
        if not len(q): p = FP[rng.integers(len(FP))]; continue
        q = q[0]; m = max(1, int(np.hypot(*(q - p)) / (v * DT)))
        o += list(p + (q - p) * np.linspace(0, 1, m + 1)[1:, None]); o += [q] * int(rng.uniform(*stay) / DT); p = q
    return np.array(o[:T])

Z = np.linspace(.1, 1.6, 8)
def body(cam, h, W, O):
    """몸 8곳 중 보이는 비율 (시간별). W: 작업자 T×2, O: 지나가는 사람 N×T×2"""
    c = cam[1:3]; d = W - c; r = np.hypot(*d.T); a = np.degrees(np.arctan2(d[:, 1], d[:, 0]))
    ok = los(c, W) & (r >= RMIN) & (r <= RMAX) & (np.abs((a - cam[3] + 180) % 360 - 180) <= HFOV / 2)
    v = np.ones((len(W), len(Z)), bool); L2 = np.maximum((d**2).sum(1), 1e-6)
    for o in O:
        t = np.clip(((o - c) * d).sum(1) / L2, 0, 1)
        off = np.hypot(*(o - (c + d * t[:, None])).T); front = t < 1 - 0.3 / np.maximum(r, .31)
        half = np.sqrt(np.maximum(PR**2 - off**2, 0)) / np.maximum(r, .1); te = np.clip(t + half, 0, 1)
        low = np.minimum(h + (Z[None] - h) * te[:, None], h + (Z[None] - h) * np.clip(t - half, 0, 1)[:, None])
        v &= ~((off < PR) & front)[:, None] | (low > PH)
    return v.mean(1) * ok, v[:, 0] & ok, ok

def gaps(seen):
    g, n = [], 0
    for s in seen:
        if s: g += [n * DT] if n else []; n = 0
        else: n += 1
    return g + ([n * DT] if n else [])

def occl(sel, h, N, runs=10, T=1500):
    un, st, foot, G = [], [], [], []
    for s in range(runs):
        rng = np.random.default_rng(1000 + s)        # 배치마다 같은 움직임을 쓴다
        W = walk(rng, T, .5, (5, 30)); O = [walk(rng, T, 1.0, (0, 2)) for _ in range(N)]
        b = [body(cams[c], h, W, O) for c in sel]
        see = np.any([x[0] >= .5 for x in b], 0); cov = np.any([x[2] for x in b], 0)
        un.append(1 - see.mean()); st.append(1 - cov.mean()); foot.append(np.any([x[1] for x in b], 0).mean()); G += gaps(see | ~cov)
    G = np.array(G) if G else np.zeros(1)
    per_h = len(G) / (runs * T * DT / 3600) if G.any() else 0
    return dict(unseen=np.mean(un) * 100, static=np.mean(st) * 100, foot=np.mean(foot) * 100, gaps_per_h=per_h,
                p50=float(np.median(G)), p95=float(np.percentile(G, 95)), max=float(G.max()))

R = {'area_m2': float(free.sum() * res**2), 'hfov': HFOV, 'rmin': float(RMIN)}
for num, (name, (_, sel, c1, c2, c3)) in enumerate(search().items()):
    cov = A[:, sel].sum(1)
    R[name] = dict(cover1=c1 * 100, cover2=c2 * 100, cover2_60=c3 * 100, cams=cams[sel][:, 1:].round(2).tolist(), occl={})
    print(f'[{HFOV:.0f}도] {name}: 1대+ {c1*100:.0f}% 2대+ {c2*100:.0f}% 60도 2대+ {c3*100:.0f}%', R[name]['cams'])
    for h in (1.5, 2.5):
        for N in (2, 4):
            o = occl(sel, h, N); R[name]['occl'][f'h{h}_N{N}'] = o
            print(f'   높이 {h} 사람 {N}: ' + ' '.join(f'{a}={b:.2f}' for a, b in o.items()), flush=True)
    v = cv2.cvtColor(np.where(wall, 0, np.where(free, 255, 200)).astype(np.uint8), cv2.COLOR_GRAY2BGR); s = 6
    v = cv2.resize(v, None, fx=s, fy=s, interpolation=0)
    px = lambda q: (int((q[0] - ox) / res * s), int((q[1] - oy) / res * s))
    for p, c in zip(P, cov): cv2.circle(v, px(p), 5, [(60, 60, 220), (0, 170, 255), (80, 170, 60)][int(min(c, 2))], -1)
    for c in cams[sel]:
        for a in (-HFOV / 2, HFOV / 2):
            t = np.radians(c[3] + a); cv2.line(v, px(c[1:3]), px(c[1:3] + .9 * np.array([np.cos(t), np.sin(t)])), (200, 60, 30), 3)
        cv2.circle(v, px(c[1:3]), 10, (200, 60, 30), -1)
    r0, c0 = np.argwhere(free).min(0) - 4; r1, c1 = np.argwhere(free).max(0) + 5
    cv2.imwrite(str(out / f'cams3_{HFOV:.0f}_{num}.png'), cv2.flip(v[r0*s:r1*s, c0*s:c1*s], 0))
(out / f'placement3_{HFOV:.0f}.json').write_text(json.dumps(R, ensure_ascii=False, indent=1))

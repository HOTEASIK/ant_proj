"""실험 A 분석. 사용: analyze.py <결과 CSV>. 판정 기준은 실험계획서.md 3절 A에 실험 전에 고정한 것이다."""
import csv, math, sys
import numpy as np
from scipy.stats import wilcoxon
R = list(csv.DictReader(open(sys.argv[1]))); F = lambda r, k: float(r[k])
def fail(r):
    if r['status'] != 'ok': return '도착 못함'
    if F(r, 'goal_err') > .40: return '엉뚱한 곳에 도착'
    if r['cond'] == 'wrong_init' and not F(r, 'recover_s') <= 30: return '위치 복구 실패'
def ci(k, n, z=1.96):
    p = k / n; c = (p + z * z / 2 / n) / (1 + z * z / n); h = z / (1 + z * z / n) * math.sqrt(p * (1 - p) / n + z * z / 4 / n / n); return f'{100 * max(0, c - h):.0f}~{100 * min(1, c + h):.0f}%'
med = lambda v: np.nanmedian(v) if len(v) and np.isfinite(v).any() else np.nan
def line(rows, name):
    k = sum(bool(fail(r)) for r in rows); g = lambda c: np.array([F(r, c) for r in rows]); w = g('recover_s')[[r['cond'] == 'wrong_init' for r in rows]]
    print(f"| {name} | {k}/{len(rows)} ({ci(k, len(rows))}) | {med(g('err50')):.3f} | {med(g('err95')):.3f} | {np.nanmax(g('errmax')):.3f} | {med(w):.1f} / {np.nanmax(w) if len(w) else np.nan:.1f} | {med(g('time_s')):.1f} | {med(g('cpu_pct')):.1f} |")
print('| 조건 | 실패 (95% 구간) | 오차 중앙값 m | 오차 95% m | 최대 m | 복구 중앙/최대 s | 도착 s | CPU % |\n|---|---|---|---|---|---|---|---|')
for m in ('amcl', 'slam'):
    a = [r for r in R if r['method'] == m]
    if not a: continue
    line(a, f'**{m} 전체**')
    for w in ('ok', 'wheel'):
        for c in ('normal', 'wrong_init', 'boxes'):
            s = [r for r in a if r['wheel'] == w and r['cond'] == c]
            if s: line(s, f'{m} {w} {c}')
for r in R:
    if fail(r): print('실패:', fail(r), {k: r[k] for k in ('method', 'wheel', 'block', 'cond', 'dir', 'status', 'goal_err', 'final_err', 'recover_s')})
K = lambda r: (r['wheel'], r['block'], r['cond'], r['dir']); A = {K(r): r for r in R if r['method'] == 'amcl'}; B = {K(r): r for r in R if r['method'] == 'slam'}; ks = [k for k in A if k in B]
rng = np.random.default_rng(0)
for c in ('err95', 'time_s', 'cpu_pct'):
    d = np.array([F(A[k], c) - F(B[k], c) for k in ks]); d = d[np.isfinite(d)]
    if len(d) > 5: b = np.median(rng.choice(d, (4000, len(d))), 1); print(f'짝 비교 {c}: AMCL - SLAM 중앙값 {np.median(d):+.3f} (95% 구간 {np.percentile(b, 2.5):+.3f} ~ {np.percentile(b, 97.5):+.3f}), Wilcoxon p={wilcoxon(d).pvalue:.2g}, n={len(d)}')
print('실시간 배율 최소', min(F(r, 'rtf') for r in R), '추정 누락 최대', max(F(r, 'missing') for r in R), '부하 최대', max(F(r, 'load') for r in R))

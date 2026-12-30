"""Planner 판정 (실험계획서.md 4절). 실패 → 최소 여유(6 cm 미만 차이는 동점) → 방향 전환(20% 미만은 동점) → NavFn 유지"""
import csv, glob, itertools, os
import numpy as np
from scipy.stats import friedmanchisquare, wilcoxon
from make_params import PLANNERS
H = os.path.dirname(os.path.abspath(__file__)); P = list(PLANNERS); R = [r for f in sorted(glob.glob(H + '/result/planner_R*.csv')) for r in csv.DictReader(open(f))]
T = {p: {(r['label'], r['pair']): r for r in R if r['planner'] == p} for p in P}; fail = {p: sum(r['ok'] == '0' for r in T[p].values()) for p in P}
key = [k for k in T[P[0]] if all(T[p][k]['ok'] == '1' for p in P)]; M = ('min_clear_m', 'turn_deg', 'length_m', 'time_ms')
V = {p: {m: np.array([float(T[p][k][m]) for k in key]) for m in M} for p in P}
print(f'# Planner 비교\n\n경로 {len(R)}개, 모두 성공한 쌍 {len(key)}개. 표의 값은 중앙값\n\n| 방식 | 실패 | 최소 여유 m | 방향 전환 도 | 길이 m | 계산 ms | 계산 95% ms |\n|---|---|---|---|---|---|---|')
for p in P: print(f'| {p} | {fail[p]}/{len(T[p])} | ' + ' | '.join(f'{np.median(V[p][m]):.2f}' for m in M) + f' | {np.percentile(V[p]["time_ms"], 95):.1f} |')
t = [p for p in P if fail[p] == min(fail.values())]; b = max(np.median(V[p]['min_clear_m']) for p in t); t = [p for p in t if b - np.median(V[p]['min_clear_m']) < .06]
b = min(np.median(V[p]['turn_deg']) for p in t); t = [p for p in t if np.median(V[p]['turn_deg']) <= 1.2 * b]
print(f'\n끝까지 남은 방식: {", ".join(t)}\n\n**선정: {"NavFnDijkstra (동점이면 유지)" if "NavFnDijkstra" in t else t[0]}**\n\nNavFnDijkstra와의 짝 비교 (중앙값 차이, Holm 보정 p)\n')
for m in M:
    if len(key) < 6: break
    d = {p: V[p][m] - V[P[0]][m] for p in P[1:]}; q = sorted((wilcoxon(d[p]).pvalue if np.any(d[p]) else 1., p) for p in d); a = 0.; s = []
    for i, (x, p) in enumerate(q): a = max(a, min(1., x * (len(q) - i))); s.append(f'{p} {np.median(d[p]):+.3f} (p={a:.1g})')
    print(f'- {m}: Friedman p={friedmanchisquare(*(V[p][m] for p in P)).pvalue:.1g}; ' + ', '.join(s))

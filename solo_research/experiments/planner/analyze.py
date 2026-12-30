"""Planner 비교 결과를 요약하고, NavFn Dijkstra(현재 기본값)와 같은 출발-도착 쌍끼리 비교한다."""
import csv, glob
from collections import Counter
import numpy as np
from scipy.stats import wilcoxon
M = ['length_m', 'min_clear_m', 'mean_clear_m', 'turn_deg', 'time_ms']
P = ['NavFnDijkstra', 'NavFnAstar', 'Smac2D', 'ThetaStar']
for f in sorted(glob.glob('result_*.csv')):
    R = list(csv.DictReader(open(f))); print('\n==', f)
    T = {p: {r['pair']: r for r in R if r['planner'] == p} for p in P}
    fail = [(r['planner'], r['pair'], r['error']) for r in R if r['ok'] == '0']; print('실패', fail)
    common = [k for k in T[P[0]] if all(T[p][k]['ok'] == '1' for p in P)]; print('공통 성공 쌍', len(common))
    V = {p: {m: np.array([float(T[p][k][m]) for k in common]) for m in M} for p in P}
    print('중앙값', M, '| 계산시간 95% | 최소 여유 0.25 m 미만 쌍 수')
    for p in P: print(f'{p:14}', *[f'{np.median(V[p][m]):9.3f}' for m in M], f'{np.percentile(V[p]["time_ms"], 95):9.1f}', (V[p]['min_clear_m'] < .25).sum())
    print('기본값과의 차이 (중앙값, Holm 대신 보수적 Bonferroni x3 보정 p)')
    for m in M:
        print(f'{m:13}', *[f'{p}: {np.median(V[p][m]-V[P[0]][m]):+.3f} (p={min(1, 3*wilcoxon(V[p][m]-V[P[0]][m]).pvalue):.1e})' for p in P[1:]])

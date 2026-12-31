#!/usr/bin/env python3
"""보고서의 숫자를 계산한다 (실험계획서 5절).  사용: report_stats.py <가림.json> <구역.json>"""
import json, sys

import numpy as np

A, Z = (json.load(open(f)) for f in sys.argv[1:3]); g = np.random.default_rng(0); M = ('지도', '기준')
key = lambda r: (r['scene'], r['seed'])
# 방법 m의 결과를 (장면, seed)로 찾을 수 있게 모은다
def pick(m, f=lambda r: True): return {key(r): r for r in A if r['method'] == m and f(r)}
# 두 방법의 차이의 평균과 95% 구간 (녹화를 10000번 다시 뽑는 부트스트랩)
def diff(a, b):
    d = np.array([a[k] - b[k] for k in a], float); s = d[g.integers(0, len(d), (10000, len(d)))].mean(1); return f'{d.mean():+.2f} [{np.percentile(s, 2.5):+.2f}, {np.percentile(s, 97.5):+.2f}]'
for name, f in (('전체', lambda r: True), ('위쪽', lambda r: not r['scene'].startswith('low-') and r['scene'] != 'room'), ('아래쪽', lambda r: r['scene'].startswith('low-'))):
    print(f'== 실험 1 {name}'); V = {}
    for m in M:
        q = pick(m, f); n = [r for k, r in q.items() if not k[0].endswith('long')]; V[m] = q
        print(m, len(q), '개 | 착각', sum(r['wrong'] for r in q.values()), '회, 녹화', sum(r['wrong'] > 0 for r in q.values()), '| 남 따라감', round(sum(r['other_s'] for r in q.values()), 1), 's | 다시 이음', sum(r['back'] for r in n), '/', sum(r['gaps'] for r in n),
              '| 맞힌 %', round(np.mean([r['found'] for r in q.values()]), 1), '| 확인 필요 s', round(sum(r['unsure_s'] for r in n), 1), '| 추적 ms', max(r['track_ms'] for r in q.values()))
    for v in ('wrong', 'other_s', 'found'): print('  지도 − 기준', v, diff(*({k: r[v] for k, r in V[m].items()} for m in M)))
a, b = ({k[0].removeprefix('low-') + str(k[1]): r['found'] for k, r in pick('지도', f).items()} for f in (lambda r: r['scene'].startswith('low-'), lambda r: not r['scene'].startswith('low-') and r['scene'] != 'room')); print('지도: 아래쪽 − 위쪽 맞힌 %', diff(a, b))
print('== 장면별 (지도 | 기준): 착각, 맞힌 %, 확인 필요 s')
for s in dict.fromkeys(r['scene'] for r in A): print(f'{s:12}', ' | '.join('  '.join(f"{r['wrong']} {r['found']:5.1f} {r['unsure_s']:4.1f}" for r in A if r['scene'] == s and r['method'] == m) for m in M))
print('== 실험 2'); 
for m in M: q = [r for r in Z if r['method'] == m]; print(m, '성공', sum(r['ok'] for r in q), '/', len(q), '| 넘은 뒤 맞힌 %', round(np.mean([r['after'] for r in q]), 1))
for s in dict.fromkeys(r['scene'] for r in Z): print(f'{s:8}', ' | '.join('  '.join(f"{'O' if r['ok'] else 'X'}{r['to'][0]}({r['delay']},{r['after']:.0f}%)" for r in Z if r['scene'] == s and r['method'] == m) for m in M))

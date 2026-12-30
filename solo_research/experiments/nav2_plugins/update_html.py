"""바탕화면 학습 HTML의 '실험 결과' 장을 지금까지의 결과로 다시 만든다. 영상은 넣지 않는다(2026-12-30 사용자 결정). 표시한 두 줄 사이만 바꾼다.  사용: update_html.py [HTML]"""
import os, re, sys, time
import numpy as np
import analyze, gap_stage, map_stage as ms
H = os.path.dirname(os.path.abspath(__file__)); RES = H + '/result'; F = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/Desktop/AMR_단독주행_기초부터.html')
A, Z = '<!-- 실험결과 시작 (update_html.py가 만듦) -->', '<!-- 실험결과 끝 -->'
SHOW = {'MPPI_s2a5': 'MPPI', 'ShimDWB': 'Rotation Shim + DWB'}; ORDER = ['DWB', 'MPPI_s2a5', 'RPP', 'Graceful', 'ShimDWB']; show = lambda c: SHOW.get(c, c)
ORIGIN = {'mdf_arena': '사진으로 잰 우리 경기장', 'arena': '예전 팀 경기장', 'depot': '터틀봇4 기본 월드. 기둥과 짐이 있다', 'maze': '터틀봇4 기본 월드. 계단 모양의 좁은 길', 'warehouse': '터틀봇4 기본 월드. 넓고 선반이 있다'}
fold = lambda n, k: sorted({r['controller'] for r in n}, key=lambda c: (ORDER.index(c) if c in ORDER else 9, c))
table = lambda head, rows: '<div class="t"><table><tr>' + ''.join(f'<th>{h}</th>' for h in head) + '</tr>' + ''.join('<tr>' + ''.join(f'<td>{c}</td>' for c in r) + '</tr>' for r in rows) + '</table></div>'
num = lambda X, k: np.array([float(r[k]) for r in X])


def cell(X):
    """도착 횟수, 걸린 시간, 최소 거리"""
    if not X: return '아직'
    ok = [r for r in X if r['success'] == '1']; hit = sum(r['collision'] == '1' for r in X); s = f'<b>{len(ok)}/{len(X)} 도착</b>'
    if hit: s += f'<br><b style="color:var(--stop)">충돌 {hit}회</b>'
    return s + (f'<br>{np.median(num(ok, "time_s")):.0f}초, {num(X, "min_gap").min():.2f} m' if ok else '')


def screen():
    R = analyze.load(RES + '/screen.csv'); total = 80; C = fold(R, 0)
    if not R: return ''
    s = '<h3>예선: 우리 경기장에서 5가지 방식</h3><p>빈 길(T1), 상자(T2), 좁은 틈(T3), 지나가는 사람(T4)을 4번씩 달렸습니다. 칸에는 도착 횟수, 걸린 시간의 가운데 값, 가장 가까웠던 거리를 적었습니다.</p>'
    s += table(['방식', '빈 길', '상자', '좁은 틈', '지나가는 사람'], [[f'<b>{show(c)}</b>', *(cell(analyze.of(R, c, t)) for t in analyze.SC)] for c in C])
    if len(R) < total: return s + f'<p>{total}번 가운데 {len(R)}번까지 했습니다. 아직 판정하지 않습니다.</p>'
    order, out, why = analyze.judge(R, 'screen'); go = order[:3]
    if 'DWB' in order and 'DWB' not in go: go = go[:2] + ['DWB']
    return s + (f"<p><b>본선에 가는 방식:</b> {', '.join(map(show, go)) or '없음'}." + (f" <b>탈락:</b> {'; '.join(f'{show(c)} ({w})' for c, w in out.items())}." if out else ' 탈락한 방식은 없습니다.') + '</p>')


def maps():
    R = analyze.load(RES + '/maps.csv'); C = fold(R, 0) or ORDER; total = len(ms.MAPS) * len(ms.SCENES) * ms.BLOCKS * len(C)
    s = '<h3>맵 5개에서 달려 보기</h3><p>한 곳에서만 잘 달리는 방식일 수도 있습니다. 그래서 Gazebo에 있는 맵 5개에서 같은 방식들을 달리게 합니다. 맵마다 약 10 m 길을 정하고, 길만 있을 때와 상자가 있을 때를 달립니다.</p>'
    s += table(['맵', '어떤 곳인가'], [[f"<b>{M['name']}</b>", ORIGIN[m]] for m, M in ms.MAPS.items()])
    if not R: return s + '<p>아직 결과가 없습니다.</p>'
    s += table(['방식', *(M['name'] for M in ms.MAPS.values())], [[f'<b>{show(c)}</b>', *(cell([r for r in R if r['controller'] == c and ms.parts(r['scene'])[0] == m]) for m in ms.MAPS)] for c in C])
    s += f'<p>{total}번 가운데 {len(R)}번까지 한 결과입니다.' + (' 아직 끝나지 않았습니다.' if len(R) < total else '') + ' 맵마다 횟수가 적으므로 순위를 정하는 데 쓰지 않고, 맵이 바뀌면 무너지는 방식이 있는지 봅니다. 창고, 미로, 물류창고의 거리는 지도로 재서 3~4 cm쯤 틀릴 수 있습니다.</p>'
    return s


def main_stage():
    R = analyze.load(RES + '/main.csv')
    if not R: return '<h3>본선</h3><p>통과한 방식을 상황마다 30번씩 달려 하나를 고릅니다. 아직 시작하지 않았습니다.</p>'
    s = '<h3>본선: 상황마다 30번</h3>' + table(['방식', '빈 길', '상자', '좁은 틈', '지나가는 사람'], [[f'<b>{show(c)}</b>', *(cell(analyze.of(R, c, t)) for t in analyze.SC)] for c in fold(R, 0)])
    if not analyze.complete(R, 'main'): return s + '<p>아직 끝나지 않았습니다.</p>'
    order, out, _ = analyze.judge(R, 'main'); return s + f"<p><b>결과:</b> {('1위 ' + show(order[0])) if order else '통과한 방식 없음'}." + (f" 탈락: {'; '.join(f'{show(c)} ({w})' for c, w in out.items())}." if out else '') + '</p>'


def gap():
    R = analyze.load(RES + '/gap.csv'); s = '<h3>가는 길을 얼마나 막아도 지나가나</h3><p>한쪽 벽에서 막대를 놓아 남는 틈을 1.20 m에서 0.45 m까지 줄입니다. 로봇 지름은 0.38 m입니다.</p>'
    if not R: return s + '<p>아직 시작하지 않았습니다.</p>'
    D = gap_stage.rows(R, RES + '/gap_raw'); C = fold(R, 0); head = ['방식', *(f'{g:.2f} m' if g else '막지 않음' for g in gap_stage.GAPS.values()), '문제없는 가장 좁은 틈']
    f = lambda q: '아직' if not q else f"{sum(r['ok'] for r in q)}/{len(q)}" + (f"<br><b style='color:var(--stop)'>충돌 {sum(r['hit'] for r in q)}회</b>" if any(r['hit'] for r in q) else ''); done = len(D) >= len(C) * len(gap_stage.SCENES) * gap_stage.BLOCKS
    return s + table(head, [[f'<b>{show(c)}</b>', *(f([r for r in D if r['c'] == c and r['s'] == g]) for g in gap_stage.SCENES), (f'{gap_stage.GAPS[k]:.2f} m' if (k := gap_stage.limit(D, c)) else '없음') if done else '아직'] for c in C]) + ('' if done else '<p>아직 끝나지 않았습니다.</p>')


t = open(F, encoding='utf8').read(); body = f'{A}\n<section id="results"><h2>실험 결과</h2><p>모두 Gazebo 시뮬레이션 결과이고, 실제 로봇의 결과가 아닙니다. {time.strftime("%Y-%m-%d %H:%M")}까지의 기록입니다.</p>\n' + '\n'.join((screen(), maps(), main_stage(), gap())) + f'\n</section>\n{Z}'
if A in t: t = re.sub(re.escape(A) + '.*?' + re.escape(Z), lambda _: body, t, flags=re.S)
else: assert t.count('<section id="s14">') == 1; t = t.replace('<section id="s14">', body + '\n\n<section id="s14">')
with open(F + '.new', 'w', encoding='utf8') as fh: fh.write(t)
os.replace(F + '.new', F); print('바꿈:', F)

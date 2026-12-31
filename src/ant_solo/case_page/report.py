"""실험 보고서 부분(HTML)을 만든다. 숫자는 모두 결과 파일에서 읽고, 판정은 실험 때 쓴 analyze.py로 다시 한다.

결론 문장이 결과와 어긋나면 assert에서 멈춘다. 결과가 바뀌면 문장도 고쳐야 한다.
"""
import contextlib
import io
import os
import re
import sys

EXPERIMENT = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'solo_research', 'experiments', 'nav2_plugins')
sys.path.insert(0, EXPERIMENT)
import analyze      # noqa: E402
import gap_stage    # noqa: E402

RESULT = os.path.join(EXPERIMENT, 'result')
NAMES = {'MPPI_s2a5': 'MPPI', 'ShimDWB': 'Rotation Shim + DWB'}
COLORS = {'MPPI_s2a5': '#f47230', 'Graceful': '#257de0', 'RPP': '#00b894'}
FINAL = ('MPPI_s2a5', 'Graceful', 'RPP')
MAPS = {'mdf_arena': '우리 경기장', 'arena': '옛 경기장', 'depot': 'depot', 'maze': 'maze', 'warehouse': 'warehouse'}


def name(method):
    return NAMES.get(method, method)


def table(head, rows, note=''):
    """표 하나. 칸의 글은 이미 HTML로 쓴 것으로 본다."""
    top = ''.join(f'<th>{h}</th>' for h in head)
    body = ''.join('<tr>' + ''.join(f'<td>{c}</td>' for c in row) + '</tr>' for row in rows)
    end = f'<p class="note">{note}</p>' if note else ''
    return f'<div class="scroll"><table><thead><tr>{top}</tr></thead><tbody>{body}</tbody></table></div>{end}'


def success(rows):
    """도착 수/횟수. 하나라도 실패했으면 굵게"""
    done = len(rows) - analyze.fails(rows)
    text = f'{done}/{len(rows)}'
    return text if done == len(rows) else f'<b>{text}</b>'


def planner_table():
    """planner.md의 첫 표를 그대로 옮긴다."""
    labels = {'NavFnDijkstra': 'NavFn (Dijkstra)', 'NavFnAstar': 'NavFn (A*)', 'Smac2D': 'Smac 2D', 'ThetaStar': 'Theta*',
              'SmacHybrid': 'Smac Hybrid-A*', 'SmacLattice': 'Smac Lattice'}
    with open(os.path.join(RESULT, 'planner.md'), encoding='utf8') as page:
        text = page.read()
    assert '선정: NavFnDijkstra' in text
    rows = []
    for line in text.splitlines():
        cells = [c.strip() for c in line.strip('|').split('|')]
        if cells[0] in labels:
            rows.append([labels[cells[0]], cells[1], f'{float(cells[2]):.2f} m', f'{float(cells[3]):.0f}°', f'{float(cells[4]):.2f} m', f'{float(cells[5]):.1f} ms'])
    assert len(rows) == 6
    return table(['Planner', '실패', '벽과 최소 거리', '방향을 튼 정도', '길이', '계산 시간'], rows, '가운데 값(중앙값)이다.')


def bars(rows, key, title, unit, digits, better):
    """방식 셋의 값을 견주는 가로 막대"""
    values = {}
    for method in FINAL:
        own = analyze.of(rows, method)
        if key == 'min_gap':
            own = [r for r in own if r['scene'] != 'T1']    # 빈 길에는 피할 물체가 없다
        values[method] = analyze.med(own, key)
    top = max(values.values())
    lines = ''.join(f'<div class="bar"><span>{name(m)}</span><span class="track"><i style="width:{v / top * 100:.1f}%;background:{COLORS[m]}"></i></span>'
                    f'<span class="num">{v:.{digits}f}{unit}</span></div>' for m, v in values.items())
    return f'<figure><figcaption><b>{title}</b> <span>{better}</span></figcaption>{lines}</figure>'


def gap_chart(rows):
    """남은 틈마다 10회 중 몇 번 도착했나"""
    widths = [(s, w) for s, w in gap_stage.GAPS.items() if w]
    x = {s: 70 + i * 110 for i, (s, _) in enumerate(widths)}
    y = lambda count: 190 - count * 16
    out = ['<svg class="chart" viewBox="0 0 640 240" role="img" aria-label="남은 틈이 좁아질수록 줄어드는 도착 횟수">']
    for count in (0, 5, 10):
        out.append(f'<path d="M50 {y(count)}H530" stroke="#d5dfe3"/><text x="40" y="{y(count) + 5}" text-anchor="end">{count}회</text>')
    for scene, width in widths:
        out.append(f'<text x="{x[scene]}" y="214" text-anchor="middle">{width * 100:.0f} cm</text>')
    out.append('<text x="290" y="235" text-anchor="middle">남은 틈</text>')
    count = {(m, s): len(analyze.of(rows, m, s)) - analyze.fails(analyze.of(rows, m, s)) for m in FINAL for s, _ in widths}
    # 75 cm까지는 셋이 똑같아 겹친다. 조금씩 비켜 그린다
    for i, method in enumerate(FINAL):
        points = [(x[s], y(count[method, s]) + (i - 1) * 4) for s, _ in widths]
        out.append(f'<polyline points="{" ".join(f"{a},{b}" for a, b in points)}" fill="none" stroke="{COLORS[method]}" stroke-width="2.5"/>')
        for (s, w), (a, b) in zip(widths, points):
            out.append(f'<circle cx="{a}" cy="{b}" r="4.5" fill="{COLORS[method]}" stroke="#fbfcfc" stroke-width="1.5"><title>{name(method)}, 틈 {w * 100:.0f} cm: {count[method, s]}/10회 도착</title></circle>')
    for method in FINAL:        # 갈라지는 60 cm에서 이름과 횟수를 적는다
        text = f'{name(method)} {count[method, "G4"]}회'
        base = y(count[method, 'G4']) + (3 if method != 'MPPI_s2a5' else -4)
        width = 34 + 8 * len(name(method))      # 글자 뒤의 선을 가리는 바탕
        out.append(f'<rect x="{x["G4"] + 9}" y="{base - 14}" width="{width}" height="19" fill="#fbfcfc"/><text x="{x["G4"] + 12}" y="{base}" class="name">{text}</text>')
    return ''.join(out) + '</svg>'


def compare_gap(main_rows):
    """본선의 짝 비교에서 최소 거리 줄을 읽는다. {(방식, 방식): (차이 m, p)}"""
    text = io.StringIO()
    with contextlib.redirect_stdout(text):
        analyze.report(main_rows, 'main')
    line = next(s for s in text.getvalue().splitlines() if s.startswith('min_gap:'))
    return {(a, b): (float(d), float(p)) for a, b, d, p in re.findall(r'(\w+)−(\w+) ([+-][\d.]+) \(p=([\d.e+-]+)\)', line)}


def build():
    tune, screen, main, gap, maps = (analyze.load(os.path.join(RESULT, f'{s}.csv')) for s in ('tune', 'screen', 'main', 'gap', 'maps'))
    assert [len(r) for r in (tune, screen, main, gap, maps)] == [16, 80, 360, 180, 200]

    tune_order, tune_out, _ = analyze.judge(tune, 'tune')
    screen_order, screen_out, _ = analyze.judge(screen, 'screen')
    main_order, main_out, _ = analyze.judge(main, 'main')
    # 아래 글이 기대는 사실
    assert tune_order[0] == 'MPPI_s2a5' and set(tune_out) == {'MPPI_s1a5', 'MPPI_s1a30'}
    assert set(screen_out) == {'DWB', 'ShimDWB'} and analyze.hits(screen) == 0
    assert main_order == ['MPPI_s2a5', 'Graceful', 'RPP'] and not main_out and analyze.fails(main) == analyze.hits(main) == 0
    assert [r['controller'] for r in gap + maps if r['collision'] == '1'] == ['MPPI_s2a5'] * 2
    pair = compare_gap(main)
    assert pair['MPPI_s2a5', 'Graceful'][1] > 0.05 > max(pair['MPPI_s2a5', 'RPP'][1], pair['Graceful', 'RPP'][1])
    total = len(tune) + len(screen) + len(main) + len(gap) + len(maps)
    limit = {m: gap_stage.GAPS[gap_stage.limit(gap_stage.rows(gap, os.path.join(RESULT, 'gap_raw')), m)] for m in FINAL}
    assert limit == {'MPPI_s2a5': 0.60, 'Graceful': 0.75, 'RPP': 0.75}

    tune_rows = [[f'속도 표본 폭 {"0.1" if "s1" in m else "0.2"}, 가감속 한도 {"0.5" if m.endswith("a5") else "3.0"}',
                  f"{analyze.med(analyze.of(tune, m), 'vmax'):.2f} m/s", f"{analyze.med(analyze.of(tune, m), 'time_s'):.0f}초",
                  f"{analyze.med(analyze.of(tune, m), 'acc95'):.2f}", '느려서 탈락' if m in tune_out else '<b>선택</b>' if m == tune_order[0] else '합격'] for m in ('MPPI_s1a5', 'MPPI_s1a30', 'MPPI_s2a5', 'MPPI_s2a30')]
    screen_rows = [[name(m), *(success(analyze.of(screen, m, s)) for s in analyze.SC), success(analyze.of(screen, m)),
                    f'{screen_order.index(m) + 1}위, 본선으로' if m in screen_order else '탈락'] for m in screen_order + sorted(screen_out)]
    main_rows = []
    for place, m in enumerate(main_order, 1):
        own = analyze.of(main, m)
        near = [r for r in own if r['scene'] != 'T1']
        main_rows.append([f'{place}위', name(m), success(own), f'{analyze.hits(own)}회', f"{analyze.med(near, 'min_gap'):.2f} m", f"{analyze.num(near, 'min_gap').min():.2f} m",
                          f"{analyze.med(own, 'acc95'):.2f} m/s²", f"{analyze.med(own, 'wz_rough'):.1f}", f"{analyze.med(own, 'time_s'):.1f}초", f"{analyze.med(own, 'cpu_pct'):.0f}%"])
    methods = sorted({r['controller'] for r in maps}, key=lambda m: analyze.fails(analyze.of(maps, m)))
    map_rows = [[name(m), *(success([r for r in analyze.of(maps, m) if r['scene'].rsplit('_', 1)[0] == k]) for k in MAPS), success(analyze.of(maps, m))] for m in methods]
    off_target = [r for r in maps if r['status'] == 'ok' and r['success'] == '0']
    timeouts = [r for r in maps if r['status'] == 'timeout']
    assert {r['scene'].rsplit('_', 1)[0] for r in off_target} == {'depot', 'warehouse'}
    assert len(off_target) + len(timeouts) + 1 == analyze.fails(maps)
    upper = analyze.ci(0, 120)[1] * 100
    slower = {m: analyze.med(analyze.of(main, m), 'time_s') - analyze.med(analyze.of(main, 'RPP'), 'time_s') for m in FINAL}

    return f'''
<section class="exp report" id="report"><h2>실험 보고서: Nav2 주행 방식 고르기</h2>
<p class="sub">2026-12-30부터 31일까지, Gazebo 시뮬레이션에서 {total}회 달린 결과</p>
<div class="lead"><p><b>본선 1위는 MPPI다. 다만 아직 확정은 아니다.</b> 본선 360회는 세 방식 모두 도착했고 충돌이 없었다. MPPI가 가장 부드러웠다.
하지만 본선 뒤에 한 두 실험에서 충돌 두 번이 모두 MPPI에서 나왔다. 전체 실험에서 충돌이 없었던 Graceful을 함께 남기고, 깊이 카메라로 바꾼 뒤 본선을 다시 해서 정한다.</p></div>

<h3>1. 무엇을 알고 싶었나</h3>
<p>우리 경기장에서 부딪히지 않고, 끝까지, 부드럽게 가는 방식을 찾는다. Planner는 지도에서 길을 찾고, Controller는 그 길을 따라 바퀴 속도를 정한다. 지금은 Planner로 NavFn, Controller로 DWB를 임시로 쓰고 있다.</p>

<h3>2. 어떻게 했나</h3>
{table(['순서', '단계', '비교한 것', '양'], [
    ['1', 'Planner 비교', '설치된 6개 모두', '경로 1,680개 (주행 없음)'], ['2', 'MPPI 조정', '설정 4개', f'{len(tune)}회'], ['3', '예선', 'Controller 5개', f'{len(screen)}회'],
    ['4', '본선', '예선을 통과한 3개', f'{len(main)}회'], ['5', '가림 단계', '같은 3개, 틈 6가지', f'{len(gap)}회'], ['6', '맵별 주행', 'Controller 5개, 맵 5개', f'{len(maps)}회']])}
<p>예선과 본선에서는 네 가지 상황을 달렸다.</p>
<ul><li><b>빈 길:</b> 막힌 것이 없다.</li><li><b>상자:</b> 길 위에 40 cm 상자가 있다. 한쪽에 1.3 m 넘게 남아 쉬운 편이다.</li><li><b>좁은 틈:</b> 틈의 반대쪽을 보고 출발해서 틈 앞에서 돌아야 한다.</li><li><b>사람:</b> 사람 모형이 앞을 가로지른다.</li></ul>
<p><b>공정하게 비교한 방법:</b> 한 묶음 안에서 모든 방식이 똑같은 출발 자세, 상자 자리, 사람 속도를 받았다. 달리는 순서는 섞었다. 속도 한도는 모두 0.30 m/s다.</p>
<p><b>고르는 규칙</b>은 결과를 보기 전에 정했다. 본선에서는 충돌이 한 번이라도 있거나 한 상황에서 도착이 90%보다 적으면 탈락이다. 통과한 것끼리는 장애물과의 거리, 가감속, 회전 흔들림, CPU 순서로 견주고, 차이가 작으면 동점으로 보고 다음 기준으로 넘어간다.</p>

<h3>3. 결과</h3>
<h4>Planner: NavFn을 그대로 쓴다</h4>
<p>NavFn과 Theta*만 실패가 없으면서 벽과의 거리와 방향 전환에서 뒤지지 않았다. 둘은 동점이라 지금 쓰는 NavFn (Dijkstra)을 유지한다.</p>
{planner_table()}
<h4>MPPI 조정: 느린 원인을 찾았다</h4>
<p>전의 설정으로는 0.30 m/s로 달리라고 해도 0.18 m/s밖에 못 냈다. 속도 표본 폭(<code>vx_std</code>)을 0.1에서 0.2로 넓히자 제 속도가 나왔다.</p>
{table(['설정', '최고 속도', '걸린 시간', '가감속 (m/s²)', '판정'], tune_rows, '빈 길을 설정마다 4회 달렸다. 0.27 m/s를 넘어야 합격이고, 여럿이면 가감속이 작은 것을 골랐다.')}
<h4>예선: DWB가 좁은 틈에서 탈락했다</h4>
<p>지금 쓰는 DWB는 좁은 틈 네 번을 모두 시간 안에 지나가지 못했다. Rotation Shim을 붙여도 같았다. 충돌은 없었다.</p>
{table(['방식', '빈 길', '상자', '좁은 틈', '사람', '도착', '판정'], screen_rows)}
<h4>본선: 셋 다 안전했고 MPPI가 가장 부드러웠다</h4>
<div class="bars">{bars(main, 'min_gap', '장애물과 최소 거리', ' m', 2, '길수록 좋다')}{bars(main, 'acc95', '가감속', '', 2, '짧을수록 부드럽다')}{bars(main, 'time_s', '걸린 시간', '초', 1, '짧을수록 빠르다')}</div>
<ul><li>MPPI와 Graceful의 거리 차이는 우연으로 볼 만큼 작다 (p = {pair['MPPI_s2a5', 'Graceful'][1]:.2f}). RPP는 둘보다 장애물에 4~5 cm 더 붙는다 (p &lt; 0.001).</li>
<li>MPPI의 가감속은 Graceful의 3분의 1이다. 거리가 동점이라 이 기준에서 1위가 정해졌다.</li>
<li>RPP가 가장 빠르다. MPPI는 {slower['MPPI_s2a5']:.0f}초, Graceful은 {slower['Graceful']:.0f}초쯤 더 걸린다. MPPI는 CPU를 두 배 쓴다.</li></ul>
{table(['순위', '방식', '도착', '충돌', '최소 거리', '가장 나빴던 거리', '가감속', '회전 흔들림', '걸린 시간', 'CPU'], main_rows, '거리는 빈 길을 뺀 세 상황의 값이다. 가장 나빴던 거리를 빼고 모두 중앙값이다.')}
<h4>가림 단계: 75 cm까지는 셋 다 문제없다</h4>
<p>도착 90%와 충돌 0회를 지킨 가장 좁은 틈은 MPPI 60 cm, Graceful과 RPP 75 cm다. 45 cm에서는 거의 못 지나갔고 MPPI가 한 번 부딪혔다. 달린 길은 바로 위 그림에서 틈을 골라 볼 수 있다.</p>
{gap_chart(gap)}
<p class="note">틈마다 10회 중 도착한 횟수다. 75 cm까지는 셋 다 10회라 선을 조금씩 비켜 그렸다.</p>
<h4>맵별 주행: MPPI의 실패가 가장 많았다</h4>
{table(['방식', *MAPS.values(), '합계'], map_rows, '맵마다 빈 길 4회와 상자 4회. 설정은 우리 경기장에서 맞춘 그대로다. 횟수가 적어 순위에는 쓰지 않았다.')}
<p>실패 {analyze.fails(maps)}회는 도착 위치가 40 cm 넘게 벗어난 것 {len(off_target)}회, 시간 초과 {len(timeouts)}회, 충돌 1회다. 위치가 벗어난 것은 <code>depot</code>과 <code>warehouse</code>에서만, 다섯 방식 모두에서 나왔다. 그래서 주행 방식보다는 위치 추정 오차로 보인다 (추정).</p>

<h3>4. 충돌 두 번은 왜 났나</h3>
<ul><li><b>45 cm 틈:</b> 로봇 지름이 38 cm라 억지로 들어가다 막대에 닿았다. Nav2는 우리의 최소 틈 60 cm 규칙을 모른다. 그래서 우리 코드가 좁은 틈을 막아야 한다.</li>
<li><b>옛 경기장의 충전독:</b> 상자에 막혀 있다가 돌아 나오며 충전독을 쳤다. 충전독은 지도에 없고, 낮아서 LiDAR에 안 보인 것으로 보인다 (추정).</li></ul>

<h3>5. 결론</h3>
{table(['항목', '결정', '확신'], [['Planner', 'NavFn (Dijkstra) 유지', '중간. 지도 하나에서 비교했다'],
    ['Controller', 'DWB는 바꿔야 한다. 후보는 MPPI (1위)와 Graceful (2위)', '중간. 깊이 카메라로 다시 확인해야 한다'], ['최소 틈', '60 cm 규칙을 우리 코드에서 지킨다', '높음. 45 cm에서 충돌이 나왔다']])}

<h3>6. 이 결과의 한계</h3>
<ul><li><b>LiDAR로 달렸다.</b> 실제로는 깊이 카메라로 장애물을 보기로 했다. 카메라는 앞 40도만 보므로 순위가 바뀔 수 있다.</li>
<li><b>모두 시뮬레이션이다.</b> 실제 로봇에서는 아직 확인하지 않았다.</li>
<li><b>충돌 0회가 충돌이 없다는 뜻은 아니다.</b> 본선처럼 120회 모두 안 부딪혀도 실제 충돌 확률은 최대 {upper:.0f}%까지 가능하다 (95% 신뢰구간).</li>
<li><b>충돌 방지 노드가 함께 켜져 있었다.</b> Controller만의 성능이 아니다.</li>
<li><b>우리 코드의 <code>tracker</code>와는 비교하지 않았다.</b> 위쪽 케이스 14개는 <code>tracker</code> 방식으로 달린 것이다.</li></ul>

<h3>7. 다음에 할 일</h3>
<ol class="todo"><li>깊이 카메라로 만드는 장애물 정보(<code>obstacle_cloud</code>)는 맵 담당이 만든다 (12월 31일에 정해짐).</li><li>센서를 바꾸고 본선을 다시 한다.</li><li>충전독을 지도에 넣거나 카메라로 보이는지 확인한다.</li><li>고른 방식을 실제 로봇에서 천천히 확인한다.</li></ol>
<p class="note">원본: <code>solo_research/experiments/nav2_plugins/</code>의 <code>실험계획서.md</code>와 <code>result/</code></p>
</section>'''


if __name__ == '__main__':
    print(re.sub(r'<[^>]+>', ' ', build()))

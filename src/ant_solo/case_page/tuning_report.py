"""MPPI를 실물에 맞춘 이야기(HTML)를 만든다. 시뮬레이션 숫자는 결과 파일에서 읽는다.

실물 숫자는 2026-12-31 rosbag(20261231_114129_base) 한 번을 분석한 값이다. 결론 문장이 결과와 어긋나면 assert에서 멈춘다.
"""
import csv
import json
import os
import sys

import numpy as np

from report import table

TUNING = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'solo_research', 'experiments', 'mppi_tuning')
sys.path.insert(0, TUNING)
import spin     # noqa: E402

COLORS = ('#257de0', '#00b894', '#f47230')
SCENES = {'T2': '상자', 'T3': '좁은 통로 (1.17 m)', 'T4': '사람이 가로지름', 'G4': '60 cm 틈'}


def load(name):
    with open(os.path.join(TUNING, 'result', name + '.csv'), encoding='utf8') as page:
        rows = list(csv.DictReader(page))
    for r in rows:
        track = np.load(os.path.join(TUNING, 'result', name + '_raw', f"{r['controller']}_{r['scene']}_{r['block']}.npz"))['rows']
        r['extra'] = spin.turns(track)[1]
    return rows


def of(rows, method, scene=None):
    return [r for r in rows if r['controller'] == method and scene in (None, r['scene'])]


def num(rows, key):
    return np.array([float(r[key]) for r in rows])


def arrived(rows):
    return f"{int(num(rows, 'success').sum())}/{len(rows)}"


def drawing():
    """실물에서 달린 길과 유령 장애물"""
    with open(os.path.join(TUNING, 'result', 'real_run.json'), encoding='utf8') as page:
        d = json.load(page)
    x, y = (lambda v: round((v + 9.0) * 90, 1)), (lambda v: round((1.4 - v) * 90, 1))
    out = [f'<rect x="{x(a)}" y="{y(b + .05)}" width="{round(w * 90, 1)}" height="4.6" fill="#17303f"/>' for a, b, w in d['walls']]
    out += [f'<rect x="{x(a - .03)}" y="{y(b + .03)}" width="5.4" height="5.4" fill="#c2255c" opacity=".55"/>' for a, b in d['ghost']]
    for i, (g, color) in enumerate(zip(d['goals'], COLORS), 1):
        line = ' '.join(f'{x(a)},{y(b)}' for a, b in g['path'])
        a, b = g['goal']
        out.append(f'<polyline points="{line}" fill="none" stroke="{color}" stroke-width="3" stroke-linejoin="round"/>'
                   f'<circle cx="{x(a)}" cy="{y(b)}" r="13" fill="{color}" stroke="#fbfcfc" stroke-width="2"/>'
                   f'<text x="{x(a)}" y="{y(b) + 5}" text-anchor="middle" style="fill:#17303f;font-weight:700">{i}</text>')
    return ('<svg class="chart" style="max-width:900px" viewBox="0 0 900 350" role="img" aria-label="실물 주행 경로. 가까운 3번 목표 앞에서 길이 여러 번 꼬였다">'
            + ''.join(out) + '</svg><p class="note">숫자는 목표 자리, 선은 그 목표로 가며 달린 길이다. 붉은 칸은 출발할 때 지도에 남아 있던 유령 장애물이다.</p>')


def build():
    two, three, block = load('robot2'), load('robot3'), load('robot_block')
    repeat = [r for i in (1, 2, 3) for r in load(f'robot3_r{i}')]
    assert (len(two), len(three), len(repeat), len(block)) == (84, 48, 12, 40)
    assert not sum(num(r, 'collision').sum() for r in (two, three, repeat))
    labels = [('base', '0.30', '전 설정'), ('open', '0.30', '<b><code>open_loop</code> 켬</b>'), ('slow', '0.15', '전 설정'), ('slow_open', '0.15', '<b><code>open_loop</code> 켬</b>'),
              ('slow_open_a6', '0.15', '여기에 경로 맞춤 6'), ('shim_slow_open', '0.15', '여기에 제자리 회전 먼저')]
    compare = [[v, text, *(c for s in ('N1', 'T1') for c in (arrived(of(two, m, s)), f"{np.median(num(of(two, m, s), 'time_s')):.0f}초", f"{np.median(num(of(two, m, s), 'extra')):.0f}°"))] for m, v, text in labels]
    assert num(of(two, 'open'), 'success').all() and num(of(two, 'slow_open'), 'success').all()
    stuck = [int((num(of(repeat, m), 'time_s') > 40).sum()) for m in ('slow_open', 'slow_open_g')]
    assert stuck == [2, 0]
    error = [np.median(num(of(three, m), 'goal_err')) * 100 for m in ('slow_open', 'slow_open_g')]
    block_rows = [[text, v, arrived(q), f"{int(num(q, 'collision').sum())}회", f"{np.median(num(q, 'time_s')):.0f}초", f"{num(q, 'min_gap').min() * 100:.0f} cm", f"{np.median(q_extra):.0f}°", f"{int(num(q, 'recov').sum())}회"]
                  for s, text in SCENES.items() for m, v in (('open_g', '0.30'), ('slow_open_g', '0.15')) for q in [of(block, m, s)] for q_extra in [num(q, 'extra')]]
    total = {m: (int(num(of(block, m), 'success').sum()), int(num(of(block, m), 'collision').sum())) for m in ('open_g', 'slow_open_g')}
    good = {m: ok >= 18 and hit == 0 for m, (ok, hit) in total.items()}
    verdict = ' '.join(f"{v} m/s는 도착 {total[m][0]}/20, 충돌 {total[m][1]}회로 <b>{'합격' if good[m] else '불합격'}</b>이다." for m, v in (('open_g', '0.30'), ('slow_open_g', '0.15')))
    lead = ('막음 케이스도 두 속도 모두 통과했다.' if all(good.values()) else '다만 막음 케이스에서 <b>0.15 m/s는 불합격</b>이었다. 60 cm 틈 앞에서 멈춘다.')
    return f'''
<section class="exp report" id="tuning"><h2>MPPI를 실물 로봇에 맞추기</h2>
<p class="sub">2026-12-31, robot4 실물 주행 1회를 분석하고 시뮬레이션에서 고친 과정</p>
<div class="lead"><p><b>실물에서 빙빙 돈 까닭으로 두 가지를 찾아 설정을 고쳤다.</b> {lead} 고친 설정으로 실물을 달려 본 적은 아직 없다.</p></div>

<h3>1. 실물에서 무슨 일이 있었나</h3>
<p>최고 속도를 0.15 m/s로 낮추고 목표 세 곳을 찍었다. 긴 직선은 잘 갔지만 방향을 돌릴 때마다 경로를 지나쳐 다시 돌았다.</p>
{drawing()}
{table(['목표', '결과', '걸린 시간', '복구', '돈 각도 합'], [['1번 (7.6 m)', '36 cm 앞에서 다음 목표로 바뀜', '86초', '3회', '870°'], ['2번 (8.0 m)', '도착', '75초', '1회', '491°'], ['3번 (1.8 m)', '<b>실패.</b> 44 cm 남기고 사람이 멈춤', '85초', '8회', '1,723°']], '실물에서 잰 값. 한 번 달린 기록이다. 범퍼 기록이 없어 부딪혔는지는 알 수 없다.')}

<h3>2. robot4는 시뮬레이션과 무엇이 다른가</h3>
{table(['항목', '실물', '원래 시뮬레이션', '뜻'], [['명령 뒤 반응까지', '0.20초', '0.04~0.08초', '실물이 늦다'], ['직진 (실제 ÷ 명령)', '0.95', '1.00', '5% 느리다'], ['회전 (실제 ÷ 명령)', '1.05', '1.00', '조금 더 돈다'], ['로봇이 계산한 높이', '14.6 → 21.6 cm', '변하지 않음', '평평한 바닥에서도 값이 오른다'], ['LiDAR 거리 흔들림', '약 2 mm', '없음', '좋다']], '속도는 바퀴로 잰 값(odom) 기준이다.')}

<h3>3. 왜 빙빙 돌았나</h3>
<h4>유령 장애물</h4>
<p>장애물 지도가 높이를 5 cm 층으로 나누고 있었다. 로봇이 계산한 높이가 바뀌면 예전 층에 찍힌 장애물을 지우지 못한다. 1번 목표의 출발 자리에서는 LiDAR 빛이 약 90% 지나가는 빈 곳에 장애물이 남아 있었다.</p>
<p><b>고친 것:</b> 층을 나누지 않는 <code>ObstacleLayer</code>로 바꿨다. 같은 실물 기록을 두 방식으로 다시 틀자, 한쪽에만 나온 장애물 덩어리가 전 방식은 지도의 10%, 새 방식은 0%였다.</p>
<h4>늦은 속도를 지금 속도로 아는 것</h4>
<p>MPPI는 바퀴로 잰 속도에서 시작해 조금씩만 바꾼다. 그 값이 0.2초 늦으면 회전을 제때 멈추지 못한다. 시뮬레이션의 반응을 실물처럼 늦추자 같은 모습이 나왔다.</p>
<p><b>고친 것:</b> 마지막 명령에서 이어서 계산하는 <code>open_loop</code>를 켰다. Nav2 공식 문서도 바퀴 값이 늦을 때 권한다.</p>

<h3>4. 어떤 설정이 가장 좋았나</h3>
<p>앞서 값 4개를 바꾼 8가지 설정을 96회 달려 회귀 분석과 PCA로 골랐다. 하지만 그때는 시뮬레이션이 실물보다 빨리 반응해서 이 문제가 보이지 않았다. 그래서 반응을 실물에 맞춘 뒤 다시 견줬다.</p>
{table(['속도 (m/s)', '설정', '가까운 목표: 도착', '시간', '헛돈 각도', '긴 주행: 도착', '시간', '헛돈 각도'], compare, '가까운 목표 10회, 긴 주행 4회. 모든 설정이 같은 출발점과 목표를 받았다. 충돌은 없었다. 시간과 각도는 중앙값이다.')}
<ul><li><code>open_loop</code>를 켜면 두 속도 모두 덜 돌고 빨라진다. 우연으로 보기 어렵다 (p &lt; 0.001).</li>
<li>여기에 경로 맞춤이나 제자리 회전을 더해도 분명히 나아지지 않았다. 그래서 단순한 쪽을 골랐다.</li>
<li><b>하나 더 고쳤다.</b> 0.15 m/s에서 가끔 목표 28 cm 앞에 40초쯤 멈춰 있었다. 도착 방향을 목표 25 cm 안에서만 맞추게 하자, 멈췄던 두 목표를 다시 달린 6회에서 멈춤이 {stuck[0]}회에서 {stuck[1]}회로 줄었다. 새 목표 12곳에서는 목표와의 오차도 {error[0]:.0f} cm에서 {error[1]:.0f} cm로 줄었다.</li></ul>
{table(['바꾼 값', '전', '최적'], [['<code>open_loop</code>', 'false', '<b>true</b>'], ['<code>GoalAngleCritic.threshold_to_consider</code>', '0.5 m', '<b>0.25 m</b>'], ['가까운 장애물 지도', '<code>VoxelLayer</code>', '<b><code>ObstacleLayer</code></b>']], '두 속도 모두 같은 값이 가장 좋았다. 시험한 후보 중 가장 좋다는 뜻이다.')}

<h3>5. 길을 막아도 괜찮은가</h3>
<p>고른 설정만 네 가지 막음 케이스를 5회씩 달렸다. 충돌 0회, 20회 중 18회 이상 도착이면 합격으로 미리 정했다.</p>
{table(['케이스', '속도 (m/s)', '도착', '충돌', '걸린 시간', '가장 가까웠던 거리', '헛돈 각도', '복구'], block_rows, '시간과 각도는 중앙값, 거리는 5회 중 가장 나쁜 값, 복구는 5회를 합친 횟수다.')}
<p>{verdict}</p>
<p><b>왜 멈췄나:</b> MPPI는 2.8초 앞까지 내다본다. 0.15 m/s면 42 cm다. 60 cm 틈에서는 장애물 가까이라 손해로 보는 구역이 1.1 m쯤 이어진다. 끝이 안 보여서 그 앞에 서 있는 쪽을 고른 것으로 보인다 (추정). 0.15 m/s의 틈 실패 5번 모두 이 구역이 시작되는 자리에서 멈췄다.</p>
<p>고칠 후보를 정했지만 견주기 전에 조정을 멈추기로 해서, <b>이 문제는 남아 있다.</b></p>

<h3>6. 깊이 카메라로 장애물 보기</h3>
<p>LiDAR는 바닥에서 19 cm 높이 한 줄만 본다. 낮은 물체를 보려고 깊이 카메라의 점을 쓰는 설정을 따로 만들었다. 기본은 아직 LiDAR다.</p>
{table(['항목', '정한 것', '까닭'], [['장애물 지도', '깊이 카메라의 점', '낮은 물체를 본다'], ['충돌 감시', '카메라와 LiDAR 둘 다', '카메라는 앞 37도와 0.8 m 밖만 본다'], ['막혀서 지도를 비울 때', '로봇 둘레 1 m는 남긴다', '바로 앞 물체가 지도에서 사라지면 부딪힌다'], ['점이 1초 끊기면', '멈춘다', '안 보이는데 빈 길로 알고 달리지 않게']])}
<p>시뮬레이션에서 높이 15 cm 팔레트를 0.15와 0.30 m/s로 한 번씩 피해 도착했다. 점이 안 오면 출발하지 않았고, 달리다 끊기면 멈췄다. 물체가 카메라 앞 0.8 m 안으로 들어온 상황에서 지도를 비우자, 통째로 비우면 물체가 사라졌고(19칸 → 0칸) 둘레를 남기면 그대로 있었다. 카메라 대신 계산으로 만든 점을 썼으므로 실제 카메라로는 아직 모른다.</p>

<h3>7. 아직 모르는 것</h3>
<ul><li><b>실물에서 확인하지 않았다.</b> 위의 비교는 실물 반응을 흉내 낸 시뮬레이션 결과다.</li>
<li><b>실물 기록은 한 번뿐이다.</b> 반응 시간과 속도 비율은 다른 날 달라질 수 있다.</li>
<li><b>유령 장애물은 시뮬레이션에 없다.</b> 고친 효과는 실물 기록을 다시 틀어서만 확인했다.</li>
<li><b>길이 완전히 막힌 경우</b>는 이 실험에 없다. 네 케이스 모두 지나갈 틈이 있다.</li>
<li><b>크기가 다른 물건 1~3개</b>를 놓는 시험은 만들었지만 돌리지 않았다.</li>
<li>카메라 삼각대가 있는 경기장은 새 설정으로 달리지 않았다.</li></ul>
<p class="note">원본: <code>solo_research/experiments/mppi_tuning/</code>의 <code>README.md</code>와 <code>result/</code></p>
</section>'''

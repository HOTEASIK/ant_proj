#!/usr/bin/env python3
"""아래쪽 구역의 중점에 상자가 있는 배송 네 건. 꼭짓점도 0, 1, 2, 3곳이 막힌다. run.sh가 부른다: DIRECTOR=corner_director.py ./run.sh <폴더>
꼭짓점의 상자는 로봇이 삼각형을 그린 순간, 갈 순서대로 그 위에 놓는다. CASES=3처럼 고를 수 있다.
경우 4: 세 곳이 모두 막히고, 늘린 꼭짓점으로 가는 로봇 쪽 바깥 길도 상자로 막는다. 두 상자 사이의 경유점을 보기 위한 것이다.
가짜 ArUco는 꼭짓점에서 360도 도는 데 6초 걸린 것으로 하고(실제로 돌지는 않는다), 표식까지 3 m 안, 표식 정면에서 60도 안, 상자에 가리지 않을 때만 찾았다고 답한다. 실제 인식 성능이 아니다."""
import json
import math
import os
import signal
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

if os.environ.get('ROS_DOMAIN_ID') != '79': sys.exit('도메인 79가 아님. run.sh로 실행')
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402
from gz.msgs10.boolean_pb2 import Boolean  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

HERE = Path(__file__).resolve().parent; sys.path[:0] = [str(HERE.parent / 'real'), str(HERE.parent)]
import foot  # noqa: E402
import places  # noqa: E402
from foot import Foot  # noqa: E402

OUT, KEY, PORT, UDP = Path(sys.argv[1]).resolve(), 'simkey', 8098, 47790; F = OUT / '위치.yaml'; MAP = os.path.expanduser('~/claude/arena_world/maps/mdf_arena/map.yaml'); GAP = 4.85
CASES = [int(k) for k in os.environ.get('CASES', '0123')]; WORKER, MATE, FACE = (.6, .9), (.6, 5.6), -20.           # 작업자가 선 곳, 동료(다른 구역), 작업자의 표식이 보는 방향(도)
MID, BOX = (1.6, 2.6), {}; HALF = dict(mid=.2, c1=.15, c2=.15, c3=.15, s1=.15, s2=.15)                                       # 상자의 반 폭 m
S, BAD, LINES, DONE = dict(gt=None, locked=None, ask=[], near=9., gap=9.), [], [], set(); rclpy.init(); n = rclpy.create_node('corner_director', namespace='robot4'); ALL = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL); udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def on_gt(m):
    S['gt'] = q = (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)); S['near'] = min(S['near'], math.dist(q[:2], WORKER), math.dist(q[:2], MATE))
    for k, (x, y) in list(BOX.items()): S['gap'] = min(S['gap'], math.hypot(max(abs(q[0] - x) - HALF[k], 0), max(abs(q[1] - y) - HALF[k], 0)))


n.create_subscription(Odometry, 'sim_ground_truth_pose', on_gt, qos_profile_sensor_data); n.create_subscription(Bool, 'safety/locked', lambda m: S.update(locked=m.data), ALL); n.create_subscription(String, 'approach/request', lambda m: S['ask'].append(json.loads(m.data)), 10)
answer, first = n.create_publisher(String, 'approach/result', 10), n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)


def until(f, s):
    e = time.time() + s
    while not (v := f()) and time.time() < e: rclpy.spin_once(n, timeout_sec=.05)
    return v


def rest(s): until(lambda: False, s)
def say(t): print('  ·', t, flush=True); udp.sendto(json.dumps(dict(note=t), ensure_ascii=False).encode(), ('127.0.0.1', UDP))
def ok(name, good, more=''): v = f"{'통과' if good else '실패'} {name} {more}"; print(v, flush=True); LINES.append(v); good or BAD.append(name); return good


def web(path, body=None):
    try: return json.loads(urllib.request.urlopen(urllib.request.Request(f'http://127.0.0.1:{PORT}{path}?k={KEY}', None if body is None else json.dumps(body).encode()), timeout=3).read())
    except OSError: return {}


def do(what, arg=None): return web('/do', dict(what=what, arg=arg)).get('why')


def clear_line(a, b):
    """a에서 b까지 상자에 가리지 않는가"""
    return all(max(abs(a[0] + (b[0] - a[0]) * k / 60 - x), abs(a[1] + (b[1] - a[1]) * k / 60 - y)) > HALF[n] for n, (x, y) in BOX.items() for k in range(61))


def sees():
    """가짜 ArUco: 지금 자리에서 작업자의 표식을 읽을 수 있는가 (정답 위치로)"""
    q = S['gt']; off = abs(math.degrees(math.remainder(math.atan2(q[1] - WORKER[1], q[0] - WORKER[0]) - math.radians(FACE), 2 * math.pi))); far = math.dist(q[:2], WORKER); good = clear_line(q, WORKER)
    return far <= 3 and off <= 60 and good, f'{far:.1f} m, 정면에서 {off:.0f}도' + ('' if good else ', 상자에 가림')


def wall(c, boxes):
    """꼭짓점의 상자 옆, 로봇 쪽 바깥 길을 상자 두 개로 막는다. 로봇이나 사람에 가까우면 놓지 않는다"""
    if 's1' in BOX: return
    d = math.dist(c[:2], MID); w = -(c[1] - MID[1]) / d, (c[0] - MID[0]) / d; side = math.copysign(1, (S['gt'][0] - c[0]) * w[0] + (S['gt'][1] - c[1]) * w[1])
    for j, name in enumerate(('s1', 's2'), 1):
        q = c[0] + side * w[0] * .5 * j, c[1] + side * w[1] * .5 * j
        if .15 < q[0] < 2.9 and .15 < q[1] < 4.7 and math.dist(q, S['gt'][:2]) > .7 and math.dist(q, WORKER) > .5: BOX[name] = q; boxes[name].put(q)


def case(k, boxes):
    """배송 한 건. 꼭짓점 k곳에 상자를 놓는다. 돌려주는 것: 결과"""
    say(f'경우 {k}: 중점에 상자' + (f' + 꼭짓점 {min(k, 3)}곳에도 상자' if k else '') + (' + 바깥 길도 막음' if k == 4 else '')); BOX.clear(); BOX['mid'] = MID; boxes['mid'].put(MID); t0 = time.time(); S.update(gap=9., near=9.); assert do('call', '아래쪽') == '', '호출을 받지 않음'
    # c: 처음 그린 삼각형, steps: 징검다리 수, asked: 찾아본 꼭짓점, moved: 늘리거나 막힌 꼭짓점, kinds: 따로 적을 일, still: 가장 오래 멈춘 시간
    c = None; steps = 0; asked, moved, kinds, still, at, since, why = [], set(), set(), 0, S['gt'], time.time(), ''
    while time.time() - t0 < 330:
        rclpy.spin_once(n, timeout_sec=.05); s = web('/state'); ph = s.get('phase')
        if math.dist(at[:2], S['gt'][:2]) > .1 or s.get('state') != 'DRIVING': at, since = S['gt'], time.time()
        still = max(still, time.time() - since)
        k2 = sum(v[2] == 'STEP' for v in s.get('log', []))
        if k2 > steps: say('좁은 틈 앞에서 멈춤 → 징검다리 목표')
        steps = k2
        if s.get('reason') == 'CORNER_VIA' and '경유점을 씀' not in kinds: kinds.add('경유점을 씀'); say('늘린 꼭짓점으로 못 감 → 두 상자 사이 경유점')
        # 출발할 때 둘레에 물체가 있으면 사람이 확인하고 누르는 "출발"을 대신 누른다. 실물에서는 사람이 봐야 한다
        if s.get('note') == 'OBSTACLE': kinds.add('출발 때 물체 때문에 기다림'); do('go')
        if ph == 'LOADING' and 'loaded' in s['can']: do('loaded')
        if s.get('corners') and c is None:
            c = s['corners']; order = s['order']                                 # 삼각형이 그려진 순간: 로봇이 갈 순서대로 k곳에 상자를 놓는다
            say(f'삼각형: 꼭짓점 {len(order)}곳, 순서 ' + ' → '.join(str(i + 1) for i in order))
            for j, i in enumerate(order[:min(k, 3)]): name = f'c{j + 1}'; BOX[name] = tuple(c[i][:2]); boxes[name].put(BOX[name])
        for i, q in enumerate(s.get('corners') or []):
            if q[2] in ('LONGER', 'BLOCKED') and c and (i, q[2]) not in moved: moved.add((i, q[2])); k == 4 and q[2] == 'LONGER' and wall(c[i], boxes); say(f"꼭짓점 {i + 1}: " + (f'{math.dist(c[i][:2], MID):.2f} → {math.dist(q[:2], MID):.2f} m로 늘림' if q[2] == 'LONGER' else '막힘. 건너뜀'))
        # 가짜 ArUco: 요청이 새로 오면 6초 뒤 정답 위치로 판단해 답한다
        if S['ask'] and S['ask'][-1]['do'] == 'start' and S['ask'][-1]['id'] not in DONE:
            q = S['ask'][-1]; DONE.add(q['id']); say(f"꼭짓점 {q.get('spot', '중점')}: ArUco(가짜)가 360도 도는 중"); rest(6); good, more = sees(); asked.append(q.get('spot')); say(f"꼭짓점 {q.get('spot', '중점')}: {'호출자를 찾음' if good else '못 찾음'} ({more})"); answer.publish(String(data=json.dumps(dict(id=q['id'], reason='ARRIVED' if good else 'NO_MARKER')))); q.get('spin') or q['zone'] != '아래쪽' or kinds.add('spin이 없음')
        if ph == 'HANDOVER' and 'receipt' in s['can']: rest(2); do('receipt')
        if ph == 'UNLOADING': why = s['reason']; do('unload')
        # 돌아가는 로봇이 구역을 벗어나면 상자를 치운다. 다음 경우를 위해서다
        if ph == 'TO_DOCK' and 'mid' in BOX and S['gt'][1] > 5.4: [b.away() for b in boxes.values()]; BOX.clear()
        if ph == '' and s.get('last'): break
    [b.away() for b in boxes.values()]; BOX.clear(); last = web('/state').get('last', ''); name = f'경우 {k}'
    ok(f'{name} 삼각형을 그림', c is not None, c); ok(f'{name} 배송이 끝남', last != '' and web('/state').get('phase') == '', f"{last}, {time.time() - t0:.0f}초, 찾아본 꼭짓점 {asked}, 바뀐 꼭짓점 {sorted((i + 1, v) for i, v in moved)} {' '.join(kinds)}")
    # 호출자를 찾았는지는 ArUco(담당 b)가 판단하므로 채점하지 않는다. 여기서는 갈 수 있는 꼭짓점마다 가서 넘겼는지만 본다. 찾았다는 답을 받으면 그 뒤는 가지 않는 것이 맞다
    lost = {i + 1 for i, v in moved if v == 'BLOCKED'}; left = [i + 1 for i in (order if c else []) if i + 1 not in lost and i + 1 not in asked]
    ok(f'{name} 갈 수 있는 꼭짓점마다 ArUco에 넘김', c is not None and (last == '완료' or not left), f'넘긴 곳 {asked}, 건너뛴 곳 {sorted(lost)}, 남은 곳 {left}'); k < 4 or ok(f'{name} 경유점을 씀', '경유점을 씀' in kinds)
    ok(f'{name} 막힌 꼭짓점 {min(k, 3)}곳을 모두 알아챔 (앞에서 찾으면 그 앞까지)', len({i for i, _ in moved}) >= min(k, 3) or last == '완료'); ok(f'{name} 상자와 닿지 않음', S['gap'] > .17, f"로봇 중심에서 상자까지 {S['gap']:.2f} m"); ok(f'{name} 사람과 0.4 m 이상', S['near'] >= .4, f"{S['near']:.2f} m"); ok(f'{name} 15초 넘게 멈추지 않음', still < 15, f'{still:.0f}초'); rest(2)


for name, q in (('적재', (.75, 7.6, 180.)), ('대기', (2.4, 7.4, 90.))): places.save_place(F, MAP, name, q)
for name, b, s in (('위쪽', [0, GAP, 3.05, 8.96], (1.6, 6.6, -90.)), ('아래쪽', [0, 0, 3.05, GAP], (*MID, -90.))): places.save_zone(F, MAP, name, s, b)
p = None
try:
    assert until(lambda: S['gt'], 60), '실제 자세가 안 옴'; g = Node(); v = Pose_V()
    for name, (x, y), yaw in (('worker', WORKER, math.radians(FACE)), ('mate', MATE, 0.)): q = v.pose.add(); q.name = name; q.position.x, q.position.y, q.orientation.z, q.orientation.w = x, y, math.sin(yaw / 2), math.cos(yaw / 2)
    g.request('/world/mdf_arena_cctv/set_pose_vector', v, Pose_V, Boolean, 2000); m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.pose.pose.position.x, m.pose.pose.position.y = S['gt'][:2]; m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(S['gt'][2] / 2), math.cos(S['gt'][2] / 2); m.pose.covariance[0] = m.pose.covariance[7] = m.pose.covariance[35] = .02
    foot.SDF = foot.SDF.replace('</geometry></visual>', '</geometry><material><ambient>.8 .15 .1 1</ambient><diffuse>.9 .2 .1 1</diffuse></material></visual>'); boxes = {k: Foot(k, (2 * w, 2 * w, .5)) for k, w in HALF.items()}
    for _ in range(10):
        first.publish(m); say('준비 중'); rest(3); log = open(OUT / 'live.log', 'a'); p = subprocess.Popen(['/usr/bin/python3', '-u', str(HERE / 'sim_live.py'), str(OUT), 'run', '--webcam', '--aruco', '--dock', '--speed', '100', '--file', str(F), '--key', KEY, '--port', str(PORT)], stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, text=True); p.stdin.write('yes\n'); p.stdin.flush()
        if until(lambda: p.poll() is not None or web('/state').get('can') == ['call'] and S['locked'] is False, 90) and p.poll() is None: break
    assert ok('준비됨', p.poll() is None and S['locked'] is False); rest(3)
    for k in CASES: case(k, boxes)
    say('끝'); rest(3)
except AssertionError as e: ok(str(e), False)
finally:
    print('상태', json.dumps(web('/state'), ensure_ascii=False), flush=True)
    if p and p.poll() is None: p.send_signal(signal.SIGINT); until(lambda: p.poll() is not None, 40)
    v = '== 모두 통과' if not BAD else f'== 실패: {BAD}'; print(v); (OUT / '채점.txt').write_text('\n'.join([*LINES, v]) + '\n')
sys.exit(bool(BAD))

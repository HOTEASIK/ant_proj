#!/usr/bin/env python3
"""전체 순서를 두 번 배송한다. 사람을 움직이고, 가짜 ArUco와 모션, 적재 담당을 대신하고, 정답 위치로 채점한다. run.sh가 부른다.
1 위쪽에서 호출 → 싣는 사이 후보가 1명 → 가는 도중 작업자가 아래쪽으로 옮김 → 구역 변경 → 찾음 → 모션 → 뒤에 물체가 있어 멈춤 → 사람이 확인 → 도킹
2 아래쪽에서 호출(작업자와 동료, 후보 2명) → 싣는 사이 작업자만 위쪽으로 옮김 → 아래쪽에 없음 → 위쪽에서 찾음 → 버튼 → 도킹
두 사람은 기다리는 동안에도 걸어 다니고, 동료는 로봇이 아래쪽 구역에 올 때 앞을 가로지른다. 지도에 없는 상자가 길에 하나 있고, 하나는 돌아가는 도중에 놓인다.
사람은 로봇이 0.7 m 안에서 가까워지면 멈춰서 기다린다. 상자와 사람에 닿지 않았는지 정답 위치로 잰다."""
import json
import math
import os
import signal
import socket
import subprocess
import sys
import threading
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
import places  # noqa: E402
import foot  # noqa: E402
from foot import Foot  # noqa: E402

OUT, KEY, PORT, UDP = Path(sys.argv[1]).resolve(), 'simkey', 8098, 47790; F = OUT / '위치.yaml'; MAP = os.path.expanduser('~/claude/arena_world/maps/mdf_arena/map.yaml'); GAP = 4.85
S, BAD, LINES = dict(gt=None, locked=None, ask=[], near=9.), [], []; rclpy.init(); n = rclpy.create_node('full_sim_director', namespace='robot4'); ALL = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
AT = dict(worker=[2.3, 5.7, -1.57], mate=[1.9, .9, 1.57]); GO = {k: [] for k in AT}; PACE = dict(worker=[(2.3, 5.7), (1.3, 5.6)], mate=[(.7, .8), (2.4, .8)]); BOX = {}; EDGE = .15; END = threading.Event(); udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def on_gt(m):
    S['gt'] = q = (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)); S['near'] = min(S['near'], *(math.dist(q[:2], p[:2]) for p in AT.values()))
    # 로봇 중심에서 상자 겉까지. 로봇 반경 0.17 m보다 작으면 닿은 것
    for k, (x, y) in BOX.items(): S[k] = min(S.get(k, 9.), math.hypot(max(abs(q[0] - x) - EDGE, 0), max(abs(q[1] - y) - EDGE, 0)))


n.create_subscription(Odometry, 'sim_ground_truth_pose', on_gt, qos_profile_sensor_data); n.create_subscription(Bool, 'safety/locked', lambda m: S.update(locked=m.data), ALL); n.create_subscription(String, 'approach/request', lambda m: S['ask'].append(json.loads(m.data)), 10)
answer, motion, first = n.create_publisher(String, 'approach/result', 10), n.create_publisher(String, 'receipt/motion', 10), n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)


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


def phase(p, s=150):
    """그 단계가 될 때까지 기다린다. 기다리는 동안 로봇이 한자리(0.1 m 안)에 가장 오래 있던 시간을 S['still']에 남긴다."""
    at, t = S['gt'], time.time()

    def done():
        nonlocal at, t
        if math.dist(at[:2], S['gt'][:2]) > .1: at, t = S['gt'], time.time()
        S['still'] = max(S.get('still', 0), time.time() - t); return web('/state').get('phase') == p
    return until(done, s)



def zone(p): return '위쪽' if p[1] > GAP else '아래쪽'


# 사람을 미끄러지듯 옮긴다. 시킨 길(GO)은 0.9 m/s, 없으면 PACE의 두 곳을 0.4 m/s로 오간다. 걷는 다리 동작은 없다
def walkers():
    g = Node(); last = time.time()
    while not END.wait(.05):
        dt, last = time.time() - last, time.time(); v = Pose_V()
        for k, p in AT.items():
            to = GO[k] or PACE.get(k)
            if to:
                x, y = to[0]; d = math.dist(p[:2], (x, y)); s = (.9 if GO[k] else .4) * dt; r = S['gt']
                if r and d > s and math.dist(p[:2], r[:2]) < .7 and (r[0] - p[0]) * (x - p[0]) + (r[1] - p[1]) * (y - p[1]) > 0: S['yield'] = S.get('yield', 0) + dt      # 로봇이 앞에 가까우면 기다린다
                elif d <= s: p[:2] = x, y; to.pop(0) if GO[k] else to.reverse()
                else: p[:] = p[0] + s * (x - p[0]) / d, p[1] + s * (y - p[1]) / d, math.atan2(y - p[1], x - p[0])
            q = v.pose.add(); q.name = k; q.position.x, q.position.y = p[:2]; q.orientation.z, q.orientation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
        g.request('/world/mdf_arena_cctv/set_pose_vector', v, Pose_V, Boolean, 500)


def aruco():
    """가짜 ArUco: 요청이 새로 오면 3초 뒤, 작업자가 정말 그 구역에 있는지로 답한다."""
    k = len(S['ask']); assert until(lambda: len(S['ask']) > k or S['ask'] and S['ask'][-1]['id'] not in DONE, 15), '인식에 넘기지 않음'; q = S['ask'][-1]; DONE.add(q['id']); here = zone(AT['worker']) == q['zone']
    say(f"ArUco(가짜)에 넘김: {q['zone']}"); rest(3); say(f"ArUco(가짜)의 답: {'호출자를 찾음' if here else '이 구역에 없음'}"); answer.publish(String(data=json.dumps(dict(id=q['id'], reason='ARRIVED' if here else 'NO_MARKER')))); return q['zone'], here


CROSS = [(2.6, 1.2), (2.6, 2.4), (.9, 3.2), (2.6, 2.4), (2.6, 1.2)]; DONE = set(); STOPS = dict(위쪽=(1.6, 6.6, -90.), 아래쪽=(1.6, 2.6, -90.)); PICK = (.75, 7.6, 180.)
for name, q in (('적재', PICK), ('대기', (2.4, 7.4, 90.))): places.save_place(F, MAP, name, q)
for name, b in (('위쪽', [0, GAP, 3.05, 8.96]), ('아래쪽', [0, 0, 3.05, GAP])): places.save_zone(F, MAP, name, STOPS[name], b)
near = lambda q, m=.25: math.dist(S['gt'][:2], q[:2]) < m; p = None; threading.Thread(target=walkers, daemon=True).start()  # noqa: E731
try:
    assert until(lambda: S['gt'], 60), '실제 자세가 안 옴'; m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.pose.pose.position.x, m.pose.pose.position.y = S['gt'][:2]; m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(S['gt'][2] / 2), math.cos(S['gt'][2] / 2); m.pose.covariance[0] = m.pose.covariance[7] = m.pose.covariance[35] = .02
    foot.SDF = foot.SDF.replace('</geometry></visual>', '</geometry><material><ambient>.8 .15 .1 1</ambient><diffuse>.9 .2 .1 1</diffuse></material></visual>')
    post = Foot('post', (.04, .04, .6)); box1, box2 = (Foot(k, (2 * EDGE, 2 * EDGE, .5)) for k in ('box1', 'box2')); BOX['box1'] = (2.35, 3.3)          # (2.3, 3.9)에 두면 칸막이 끝과의 사이가 약 0.8 m가 되어 MPPI가 2분 동안 멈춘 적이 있다 (2026-12-31, 1회)
    box1.put(BOX['box1'])
    for _ in range(10):
        first.publish(m); say('준비 중'); rest(3); log = open(OUT / 'live.log', 'a'); p = subprocess.Popen(['/usr/bin/python3', '-u', str(HERE / 'sim_live.py'), str(OUT), 'run', '--webcam', '--aruco', '--dock', '--speed', '100', '--file', str(F), '--key', KEY, '--port', str(PORT)], stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, text=True); p.stdin.write('yes\n'); p.stdin.flush()
        if until(lambda: p.poll() is not None or web('/state').get('can') == ['call'] and S['locked'] is False, 90) and p.poll() is None: break
    assert ok('0 웹캠, 인식, Nav2가 모두 준비됨', p.poll() is None and S['locked'] is False); rest(3)

    say('작업자가 위쪽 구역에서 호출'); ok('1 호출', do('call', '위쪽') == ''); ok('1 적재 위치 도착', phase('LOADING') and near(PICK)); say('적재 담당이 물건을 실음'); rest(4); do('loaded'); phase('TO_WORKER', 10); rest(1.5)
    say('작업자가 아래쪽 구역으로 걸어감'); PACE.pop('worker'); GO['worker'] += [(2.45, 4.9), (1.7, 4.2), (.7, 2.0)]; ok('1 가는 도중 웹캠 추적으로 구역 변경', until(lambda: web('/state').get('reason') == 'ZONE_MISMATCH', 20) and web('/state').get('going') == '아래쪽'); until(lambda: S['gt'][1] < 4.7, 60); say('상자를 피해 가는 길에 동료가 앞을 가로지름'); GO['mate'] += CROSS; ok('1 새 구역에 도착', phase('APPROACH') and near(STOPS['아래쪽']), [round(v, 2) for v in S['gt']]); z, here = aruco(); ok('1 호출자를 찾음', here and phase('HANDOVER', 10))
    at = S['gt']; post.put((at[0] + .36 * math.cos(at[2] - 2.12), at[1] + .36 * math.sin(at[2] - 2.12))); say('작업자가 물건을 내림. 뒤에 물체가 놓임'); rest(5); say('작업자의 모션 신호(가짜)'); motion.publish(String(data=json.dumps(dict(marker_id=7, reason='RECEIVED')))); ok('1 모션으로 내림 확인', until(lambda: web('/state').get('reason') == 'RECEIVED_MOTION', 3))
    ok('1 물체가 있어 출발하지 않음', until(lambda: web('/state').get('note') == 'OBSTACLE', 12) and not rest(3) and math.dist(at[:2], S['gt'][:2]) < .03, web('/state').get('near')); say('사람이 눈으로 확인하고 "출발"'); do('go'); ok('1 확인한 뒤 출발', until(lambda: math.dist(at[:2], S['gt'][:2]) > .15, 20)); rest(4); post.away(); say(''); until(lambda: S['gt'][1] > 4.3, 60); BOX['box2'] = (2.35, 6.3); box2.put(BOX['box2']); say('돌아가는 길에 새 상자가 놓임'); ok('1 도킹하고 끝', phase('', 200) and web('/state').get('last') == '완료', web('/state').get('last')); rest(4)

    say('아래쪽 구역에서 호출. 작업자와 동료 2명이 후보'); ok('2 호출', do('call', '아래쪽') == ''); until(lambda: False, 1); c = web('/state'); ok('2 적재 위치 도착', phase('LOADING') and near(PICK)); say('싣는 사이 작업자만 위쪽 구역으로 감'); GO['worker'] += [(1.7, 4.2), (2.45, 4.7), (2.45, 5.1), (.8, 5.5)]; until(lambda: not GO['worker'], 20); rest(4); do('loaded')
    say(''); until(lambda: S['gt'][1] < 4.7, 90); say('동료가 다시 앞을 가로지름'); GO['mate'] += CROSS; ok('2 동료가 남은 아래쪽에 먼저 도착', phase('APPROACH') and near(STOPS['아래쪽']), [round(v, 2) for v in S['gt']]); z, here = aruco(); ok('2 이 구역에 호출자가 없음', not here and phase('TO_WORKER', 10)); say('웹캠으로 추적한 다음 구역으로'); ok('2 추적한 다음 구역에 도착', phase('APPROACH') and near(STOPS['위쪽']), [round(v, 2) for v in S['gt']]); z, here = aruco(); ok('2 호출자를 찾음', here and phase('HANDOVER', 10))
    say('작업자가 물건을 내림'); rest(5); say('작업자가 화면에서 "모두 내렸습니다"'); ok('2 버튼으로 내림 확인', do('receipt') == ''); ok('2 도킹하고 끝', phase('', 200) and web('/state').get('last') == '완료', web('/state').get('last')); say('끝'); rest(4); ok('사람과 닿지 않음 (중심끼리 0.40 m 이상)', S['near'] >= .4, f"가장 가까울 때 {S['near']:.2f} m, 사람이 기다려 준 시간 {S.get('yield', 0):.1f}초"); [ok(f'상자와 닿지 않음 ({k}, 로봇 반경 0.17 m)', S[k] > .17, f'로봇 중심에서 {S[k]:.2f} m') for k in BOX]; ok('가는 도중 15초 넘게 멈추지 않음', S['still'] < 15, f"가장 오래 멈춘 시간 {S['still']:.0f}초")
except AssertionError as e: ok(str(e), False)
finally:
    if BAD: say('실패: ' + BAD[0])
    print('상태', json.dumps(web('/state'), ensure_ascii=False), flush=True)
    if p and p.poll() is None: p.send_signal(signal.SIGINT); until(lambda: p.poll() is not None, 40)
    END.set(); v = '== 모두 통과' if not BAD else f'== 실패: {BAD}'; print(v); (OUT / '채점.txt').write_text('\n'.join([*LINES, v]) + '\n')
sys.exit(bool(BAD))

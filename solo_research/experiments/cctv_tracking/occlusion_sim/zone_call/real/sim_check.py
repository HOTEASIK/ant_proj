#!/usr/bin/env python3
"""live.py를 가제보에서 점검한다. sim_check.sh가 부른다. 화면의 버튼은 화면과 같은 주소로 누르고, 범퍼는 상자로 실제로 민다.
1 처음 위치 없이는 시작 안 함  2 제자리 내림 확인(범퍼), 로봇이 안 움직임  3 배송: 주행 중 구역 변경, 정지와 재개, 버튼, 도킹
4 배송: 범퍼, 보류, 도킹  5 끝내면 잠기고 멈춤
6 배송: 출발할 때 옆에 물체, 가짜 ArUco 인식에 넘김(없음 → 다음 구역 → 찾음), 가짜 모션 신호"""
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
import urllib.request

if os.environ.get('ROS_DOMAIN_ID') != '79': sys.exit('도메인 79가 아님. sim_check.sh로 실행')
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402
from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

HERE = os.path.dirname(os.path.realpath(__file__)); sys.path[:0] = [HERE, os.path.dirname(HERE)]
import places  # noqa: E402
from foot import Foot  # noqa: E402

MAP = os.path.expanduser('~/claude/arena_world/maps/mdf_arena/map.yaml'); F = tempfile.mkdtemp() + '/p.yaml'; KEY, PORT = 'simkey', 8099; BAD = []
rclpy.init(); n = rclpy.create_node('live_sim_check', namespace='robot4'); S = dict(gt=None, locked=None, pressed=False)
n.create_subscription(Odometry, 'sim_ground_truth_pose', lambda m: S.update(gt=(m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w))), qos_profile_sensor_data)
n.create_subscription(Bool, 'safety/locked', lambda m: S.update(locked=m.data), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)); first = n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
n.create_subscription(HazardDetectionVector, 'hazard_detection', lambda m: S.update(pressed=any(d.type == HazardDetection.BUMP for d in m.detections)), qos_profile_sensor_data)

ASKED = []; n.create_subscription(String, 'approach/request', lambda m: ASKED.append(json.loads(m.data)), 10); answer, motion = n.create_publisher(String, 'approach/result', 10), n.create_publisher(String, 'receipt/motion', 10)


def until(f, s):
    e = time.time() + s
    while not (v := f()) and time.time() < e: rclpy.spin_once(n, timeout_sec=.05)
    return v


def rest(s): until(lambda: False, s)
def ok(name, good, more=''): print('통과' if good else '실패', name, more, flush=True); good or BAD.append(name); return good


def web(path, body=None):
    try: return json.loads(urllib.request.urlopen(urllib.request.Request(f'http://127.0.0.1:{PORT}{path}?k={KEY}', None if body is None else json.dumps(body).encode()), timeout=3).read())
    except OSError: return {}


def do(what, arg=None): return web('/do', dict(what=what, arg=arg)).get('why')
def say(w): p.stdin.write(w + '\n'); p.stdin.flush(); rest(.4)
def phase(p, s=150): return until(lambda: web('/state').get('phase') == p, s)
def start(*a): p = subprocess.Popen(['/usr/bin/python3', '-u', HERE + '/live.py', *a, '--file', F, '--key', KEY, '--port', str(PORT)], stdin=subprocess.PIPE, stdout=open(F + '.log', 'a'), stderr=subprocess.STDOUT, text=True); p.stdin.write('yes\n'); p.stdin.flush(); return p


# 상자를 5 mm씩 다가가 앞 범퍼를 한 번 민다. 눌렸으면 True
def kick(foot):
    at, gap = S['gt'], .02; S['pressed'] = False
    while not S['pressed'] and gap > -.03: foot.near(at, gap); gap -= .005; until(lambda: S['pressed'], .06)
    hit = S['pressed']; rest(.2); foot.away(); until(lambda: not S['pressed'], 2); rest(.3); return bool(hit)


def near(q, m=.25): return math.dist(S['gt'][:2], q[:2]) < m


# 시뮬레이션 지도의 자리: 적재, 대기, 위쪽 구역, 아래쪽 구역. x, y (m), 방향 (도). 임시 파일에만 저장한다
PICK, HOME, UP, DOWN = (.75, 7.6, 180.), (2.4, 7.4, 90.), (1.6, 6.6, -90.), (1.6, 2.6, -90.)
for name, q in (('적재', PICK), ('대기', HOME)): places.save_place(F, MAP, name, q)
for name, q in (('위쪽', UP), ('아래쪽', DOWN)): places.save_zone(F, MAP, name, q)
p = None
try:
    assert until(lambda: S['gt'], 60), '실제 자세가 안 옴'; p = start('check', '--dock'); until(lambda: p.poll() is not None, 60); ok('1 처음 위치 없이는 준비 안 됨', p.returncode not in (0, None))
    m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.pose.pose.position.x, m.pose.pose.position.y = S['gt'][:2]; m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(S['gt'][2] / 2), math.cos(S['gt'][2] / 2); m.pose.covariance[0] = m.pose.covariance[7] = .02; m.pose.covariance[35] = .02
    good = False
    for _ in range(12):
        first.publish(m); rest(4); p = start('check', '--dock'); until(lambda: p.poll() is not None, 60)
        if p.returncode == 0: good = True; break
    if not ok('1 처음 위치를 넣으면 준비됨', good): raise SystemExit
    foot = Foot(); p = start('bench'); phase('HANDOVER', 40); at = S['gt']; rest(4)
    # 도크 위에서는 앞이 도크라 발을 댈 수 없으므로, 여기서는 버튼과 잠김만 본다
    ok('2 제자리: 잠긴 채로 버튼을 받음', S['locked'] and do('resume') == 'WRONG_PHASE' and do('receipt') == '' and until(lambda: p.poll() is not None, 20) == True and p.returncode == 0 and math.dist(at[:2], S['gt'][:2]) < .01)  # noqa: E712

    p = start('run', '--dock', '--speed', '100'); ok('3 시작', until(lambda: web('/state').get('can') == ['call'] and S['locked'] is False, 60)); say('1'); ok('3 터미널에 쳐서 호출', phase('TO_LOAD', 3))
    ok('3 적재 위치 도착', phase('LOADING') and near(PICK), S['gt']); say('실음'); phase('TO_WORKER', 10); rest(4); say(''); ok('3 엔터로 정지', until(lambda: S['locked'], 2)); rest(1.5); at = S['gt']; rest(3); ok('3 정지한 동안 안 움직임', math.dist(at[:2], S['gt'][:2]) < .02)
    say('2'); rest(2.5); say('재개'); ok('3 재개 뒤 바뀐 구역에 도착', phase('APPROACH') and near(DOWN), S['gt']); say('맞음'); ok('3 내림 확인 기다림', phase('HANDOVER', 20)); rest(3); say('내림'); ok('3 내림을 쳐서 출발', phase('TO_DOCK', 5)); ok('3 도킹하고 끝', phase('', 200) and web('/state').get('last') == '완료', web('/state').get('last'))

    ok('4 도크에서 다시 호출', do('call', '아래쪽') == ''); ok('4 적재 위치 도착', phase('LOADING') and near(PICK), S['gt']); do('loaded'); phase('TO_WORKER', 10); rest(4); do('moved', '위쪽'); ok('4 주행 중 바뀐 구역에 도착', phase('APPROACH') and near(UP), S['gt']); do('marker', 'ok'); phase('HANDOVER', 20); at = S['gt']; rest(3.5)
    k = [kick(foot), kick(foot)]; ok('4 상자로 범퍼 두 번 밀기', all(k) and until(lambda: web('/state').get('reason') == 'RECEIVED_BUMPER', 3), k); rest(1.5); ok('4 보류', do('hold') == ''); rest(7); ok('4 보류하면 안 떠남', web('/state').get('reason') == 'UNLOAD_HELD' and math.dist(at[:2], S['gt'][:2]) < .05, f"밀린 거리 {math.dist(at[:2], S['gt'][:2]):.3f} m")
    k = [kick(foot), kick(foot)]; ok('4 다시 두 번 밀면 출발', all(k) and phase('TO_DOCK', 12), k); ok('4 도킹하고 끝', phase('', 200) and web('/state').get('last') == '완료', web('/state').get('last'))
    ok('5 마지막 호출', do('call', '위쪽') == ''); until(lambda: math.dist(S['gt'][:2], (2.53, 8.53)) > 1.0, 90); p.send_signal(signal.SIGINT); until(lambda: S['locked'], 5); rest(2); at = S['gt']; until(lambda: p.poll() is not None, 40); ok('5 Ctrl+C로 잠기고 멈춤', S['locked'] and p.poll() is not None and math.dist(at[:2], S['gt'][:2]) < .02)

    # 왼쪽 뒤에 LiDAR에 보이는 가는 기둥을 두고 호출한다. 실물에서 출발하지 못했던 상황(0.34 m의 물체)과 같다
    p = start('run', '--aruco', '--speed', '100'); ok('6 --aruco로 시작', until(lambda: web('/state').get('can') == ['call'] and S['locked'] is False, 60)); at = S['gt']; post = Foot('post', (.04, .04, .6)); post.put((at[0] + .36 * math.cos(at[2] + 2.12), at[1] + .36 * math.sin(at[2] + 2.12))); rest(2); do('call', '위쪽')
    ok('6 물체가 있으면 출발하지 않고 어디인지 보여 줌', until(lambda: web('/state').get('note') == 'OBSTACLE', 10) and not rest(3) and math.dist(at[:2], S['gt'][:2]) < .02, web('/state').get('near')); say('출발'); ok('6 사람이 확인하면 출발', until(lambda: math.dist(at[:2], S['gt'][:2]) > .1 or abs(math.remainder(S['gt'][2] - at[2], math.tau)) > .2, 20)); rest(4); post.away()
    ok('6 적재 위치 도착', phase('LOADING') and near(PICK), S['gt']); do('loaded'); ok('6 도착하면 인식에 넘김', phase('APPROACH') and until(lambda: len(ASKED) == 1, 10) and ASKED[0]['zone'] == '위쪽', ASKED); ok('6 사람 버튼은 안 받음', do('marker', 'ok') == 'WRONG_PHASE')
    do('moved', '아래쪽'); rest(3); answer.publish(String(data=json.dumps(dict(id=ASKED[0]['id'], reason='NO_MARKER')))); ok('6 없다고 하면 다음 구역으로', phase('TO_WORKER', 5) and phase('APPROACH') and near(DOWN) and until(lambda: len(ASKED) == 2, 10), S['gt'])
    answer.publish(String(data=json.dumps(dict(id=ASKED[0]['id'], reason='ARRIVED')))); rest(1); ok('6 앞 구역의 늦은 답은 버림', web('/state').get('phase') == 'APPROACH'); answer.publish(String(data=json.dumps(dict(id=ASKED[1]['id'], reason='ARRIVED')))); ok('6 찾으면 내림 확인', phase('HANDOVER', 5)); rest(2.5)
    motion.publish(String(data=json.dumps(dict(marker_id=ASKED[1]['marker_id'], reason='RECEIVED')))); ok('6 모션이면 5초 뒤 출발', until(lambda: web('/state').get('reason') == 'RECEIVED_MOTION', 3) and phase('TO_DOCK', 8)); ok('6 대기 위치로 복귀', phase('', 200) and web('/state').get('last') == '완료' and near(HOME), S['gt'])
finally:
    if p and p.poll() is None: p.send_signal(signal.SIGINT); until(lambda: p.poll() is not None, 40)
    print('--- live.py가 한 말'); print(open(F + '.log').read()[-5000:] if os.path.exists(F + '.log') else '')
print('== 모두 통과' if not BAD else f'== 실패: {BAD}'); sys.exit(bool(BAD))

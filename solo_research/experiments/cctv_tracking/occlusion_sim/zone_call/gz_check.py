#!/usr/bin/env python3
"""시험 3: 가제보에서 호출 한 건을 끝까지 돌린다. 웹 화면 대신 더미 호출을 mission/call로 보내고, 실제 자세로 채점한다. gz_check.sh가 부른다.
사용: gz_check.py <구역 수> <결과.json> <호출 구역> <내림 확인 방법>
방법: bumper 상자로 앞 범퍼를 두 번 밂, button 화면 버튼, hold 두 번 밀고 '아직 내리는 중'을 누른 뒤 버튼, none 아무것도 안 함(짐을 되가져와야 함)"""
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String

from ant_interfaces.msg import ItemQuantity, MissionState, ZonePeople
from ant_interfaces.srv import CallRobot, ConfirmReceipt, ConfirmUnload, HoldDeparture, ResumeMission
from ant_solo.ros_util import LATCHED, pose3
from irobot_create_msgs.msg import DockStatus, HazardDetection, HazardDetectionVector
from call_data import dummy_db, find, zones
from foot import Foot

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '../../../nav2_plugins'))
import arena  # noqa: E402

N, OUT, CALLED, HOW = int(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4]
rclpy.init(); n = rclpy.create_node('gz_check', namespace='robot4', parameter_overrides=[Parameter('use_sim_time', value=True)]); S = dict(gt=None, locked=None, gap=9.0, state=None, report=None, arrive=None, people=0, track=[], states=[], pressed=False, stood=[], docked=None); W = arena.walls(); Z = {z.name: z for z in zones(dummy_db(N))}


def on_gt(m):
    S['gt'] = q = pose3(m.pose.pose); s = S['state']
    if s and s.phase not in ('', 'TO_LOAD', 'TO_DOCK'): S['gap'] = min(S['gap'], arena.gap(q, W, [(*arena.PARKED, .189)]))          # 도크 앞은 원래 벽에 가깝다
    if s and s.phase == 'HANDOVER': S['stood'].append(q)
    if s: S['track'].append((round(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 2), *(round(v, 3) for v in q), s.phase))


# 단계가 바뀔 때마다 적어 둔다. HANDOVER에 처음 들어간 자리가 도착한 자리다
def on_state(m):
    if m.phase: S['states'].append((m.phase, m.state, m.has_cargo, m.eta_s))
    if m.phase == 'HANDOVER' and S['arrive'] is None: S['arrive'] = S['gt']
    if S['state'] is None or (m.phase, m.state, m.reason) != (S['state'].phase, S['state'].state, S['state'].reason): print(f'  {m.phase or "-"} {m.state} {m.reason}', flush=True)
    S['state'] = m


n.create_subscription(Odometry, 'sim_ground_truth_pose', on_gt, qos_profile_sensor_data); n.create_subscription(Bool, 'safety/locked', lambda m: S.update(locked=m.data), LATCHED); n.create_subscription(MissionState, 'mission/state', on_state, LATCHED)
n.create_subscription(String, 'sim/mission_report', lambda m: S.update(report=json.loads(m.data)), LATCHED); n.create_subscription(ZonePeople, 'cctv/zone_people', lambda m: S.update(people=S['people'] + 1), 10)
n.create_subscription(HazardDetectionVector, 'hazard_detection', lambda m: S.update(pressed=any(d.type == HazardDetection.BUMP for d in m.detections)), qos_profile_sensor_data); n.create_subscription(DockStatus, 'dock_status', lambda m: S.update(docked=m.is_docked), qos_profile_sensor_data)
receipt, hold, unload = n.create_client(ConfirmReceipt, 'mission/confirm_receipt'), n.create_client(HoldDeparture, 'mission/hold_departure'), n.create_client(ConfirmUnload, 'mission/confirm_unload')
call, resume = n.create_client(CallRobot, 'mission/call'), n.create_client(ResumeMission, 'mission/resume')


# f가 참이 되거나 s초가 지날 때까지 ROS를 돌린다
def until(f, s):
    e = time.time() + s
    while not (v := f()) and time.time() < e: rclpy.spin_once(n, timeout_sec=.05)
    return v


# 서비스를 부르고 답을 기다린다. 없으면 None
def ask(client, q):
    if not client.wait_for_service(20): return None
    f = client.call_async(q); until(f.done, 10); return f.result() if f.done() else None


assert until(lambda: S['gt'], 60), '실제 자세가 안 옴'
if S['locked'] is not False: assert until(lambda: ask(resume, ResumeMission.Request(approved_by='OP:900')) and until(lambda: S['locked'] is False, 4), 90), '재개가 안 됨'
# [플로우차트 3쪽] "호출 번호"는 아직 고정 글자다. UUID로 바꿔야 한다
q = CallRobot.Request(request_id='dummy-0001', worker_id='101', items=[ItemQuantity(item_id='BOLT-M12', quantity=2)], zone_id=find(dummy_db(N)['zone_list'], name=CALLED)['_id'], requested_at=n.get_clock().now().to_msg())
r = until(lambda: (lambda a: a if a and a.accepted else print('  거절', a and a.reason, flush=True) or until(lambda: False, 2))(ask(call, q)), 60); assert r, '호출이 거절됨'


def phase(p, r=None): return S['state'] is not None and S['state'].phase == p and (r is None or S['state'].reason == r)
def rest(s): until(lambda: False, s)


def push(foot):
    """발을 5 mm씩 다가가 범퍼가 눌리면 0.2초 뒤에 뗀다. 눌렸으면 True"""
    at, gap = S['gt'], .02; S['pressed'] = False
    while not S['pressed'] and gap > -.03: foot.near(at, gap); gap -= .005; until(lambda: S['pressed'], .06)
    hit = S['pressed']; rest(.2); foot.away(); return bool(hit and until(lambda: not S['pressed'], 2))


# 작업자와 적재 담당을 대신한다
W_ID, MID = '101', r.mission_id; foot = Foot() if HOW in ('bumper', 'hold') else None; pushes = []; ANS = {}
# [플로우차트 4쪽]의 네 가지 길 중 HOW로 고른 하나를 한다
if until(lambda: phase('HANDOVER'), 300):
    rest(4)
    if foot:
        for i in range(2): pushes.append(push(foot)); rest(.3)
        print('  범퍼 밀기', pushes, flush=True); until(lambda: phase('HANDOVER', 'RECEIVED_BUMPER'), 2)
    if HOW == 'hold': rest(2); ANS['hold'] = ask(hold, HoldDeparture.Request(mission_id=MID, requester_id=W_ID)).accepted; until(lambda: False, 7); ANS['still_here'] = phase('HANDOVER', 'UNLOAD_HELD')
    if HOW == 'button': ANS['other'] = ask(receipt, ConfirmReceipt.Request(mission_id=MID, requester_id='102')).reason      # 다른 작업자는 거절
    if HOW in ('button', 'hold'): ANS['receipt'] = ask(receipt, ConfirmReceipt.Request(mission_id=MID, requester_id=W_ID)).accepted
    if HOW == 'none' and until(lambda: phase('UNLOADING') or S['report'], 400): rest(3); ANS['waits'] = phase('UNLOADING', 'ARRIVED'); ANS['unload'] = ask(unload, ConfirmUnload.Request(mission_id=MID, operator_id='201')).accepted
until(lambda: S['report'], 400); rest(1); rep = S['report'] or {}; d = rep.get('delivery', {}); stop = Z.get(rep.get('dest')); err = math.dist(S['arrive'][:2], stop.stop[:2]) if S['arrive'] and stop else None
# 채점: 지나온 단계, 이유 값, 짐 표시, 밀려난 거리, 정차 오차, 벽과의 거리
told = {(p, s) for p, s, *_ in S['states']}; state_ok = {('TO_LOAD', 'DRIVING'), ('LOADING', 'WAITING'), ('TO_WORKER', 'DRIVING'), ('HANDOVER', 'WAITING'), ('TO_DOCK', 'DRIVING')} <= told and all(c for p, _, c, _ in S['states'] if p == 'HANDOVER') and not any(c for p, _, c, _ in S['states'] if p == 'TO_DOCK')
moved = max((math.dist(q[:2], S['stood'][0][:2]) for q in S['stood']), default=0.)
out = dict(state_ok=state_ok, eta=[round(e, 1) for p, *_, e in S['states'] if p == 'HANDOVER' and e >= 0][:3], zones=N, how=HOW, pushes=pushes, answers=ANS, docked=S['docked'], moved_m=round(moved, 3), received=[k[2] for k in rep.get('log', []) if k[0] == 'HANDOVER'], called=CALLED, status=d.get('status'), fail=d.get('fail_reason'), dest=rep.get('dest'), caller_at=rep.get('caller_at'), visited=rep.get('visited'), canceled=sum(k[1] == 'cancel' for k in rep.get('nav', [])), error_m=err and round(err, 3), gap_m=round(S['gap'], 3), zone_people=S['people'], nav=rep.get('nav'), log=rep.get('log'), track=S['track'][::4])
WANT = dict(bumper=['UNLOAD_PENDING', 'RECEIVED_BUMPER'], button=['UNLOAD_PENDING', 'RECEIVED'], hold=['UNLOAD_PENDING', 'RECEIVED_BUMPER', 'UNLOAD_HELD', 'RECEIVED'], none=['UNLOAD_PENDING', 'NO_RECEIPT'])[HOW]
out['ok'] = bool(d.get('status') == ('실패' if HOW == 'none' else '완료') and out['received'] == WANT and all(pushes) and all(ANS.values()) and out['docked'] and state_ok and moved <= .05 and out['dest'] == out['caller_at'] and err is not None and err <= .15 and S['gap'] > 0)
json.dump(out, open(OUT, 'w'), ensure_ascii=False); print('통과' if out['ok'] else '실패', {k: v for k, v in out.items() if k not in ('nav', 'log', 'track')}, flush=True); sys.exit(not out['ok'])

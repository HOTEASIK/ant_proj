"""단독 주행 전체를 시뮬레이션에서 확인한다. sim.sh가 '준비됨'을 낸 뒤: ./sim.sh env /usr/bin/python3 check.py
순서: 잠긴 채 거절 → 재개 → 도크에서 나오기 → 빈 길 → 상자 우회 → 달리는 중 정지 → 재개 뒤 계속 → 도킹"""
import math, os, sys, time
import numpy as np, rclpy
from geometry_msgs.msg import PoseStamped
from irobot_create_msgs.action import Dock, Undock
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from ant_interfaces.action import Drive
from ant_interfaces.msg import FleetProgress
from ant_interfaces.srv import ResumeMission
from ant_solo.ros_util import LATCHED, pose3, to_pose
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '../../../solo_research/experiments/nav2_plugins')); import arena
from gz.transport13 import Node as Gz
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
rclpy.init(); n = rclpy.create_node('check', namespace='robot4', parameter_overrides=[Parameter('use_sim_time', value=True)]); S = dict(gt=None, map='', locked=None, gap=9., states=[], bat=None, box=None, ev=[]); W = arena.walls(); bad = []


def on_gt(m):
    S['gt'] = q = pose3(m.pose.pose); r = W if S['box'] is None else np.vstack([W, (*S['box'], .2, .2)]); S['gap'] = min(S['gap'], arena.gap(q, r, [(*arena.PARKED, .189)]))


n.create_subscription(Odometry, 'sim_ground_truth_pose', on_gt, Q); n.create_subscription(String, 'map/status', lambda m: S.update(map=m.data), LATCHED); n.create_subscription(Bool, 'safety/locked', lambda m: S.update(locked=m.data), LATCHED)
n.create_subscription(FleetProgress, 'fleet/progress', lambda m: S['states'].append(m.drive_state) if not S['states'] or S['states'][-1] != m.drive_state else None, 10); n.create_subscription(String, 'safety/event', lambda m: S['ev'].append(m.data), 10)
n.create_subscription(BatteryState, 'battery_state', lambda m: S.update(bat=m.percentage), Q)
A = {k: ActionClient(n, t, k) for k, t in (('drive', Drive), ('solo/dock', Dock), ('solo/undock', Undock))}; stop = n.create_client(Trigger, 'safety/stop'); res = n.create_client(ResumeMission, 'mission/resume')


def until(f, s):
    e = time.time() + s
    while not (v := f()) and time.time() < e: rclpy.spin_once(n, timeout_sec=.05)
    return bool(v)                                       # f를 한 번 더 부르지 않는다 (재개 승인이 두 번 가면 안 됨)


def check(name, ok, info=''): print('통과' if ok else '실패', name, info, flush=True); bad.extend([] if ok else [name])


def act(name, goal, limit=100, during=None):
    S.update(gap=9., states=[], ev=[]); assert A[name].wait_for_server(20), name; f = A[name].send_goal_async(goal); until(f.done, 5); r = f.result().get_result_async()
    if during: during()
    until(r.done, limit); return r.result().result if r.done() else None


def go(q, **k): return act('drive', Drive.Goal(goal=PoseStamped(pose=to_pose(to_map(q)))), **k)
def resume(): f = res.call_async(ResumeMission.Request(approved_by='OP:900')); until(f.done, 5); return until(lambda: S['locked'] is False, 5)
def err(q): return round(math.dist(S['gt'][:2], q[:2]), 3)


def halt():
    until(lambda: '주행 중' in S['states'], 20); until(lambda: False, 6); stop.call_async(Trigger.Request()); until(lambda: S['locked'], 3); until(lambda: False, .8); a = S['gt']; until(lambda: False, 1.5); S['moved'] = math.dist(a[:2], S['gt'][:2])


# 지도 좌표가 시뮬레이션 월드와 다를 때: FRAME="x,y,도" (월드 → 지도). 판정은 늘 월드의 실제 자세로 한다
fx, fy, fa = map(float, os.environ.get('FRAME', '0,0,0').split(',')); fa = math.radians(fa); to_map = lambda q: (fx + q[0] * math.cos(fa) - q[1] * math.sin(fa), fy + q[0] * math.sin(fa) + q[1] * math.cos(fa), q[2] + fa)
P1, P2 = arena.P1, arena.P2; t0 = time.time()
check('지도와 위치 준비', until(lambda: S['map'] == 'READY' and S['gt'] and S['bat'] is not None, 60), (S['map'], S['bat'])); until(lambda: False, 2); check('켜면 잠겨 있음', S['locked'] is True)
r = go(P1, limit=10); check('잠긴 채 출발 거절', r and not r.success and r.reason == 'STOP_CMD', r and r.reason)
check('재개 승인으로 풀림', until(resume, 15), S['ev'])
r = act('solo/undock', Undock.Goal(), 40); check('도크에서 나옴', r and not r.is_docked)
r = go(P1); check('빈 길 도착', r and r.success and err(P1) < .15 and S['gap'] > 0, f"{r and r.reason} 실제 오차 {err(P1)} m, 최소 거리 {S['gap']:.2f} m {S['states']}")
S['box'] = (1.5, 2.9); f = EntityFactory(sdf='<sdf version="1.9"><model name="box"><static>true</static><link name="l"><collision name="c"><geometry><box><size>0.4 0.4 0.5</size></box></geometry></collision><visual name="v"><geometry><box><size>0.4 0.4 0.5</size></box></geometry></visual></link></model></sdf>'); f.pose.position.x, f.pose.position.y, f.pose.position.z = 1.5, 2.9, .25; print('상자', Gz().request('/world/mdf_arena/create', f, EntityFactory, Boolean, 3000))
r = go(P2); check('상자를 돌아 도착', r and r.success and err(P2) < .15 and S['gap'] > 0 and S['states'].count('경로 요청') >= 2, f"{r and r.reason} 실제 오차 {err(P2)} m, 최소 거리 {S['gap']:.2f} m {S['states']}")
r = go(P1, during=halt); check('달리는 중 정지', r and r.reason in ('STOP_CMD', 'CANCELED') and S['locked'] and S['moved'] < .02, f"{r and r.reason} 정지 0.8초 뒤 움직인 거리 {S['moved']:.3f} m")
check('다시 재개', until(resume, 15), S['ev']); r = go((2.4, 7.4, 1.57)); check('재개 뒤 도착', r and r.success, r and r.reason)
r = act('solo/dock', Dock.Goal(), 70); check('도킹', r and r.is_docked)
print(f'{time.time() - t0:.0f}초, 실패: {bad or "없음"}'); sys.exit(bool(bad))

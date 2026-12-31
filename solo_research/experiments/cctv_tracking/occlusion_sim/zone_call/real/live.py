#!/usr/bin/env python3
"""실물 배송 시험. 지도, MPPI, 정지 잠금은 mppi_tuning/real의 것을 그대로 쓴다. 순서는 실물_시험.md를 따를 것.

  live.py check      준비가 됐는지만 본다. 로봇이 움직이지 않는다
  live.py bench      제자리에서 내림 확인(범퍼, 버튼)만 해 본다. 정지 잠금을 풀지 않는다
  live.py run        ★ 로봇이 움직인다. yes를 입력하면 터미널이나 화면에서 호출할 때마다 배송한다. 끝내기: Ctrl+C
      --speed 50     최고 속도 % (50이면 0.15 m/s)
      --dock         돌아와서 충전독에 넣는다. 도크 위에서 시작할 수도 있다. 없으면 '대기' 위치에 선다
      --webcam       화면에서 구역을 고르는 대신 웹캠 추적을 쓴다 (webcam.py lens와 floor를 마친 뒤)
      --aruco        도착하면 ArUco 인식(담당 b)에 넘기고 그 결과로 정한다. 약속은 approach.py. 없으면 사람이 화면에서 답한다
      --phone        같은 네트워크의 휴대폰에서도 화면을 연다. 없으면 이 PC에서만 열린다
화면의 정지는 비상 정지가 아니다. 바로 멈출 수 있게 로봇 옆에 한 사람이 서 있어야 한다.
이 프로그램은 cmd_vel과 사용자 지정 메시지를 보내지 않는다."""
import argparse
import importlib.util
import json
import math
import os
import secrets
import signal
import socket
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from irobot_create_msgs.action import Dock, Undock
from irobot_create_msgs.msg import AudioNote, AudioNoteVector, DockStatus, HazardDetection, HazardDetectionVector
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import places  # noqa: E402
from ant_solo.obstacle import not_wall  # noqa: E402
from ant_solo.params import Params  # noqa: E402
from ant_solo.ros_util import LATCHED, to_grid, to_pose, yaw_of  # noqa: E402
from approach import Approach  # noqa: E402
from corners import Corners  # noqa: E402
from desk import Desk, ManualPeople, menu, serve, typed  # noqa: E402

spec = importlib.util.spec_from_file_location('mppi_drive', HERE.parents[3] / 'mppi_tuning/real/drive.py'); mppi = importlib.util.module_from_spec(spec); spec.loader.exec_module(mppi)

mppi.TOPICS = [*mppi.TOPICS, 'approach/request', 'approach/result', 'receipt/motion']          # 인식과 주고받은 것도 rosbag에 남긴다
FRONT = ('bump_front_left', 'bump_front_center', 'bump_front_right')
REFLEX = 'reflexes.REFLEX_BUMP'
STALE_S, READY_S, CANCEL_S, BEEP_S, SELF_M = 3.0, 20.0, 8.0, 3.0, 0.20      # 위치가 끊긴 것으로 보는 시간, 출발 준비를 기다리는 시간, 취소의 답을 기다리는 시간, 알림음 간격, 로봇 자신의 반경 [제안]
ARRIVE_M, RESEND = 0.6, 3                       # Nav2가 성공이라고 해도 목표에서 이보다 멀면 도착이 아니다. 같은 목표를 다시 보내는 횟수 [제안]
PASS_M = 0.25                                   # 사람이 확인해도 이보다 가까운 물체가 있으면 출발하지 않는다. 로봇 반경 0.17~0.19 m에 여유를 더함 [제안]
SIDES = ('앞', '왼쪽 앞', '왼쪽', '왼쪽 뒤', '뒤', '오른쪽 뒤', '오른쪽', '오른쪽 앞')


class Live(mppi.Driver):
    """mppi_tuning/real/drive.py의 연결 검사, 잠금 풀기, 멈추기를 그대로 쓰고 임무에 필요한 것을 더한다. 임무 쪽에서는 nav로 쓴다."""

    def __init__(self, robot):
        super().__init__(robot); self.p, self.note, self.out, self.kind, self.sent, self.turn, self.want_cancel, self.log = Params(), '', None, None, False, 0, None, []
        self.scan = self.grid = self.map = self.docked = self.odom = None; self.scan_at = self.hazard_at = -1e9; self.last, self.stamp, self.fresh_at, self.reflex_was, self.reflex_now = None, None, -1e9, None, None; self.reflex_off = False; self.on_bump = lambda t, pressed: None
        self.create_subscription(LaserScan, 'scan', self._scan, qos_profile_sensor_data); self.create_subscription(OccupancyGrid, 'map', self._map, LATCHED); self.create_subscription(DockStatus, 'dock_status', lambda m: setattr(self, 'docked', m.is_docked), qos_profile_sensor_data)
        self.create_subscription(HazardDetectionVector, 'hazard_detection', self._hazard, qos_profile_sensor_data); self.create_subscription(Odometry, 'odom', lambda m: setattr(self, 'odom', (m.pose.pose.position.x, m.pose.pose.position.y)), qos_profile_sensor_data)
        self.audio = self.create_publisher(AudioNoteVector, 'cmd_audio', 10); self.stopper = self.create_client(Trigger, 'safety/stop'); self.reflex_set = self.create_client(SetParameters, 'motion_control/set_parameters')
        self.looked = self.found = None; self.found_at = -1e9; self.near, self.near_m, self.passed = '', math.inf, False; self.asker = self.create_publisher(String, 'approach/request', 10); self.on_result = self.on_motion = lambda m: None
        self.create_subscription(String, 'approach/result', lambda m: self.on_result(self._json(m)), 10); self.create_subscription(String, 'receipt/motion', lambda m: self.on_motion(self._json(m)), 10)
        self.docks = {'dock': (ActionClient(self, Dock, 'dock'), Dock), 'undock': (ActionClient(self, Undock, 'undock'), Undock)}

    # ---- ArUco 인식, 모션 인식과 주고받기. 라즈베리 파이와 이어진 통신이라 표준 형식(String에 JSON)만 쓴다 ----
    def ask(self, d): self.asker.publish(String(data=json.dumps(d, ensure_ascii=False)))

    @staticmethod
    def _json(m):
        try: d = json.loads(m.data)
        except ValueError: return {}
        return d if isinstance(d, dict) else {}

    # ---- 받는 값 ----
    def _scan(self, m): self.scan, self.scan_at = m, time.monotonic()
    def _map(self, m): self.cells = np.array(m.data).reshape(m.info.height, m.info.width); self.map, self.grid = m.info, to_grid(m)

    # [플로우차트 4쪽] "앞 범퍼 3곳의 눌림 값을 읽는다"
    def _hazard(self, m):
        self.hazard_at = time.monotonic(); self.on_bump(self.hazard_at, any(d.type == HazardDetection.BUMP and d.header.frame_id in FRONT for d in m.detections))

    # ---- mission.py가 쓰는 주행 ----
    def now(self): return time.monotonic()

    def pose(self):
        """지도 위 로봇 위치. tf가 새로 왔을 때만 '지금 값'으로 친다. 로봇과 PC의 시계가 달라도 되게 받은 때로 센다."""
        try: t = self.tf.lookup_transform('map', 'base_link', Time())
        except Exception: return self.last                                       # tf는 준비 전 여러 종류의 오류를 낸다
        s = (t.header.stamp.sec, t.header.stamp.nanosec)
        if s != self.stamp: self.stamp, self.fresh_at = s, time.monotonic()
        self.last = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)); return self.last

    # 위치가 3초 안에 새로 왔는지
    def fresh(self): return self.pose() is not None and time.monotonic() - self.fresh_at < STALE_S
    def result(self): return self.out

    # [플로우차트 1쪽] "AMR을 보낸다", [플로우차트 4쪽] "출발할 때 반사 동작을 다시 켬". 여기서는 적어만 두고, 둘레를 본 뒤 tick()이 보낸다
    def start(self, kind, goal=None):
        self.passed = False; self.again = 0; self.turn += 1; self.out, self.kind, self.target, self.sent, self.want_cancel, self.goal, self.began, self.beeped = None, kind, goal, False, None, None, time.monotonic(), -1e9; self.log.append((round(time.monotonic(), 1), kind, goal))
        if kind == 'undock' and self.docked is not True: self._end(self.docked is False, 'ARRIVED' if self.docked is False else 'DOCK_FAILED')       # 이미 내려와 있음 / 도크 상태를 모름
        elif self.reflex_now is False: self.reflex(True)

    # [플로우차트 1쪽] "주행을 취소하고". 끝난 것은 result()로 알린다
    def cancel(self):
        self.log.append((round(time.monotonic(), 1), 'cancel', None)); self.want_cancel = time.monotonic()
        if not self.sent: self._end(False, 'CANCELED')
        elif self.goal: self.goal.cancel_goal_async()

    def redirect(self, goal):
        """달리는 중에 목표만 바꾼다. Nav2가 앞의 목표를 새 목표로 갈아 끼우므로 멈추지 않는다. 아직 보내지 않았거나 취소하는 중이면 False.
        달리던 주행을 이어 가는 것이라 출발 전 둘레 검사(around)는 다시 하지 않는다. 충돌 감시와 정지 잠금은 그대로 작동한다"""
        if self.kind != 'drive' or self.out is not None or not self.goal or self.want_cancel or self.locked is not False: return False
        self.log.append((round(time.monotonic(), 1), 'redirect', goal))
        self.turn += 1                                                          # 앞 목표의 늦은 답(중단됨)을 무시하게 한다
        self.goal, self.target = None, goal
        self.again = 0
        self._send()
        return True

    # 주행 하나를 끝낸다. turn을 올려, 늦게 온 옛 답을 무시하게 한다
    def _end(self, ok, why):
        if self.out is None: self.out, self.note = (bool(ok), why), ''; self.turn += 1; self.log.append((round(time.monotonic(), 1), 'end', why))

    def around(self):
        """출발 전, 멈춘 채로 둘레를 본다. 지도에 있는 벽은 뺀다. 비었으면 ''. 막는 물체의 방향과 거리는 near에 적는다"""
        self.near, self.near_m = '', math.inf
        if not self.fresh(): return 'LOST'
        if self.grid is None or self.scan is None or time.monotonic() - self.scan_at > self.p.scan_timeout_s: return 'SENSOR_LOST'
        m = self.scan; r = np.array(m.ranges, float); a = m.angle_min + np.arange(len(r)) * m.angle_increment; ok = np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max)
        try: t = self.tf.lookup_transform('base_link', m.header.frame_id, Time()).transform
        except Exception: return 'SENSOR_LOST'
        if ok.sum() < 30: return 'SENSOR_LOST'
        y = yaw_of(t.rotation); q = np.c_[r[ok] * np.cos(a[ok] + y) + t.translation.x, r[ok] * np.sin(a[ok] + y) + t.translation.y]; d = np.hypot(*q.T); q = q[(d > SELF_M) & (d < self.p.depart_clear_scan_m)]
        if not len(q): return ''
        x, y, w = self.pose(); c, s = math.cos(w), math.sin(w); k = not_wall(q @ np.array([(c, s), (-s, c)]) + (x, y), self.grid, self.p)
        if len(k) < 3: return ''
        d = np.hypot(*(k - (x, y)).T); i = d.argmin(); self.near_m = float(d[i]); self.near = f'{SIDES[round((math.atan2(k[i][1] - y, k[i][0] - x) - w) / (math.pi / 4)) % 8]} {d[i]:.2f} m'; return 'OBSTACLE'

    def look(self):
        """(지도에 없는 점들, 로봇 위치). 정차할 자리에 물체가 있는지 달리면서 본다. 지금 잴 수 없으면 None. corners.py가 쓴다.
        around()와 다른 점: around()는 멈춘 채 둘레 0.5 m만 보고, 이것은 달리는 중에 LiDAR가 닿는 곳을 모두 본다"""
        m = self.scan
        me = self.pose()
        # 지도, 위치, LiDAR 가운데 하나라도 없거나 오래됐으면 "모름". 없는 것을 비었다고 하지 않는다
        if m is None or self.grid is None or not self.fresh() or time.monotonic() - self.scan_at > self.p.scan_timeout_s: return None
        k = (m.header.stamp.sec, m.header.stamp.nanosec)
        if k == self.looked: return self.found                                 # 같은 스캔이면 앞의 계산을 그대로 쓴다. 한 주기에 여러 번 불린다
        try: t = self.tf.lookup_transform('map', m.header.frame_id, Time.from_msg(m.header.stamp)).transform      # 스캔을 잰 때의 자세. 돌면서 재도 벽이 어긋나지 않는다
        except Exception: return self.found if time.monotonic() - self.found_at < .5 else None        # 그때의 자세가 아직 안 왔으면 0.5초까지는 앞의 결과를 쓴다
        # 거리와 각도를 지도 위의 점으로 바꾸고, 지도에 있는 벽 가까이의 점은 뺀다. 로봇 자신(SELF_M)도 뺀다
        r = np.array(m.ranges, float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment + yaw_of(t.rotation)
        ok = np.isfinite(r) & (r >= max(m.range_min, SELF_M)) & (r <= m.range_max)
        q = np.c_[r * np.cos(a) + t.translation.x, r * np.sin(a) + t.translation.y][ok]
        self.looked, self.found_at, self.found = k, time.monotonic(), (not_wall(q, self.grid, self.p), me)
        return self.found

    def go_anyway(self):
        """둘레의 물체를 사람이 눈으로 확인했다. 이번 출발 한 번만, PASS_M보다 멀 때만 지나간다. 달리는 동안의 충돌 감시는 그대로다."""
        if self.note != 'OBSTACLE': return 'WRONG_PHASE'
        if self.near_m < PASS_M: return 'TOO_CLOSE'
        self.passed = True; return ''

    def tick(self):
        """주기마다 부른다. 출발을 기다리는 목표를 보내고, 달리는 동안 멈출 까닭이 생겼는지 본다."""
        now = time.monotonic(); self.pose()
        if self.kind is None or self.out is not None: return
        if self.locked is not False:
            if self.goal: self.goal.cancel_goal_async()
            return self._end(False, 'STOP_CMD')
        if self.sent:
            if self.want_cancel and now - self.want_cancel > CANCEL_S: self.stop(); self._end(False, 'STOP_CMD')       # 취소의 답이 없으면 잠근다
            elif self.kind == 'drive' and now - self.fresh_at > STALE_S: self.stop(); self._end(False, 'LOST')
            return
        why = self.around() if self.kind == 'drive' else ''
        if why == 'OBSTACLE' and self.passed and self.near_m >= PASS_M: self.log.append((round(now, 1), 'passed', self.near)); why = ''
        self.note = why
        if why == 'OBSTACLE':
            if now - self.beeped > BEEP_S: self.beeped = now; self.beep()
        elif why:
            if now - self.began > READY_S: self.stop(); self._end(False, 'LOST')
        else: self._send()

    # [플로우차트 1쪽] "AMR을 보낸다"의 실물용. ant_solo의 drive 액션이 아니라 Nav2의 navigate_to_pose를 쓴다. 그래서 막힘은 BLOCKED 하나이고 ISOLATED는 나오지 않는다
    def _send(self):
        turn = self.turn
        if self.kind == 'drive': client, g = self.navigate, NavigateToPose.Goal(pose=PoseStamped(pose=to_pose(self.target))); g.pose.header.frame_id = 'map'
        else: client, kind = self.docks[self.kind]; g = kind.Goal()
        if not client.server_is_ready(): return self._end(False, 'BLOCKED' if self.kind == 'drive' else 'DOCK_FAILED')
        self.sent = True

        def accepted(f):
            h = f.result()
            if turn != self.turn: h.accepted and h.cancel_goal_async(); return                        # 답을 기다리는 사이 이미 끝난 일
            if not h.accepted: return self._end(False, 'BLOCKED' if self.kind == 'drive' else 'DOCK_FAILED')
            self.goal = h; h.get_result_async().add_done_callback(done)
            if self.want_cancel: h.cancel_goal_async()

        def done(f):
            if turn != self.turn: return
            r = f.result(); self.goal = None
            if r.status == GoalStatus.STATUS_CANCELED: self._end(False, 'CANCELED')
            elif self.kind == 'drive' and r.status == GoalStatus.STATUS_SUCCEEDED and math.dist(self.pose()[:2], self.target[:2]) > ARRIVE_M:
                # 목표를 바꾸는 순간 앞의 목표에 닿으면, Nav2가 앞의 성공을 새 목표의 답으로 돌려주기도 한다 (2026-12-31 시뮬레이션에서 도크로 잘못 알고 도킹을 시작함)
                self.again += 1                                                 # 같은 목표를 다시 보낸 횟수
                self.log.append((round(time.monotonic(), 1), 'not_there', self.target))
                if self.again > RESEND or self.want_cancel or self.locked is not False: self._end(False, 'BLOCKED')
                else: self.turn += 1; self._send()
            elif self.kind == 'drive': self._end(r.status == GoalStatus.STATUS_SUCCEEDED, 'ARRIVED' if r.status == GoalStatus.STATUS_SUCCEEDED else 'BLOCKED')
            else: ok = r.result.is_docked == (self.kind == 'dock'); self._end(ok, 'ARRIVED' if ok else 'DOCK_FAILED')
        client.send_goal_async(g).add_done_callback(accepted)

    def stop(self):
        """정지 잠금을 건다. 답을 기다리지 않는다."""
        self.stopper.call_async(Trigger.Request())

    def beep(self): self.audio.publish(AudioNoteVector(notes=[AudioNote(frequency=k, max_runtime=Duration(nanosec=200_000_000)) for k in (660, 880)]))

    # ---- 범퍼 반사 동작 ----
    def _reflex_msg(self, on): return SetParameters.Request(parameters=[ParameterMsg(name=REFLEX, value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=on))])

    def reflex(self, on):
        """물건을 내리는 사람 앞에서는 끄고, 다음 출발 때 다시 켠다."""
        self.reflex_now = None; self.reflex_off |= not on
        if not self.reflex_set.service_is_ready(): self.note = '범퍼 반사 동작을 바꾸지 못함: 로봇이 물러날 수 있음'; return

        def done(f):
            ok = f.result() is not None and all(r.successful for r in f.result().results); self.reflex_now = on if ok else None; self.note = '' if ok else '범퍼 반사 동작을 바꾸지 못함: 로봇이 물러날 수 있음'
            print(f"범퍼 반사 동작 {'켬' if on else '끔'}: {'됨' if ok else '안 됨. 범퍼를 밀면 로봇이 스스로 물러날 수 있음'}", flush=True)
        self.reflex_set.call_async(self._reflex_msg(on)).add_done_callback(done)

    def read_reflex(self):
        a = self.call(GetParameters, 'motion_control/get_parameters', GetParameters.Request(names=[REFLEX])); return a.values[0].bool_value if a and a.values and a.values[0].type == ParameterType.PARAMETER_BOOL else None

    def restore_reflex(self):
        if not self.reflex_off or self.reflex_was is None or self.read_reflex() == self.reflex_was: return
        a = self.call(SetParameters, 'motion_control/set_parameters', self._reflex_msg(self.reflex_was)); print('범퍼 반사 동작을 처음 값으로 되돌림' if a and a.results[0].successful else '★ 범퍼 반사 동작을 되돌리지 못함. 로봇을 다시 켜면 처음 값이 된다')


# 로봇을 움직이지 않고 준비를 확인한다. 배터리는 보지 않는다 (배터리 확인은 ant_solo의 drive에만 있음)
def ready(n, d, a):
    """준비 상태. (문제, 알림)"""
    end = time.monotonic() + 10
    while time.monotonic() < end and (n.grid is None or n.locked is None or n.docked is None or n.hazard_at < 0): time.sleep(.1)
    n.reflex_was = n.read_reflex(); bad = places.check(d, a.webcam); tell = []
    if a.what != 'bench': more = places.on_newest(d); bad += more[0]; tell += more[1]
    if n.locked is None: bad.append('정지 잠금(safety/locked)이 안 보임')
    if n.hazard_at < 0: (bad if a.what == 'bench' else tell).append('hazard_detection이 안 옴. 범퍼로는 확인할 수 없음 (버튼은 됨)')
    if n.reflex_was is None: tell.append('범퍼 반사 동작의 값을 읽지 못함. 끌 수 없으면 범퍼를 밀 때 로봇이 물러날 수 있음')
    if a.what == 'bench': return bad, tell
    if n.docked is None: bad.append('dock_status가 안 옴')
    if n.map is None: bad.append('지도가 안 옴. Nav2를 먼저 켤 것')
    elif not bad:
        import yaml
        from cv2 import imread
        y = yaml.safe_load(Path(d['map']).read_text()); h, w = imread(str(Path(d['map']).parent / y['image']), -1).shape[:2]; o = n.map.origin.position
        im = imread(str(Path(d['map']).parent / y['image']), -1); wall = (im / 255. if y.get('negate') else 1 - im / 255.) > y['occupied_thresh']
        if (w, h) == (n.map.width, n.map.height) and (wall[::-1] != (n.cells == 100)).mean() > .001: bad.append(f"켜진 지도의 벽이 위치를 잰 지도와 다름 ({d['map']}). Nav2를 이 지도로 다시 켤 것")
        if (w, h) != (n.map.width, n.map.height) or max(abs(o.x - y['origin'][0]), abs(o.y - y['origin'][1]), abs(n.map.resolution - y['resolution'])) > 1e-3: bad.append(f"켜진 지도와 위치를 잰 지도가 다름 ({d['map']})")
    if n.docked and not a.dock: bad.append('도크 위에 있음. 언독한 뒤 처음 위치를 넣거나 --dock을 쓸 것')
    if n.docked is False:
        for _ in range(50):
            if n.fresh() and not n.around().startswith(('LOST', 'SENSOR')): break
            time.sleep(.1)
        w = n.around(); bad += ['로봇 위치를 모름. RViz의 2D Pose Estimate로 처음 위치를 넣을 것'] if w == 'LOST' else ['LiDAR가 안 옴'] if w == 'SENSOR_LOST' else []; tell += [f'둘레 0.5 m 안에 지도에 없는 물체가 있음: {n.near}. 치우거나, 출발할 때 눈으로 확인하고 "출발"을 칠 것'] if w == 'OBSTACLE' else []
    elif n.docked: tell.append('도크 위라 LiDAR가 꺼져 있어 위치를 확인할 수 없음. 처음 위치를 넣어 두었어야 함. 내려온 뒤 20초 안에 위치가 안 나오면 멈춤')
    if not n.navigate.wait_for_server(timeout_sec=5): bad.append('navigate_to_pose가 준비되지 않음')
    if a.aruco and not n.count_subscribers(n.asker.topic_name): bad.append(f'{n.asker.topic_name}을 받는 ArUco 인식 프로그램이 없음. 먼저 켜거나 --aruco를 뺄 것')
    if a.dock and not all(c.wait_for_server(timeout_sec=5) for c, _ in n.docks.values()): bad.append('dock/undock 액션이 없음')
    return bad, tell


def address():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try: s.connect(('192.0.2.1', 9)); return s.getsockname()[0]             # 보내지 않고 내 주소만 알아본다
    except OSError: return '127.0.0.1'
    finally: s.close()


# 0.05초마다: 재개 → 주행 확인(tick) → 임무 한 걸음(step) → 바뀐 상태 출력
def loop(n, desk, a):
    """Ctrl+C까지 돈다."""
    start = shown = None; far = 0.

    def read():
        rest = b''
        while b := os.read(0, 4096):                                       # sys.stdin으로 읽으면 끝낼 때 파이썬이 걸릴 수 있다
            *lines, rest = (rest + b).split(b'\n')
            for line in (v.decode(errors='replace') for v in lines): why = typed(desk, line); print('   → ' + (why or ('정지를 보냄' if line.strip() in ('', '정지') else '받음')), flush=True)
    if a.what == 'run': threading.Thread(target=read, daemon=True).start()
    while True:
        if desk.want_resume and a.what == 'run':
            desk.want_resume = False
            try: n.unlock(a.speed); desk.message = ''
            except SystemExit as e: desk.message = str(e); n.stop()
        with desk.lock: n.tick()
        desk.step()
        if a.what == 'run':
            s = desk.state(); k = (s['phase'], s['reason'], s['note'], s['message'], s['locked'], s['going'], tuple(s['can']))
            if k != shown: shown = k; print(menu(s), flush=True)
        if a.what == 'bench':
            if n.odom: start = start or n.odom; far = max(far, math.dist(n.odom, start))
            if not desk.job: print(f'내림 확인: {desk.last}. 기다리는 동안 움직인 거리 {far * 100:.1f} cm (바퀴로 잰 값)'); return
        time.sleep(.05)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); a.add_argument('what', choices=('check', 'bench', 'run')); a.add_argument('--robot', default='robot4'); a.add_argument('--file', default=str(places.FILE)); a.add_argument('--profile', default='robot'); a.add_argument('--speed', type=mppi.percent, default=50)
    a.add_argument('--dock', action='store_true'); a.add_argument('--webcam', action='store_true'); a.add_argument('--aruco', action='store_true'); a.add_argument('--phone', action='store_true'); a.add_argument('--port', type=int, default=8088); a.add_argument('--key', default=secrets.token_urlsafe(9)); a = a.parse_args()
    d = places.load(a.file); rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO); signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt())); n = Live(a.robot.strip('/')); bag = web = cam = desk = None

    def spin():
        try: rclpy.spin(n)
        except ExternalShutdownException: pass
    th = threading.Thread(target=spin, daemon=True); th.start()
    try:
        if a.what == 'bench' and not d.get('zones'): d = dict(places={'적재': [0, 0, 0], '대기': [0, 0, 0]}, zones={'제자리': dict(stop=[0, 0, 0])}); bad, tell = ready(n, d, a); bad = [b for b in bad if 'hazard' in b or '잠금' in b]      # 위치를 재기 전에도 해 볼 수 있다
        else: bad, tell = ready(n, d, a)
        for t in tell: print('알림:', t)
        for b in bad: print('문제:', b)
        if a.what == 'bench' and n.locked is False: bad.append(1); print('문제: 정지 잠금이 풀려 있음. 다른 주행 프로그램을 끌 것')
        if a.what != 'bench' and not bad: n.check_chain(); print('정지 잠금 연결: 맞음')
        if bad: sys.exit('준비되지 않음')
        if a.what == 'check': print('준비됨. 로봇은 움직이지 않았음'); return
        db, zones = places.real_db(d, a.webcam)
        if a.webcam:
            from campeople import CamPeople
            people = cam = CamPeople(HERE / '보정'); cam.wait()
        else: people = ManualPeople(zones)
        n.last = n.last or (0., 0., 0.); desk = Desk(db, zones, n, people, places.rad(d['places']['대기']), a.dock, Approach(n.ask, n.stop) if a.aruco else None); desk.stop = n.stop; desk.corners = Corners(zones, n.look, lambda q: float(n.grid.at(np.array([q]))[0]), lambda: n.grid)
        if a.what == 'run':
            n.use(a.profile); print(f"/{a.robot}: 최고 {.3 * a.speed / 100:.2f} m/s. 적재 {d['places']['적재'][:2]}, 대기 {d['places']['대기'][:2]}, 구역 " + ', '.join(f"{k} {z['stop'][:2]}" for k, z in d['zones'].items()) + (', 돌아와서 도킹' if a.dock else ''))
            if input('이제부터 호출하면 로봇이 묻지 않고 움직입니다. 길에 사람이 없고 바로 멈출 수 있으면 yes 입력: ').strip() != 'yes': print('시작하지 않음'); return
            bag = mppi.Bag(n.robot, a.profile); n.unlock(a.speed)
        else: desk.bench()
        def result(m):
            with desk.lock: desk.approach and desk.approach.got(m)

        def motion(m):
            if m.get('reason') == 'RECEIVED' and desk.m and str(m.get('marker_id')) == str(desk.m.d['marker_id']): print('모션 신호:', desk.do('motion') or '받음', flush=True)
        n.on_result, n.on_motion = result, motion; n.on_bump = desk.bump; web = serve(desk, a.key, '0.0.0.0' if a.phone else '127.0.0.1', a.port); print(f"화면: http://{address() if a.phone else '127.0.0.1'}:{web.server_address[1]}/?k={a.key}\n" + ('앞 범퍼를 짧게 두 번 밀거나 화면의 버튼을 누르세요. 로봇은 잠겨 있습니다' if a.what == 'bench' else '멈추고 끝내기: Ctrl+C'), flush=True); loop(n, desk, a)
    except KeyboardInterrupt: print('사용자가 멈춤')
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)                       # 멈추는 동안 다시 눌러도 끝까지 한다
        if desk and desk.approach: desk.approach.cancel()
        if bag:
            n.close(bag); Path(bag.folder + '_mission.json').write_text(json.dumps(dict(places=d, log=desk.m.log if desk and desk.m else [], nav=n.log, delivery=db['delivery_log']), ensure_ascii=False, indent=1)); print('기록:', bag.folder)
        n.restore_reflex()
        if web: web.shutdown()
        if cam: cam.close()
        rclpy.shutdown(); th.join(2)


if __name__ == '__main__': main()

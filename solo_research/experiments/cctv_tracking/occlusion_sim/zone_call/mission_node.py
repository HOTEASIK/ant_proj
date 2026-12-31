#!/usr/bin/env python3
"""임무 노드 (시뮬레이션 시험용): mission/call을 받아 구역을 고르고, 단독 주행의 drive 액션으로 AMR을 보낸다. 순서는 mission.py.

  받음  mission/call (CallRobot), safety/locked, tf          냄  mission/state (MissionState), cctv/zone_people (ZonePeople)
  받음  mission/confirm_receipt, mission/hold_departure (작업자 화면), mission/confirm_unload (적재 화면), hazard_detection (앞 범퍼)
  부름  drive, solo/undock, solo/dock (ant_solo의 drive.py), motion_control/set_parameters (범퍼 반사 동작), cmd_audio (알림음)
웹캠은 녹화를 다시 넣고, 적재와 표식 확인은 더미다. cmd_vel은 보내지 않는다. 임무 노드의 heartbeat는 sim/fake_inputs.py가 대신 보낸다.
파라미터: recording(녹화 이름), zones(2 또는 4), when(사람들이 움직이기 시작하는 임무 단계)"""
import json

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped
from irobot_create_msgs.action import Dock, Undock
from irobot_create_msgs.msg import AudioNote, AudioNoteVector, HazardDetection, HazardDetectionVector
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from ant_interfaces.action import Drive
from ant_interfaces.msg import MissionState, ZonePeople
from ant_interfaces.srv import CallRobot, ConfirmReceipt, ConfirmUnload, HoldDeparture
from ant_solo.ros_util import LATCHED, to_pose, yaw_of

from call_data import accept, dummy_db, find, post_mission, zones
from mission import Mission
from people import People
from replay import CALL_AT, Replay
from zone_goal import ZoneGoal

FRONT = ('bump_front_left', 'bump_front_center', 'bump_front_right')      # 옆에서 부딪힌 것은 신호로 보지 않는다


class RosNav:
    """mission.py가 쓰는 주행. 액션을 보내고 결과를 기억한다."""

    def __init__(self, node):
        self.n, self.locked, self.out, self.handle, self.want_cancel, self.log = node, None, None, None, False, []
        self.clients = {'drive': ActionClient(node, Drive, 'drive'), 'undock': ActionClient(node, Undock, 'solo/undock'), 'dock': ActionClient(node, Dock, 'solo/dock')}
        self.reflex_client, self.audio = node.create_client(SetParameters, 'motion_control/set_parameters'), node.create_publisher(AudioNoteVector, 'cmd_audio', 10)
        self.tf = Buffer(); self.listener = TransformListener(self.tf, node); self.last = None

    def ready(self): return self.locked is False and self.pose() is not None and all(c.server_is_ready() for c in self.clients.values())
    def now(self): return self.n.get_clock().now().nanoseconds * 1e-9
    def result(self): return self.out

    def pose(self):
        try: t = self.tf.lookup_transform('map', 'base_link', Time()).transform; self.last = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        except TransformException: pass
        return self.last

    def start(self, kind, goal=None):
        self.out, self.handle, self.want_cancel = None, None, False; self.log.append((round(self.now(), 1), kind, goal)); self.kind = kind
        q = {'drive': Drive, 'undock': Undock, 'dock': Dock}[kind].Goal()
        if goal: q.goal = PoseStamped(pose=to_pose(goal)); q.goal.header.frame_id = 'map'
        self.clients[kind].send_goal_async(q).add_done_callback(self._accepted)

    def _accepted(self, f):
        self.handle = f.result()
        if not self.handle.accepted: self.out = (False, 'REJECTED'); return
        self.handle.get_result_async().add_done_callback(self._done)
        if self.want_cancel: self.handle.cancel_goal_async()

    # drive는 성공 여부와 이유를 주지만, 도크 액션은 is_docked만 주므로 이유를 여기서 만든다
    def _done(self, f):
        r = f.result().result
        self.out = (r.success, r.reason) if self.kind == 'drive' else ((r.is_docked == (self.kind == 'dock')), 'ARRIVED' if r.is_docked == (self.kind == 'dock') else 'STOP_CMD' if self.locked is not False else 'DOCK_FAILED')

    def reflex(self, on):
        """범퍼가 눌리면 스스로 물러나는 동작. 물건을 내리는 사람 앞에서는 끈다. 켜는 것은 다음 주행을 시작할 때 drive.py가 한다."""
        self.log.append((round(self.now(), 1), 'reflex', on))
        if not self.reflex_client.service_is_ready(): self.n.get_logger().warn('범퍼 반사 동작을 바꾸지 못함: 서비스 없음'); return
        q = SetParameters.Request(parameters=[Parameter(name='reflexes.REFLEX_BUMP', value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=on))])
        self.reflex_client.call_async(q).add_done_callback(lambda f: self.n.get_logger().info(f'범퍼 반사 동작 {on}: {[(r.successful, r.reason) for r in f.result().results]}'))

    def beep(self):
        """곧 출발한다는 알림음"""
        self.log.append((round(self.now(), 1), 'beep', None)); self.audio.publish(AudioNoteVector(notes=[AudioNote(frequency=k, max_runtime=Duration(nanosec=200_000_000)) for k in (660, 880)]))

    def cancel(self):
        """취소를 부탁한다. 결과는 주행 노드가 멈춘 뒤 result()로 온다."""
        self.want_cancel = True; self.log.append((round(self.now(), 1), 'cancel', None))
        if self.handle: self.handle.cancel_goal_async()


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node'); p = lambda k, v: self.declare_parameter(k, v).value
        self.rec, self.when = Replay(p('recording', 'swap_7')), p('when', 'TO_WORKER'); self.db = dummy_db(p('zones', 2)); self.zones = zones(self.db)
        self.nav, self.people, self.goal, self.m, self.job, self.moved, self.last, self.shown = RosNav(self), People(), ZoneGoal(self.zones), None, None, None, -1e9, 0
        self.create_subscription(Bool, 'safety/locked', lambda m: setattr(self.nav, 'locked', m.data), LATCHED)
        self.state_pub = self.create_publisher(MissionState, 'mission/state', LATCHED); self.people_pub = self.create_publisher(ZonePeople, 'cctv/zone_people', 10); self.report_pub = self.create_publisher(String, 'sim/mission_report', LATCHED)
        self.create_service(CallRobot, 'mission/call', self.call)
        self.create_service(ConfirmReceipt, 'mission/confirm_receipt', lambda q, r: self.answer(r, 'confirm_receipt', q.mission_id, q.requester_id)); self.create_service(HoldDeparture, 'mission/hold_departure', lambda q, r: self.answer(r, 'hold_departure', q.mission_id, q.requester_id))
        self.create_service(ConfirmUnload, 'mission/confirm_unload', lambda q, r: self.answer(r, 'confirm_unload', q.mission_id, q.operator_id)); self.create_subscription(HazardDetectionVector, 'hazard_detection', self.hazard, qos_profile_sensor_data)
        # [플로우차트 3쪽] cctv/zone_people은 1 Hz이고 위치만 보낸다. 임무 단계가 바뀔 때도 한 번 더 보낸다 (설계도는 5 Hz, stay_s와 상태 포함)
        self.create_timer(0.05, self.step); self.create_timer(1.0, self.publish)

    # 녹화의 시각. 정한 단계(when)가 되기 전에는 호출한 순간에 멈춰 둔다
    def clock(self): return CALL_AT if self.moved is None else min(CALL_AT + self.nav.now() - self.moved, self.rec.length)

    # 녹화를 쓰므로 None(끊김)을 돌려주는 일이 없다. [플로우차트 1쪽] "웹캠이 연결돼 있는가?"의 아니오는 이 노드로는 시험되지 않는다
    def seen(self):
        t = self.nav.now()
        if t - self.last > 0.0999: self.last = t; self.people.update(t, self.rec.boxes(self.clock()))
        return self.people.seen()

    # [플로우차트 1쪽] "표식을 확인한다: 3초 뒤 정답으로 답하는 더미". 기다리는 3초는 mission.py의 VERIFY_S
    def verify(self, zone):
        """follow_and_verify의 더미. 정답 위치로 답한다."""
        where = [self.goal.zone_of(xy) for xy in self.rec.people(self.clock()).values()]
        return 'ARRIVED' if self.goal.zone_of(self.rec.caller(self.clock())) == zone else 'WRONG_MARKER' if zone in where else 'NO_MARKER'

    def call(self, q, r):
        """웹 서버의 요청(CallRobot)을 도면의 POST /api/missions 양식으로 바꿔 확인한다."""
        r.eta_s = -1.0
        if self.job: r.reason = 'WRONG_PHASE'; return r
        if not self.nav.ready(): r.reason = 'STOP_CMD' if self.nav.locked is not False else 'LOST'; return r
        worker, zone = find(self.db['worker_list'], worker_id=int(q.worker_id) if q.worker_id.isdigit() else None), find(self.db['zone_list'], _id=q.zone_id)
        # [플로우차트 3쪽] "한 종류만 받음". q.request_id는 읽지 않는다
        if len(q.items) != 1 or not find(self.db['material_list'], name=q.items[0].item_id): r.reason = 'WRONG_ITEM'; return r
        if not worker or not zone: r.reason = 'NOT_FOUND'; return r
        t = self.nav.now(); a = accept(self.db, post_mission(self.db, worker['worker_id'], q.items[0].item_id, q.items[0].quantity, zone['name']), t); r.accepted, r.mission_id, r.reason = a['accepted'], a['mission_id'], a['reason']
        if not r.accepted: return r
        # [플로우차트 1쪽] "모두 후보로 기억한다". 추적기가 사람을 알아보게 호출 전 1초를 먼저 넣는다
        for i in range(round(CALL_AT * 10) + 1): self.people.update(t - CALL_AT + i / 10, self.rec.boxes(i / 10))      # 호출 전 1초
        self.last = t; self.goal.call(t, zone['name'], self.people.visible()); self.people.call(t, list(self.goal.people))
        self.m = Mission(self.db, r.mission_id, 'robot4', self.nav, self.goal, self.seen, self.verify); self.job = self.m.run(); return r

    def answer(self, r, name, *args):
        """화면의 버튼 하나를 임무에 넘기고 답을 채운다."""
        r.reason = getattr(self.m, name)(*args) if self.job else 'NOT_FOUND'; r.accepted = not r.reason; return r

    # [플로우차트 4쪽] "앞 범퍼 3곳의 눌림 값을 읽는다"
    def hazard(self, msg):
        if self.job: self.m.bump(self.nav.now(), any(d.type == HazardDetection.BUMP and d.header.frame_id in FRONT for d in msg.detections))

    def step(self):
        if not self.job: return
        try: next(self.job)
        except StopIteration: self.job = None
        if self.moved is None and self.m.phase == self.when and (self.when != 'TO_WORKER' or self.nav.handle and self.nav.out is None): self.moved = self.nav.now()
        if len(self.m.log) != self.shown: self.shown = len(self.m.log); self.publish(); self.get_logger().info(f"{self.m.phase} {self.m.state} {self.m.reason} → {self.m.choice.zone if self.m.choice else ''}")
        if not self.job:
            d = self.m.d; self.report_pub.publish(String(data=json.dumps(dict(delivery=d, dest=find(self.db['zone_list'], _id=d['dest_zone'])['name'], caller_at=self.goal.zone_of(self.rec.caller(self.clock())), visited=self.m.visited, nav=self.nav.log, log=self.m.log), ensure_ascii=False)))

    # [플로우차트 3쪽] "임무 상태". eta_s는 [플로우차트 4쪽]의 출발까지 남은 시간일 때만 채우고, 그 밖에는 -1
    def publish(self):
        s = MissionState(); s.header.stamp = self.get_clock().now().to_msg(); s.eta_s = -1.0
        if self.m: s.mission_id, s.phase, s.state, s.reason, s.has_cargo = self.m.d['_id'], self.m.phase, self.m.state, self.m.reason, self.m.cargo
        else: s.state = 'IDLE'
        left = self.m.receipt.left(self.nav.now()) if self.m and self.m.receipt else None
        if left is not None: s.eta_s = float(left)                                # 출발까지 남은 시간
        self.state_pub.publish(s)
        for z in self.zones if self.m else []:
            q = ZonePeople(header=s.header, zone_id=find(self.db['zone_list'], name=z.name)['_id']); q.header.frame_id = 'map'
            q.positions = [Point(x=float(xy[0]), y=float(xy[1])) for xy in self.people.visible().values() if self.goal.zone_of(xy) == z.name]; self.people_pub.publish(q)


def main():
    rclpy.init(); n = MissionNode()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass


if __name__ == '__main__': main()

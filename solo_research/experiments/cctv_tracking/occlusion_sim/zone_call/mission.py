"""호출 1건의 순서: 적재 → 작업자가 있는 구역 → 표식 확인 → 내림 확인 → 복귀. ROS를 쓰지 않는다.

순서와 이름은 '로직 요약.drawio'의 호출 쪽과 변수정의.md 2절을 따른다. 적재 확인과 표식 확인은 몇 초 뒤 넘어가는 더미다.
물건을 내렸다는 확인은 receipt.py가 한다. 확인이 없으면 짐을 적재 위치로 되가져가고, 적재 담당이 내렸다고 누른 뒤에 충전하러 간다.
drive_logic.py처럼 yield로 한 걸음씩 진행한다. 주행(nav)은 한 번에 한 가지만 하므로, 목적지를 바꿀 때는 취소가 끝난 것을 확인한 뒤 새 목표를 보낸다.

nav: now(), pose(), locked, start('undock' | 'drive' | 'dock', 목표), result() → None 또는 (성공, 이유), cancel(),
     reflex(켬): 범퍼가 눌리면 스스로 물러나는 동작, beep(): 곧 출발한다는 알림음
seen(): 번호 → (위치, SEEN 또는 LOST). 웹캠이 끊겼으면 None
verify(구역): ARRIVED, WRONG_MARKER, NO_MARKER, MARKER_LOST 중 하나 (follow_and_verify의 이유)
"""
from call_data import find
from receipt import Receipt

DOCK_FRONT = (2.4, 7.4, 1.57)
LOADING_S, VERIFY_S = 4.0, 3.0
CALL_HUMAN = ('LOST', 'ISOLATED')               # 로봇이 혼자 움직이면 안 되는 실패


class Mission:
    def __init__(self, db, mission_id, robot, nav, goal, seen, verify):
        self.db, self.d, self.nav, self.goal, self.seen, self.verify = db, find(db['delivery_log'], _id=mission_id), nav, goal, seen, verify
        self.d.update(status='배정됨', robot_id=find(db['turtle_status'], name=robot)['_id'])     # 배정은 관제 담당. 여기서는 한 대뿐이라 바로 정한다
        self.requester = str(find(db['worker_list'], marker_id=self.d['marker_id'])['worker_id']); self.cargo, self.receipt, self.unloaded = False, None, False
        self.log, self.phase, self.state, self.reason, self.choice, self.visited = [], '', 'IDLE', '', None, []

    def zone_id(self, name): return find(self.db['zone_list'], name=name)['_id']

    def set(self, phase, state, reason=''):
        self.phase, self.state, self.reason = phase, state, reason; self.log.append((phase, state, reason))

    def look(self):
        """사람들을 보고 갈 구역을 다시 정한다. 적재하는 동안에도 계속 본다."""
        s = self.seen(); self.choice = self.goal.update(self.nav.now(), s or {}, self.nav.pose(), s is not None); return self.choice

    def wait(self, s):
        t = self.nav.now()
        while self.nav.now() - t < s: self.look(); yield

    # ---- 화면의 버튼. 받으면 '', 거절하면 이유를 돌려준다 ----
    def _refuse(self, mission_id, phase, who=None):
        if mission_id != self.d['_id']: return 'NOT_FOUND'
        if who is not None and who != self.requester: return 'NOT_OWNER'
        return '' if self.phase == phase else 'WRONG_PHASE'

    def confirm_receipt(self, mission_id, requester):
        """작업자 화면의 '모두 내렸습니다'"""
        why = self._refuse(mission_id, 'HANDOVER', requester) or ('' if self.receipt else 'WRONG_PHASE')
        if not why: self.receipt.done(self.nav.now())
        return why

    def hold_departure(self, mission_id, requester):
        """작업자 화면의 '아직 내리는 중'"""
        return self._refuse(mission_id, 'HANDOVER', requester) or ('' if self.receipt and self.receipt.hold(self.nav.now()) else 'WRONG_PHASE')

    def confirm_unload(self, mission_id, operator):
        """적재 담당 화면의 '짐 내림 완료'. 적재 담당인지는 웹 서버가 확인한다."""
        why = self._refuse(mission_id, 'UNLOADING')
        if not why: self.unloaded = True
        return why

    def bump(self, t, pressed):
        """앞 범퍼 값이 올 때마다 부른다. 내림 확인을 기다릴 때만 쓴다."""
        if self.receipt: self.receipt.bump(t, pressed)

    def handover(self):
        """작업자가 물건을 다 내렸다고 알릴 때까지 서서 기다린다."""
        self.nav.reflex(False); self.receipt = r = Receipt(self.nav.now()); self.set('HANDOVER', 'WAITING', r.reason)
        while not (out := r.step(self.nav.now())):
            if r.reason != self.reason:
                self.set('HANDOVER', 'WAITING', r.reason)
                if r.leaving: self.nav.beep()
            self.look(); yield
        self.receipt = None
        if out != self.reason: self.set('HANDOVER', 'WAITING', out)
        return out

    def done(self):
        while self.nav.result() is None: self.look(); yield
        return self.nav.result()

    def go(self, kind, target=None, follow=False):
        """주행 한 번. follow면 target 대신 사람들이 있는 구역으로 가고, 가는 동안 구역이 바뀌면 따라 바꾼다."""
        phase = self.phase
        while True:
            if self.nav.locked is not False:                                 # 정지 잠금은 관제가 풀 때까지 기다린다. 멈춘 동안에는 새 목표를 보내지 않는다
                self.set(phase, 'STOPPED', 'STOP_CMD')
                while self.nav.locked is not False: self.look(); yield
                self.set(phase, 'DRIVING', 'RESUMED')
            zone = None
            if follow:
                c = self.look(); zone = c.zone
                if zone is None: return False, 'PERSON_NOT_SEEN', None
                target = c.stop; self.d['dest_zone'] = self.zone_id(zone)
            self.nav.start(kind, target); changed = False
            while self.nav.result() is None:
                c = self.look()
                if follow and c.zone not in (None, zone) and self.nav.locked is False:
                    self.nav.cancel(); yield from self.done(); self.set(phase, 'DRIVING', 'ZONE_MISMATCH'); changed = True; break
                yield
            if changed: continue
            ok, why = self.nav.result()
            if why == 'CANCELED': yield from self.wait(1.0)                    # 정지하면 주행이 먼저 취소되고 잠김 신호가 조금 늦게 올 수 있다
            if ok or not (why == 'STOP_CMD' or why == 'CANCELED' and self.nav.locked is not False): return ok, why, zone

    def fail(self, why, cargo):
        """실패로 끝낸다. 짐이 있으면 적재 위치에 내려놓고 충전 위치로 간다."""
        self.d.update(status='실패', fail_reason=why)
        if why in CALL_HUMAN: return self.set(self.phase, 'STOPPED', why)
        if cargo:
            self.set('TO_RETURN', 'DRIVING', why); ok, w, _ = yield from self.go('drive', self.pickup)
            if not ok: return self.set('TO_RETURN', 'STOPPED', w)
            self.set('UNLOADING', 'WAITING', 'ARRIVED')
            while not self.unloaded: self.look(); yield                       # 짐이 비었는지 AMR은 모른다. 적재 담당이 누를 때까지 떠나지 않는다
            self.cargo = False; self.set('UNLOADING', 'WAITING', 'UNLOADED')
        yield from self.home()

    def home(self):
        self.set('TO_DOCK', 'DRIVING', 'DEPARTED'); ok, w, _ = yield from self.go('drive', DOCK_FRONT)
        if ok: ok, w, _ = yield from self.go('dock')
        if self.d['completed_at'] is None: self.d['completed_at'] = self.nav.now()      # 전달하지 못한 임무는 끝난 시각을 적는다
        self.set('' if ok else 'TO_DOCK', 'IDLE' if ok else 'STOPPED', 'ARRIVED' if ok else w)

    def run(self):
        m = find(self.db['material_list'], _id=self.d['material_id']); self.pickup = m['pickup_x'], m['pickup_y'], m['pickup_yaw']; now = self.nav.now
        self.set('TO_LOAD', 'DRIVING', 'DEPARTED'); ok, why, _ = yield from self.go('undock')
        if ok: ok, why, _ = yield from self.go('drive', self.pickup)
        if not ok: return (yield from self.fail(why, False))
        self.set('LOADING', 'WAITING', 'ARRIVED'); yield from self.wait(LOADING_S)
        self.cargo = True; self.d.update(status='배송중', departed_at=now()); why = ''
        while True:
            self.set('TO_WORKER', 'DRIVING', why or 'LOADED'); ok, w, zone = yield from self.go('drive', follow=True)
            if not ok: return (yield from self.fail(why if w == 'PERSON_NOT_SEEN' and why else w, True))
            self.visited.append(zone); self.set('APPROACH', 'WAITING', 'ARRIVED'); yield from self.wait(VERIFY_S); why = self.verify(zone)
            if why == 'ARRIVED': break
            self.goal.not_here(now(), zone)
        self.d.update(status='도착', arrived_at=now()); out = yield from self.handover()
        if out == 'NO_RECEIPT': return (yield from self.fail(out, True))
        self.cargo = False; self.d.update(status='완료', completed_at=now()); yield from self.home()

"""호출 1건의 순서: 적재 → 작업자가 있는 구역 → 표식 확인 → 내림 확인 → 복귀. ROS를 쓰지 않는다.

순서와 이름은 '로직 요약.drawio'의 호출 쪽과 변수정의.md 2절을 따른다. 적재 확인과 표식 확인은 몇 초 뒤 넘어가는 더미다.
물건을 내렸다는 확인은 receipt.py가 한다. 확인이 없으면 짐을 적재 위치로 되가져가고, 적재 담당이 내렸다고 누른 뒤에 충전하러 간다.
drive_logic.py처럼 yield로 한 걸음씩 진행한다. 주행(nav)은 한 번에 한 가지만 하므로, 목적지를 바꿀 때는 취소가 끝난 것을 확인한 뒤 새 목표를 보낸다.

nav: now(), pose(), locked, start('undock' | 'drive' | 'dock', 목표), result() → None 또는 (성공, 이유), cancel(),
     reflex(켬): 범퍼가 눌리면 스스로 물러나는 동작, beep(): 곧 출발한다는 알림음
seen(): 번호 → (위치, SEEN 또는 LOST). 웹캠이 끊겼으면 None
verify(구역): ARRIVED, WRONG_MARKER, NO_MARKER, MARKER_LOST 중 하나 (follow_and_verify의 이유). None이면 아직 모름
corners: 중점에 물체가 있을 때 돌아볼 꼭짓점(corners.py). 없으면 중점만 쓴다
loaded(): 짐을 다 실었으면 True. 없으면 몇 초 뒤 넘어간다. home: 돌아갈 곳, dock: 충전독에 넣을지
"""
import math

from call_data import find
from receipt import Receipt

# 충전독 앞 x, y (m), 방향 (rad). 시뮬레이션 지도의 값이라 실물에서는 home으로 따로 받는다
DOCK_FRONT = (2.4, 7.4, 1.57)
# 더미의 시간 s: 적재 확인, 표식 확인
LOADING_S, VERIFY_S = 4.0, 3.0
VIA_S = 10.0                                    # 늘린 꼭짓점으로 가다 이만큼 나아가지 못하면 경유점을 거쳐 다시 간다 [제안]
STUCK_S = 25.0                                  # 꼭짓점으로 가다 이만큼 나아가지 못하면 다음 꼭짓점으로 [제안]. 출발 전에 둘레가 비기를 기다리는 시간은 세지 않는다
# 좁은 틈 앞에서 멈췄을 때: 이만큼 제자리면 징검다리 목표를 준다, 징검다리에 이만큼 가까워지면 멈추지 않고 원래 목표로 바꾼다, 한 주행에 줄 수 있는 횟수 [제안]
STILL_S, STILL_M, NEXT_M, STEPS = 5.0, .2, .35, 12
ARRIVE_M = 1.0                                  # 도착했다는데 목표에서 이보다 멀면 믿지 않는다. 엉뚱한 곳에서 도킹하거나 물건을 내리지 않게 한다 [제안]
CLOSE_M = .6                                    # 꼭짓점에 이만큼 가까이 멈춰 있으면 도착으로 친다. 인식이 360도 돌며 찾으므로 정확히 설 필요가 없다 [제안]
NOT_HERE = ('NO_MARKER', 'MARKER_LOST', 'WRONG_MARKER', 'ZONE_BLOCKED')      # 다음 구역으로 가는 이유. ZONE_BLOCKED는 물체 때문에 한 곳도 보지 못한 것
CALL_HUMAN = ('LOST', 'ISOLATED')               # 로봇이 혼자 움직이면 안 되는 실패


class Mission:
    def __init__(self, db, mission_id, robot, nav, goal, seen, verify, loaded=None, home=DOCK_FRONT, dock=True, corners=None):
        self.corners, self.spot, self.open = corners, None, False               # spot: 지금 찾는 꼭짓점 {'spot': 1, 'spots': 3}. 중점이면 None
        self.loaded, self.home_at, self.dock = loaded, home, dock
        self.db, self.d, self.nav, self.goal, self.seen, self.verify = db, find(db['delivery_log'], _id=mission_id), nav, goal, seen, verify
        self.d.update(status='배정됨', robot_id=find(db['turtle_status'], name=robot)['_id'])     # 배정은 관제 담당. 여기서는 한 대뿐이라 바로 정한다
        self.requester = str(find(db['worker_list'], marker_id=self.d['marker_id'])['worker_id']); self.cargo, self.receipt, self.unloaded = False, None, False
        self.log, self.phase, self.state, self.reason, self.choice, self.visited = [], '', 'IDLE', '', None, []

    def zone_id(self, name): return find(self.db['zone_list'], name=name)['_id']

    def set(self, phase, state, reason=''):
        self.phase, self.state, self.reason = phase, state, reason; self.log.append((phase, state, reason))

    # [플로우차트 1쪽] "그동안에도 후보를 계속 추적". 기다리는 곳마다 이것을 불러 사람들의 구역을 새로 고친다.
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

    # [플로우차트 4쪽] "작업자가 화면에서 '모두 내렸습니다'를 누른다". 범퍼와 달리 5초를 기다리지 않고 바로 출발한다.
    def confirm_receipt(self, mission_id, requester):
        """작업자 화면의 '모두 내렸습니다'"""
        why = self._refuse(mission_id, 'HANDOVER', requester) or ('' if self.receipt else 'WRONG_PHASE')
        if not why: self.receipt.done(self.nav.now())
        return why

    def confirm_motion(self, mission_id):
        """정해 둔 동작을 인식했다는 신호. 5초 뒤 출발한다."""
        return self._refuse(mission_id, 'HANDOVER') or ('' if self.receipt and self.receipt.motion(self.nav.now()) else 'WRONG_PHASE')

    # [플로우차트 4쪽] "작업자가 출발을 보류했는가?"의 버튼 쪽. 범퍼로 확인한 뒤 5초 동안만 받는다.
    def hold_departure(self, mission_id, requester):
        """작업자 화면의 '아직 내리는 중'"""
        return self._refuse(mission_id, 'HANDOVER', requester) or ('' if self.receipt and self.receipt.hold(self.nav.now()) else 'WRONG_PHASE')

    # [플로우차트 4쪽] "적재 담당이 '짐 내림 완료'를 누른다"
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
        # [플로우차트 4쪽] 맨 위 "범퍼 반사 동작을 끄고 범퍼 값을 잠시 무시한다". 무시하는 2초는 receipt.py 안의 BumpConfirm이 잰다.
        self.nav.reflex(False); self.receipt = r = Receipt(self.nav.now()); self.set('HANDOVER', 'WAITING', r.reason)
        while not (out := r.step(self.nav.now())):
            if r.reason != self.reason:
                self.set('HANDOVER', 'WAITING', r.reason)
                # [플로우차트 4쪽] "곧 출발한다고 알린다"
                if r.leaving: self.nav.beep()
            self.look(); yield
        self.receipt = None
        if out != self.reason: self.set('HANDOVER', 'WAITING', out)
        return out

    def done(self):
        while self.nav.result() is None: self.look(); yield
        return self.nav.result()

    # [플로우차트 5쪽] "다음 꼭짓점으로 간다"의 징검다리. 꼭짓점뿐 아니라 적재 위치나 도크로 갈 때도 쓴다
    def _squeeze(self, target):
        """달리다 한자리에 머물면 틈 너머 가까운 곳(징검다리)을 먼저 목표로 준다. 주행을 끝내지 않고 목표만 바꾼다. MPPI 값은 바꾸지 않는다.
        still: 머물기 시작한 자리와 시각, via: 지금 가고 있는 징검다리(없으면 None), steps: 이번 주행에 준 횟수"""
        me, t = self.nav.pose(), self.nav.now()
        # 0.2 m 넘게 움직였으면 처음부터 다시 센다. note가 있으면 출발 전 둘레가 비기를 기다리는 중이라 막힌 것이 아니다
        moved = math.dist(me[:2], self.still[0][:2]) > STILL_M or getattr(self.nav, 'note', '')
        if moved: self.still = me, t
        late = t - self.still[1] > STILL_S                                     # 5초째 제자리
        near = self.via and math.dist(me[:2], self.via[:2]) < NEXT_M           # 징검다리에 거의 옴
        if not (near or late): return
        self.still = me, t
        at = None
        # 새 징검다리를 줄 때: 제자리에 머물렀거나, 징검다리에 왔는데 아직 틈 안이다. 목표가 0.6 m 안이면 줄 것이 없다
        if self.steps < STEPS and math.dist(me[:2], target[:2]) > .6 and (not near or self.corners.tight()): at = self.corners.step(target, [q for q, _ in (self.seen() or {}).values()])
        if at:
            if self.nav.redirect(at):
                self.via = at
                self.steps += 1
                self.log.append((self.phase, 'DRIVING', 'STEP'))
        # 틈을 벗어났거나 더 줄 징검다리가 없으면 원래 목표로 돌아간다
        elif self.via and self.nav.redirect(target): self.via = None

    # 징검다리에서 주행이 끝나 버렸으면 원래 목표로 다시 보낸다. True면 go()가 계속 기다린다
    def _again(self, kind, target):
        ok, why = self.nav.result()
        if not self.via or not (ok or why == 'BLOCKED'): return False
        self.via = None
        self.nav.start(kind, target)
        self.still = self.nav.pose(), self.nav.now()
        return True

    def go(self, kind, target=None, follow=False, check=None):
        """주행 한 번. follow면 target 대신 사람들이 있는 구역으로 가고, 가는 동안 구역이 바뀌면 따라 바꾼다. check()가 이유를 돌려주면 취소하고 그 이유로 끝낸다."""
        phase = self.phase
        while True:
            # [플로우차트 1쪽] "AMR을 보낸다" 앞의 조건: 정지 잠금 중에는 새 목표를 보내지 않는다
            if self.nav.locked is not False:                                 # 정지 잠금은 관제가 풀 때까지 기다린다. 멈춘 동안에는 새 목표를 보내지 않는다
                self.set(phase, 'STOPPED', 'STOP_CMD')
                while self.nav.locked is not False: self.look(); yield
                self.set(phase, 'DRIVING', 'RESUMED')
            zone = None
            if follow:
                c = self.look(); zone = c.zone
                if zone is None: return False, 'PERSON_NOT_SEEN', None
                # [플로우차트 1쪽] "구역의 정차 위치를 목표로 정한다". 사람 앞까지 가는 일은 담당 b의 접근이 맡는다
                target = c.stop; self.d['dest_zone'] = self.zone_id(zone)
            if check and (why := check()): return False, why, zone
            # 꼭짓점을 바꿀 때는 달리는 채로 목표만 바꾼다. 틈 안에서 멈추면 출발 전 둘레 검사에 걸려 떠나지 못한다
            # open: 앞의 go()가 주행을 끝내지 않고 넘겨준 것. 목표만 바꾸지 못하면(redirect가 False) 취소하고 새로 출발한다
            if self.open and self.nav.result() is None and not (kind == 'drive' and self.nav.redirect(target)):
                self.nav.cancel()
                yield from self.done()
                self.open = False
            if not self.open or self.nav.result() is not None: self.nav.start(kind, target)
            self.open = changed = False
            self.via, self.steps, self.still = None, 0, (self.nav.pose(), self.nav.now())      # _squeeze()가 쓰는 값을 처음으로
            while self.nav.result() is None or self._again(kind, target):
                c = self.look(); stop = self.nav.locked is not False
                # 그만 가야 할 까닭이 있는가: 정지 중이면 보지 않음 → check가 있으면(꼭짓점) 그 답 → 없으면(구역의 중점) 중점에 물체가 있는지. [플로우차트 5쪽] "중점에 물체가 있는가?"
                why = '' if stop else check() if check else 'CENTER_BLOCKED' if follow and self.corners and c.zone in (None, zone) and self.corners.blocked(zone, self.nav.now()) else ''
                if why in ('ZONE_MISMATCH', 'NEAR'):                            # 구역이 바뀌었거나 꼭짓점에 다 온 것: 멈춘다
                    self.nav.cancel()
                    yield from self.done()
                elif why: self.open = True                                      # 다른 점으로 바꾸는 것: 달리는 채로 두고 다음 go()가 이어받는다
                if why: return False, why, zone
                if kind == 'drive' and not stop and self.corners: self._squeeze(target)
                # [플로우차트 1쪽] "주행을 취소하고, 멈춘 것을 확인한 뒤 새 구역으로". cancel → done()으로 결과 확인 → while 처음으로 돌아가 새 목표
                if follow and c.zone not in (None, zone) and self.nav.locked is False:
                    self.nav.cancel(); yield from self.done(); self.set(phase, 'DRIVING', 'ZONE_MISMATCH'); changed = True; break
                yield
            if changed: continue
            ok, why = self.nav.result()
            # 도착했다는 답을 실제 위치로 다시 본다. 틀린 답을 믿으면 엉뚱한 곳에서 도킹을 시작한다
            if ok and kind == 'drive' and math.dist(self.nav.pose()[:2], target[:2]) > ARRIVE_M: ok, why = False, 'BLOCKED'
            if why == 'CANCELED': yield from self.wait(1.0)                    # 정지하면 주행이 먼저 취소되고 잠김 신호가 조금 늦게 올 수 있다
            # 보기 전에 Nav2가 먼저 길이 없다고 한 때: 중점의 물체 때문이면 삼각형으로 넘어간다
            if follow and why == 'BLOCKED' and self.corners and self.corners.blocked(zone, self.nav.now(), wait=False): why = 'CENTER_BLOCKED'
            if ok or not (why == 'STOP_CMD' or why == 'CANCELED' and self.nav.locked is not False): return ok, why, zone

    def ask(self, zone):
        """도착한 자리에서 표식을 확인한다. verify가 None이면 아직 모르는 것이라 계속 기다린다."""
        self.set('APPROACH', 'WAITING', 'ARRIVED'); yield from self.wait(VERIFY_S); why = self.verify(zone)
        while why is None: self.look(); yield; why = self.verify(zone)
        return why

    # [플로우차트 5쪽] 전체. 삼각형의 계산은 corners.py가 하고, 여기서는 순서만 정한다
    def around(self, zone):
        """중점의 물체를 감싸는 삼각형의 꼭짓점을 차례로 가서 찾는다. 찾으면 바로 끝낸다.
        돌려주는 것: ARRIVED, NOT_HERE의 이유, ZONE_MISMATCH(작업자가 구역을 옮김), 주행 실패의 이유"""
        s = self.corners
        me = self.nav.pose()
        # who: 먼저 가까이 갈 곳. 이 구역에 있다고 보는, 아직 확인하지 않은 후보 가운데 로봇에서 가장 가까운 사람
        who = [p.xy for p in self.goal.people.values() if p.zone == zone and not p.checked and p.xy and self.goal.zone_of(p.xy) == zone]
        who = min(who, key=lambda q: math.dist(q, me[:2]), default=me)
        if math.dist(who[:2], self.goal.zones[zone].stop[:2]) < .5: who = me           # 위치를 모르거나 중점에 있으면 로봇에 가까운 곳부터
        # out: 이 구역의 결과. 한 곳이라도 찾아보면 인식의 답으로 바뀐다. 끝까지 그대로면 "없음"이 아니라 "못 봤음"이다. why: 화면에 보일 까닭
        out, why = 'ZONE_BLOCKED', 'CENTER_BLOCKED'
        for i in s.open(zone, who, who is not me):
            via, used = None, False                                                     # via: 지금 가는 경유점, used: 이 꼭짓점에서 경유점을 이미 썼는지
            # 꼭짓점이 늘어나거나 경유점이 생길 때마다 한 바퀴 더 돈다. at()이 None이면(막힘) else로 간다
            while at := via or s.at(i, self.nav.pose()):
                here = [self.nav.pose(), self.nav.now()]                         # 머무는 자리와 그때부터의 시각

                # 가는 동안 주기마다 부른다. ''이면 계속 가고, 이유를 돌려주면 이 주행을 그만둔다
                def check():
                    if self.look().zone not in (None, zone): return 'ZONE_MISMATCH'                 # 작업자가 다른 구역으로 감
                    p, t = self.nav.pose(), self.nav.now()
                    if math.dist(p[:2], here[0][:2]) > STILL_M or getattr(self.nav, 'note', ''): here[:] = p, t
                    # 경유점으로 가는 중: 가까워지면 멈추지 않고 넘어간다. 틈 안에서 멈추면 출발 검사에 걸린다
                    if via: return 'PASSED' if math.dist(p[:2], at[:2]) < NEXT_M else 'BLOCKED' if t - here[1] > STUCK_S else ''
                    if t - here[1] > VIA_S and not used and s.middle(i, p): return 'BLOCKED'        # 늘린 꼭짓점으로 못 감: 경유점을 써 본다
                    # 꼭짓점을 조금 지나쳐 등 뒤에 두면 MPPI는 돌아서지 않고 멈춘다. 인식이 360도 돌 것이라 여기서 넘겨도 된다
                    if t - here[1] > STILL_S and math.dist(p[:2], at[:2]) < CLOSE_M and not s.tight(): return 'NEAR'
                    return s.fix(i, t) or ('BLOCKED' if t - here[1] > STUCK_S else '')              # 꼭짓점에 물체가 보임 / 너무 오래 제자리
                self.set('TO_WORKER', 'DRIVING', why)
                ok, why, _ = yield from self.go('drive', at, check=check)
                if why == 'NEAR': ok = True
                # 경유점이 끝났으면(닿지 못했어도) 다시 늘린 꼭짓점으로
                if via and why in ('PASSED', 'ARRIVED', 'BLOCKED'):
                    via, why = None, 'CORNER_VIA'
                    continue
                # [플로우차트 5쪽] "두 물체 사이의 경유점을 지난다". 꼭짓점마다 한 번만
                if why == 'BLOCKED' and not used and (via := s.middle(i, self.nav.pose())):
                    used, why = True, 'CORNER_VIA'
                    continue
                if why != 'CORNER_MOVED': break                                          # 늘렸으면 새 자리로 한 번 더, 아니면 이 주행은 끝
            else:
                why = 'CORNER_BLOCKED'
                continue
            if why in ('BLOCKED', 'CORNER_BLOCKED'):                                     # 길이 없으면 다음 꼭짓점으로
                s.drop(i)
                why = 'CORNER_BLOCKED'
                continue
            if not ok: return why                                                        # 위치를 잃음, 구역이 바뀜 등: 이 구역을 그만둔다
            # [플로우차트 5쪽] "ArUco에 넘긴다" → "호출자를 찾았는가?". spot은 approach.py가 요청에 담는다
            self.spot = dict(spot=i + 1, spots=3)
            out = yield from self.ask(zone)
            self.spot = None
            s.seen(i)
            if out == 'ARRIVED': break
            why = out
        return out

    # [플로우차트 1쪽] "짐을 반납하고 돌아간다", [플로우차트 4쪽] "짐을 적재 위치로 되가져간다"
    def fail(self, why, cargo):
        """실패로 끝낸다. 짐이 있으면 적재 위치에 내려놓고 충전 위치로 간다."""
        self.d.update(status='실패', fail_reason=why)
        # [플로우차트 1쪽] "위치를 잃거나 갇히면 그 자리에 멈춤". 짐을 실은 채 끝날 수 있다.
        # 주의: 여기와 아래 TO_RETURN의 STOPPED에서는 home()을 거치지 않아 completed_at이 비어 있다. 시험용이라 그대로 둔다 (플로우차트 4쪽 맨 아래)
        if why in CALL_HUMAN: return self.set(self.phase, 'STOPPED', why)
        if cargo:
            self.set('TO_RETURN', 'DRIVING', why); ok, w, _ = yield from self.go('drive', self.pickup)
            if not ok: return self.set('TO_RETURN', 'STOPPED', w)
            # [플로우차트 4쪽] "적재 담당이 '짐 내림 완료'를 누른다"를 기다린다
            self.set('UNLOADING', 'WAITING', 'ARRIVED')
            while not self.unloaded: self.look(); yield                       # 짐이 비었는지 AMR은 모른다. 적재 담당이 누를 때까지 떠나지 않는다
            self.cargo = False; self.set('UNLOADING', 'WAITING', 'UNLOADED')
        yield from self.home()

    # [플로우차트 4쪽] "충전 위치로 간다" → "충전독에 넣는다" → "임무를 끝내고 다음 호출을 기다린다". 실패하면 "멈추고 사람을 부른다"(STOPPED)
    def home(self):
        self.set('TO_DOCK', 'DRIVING', 'DEPARTED'); ok, w, _ = yield from self.go('drive', self.home_at)
        if ok and self.dock: ok, w, _ = yield from self.go('dock')
        if self.d['completed_at'] is None: self.d['completed_at'] = self.nav.now()      # 전달하지 못한 임무는 끝난 시각을 적는다
        self.set('' if ok else 'TO_DOCK', 'IDLE' if ok else 'STOPPED', 'ARRIVED' if ok else w)

    def run(self):
        m = find(self.db['material_list'], _id=self.d['material_id']); self.pickup = m['pickup_x'], m['pickup_y'], m['pickup_yaw']; now = self.nav.now
        self.set('TO_LOAD', 'DRIVING', 'DEPARTED'); ok, why, _ = yield from self.go('undock')
        if ok: ok, why, _ = yield from self.go('drive', self.pickup)
        if not ok: return (yield from self.fail(why, False))
        # [플로우차트 1쪽] "적재 위치로 가서 싣는다". loaded가 없으면 4초 더미, 있으면(실물용) 사람이 누를 때까지 기다린다
        self.set('LOADING', 'WAITING', 'ARRIVED')
        if self.loaded is None: yield from self.wait(LOADING_S)
        else:
            while not self.loaded(): self.look(); yield
        self.cargo = True; self.d.update(status='배송중', departed_at=now()); why = ''
        while True:
            # [플로우차트 1쪽] "웹캠이 연결돼 있는가?"부터 "도착했는가?"까지. 구역을 고르고 바꾸는 일은 go(follow=True)가 한다
            self.set('TO_WORKER', 'DRIVING', why or 'LOADED'); ok, w, zone = yield from self.go('drive', follow=True)
            if w == 'CENTER_BLOCKED':
                why = yield from self.around(zone)
                if why == 'ZONE_MISMATCH': continue
                if why != 'ARRIVED' and why not in NOT_HERE: return (yield from self.fail(why, True))
            elif not ok: return (yield from self.fail(why if w == 'PERSON_NOT_SEEN' and why else w, True))
            # [플로우차트 1쪽] "표식을 확인한다"
            else: why = yield from self.ask(zone)
            self.visited.append(zone)
            if why == 'ARRIVED': break
            # [플로우차트 1쪽] "호출자인가?"의 아니오 → 남은 구역. 다른 번호(WRONG_MARKER)도 똑같이 다룬다 (b, f와 합의 필요)
            self.goal.not_here(now(), zone)
        # [플로우차트 1쪽] "도착을 기록한다" → "물건을 내리고 복귀한다". 뒤의 순서는 4쪽
        self.d.update(status='도착', arrived_at=now()); out = yield from self.handover()
        # [플로우차트 4쪽] "관제에 내림 확인이 없다고 알린다". 배송은 실패로 남긴다
        if out == 'NO_RECEIPT': return (yield from self.fail(out, True))
        # [플로우차트 4쪽] "전달 완료와 확인 방법을 기록한다". 확인 방법은 DB가 아니라 mission/state의 reason으로 나간다
        self.cargo = False; self.d.update(status='완료', completed_at=now()); yield from self.home()

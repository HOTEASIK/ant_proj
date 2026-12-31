"""구역에 도착한 뒤 ArUco 인식(담당 b)에 넘기고 결과를 받는 약속. 인식과 접근 이동은 여기서 하지 않는다. ROS를 쓰지 않는다.

보내는 값 approach/request:  {"id": "...", "do": "start", "marker_id": 7, "zone": "상하차 구역"}   도착하면 한 번
                             중점에 물체가 있어 꼭짓점에 섰으면 "spot": 1, "spots": 3, "spin": true가 더 붙는다. 인식이 그 자리에서 360도 돌며 찾는다
                             {"id": "...", "do": "cancel"}                                      정지했거나 시간이 넘었을 때
받는 값   approach/result:   {"id": "...", "reason": "ARRIVED"}      ARRIVED 호출자를 찾음 / NO_MARKER, MARKER_LOST, WRONG_MARKER 이 구역에 없음 / CANCELED
id는 요청마다 새로 정한다. 받은 id를 그대로 돌려줘야 하고, 다른 id의 답은 버린다(앞 구역의 늦은 답이 다음 구역에 쓰이지 않게).
이름과 이유는 docs/standards/인터페이스.md의 follow_and_verify를 따른다. 모두 [제안]이며 b와 합의해야 한다.
"""
REASONS = ('ARRIVED', 'NO_MARKER', 'MARKER_LOST', 'WRONG_MARKER', 'CANCELED')
TIMEOUT_S, CANCEL_S = 270.0, 8.0                 # follow_timeout_s. 취소의 답을 기다리는 시간 [제안]


class Approach:
    def __init__(self, send, stop): self.send, self.stop, self.n = send, stop, 0; self.reset()

    # 임무를 새로 시작할 때
    def reset(self): self.id = self.answer = self.canceled = None; self.failed = False

    def got(self, m):
        """받은 결과 하나. 지금 요청의 답이 아니면 버린다."""
        if isinstance(m, dict) and self.id and m.get('id') == self.id and m.get('reason') in REASONS: self.answer = m['reason']

    def cancel(self):
        if self.id: self.send(dict(id=self.id, do='cancel'))

    def step(self, t, locked, mission_id, marker_id, zone, spot=None):
        """도착한 구역에 서 있는 동안 계속 부른다. 결과의 이유, 아직이면 None. failed가 되면 사람이 대신 답한다."""
        if self.failed: return None
        if locked:                                                              # 정지하면 접근도 취소하고, 풀리면 새로 요청한다
            self.cancel(); self.id = self.answer = self.canceled = None; return None
        if self.id is None:
            self.n += 1; self.id, self.answer, self.canceled, self.since = f'{mission_id}:{self.n}', None, None, t
            self.send(dict(id=self.id, do='start', marker_id=marker_id, zone=zone, **(dict(spot, spin=True) if spot else {}))); return None
        if self.answer:
            out, timed_out = self.answer, self.canceled is not None; self.id = self.answer = self.canceled = None
            if out == 'CANCELED' and not timed_out: self.failed = True; return None         # 부르지 않은 취소: 까닭을 모르므로 사람에게 묻는다
            return 'MARKER_LOST' if out == 'CANCELED' else out
        if self.canceled is None:
            if t - self.since >= TIMEOUT_S: self.canceled = t; self.cancel()
        elif t - self.canceled >= CANCEL_S: self.id, self.failed = None, True; self.stop()          # 취소의 답이 없으면 b가 아직 로봇을 움직일 수 있다. 새 목표를 보내지 않고 잠근다

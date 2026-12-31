"""호출한 뒤 사람들이 구역을 옮길 때, AMR이 어느 구역의 정차 위치로 갈지 정한다. ROS를 쓰지 않는다. 규칙은 설계.md.

웹캠은 누가 호출했는지 모른다. 그래서 호출한 순간 그 구역에 있던 사람을 모두 후보로 두고 따라간다.
"""
import math
from dataclasses import dataclass, field

SEEN, LOST = 'SEEN', 'LOST'     # 지금 보임 / 누구인지 확실하지 않음. 잠깐 가려진 사람은 update에 넣지 않는다


@dataclass(frozen=True)
class Zone:
    name: str
    box: tuple                  # 경계 x_min, y_min, x_max, y_max (m)
    stop: tuple                 # 정차 위치 x, y, yaw


@dataclass
class Person:
    zone: str = None            # 지금 있다고 보는 구역
    next: str = None            # 옮겨 가는 중으로 보이는 구역과 그때부터의 시각
    since: float = 0.0
    last: float = None          # 지금 구역에서 마지막으로 본 시각
    xy: tuple = None            # 마지막으로 본 위치
    lost: bool = False
    guess: bool = False         # 경계 가까이 있어 옆 구역으로 넘긴 사람
    checked: bool = False       # AMR이 가서 호출자가 아님을 확인함


@dataclass
class Decision:
    zone: str                   # None이면 갈 곳이 없음 → 관제에 알림
    stop: tuple
    reason: str
    unsure: bool
    count: dict = field(default_factory=dict)      # 구역마다 아직 확인하지 않은 후보 수


class ZoneGoal:
    def __init__(self, zones, settle_s=2.0, person_stay_s=10.0, max_visits=3, error_m=0.3):
        self.error_m = error_m; self.zones = {z.name: z for z in zones}; self.settle_s, self.person_stay_s, self.max_visits = settle_s, person_stay_s, max_visits

    def zone_of(self, xy):
        return next((z.name for z in self.zones.values() if z.box[0] <= xy[0] <= z.box[2] and z.box[1] <= xy[1] <= z.box[3]), None)

    # [플로우차트 1쪽] "그 구역에 있던 사람을 모두 후보로 기억한다". 웹캠은 누가 호출했는지 모르므로 한 명을 고르지 않는다.
    def call(self, t, zone, people):
        """호출을 받았다. people: 번호 → 지금 보이는 위치. 그 구역에 있는 사람이 후보가 된다."""
        self.called = self.zones[zone].name; self.now = None; self.closed, self.visits = set(), 0
        self.people = {k: Person(zone, last=t, xy=xy) for k, xy in people.items() if self.zone_of(xy) == zone}; self.others = {}

    # [플로우차트 1쪽] "호출자인가?"의 아니오. 확인한 구역을 닫고 센다. 3곳을 셌으면 _pick이 None을 돌려준다.
    def not_here(self, t, zone):
        """zone에 가서 확인했지만 호출자가 없었다."""
        self.closed.add(zone); self.visits += 1; self.now = None
        for p in self.people.values():
            if p.zone != zone or p.checked: continue
            to = p.next or self._beside(p, zone)                                                # 확인하는 사이 옮겨 가는 중이던 사람, 경계 가까이 있던 사람은 옆 구역에 있을 수 있다
            if to and not (to in self.closed and self._out(p, zone) <= self.error_m): p.zone, p.next, p.guess = to, None, self._out(p, zone) <= self.error_m
            else: p.checked = True

    def _beside(self, p, zone):
        """위치 오차 안에 있는 옆 구역. 이미 확인한 구역은 뺀다."""
        return next((z for z in self.zones if z != zone and z not in self.closed and self._out(p, z) <= self.error_m), None)

    def _out(self, p, zone):
        """마지막으로 본 위치가 구역에서 벗어난 거리 m. 안이면 0"""
        b = self.zones[zone].box; return math.hypot(max(b[0] - p.xy[0], 0, p.xy[0] - b[2]), max(b[1] - p.xy[1], 0, p.xy[1] - b[3]))

    # [플로우차트 1쪽] "가는 동안 후보의 구역이 바뀌었는가?"의 "새 구역에서 2초". 후보는 settle_s(2초), 새로 나타난 사람은 person_stay_s(10초)를 stay로 받는다.
    def _move(self, t, p, xy, stay):
        z = self.zone_of(xy); p.xy = tuple(xy)
        if p.guess and self._out(p, p.zone) <= self.error_m: return                             # 경계에 그대로 서 있으면 넘긴 구역에 있다고 계속 본다
        p.guess = False
        if z is None: p.next = None
        elif z == p.zone: p.next, p.last = None, t
        elif z != p.next: p.since = t if p.next or p.last is None else p.last; p.next = z       # 가려져 있던 동안도 이전 구역을 떠난 시간으로 친다
        if p.next and t - p.since >= stay: p.zone, p.next, p.last = z, None, t

    def update(self, t, seen, robot, camera_ok=True):
        """seen: 번호 → (위치, SEEN 또는 LOST). 어느 구역으로 갈지 돌려준다."""
        # [플로우차트 1쪽] "웹캠이 연결돼 있는가?". 아니오면 사람의 구역을 그대로 두므로 마지막으로 정한 구역이 유지된다.
        if camera_ok:
            for k, (xy, state) in seen.items():
                p = self.people.get(k) or self.others.setdefault(k, Person()); p.lost = state == LOST
                if not p.lost: self._move(t, p, xy, self.settle_s if k in self.people else self.person_stay_s)
            for k in [k for k in self.others if k not in seen]: del self.others[k]
        else:
            for p in [*self.people.values(), *self.others.values()]: p.next, p.last = None, None if p.last is None else t                # 안 보이는 동안은 머문 시간으로 치지 않는다
        for p in self.people.values():                                                          # 확인이 끝난 구역에 새 후보가 들어오면 다시 연다
            if not p.checked: self.closed.discard(p.zone)
        # [플로우차트 1쪽] "확인하지 않은 후보가 있는가?"에 쓰는 수
        count = {z: sum(p.zone == z and not p.checked for p in self.people.values()) for z in self.zones}
        self.now = self._pick(count, robot)
        lost = any(p.lost for p in self.people.values() if p.zone == self.now and not p.checked)
        # 이 이유는 Decision에만 담긴다. mission.py는 zone과 stop만 쓰므로 CCTV_UNKNOWN은 아직 mission/state로 나가지 않는다.
        reason = 'CCTV_UNKNOWN' if not camera_ok else 'PERSON_NOT_SEEN' if self.now is None or not count[self.now] else 'ZONE_MISMATCH' if self.now != self.called else 'ACCEPTED'
        return Decision(self.now, self.zones[self.now].stop if self.now else None, reason, not camera_ok or lost or not self.now or not count[self.now], count)

    def _pick(self, count, robot):
        # [플로우차트 1쪽] "확인한 구역이 3곳보다 적은가?"의 아니오
        if self.visits >= self.max_visits: return None
        near = lambda z: math.dist(robot[:2], self.zones[z].stop[:2]); most = max(count.values())
        # [플로우차트 1쪽] "후보가 가장 많은 구역을 고른다". 같은 수면 가던 구역이 먼저이고, 가던 구역이 없을 때 AMR과 가까운 쪽이다.
        if most:
            if self.now and count[self.now] == most: return self.now                             # 같은 수면 가던 곳을 바꾸지 않는다
            return min((z for z in count if count[z] == most), key=near)
        # [플로우차트 1쪽] "호출한 구역 → 새로 10초 머문 사람의 구역 순서로 고른다". 둘 다 없으면 None(못 찾음)
        if self.called not in self.closed: return self.called
        new = {p.zone for p in self.others.values() if p.zone} - self.closed
        return self.now if self.now in new else min(new, key=near, default=None)

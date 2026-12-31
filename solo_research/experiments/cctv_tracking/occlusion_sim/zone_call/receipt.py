"""물건을 내렸다는 확인. '로직 요약.drawio'의 C1-3과 플로우차트.md 13번을 따른다. ROS를 쓰지 않는다.

앞 범퍼를 짧게 두 번 밀기 → 5초 뒤 출발 (그 사이 다시 밀거나 '아직 내리는 중'을 누르면 보류)
정해 둔 동작(모션)을 인식함 → 범퍼와 같이 5초 뒤 출발. 인식은 다른 프로그램이 하고 여기서는 신호만 받는다
화면의 '모두 내렸습니다' → 바로 출발          3분 동안 확인이 없으면 NO_RECEIPT
범퍼 규칙과 값은 prototype/bump.py의 것을 그대로 쓴다.
"""
import sys
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parents[4] / 'prototype'))
from bump import BumpConfirm  # noqa: E402

# [플로우차트 4쪽] "3분이 지났는가?"
RECEIPT_TIMEOUT_S = 180.0                       # receipt_timeout_s. 보류할 때마다 처음부터 다시 잰다
PRESSED = ('bump_front_center',)                # 앞 범퍼 3곳은 구별하지 않으므로 하나로 넘긴다


class Receipt:
    def __init__(self, t): self.since, self.pressed, self.out, self.reason, self.rule = t, False, None, 'UNLOAD_PENDING', BumpConfirm(); self.rule.step(t, (), True)

    @property
    def leaving(self): return self.rule.pending is not None

    def left(self, t):
        """출발까지 남은 시간 s. 출발을 기다리는 중이 아니면 None"""
        return self.rule.left(t)

    def bump(self, t, pressed):
        """앞 범퍼 값이 올 때마다 부른다. 타이머에서만 보면 짧게 민 것을 놓친다."""
        # [플로우차트 4쪽] "앞 범퍼를 짧게 두 번 밀었는가?". PENDING: 두 번 밀어 5초를 세기 시작, CANCELED: 그 사이 다시 밂, CONFIRMED: 5초가 지남
        self.pressed = pressed; e = self.rule.step(t, PRESSED if pressed else (), True)
        if e == 'PENDING': self.reason = 'RECEIVED_BUMPER'
        elif e == 'CANCELED': self._held(t)
        elif e == 'CONFIRMED': self.out = self.reason

    def motion(self, t):
        """정해 둔 동작을 알아봤다는 신호. 잘못 알아볼 수 있으므로 5초를 기다리고 보류를 받는다. 이미 출발을 기다리면 무시한다."""
        if self.out or self.leaving: return False
        self.rule.pending, self.rule.first, self.reason = t, None, 'RECEIVED_MOTION'; return True

    # [플로우차트 4쪽] "화면에서 내림을 확인했는가?"의 예. out을 바로 정하므로 5초 기다림이 없다
    def done(self, t): self.reason = self.out = 'RECEIVED'

    def hold(self, t):
        """'아직 내리는 중'. 출발을 기다리는 동안에만 받는다."""
        if not self.leaving: return False
        self.rule.pending = self.rule.first = None; self._held(t); return True

    # [플로우차트 4쪽] "출발을 보류하고 3분을 다시 잰다"
    def _held(self, t): self.since, self.reason = t, 'UNLOAD_HELD'

    def step(self, t):
        """RECEIVED, RECEIVED_BUMPER, RECEIVED_MOTION, NO_RECEIPT 또는 None(아직)"""
        if not self.out: self.bump(t, self.pressed)
        # 출발을 기다리는 5초 동안에는 시간이 넘어도 NO_RECEIPT로 보지 않는다
        if not self.out and not self.leaving and t - self.since >= RECEIPT_TIMEOUT_S: self.reason = self.out = 'NO_RECEIPT'
        return self.out

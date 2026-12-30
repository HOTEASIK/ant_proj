"""범퍼로 '다 내렸음'을 알리는 후보 규칙. ROS 없이 시험할 수 있게 분리했다.
  짧게 두 번 밀기 -> 5초 대기(PENDING) -> 확정(CONFIRMED). 대기 중 다시 밀면 취소."""
FRONT = {'bump_front_left', 'bump_front_center', 'bump_front_right'}
class BumpConfirm:
    SETTLE = 2.0      # 멈춘 뒤 이 시간 동안은 무시
    MAX_PUSH = 1.0    # 이보다 길면 기대거나 물건이 닿은 것으로 봄
    GAP = (0.15, 2.0) # 두 번 사이의 간격
    GRACE = 1.0       # 두 번째 직후 한 번 더 민 것은 취소로 보지 않음
    WAIT = 5.0        # 출발 전 취소할 수 있는 시간
    def __init__(self): self.reset()
    def reset(self): self.armed_at = self.down = self.first = self.pending = None
    def left(self, t): return None if self.pending is None else max(0., self.WAIT-(t-self.pending))
    def step(self, t, frames, armed):
        """frames: 지금 눌린 범퍼 이름들. armed: 수령 대기 중이고 멈춰 있고 잠기지 않음"""
        if not armed: self.reset(); return None
        if self.armed_at is None: self.armed_at = t
        on = bool(FRONT & set(frames)); ev = None
        if t-self.armed_at < self.SETTLE: self.down = 'ignore' if on else None; return None
        if on and self.down is None:
            self.down = t
            if self.pending is not None and t-self.pending > self.GRACE:
                self.pending = self.first = None; self.down = 'ignore'; return 'CANCELED'
        elif not on and self.down is not None:
            d, self.down = self.down, None
            if d != 'ignore' and self.pending is None and t-d <= self.MAX_PUSH:
                if self.first is not None and self.GAP[0] <= d-self.first <= self.GAP[1]: self.pending, self.first = t, None; return 'PENDING'
                self.first = t
        if self.pending is not None and t-self.pending >= self.WAIT and not on:
            self.reset(); return 'CONFIRMED'
        return ev

"""시험에서 사람을 대신한다: 물건을 내리는 작업자와, 반납한 짐을 내리는 적재 담당."""
PUSH = ((0., .2), (.6, .8))                     # 앞 범퍼를 짧게 두 번 미는 때 (누름, 뗌) s
HOW = ('bumper', 'button', 'hold', 'none')      # 발로 두 번, 화면 버튼, 두 번 밀고 보류했다가 다시 두 번, 아무것도 안 함


class Helper:
    def __init__(self, how='button', loader=True, unload_s=4.0): self.how, self.loader, self.unload_s, self.phase, self.at, self.held = how, loader, unload_s, None, 0., None

    def __call__(self, m, t):
        """주기마다 부른다. m: Mission"""
        if m.phase != self.phase: self.phase, self.at, self.held = m.phase, t, None
        s = t - self.at
        if m.phase == 'HANDOVER':
            if self.how == 'button':
                if s >= self.unload_s and m.receipt: m.confirm_receipt(m.d['_id'], m.requester)
            # push: 두 번 밀기를 시작하는 때. 보류한 뒤에는 3초 쉬고 다시 두 번 민다
            elif self.how in ('bumper', 'hold'):
                push = self.unload_s if self.held is None else self.held + 3
                holding = self.how == 'hold' and self.held is None and 0 <= s - push - 3 < .2       # 두 번 민 뒤 약 2초에 다시 민다
                m.bump(t, holding or any(a <= s - push < b for a, b in PUSH))
                if self.how == 'hold' and self.held is None and s > push + 3.5: self.held = s
        # [플로우차트 4쪽] "적재 담당이 '짐 내림 완료'를 누른다". loader=False면 누르지 않는다
        elif m.phase == 'UNLOADING' and self.loader and s >= self.unload_s: m.confirm_unload(m.d['_id'], 'LOADER:1')

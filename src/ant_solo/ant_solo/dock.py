"""공통 3. 충전독에 넣기."""

DOCK_STATUS_WAIT_S = 2.0  # dock_status는 1초에 한 번 와서 조금 늦게 바뀐다


def dock(r):
    """충전독에 붙는다. 실패하면 dock_retry_max번까지 다시 한다.

    돌려주는 값: (성공, 이유)
    """
    for _ in range(r.p.dock_retry_max):
        # 도킹을 시키고 끝나기를 기다린다
        r.send_dock('dock')
        start_time = r.now()
        while r.dock_busy() and r.now() - start_time < r.p.dock_timeout_s:
            yield

        # 제한 시간을 넘겼으면 취소한다
        r.cancel_dock()

        # 정말 붙었는지 센서(dock_status)로 확인한다
        start_time = r.now()
        while r.docked is not True and r.now() - start_time < DOCK_STATUS_WAIT_S:
            yield

        if r.docked is True:
            return True, ''

    return False, 'DOCK_FAILED'

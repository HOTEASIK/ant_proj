"""공통 2. 충전독에서 빼기."""

DOCK_STATUS_WAIT_S = 2.0  # dock_status는 1초에 한 번 와서 조금 늦게 바뀐다


def undock(r):
    """충전독에서 나온다. 돌려주는 값: (성공, 이유)"""
    # 이미 나와 있으면 할 일이 없다
    if r.docked is False:
        return True, ''

    # 언독을 시키고 끝나기를 기다린다
    r.send_dock('undock')
    start_time = r.now()
    while r.dock_busy() and r.now() - start_time < r.p.dock_timeout_s:
        yield

    # 제한 시간을 넘겼으면 취소한다. 이미 끝났으면 아무 일도 없다
    r.cancel_dock()

    # 정말 빠졌는지 센서(dock_status)로 확인한다
    start_time = r.now()
    while r.docked is not False and r.now() - start_time < DOCK_STATUS_WAIT_S:
        yield

    if r.docked is False:
        return True, ''
    return False, 'UNDOCK_FAILED'

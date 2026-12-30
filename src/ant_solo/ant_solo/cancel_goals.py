"""공통 9. 진행 중인 목표 취소."""


def cancel_goals(r, timeout_s=3.0):
    """모든 목표를 취소하고, 정말 끝났는지 확인한다.

    돌려주는 값: 모두 끝났으면 True, 제한 시간을 넘기면 False
    """
    r.cancel_all()
    start_time = r.now()

    # 취소를 요청했다고 바로 끝나지 않는다. 끝난 것을 확인할 때까지 기다린다
    while r.goals_active():
        if r.now() - start_time >= timeout_s:
            return False
        yield

    return True

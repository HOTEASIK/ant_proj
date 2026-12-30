"""공통 4. 멈춘 AMR의 위치 확인."""

UPDATE_PERIOD_S = 1.0  # AMCL에 다시 추정하라고 요청하는 간격


def localize_check(r, timeout_s=None):
    """위치를 다시 찾을 때까지 기다린다. 돌려주는 값: (성공, 이유)

    일치율이 0.8 이상으로 1초 이어지면 찾은 것으로 본다.
    """
    p = r.p
    if timeout_s is None:
        timeout_s = p.loc_recover_timeout_s

    start_time = r.now()
    last_request = -1e9  # 아주 옛날 시각. 처음에 바로 요청하게 한다

    while r.now() - start_time < timeout_s:
        # 위치가 나오고, 일치율이 충분히 오래 좋으면 성공
        if r.pose() is not None and r.match_for(p.loc_match_resume) >= p.loc_match_time_s:
            return True, ''

        # AMCL은 로봇이 멈춰 있으면 스스로 다시 추정하지 않는다. 그래서 요청한다
        if r.now() - last_request >= UPDATE_PERIOD_S:
            r.nomotion_update()
            last_request = r.now()
        yield

    return False, 'LOST'

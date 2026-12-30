"""안전 감시의 순서 (A4). safety_watch.py가 0.05초마다 한 걸음씩 진행한다."""
from .cancel_goals import cancel_goals
from .localize_check import localize_check

BATTERY_HYSTERESIS = 0.05  # 이만큼 다시 충전돼야 '부족' 표시를 지운다


def watch(r):
    """끝나지 않고 계속 감시한다. yield마다 멈췄다가 다음 차례에 이어서 한다."""
    p = r.p
    was_locked = None
    low_battery = False

    while True:
        # 1) 방금 잠겼는가 (정지 버튼, PC 신호 끊김)
        #    잠그는 일은 로봇 안의 정지 잠금 노드가 이미 했다. 여기서는 남은 목표를 취소한다
        if r.locked and was_locked is False:
            r.event(r.lock_reason())
            yield from cancel_goals(r)
        was_locked = r.locked

        # 2) 위치를 잃었는가. 다시 찾아 보고, 못 찾으면 잠근다
        ready = r.map_status == 'READY' and r.locked is False
        if ready and r.match_low_for(p.loc_match_min) >= p.loc_match_time_s:
            r.event('LOST')
            found, _ = yield from localize_check(r)
            if found:
                r.event('LOC_OK')
            else:
                r.lock('LOST')
                yield from cancel_goals(r)

        # 3) 관제 담당자가 재개를 승인했는가
        #    이미 풀려 있으면 아무것도 하지 않는다. 달리던 목표를 취소하면 안 된다
        approved_by = r.take_resume()
        if approved_by and r.locked is not False:
            yield from resume(r)
            was_locked = r.locked

        # 4) 한 구간이 너무 오래 걸리는가
        if r.driving_for() > p.leg_timeout_s:
            r.event('TIMEOUT')
            yield from cancel_goals(r)

        # 5) 배터리가 방금 부족해졌는가. 같은 일을 되풀이해 알리지 않는다
        if r.battery is not None:
            minimum = p.battery_min(0.0)
            if not low_battery and r.battery < minimum:
                low_battery = True
                r.event('LOW_BATTERY')
            elif r.battery > minimum + BATTERY_HYSTERESIS:
                low_battery = False

        # 6) 임무 취소 요청이 왔는가 (권한은 서비스에서 이미 확인했다)
        if r.take_cancel():
            r.event('CANCELED')
            yield from cancel_goals(r)

        yield


def resume(r):
    """잠금을 푼다. 순서가 중요하다: 상태 확인 → 옛 목표 취소 → 잠금 풀기"""
    # 지도와 위치가 정상이어야 한다
    position_ok = (r.map_status == 'READY' and r.match is not None
                   and not r.match_stale() and r.match >= r.p.loc_match_resume)
    if not position_ok:
        r.event('RESUME_FAILED:LOST')
        return

    # 옛 목표가 남은 채 풀면 로봇이 갑자기 출발한다
    canceled = yield from cancel_goals(r)
    if not canceled:
        r.event('RESUME_FAILED:CANCEL')
        return

    unlocked = yield from r.unlock()
    r.event('RESUMED' if unlocked else 'RESUME_FAILED:COMM_LOST')

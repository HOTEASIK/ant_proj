"""A2 순서 시험: 가짜 로봇으로 도면의 갈림길을 하나씩 지난다."""
import math
import numpy as np
from fake_robot import Fake
from test_core import arena
from ant_solo.dock import dock
from ant_solo.drive_logic import drive
from ant_solo.params import Params
from ant_solo.undock import undock

A, B = (.7, 1., 1.57), (2.3, 7.6, 1.57)
fixed = lambda x, y, r, a=0, b=1e9: (lambda t: (x, y, r) if a <= t < b else None)


def make(*things, start=A, **k): return Fake(Params(**k), arena(), start, things)
def arrived(r, goal=B): return math.dist(r.x[:2], goal[:2]) <= .06


def test_clear_run(): r = make(); assert r.finish(drive(r, B)) == (True, 'ARRIVED') and arrived(r) and r.t < 160


def test_refuse_to_depart():
    for k, v, why in (('battery', .05, 'LOW_BATTERY'), ('battery', None, 'LOW_BATTERY'), ('map_status', 'LOADING', 'NO_MAP'), ('locked', True, 'STOP_CMD'), ('locked', None, 'STOP_CMD'), ('match', .5, 'LOST')):
        r = make(); r.set_match(1.); setattr(r, k, v); assert r.finish(drive(r, B)) == (False, why); assert np.allclose(r.x, A)


def test_depart_waits_for_person(): r = make(fixed(.7, 1.45, .1, 0, 110)); assert r.finish(drive(r, B))[0] and r.beeps >= 2 and r.log[1][0] == '경로 요청'
def test_depart_calls_human_but_keeps_waiting(): r = make(fixed(.7, 1.45, .1, 0, 140)); assert r.finish(drive(r, B))[0] and ('사람 호출', 'OBSTACLE') in r.log
def test_no_path(): r = make(); r.grid = arena(.45); assert r.finish(drive(r, B)) == (False, 'NO_PATH')
def test_detour_around_box(): r = make(fixed(1.55, 3.2, .2)); assert r.finish(drive(r, B))[0] and r.min_gap > .05 and r.blocked_count == 0 and len(r.asked) >= 2


def test_person_passes_then_continue():
    r = make(lambda t: (.3 + .5 * (t - 105), 3.0, .15) if 105 < t < 110.5 else None); assert r.finish(drive(r, B))[0] and r.min_gap > 0 and r.blocked_count == 0


def test_gap_blocked_turns_back_then_goes():
    r = make(fixed(2.45, 4.85, .35, 0, 170)); assert r.finish(drive(r, B))[0]; assert '재시도 대기' in r.states() and 1 <= r.blocked_count < 3 and r.min_gap > 0


def test_gap_blocked_forever_fails_after_three():
    r = make(fixed(2.45, 4.85, .35)); assert r.finish(drive(r, B)) == (False, 'BLOCKED'); assert r.blocked_count == 3 and r.min_gap > 0 and r.x[1] < 4


def test_isolated_calls_human():
    r = make(fixed(2.45, 4.85, .35), isolated_timeout_s=100., obstacle_expire_s=1e9); r.can_rotate = lambda: False; assert r.finish(drive(r, B)) == (False, 'ISOLATED') and '고립' in r.states() and r.last_state == '사람 호출'


def test_lost_recovers(): r = make(); r.quality = lambda t: .4 if 110 < t < 118 else .95; assert r.finish(drive(r, B))[0] and ('위치 잃음', 'LOST') in r.log
def test_lost_calls_human(): r = make(); r.quality = lambda t: .4 if t > 110 else .95; assert r.finish(drive(r, B)) == (False, 'LOST') and r.last_state == '사람 호출'
def test_match_goes_silent(): r = make(); r.quality = lambda t: 1.; f = r.set_match; r.set_match = lambda v: f(v) if r.t < 110 else None; assert r.finish(drive(r, B)) == (False, 'LOST')


def test_camera_lost_stops():
    r = make(); r.camera = lambda t: not 112 < t < 120; j = drive(r, B); moved = []
    while r.t < 119: next(j); r.step(); moved.append((r.t, *r.x[:2]))
    m = np.array([q[1:] for q in moved if q[0] > 114.5]); assert np.ptp(m, axis=0).max() < .01; assert r.finish(j)[0]


def test_lock_stops_drive():
    r = make(); j = drive(r, B)
    while r.t < 112: next(j); r.step()
    r.locked = True; assert r.finish(j) == (False, 'STOP_CMD')


def test_hold_and_new_plan():
    r = make(); j = drive(r, B)
    while r.t < 110: next(j); r.step()
    r.hold = True
    for _ in range(60): next(j); r.step()
    x = r.x.copy(); [(next(j), r.step()) for _ in range(40)]; assert np.allclose(x, r.x, atol=.01) and '관제 대기' in r.states()
    i = r.request_plan(B, (), None, False, 0.); r.push = r.ans[i]; r.hold = False; assert r.finish(j)[0] and ('ACK', i) in r.log


def test_pushed_off_path():
    r = make(); j = drive(r, B)
    while r.t < 118: next(j); r.step()
    r.x[0] += .5; assert r.finish(j)[0] and ('경로 이탈', 'OFF_PATH') in r.log


def test_unseen_object_blocks():                         # 카메라가 못 보는 가까운 물체에 충돌 방지가 걸린 경우
    r = make(); r.stuck = lambda t: 115 < t < 140; assert r.finish(drive(r, B))[0] and '막힘' in r.states()


def test_group_leaves_it_to_control():
    r = make(fixed(2.45, 4.85, .35)); assert r.finish(drive(r, B, ('robot3', 'robot4')))[1] in ('BLOCKED', 'NO_PATH') and '재시도 대기' not in r.states()


def test_dock_and_undock():
    r = make(); assert r.finish(undock(r)) == (True, ''); assert r.finish(dock(r)) == (True, ''); r.dock_ok = False; assert r.finish(undock(r)) == (False, 'UNDOCK_FAILED'); r.docked = False; assert r.finish(dock(r)) == (False, 'DOCK_FAILED')

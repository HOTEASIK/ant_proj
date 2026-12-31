"""receipt.py 시험: 물건을 내렸다는 확인. 앞 범퍼를 두 번 밀거나 화면 버튼을 누른다."""
# 플로우차트에서 보는 곳: 4쪽의 내림 확인
from receipt import Receipt


def play(presses=(), buttons=(), until=30., r=None):
    """presses: (누른 시각, 뗀 시각), buttons: (시각, 'done' 또는 'hold'). 도착은 0초. (끝난 시각, 결과, 지나온 이유)를 돌려준다."""
    r = r or Receipt(0.); why = [r.reason]
    for i in range(round(until * 50)):
        t = i / 50; r.bump(t, any(a <= t < b for a, b in presses))
        for at, k in buttons:
            if abs(at - t) < 1e-6: getattr(r, k)(t)
        out = r.step(t)
        if r.reason != why[-1]: why.append(r.reason)
        if out: return t, out, why
    return None, None, why


def test_two_short_pushes_leave_after_five_seconds():
    t, out, why = play([(3, 3.2), (3.6, 3.8)]); assert out == 'RECEIVED_BUMPER' and 8.7 < t < 9 and why == ['UNLOAD_PENDING', 'RECEIVED_BUMPER']


def test_one_push_is_not_enough(): assert play([(3, 3.2)])[1] is None


def test_pushes_right_after_arrival_are_ignored(): assert play([(.5, .7), (1.1, 1.3)])[1] is None


def test_leaning_on_the_bumper_is_not_a_push(): assert play([(3, 5), (5.5, 7.5)])[1] is None and play([(3, 3.2), (3.6, 5.6)])[1] is None


def test_pushes_too_far_apart_do_not_count_but_the_later_one_starts_again():
    assert play([(3, 3.2), (6, 6.2)])[1] is None and play([(3, 3.2), (6, 6.2), (6.6, 6.8)])[1] == 'RECEIVED_BUMPER'


def test_bouncing_contact_is_one_push(): assert play([(3, 3.1), (3.16, 3.3)])[1] is None


def test_screen_button_finishes_at_once():
    t, out, _ = play(buttons=[(4, 'done')]); assert out == 'RECEIVED' and t < 4.1


def test_third_hurried_push_does_not_hold(): assert play([(3, 3.2), (3.6, 3.8), (4.2, 4.4)])[1] == 'RECEIVED_BUMPER'


def test_push_while_leaving_holds_and_needs_a_new_confirmation():
    t, out, why = play([(3, 3.2), (3.6, 3.8), (6, 6.2)]); assert out is None and why[-1] == 'UNLOAD_HELD'
    t, out, why = play([(3, 3.2), (3.6, 3.8), (6, 6.2), (12, 12.2), (12.6, 12.8)]); assert out == 'RECEIVED_BUMPER' and t > 17


def test_the_holding_push_is_not_counted_as_a_first_push(): assert play([(3, 3.2), (3.6, 3.8), (6, 6.2), (6.6, 6.8)])[1] is None


def test_hold_button_works_only_while_leaving():
    r = Receipt(0.); assert not r.hold(1.)
    t, out, why = play([(3, 3.2), (3.6, 3.8)], [(6, 'hold')]); assert out is None and why[-1] == 'UNLOAD_HELD'


def test_no_confirmation_times_out_and_holding_restarts_the_clock():
    t, out, _ = play(until=200); assert out == 'NO_RECEIPT' and 179.9 < t < 180.1
    t, out, _ = play([(100, 100.2), (100.6, 100.8), (103, 103.2)], until=300); assert out == 'NO_RECEIPT' and 282.9 < t < 283.1


def test_robot_does_not_leave_while_the_bumper_is_pressed(): assert play([(3, 3.2), (3.6, 3.8), (4.2, 12)], until=11.9)[1] is None


def test_motion_leaves_after_five_seconds_and_can_be_held():
    r = Receipt(0.); assert r.motion(3.) and r.reason == 'RECEIVED_MOTION' and not r.motion(4.) and r.step(7.9) is None and r.step(8.1) == 'RECEIVED_MOTION'
    r = Receipt(0.); r.motion(3.); assert r.hold(5.) and r.step(9.) is None and r.reason == 'UNLOAD_HELD' and r.motion(10.) and r.step(15.1) == 'RECEIVED_MOTION'

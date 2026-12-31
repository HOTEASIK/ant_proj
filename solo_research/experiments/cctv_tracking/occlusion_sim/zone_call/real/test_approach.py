"""approach.py 시험: ArUco 인식에 넘기고 결과를 받는 약속"""
import pytest

from approach import CANCEL_S, TIMEOUT_S, Approach
from test_desk import desk, until  # noqa: F401
from test_places import f  # noqa: F401


@pytest.fixture
def a(): s = []; k = Approach(s.append, lambda: s.append('stop')); k.sent = s; return k


def step(a, t, locked=False): return a.step(t, locked, 'm', 7, '위쪽')


def test_asks_once_and_ignores_answers_to_other_requests(a):
    assert step(a, 0) is None and step(a, 1) is None and a.sent == [dict(id='m:1', do='start', marker_id=7, zone='위쪽')]
    for bad in (dict(id='m:0', reason='ARRIVED'), dict(reason='ARRIVED'), dict(id='m:1', reason='뭐지'), None): a.got(bad)
    assert step(a, 2) is None; a.got(dict(id='m:1', reason='ARRIVED')); assert step(a, 3) == 'ARRIVED'
    step(a, 4); assert a.id == 'm:2'; a.got(dict(id='m:1', reason='ARRIVED')); assert step(a, 5) is None             # 앞 구역의 늦은 답


def test_stop_cancels_and_asks_again_after_release(a):
    step(a, 0); step(a, 1, True); step(a, 2, True); assert a.sent[1:] == [dict(id='m:1', do='cancel')]; a.got(dict(id='m:1', reason='CANCELED')); step(a, 3); assert a.sent[-1]['id'] == 'm:2' and not a.failed


def test_too_long_is_canceled_before_moving_on(a):
    step(a, 0); assert step(a, TIMEOUT_S) is None and a.sent[-1]['do'] == 'cancel'; a.got(dict(id='m:1', reason='CANCELED')); assert step(a, TIMEOUT_S + 1) == 'MARKER_LOST'


def test_no_answer_to_the_cancel_locks_the_robot_and_asks_a_person(a):
    step(a, 0); step(a, TIMEOUT_S); step(a, TIMEOUT_S + CANCEL_S); assert a.sent[-1] == 'stop' and a.failed and step(a, 999) is None


def deliver(desk, reasons):  # noqa: F811
    """reasons의 순서대로 답하는 가짜 인식. 앞 사람이 아래쪽으로 옮긴 것으로 한다"""
    left = list(reasons); desk.approach = Approach(lambda d: d['do'] == 'start' and desk.approach_got.append(d), desk.stop); desk.approach_got = []
    desk.do('call', '위쪽'); until(desk, 'LOADING'); desk.do('loaded'); until(desk, 'APPROACH')
    for _ in range(1500):
        desk.step(); desk.nav.step()
        if desk.approach_got and desk.approach.id == desk.approach_got[-1]['id'] and left and len(desk.approach_got) + len(left) == len(reasons) + 1:
            desk.people.zone = '아래쪽'; [(desk.step(), desk.nav.step()) for _ in range(30)]; desk.approach.got(dict(id=desk.approach.id, reason=left.pop(0)))
        if desk.state()['phase'] == 'HANDOVER': return


def test_not_here_goes_to_the_next_zone_then_motion_sends_it_home(desk):  # noqa: F811
    desk.stop = lambda: None; deliver(desk, ['NO_MARKER', 'ARRIVED']); assert [d['zone'] for d in desk.approach_got] == ['위쪽', '아래쪽'] and desk.state()['phase'] == 'HANDOVER' and desk.approach_got[0]['marker_id'] == 7      # 숫자로 보낸다
    assert desk.do('marker', 'ok') == 'WRONG_PHASE' and desk.do('motion') == ''; desk.step(); assert desk.state()['reason'] == 'RECEIVED_MOTION' and 'hold' in desk.state()['can']; until(desk, ''); assert desk.state()['last'] == '완료'


def test_corner_request_tells_to_spin(a): a.step(0, False, 'm', 7, '위쪽', dict(spot=2, spots=3)); assert a.sent == [dict(id='m:1', do='start', marker_id=7, zone='위쪽', spot=2, spots=3, spin=True)]

"""desk.py 시험: 화면의 버튼으로 배송 한 건을 진행한다. 주행은 test_mission.py의 가짜를 쓴다."""
# 플로우차트에서 보는 곳: 1쪽과 4쪽을 화면 버튼으로 진행하는 부분
import json
import urllib.error
import urllib.request

import pytest

from desk import Desk, ManualPeople, menu, serve, typed
from places import real_db
from test_mission import Nav
from test_places import f  # noqa: F401
from places import load, save_zone


@pytest.fixture
def desk(f):  # noqa: F811
    save_zone(f, load(f)['map'], '아래쪽', (1., 1., 0.)); d = load(f); db, zones = real_db(d); nav = Nav(); nav.locked = False; nav.note = ''; return Desk(db, zones, nav, ManualPeople(zones), home=(1., 0., 0.), dock=False)


def until(desk, phase, s=60):
    for _ in range(int(s * 10)):
        desk.step(); desk.nav.step()
        if desk.state()['phase'] == phase: return
    raise AssertionError(desk.state())


def test_whole_delivery_with_the_buttons(desk):
    assert desk.do('call', '위쪽') == ''; until(desk, 'LOADING'); assert desk.do('receipt') == 'WRONG_PHASE'; assert desk.do('loaded') == ''; until(desk, 'APPROACH'); assert desk.do('marker', 'ok') == ''
    until(desk, 'HANDOVER'); assert 'receipt' in desk.state()['can'] and desk.do('receipt') == ''; until(desk, ''); assert desk.state()['last'] == '완료' and desk.state()['can'] == ['call']


def test_worker_moves_to_another_zone_while_driving(desk):
    desk.do('call', '위쪽'); until(desk, 'LOADING'); desk.do('loaded'); until(desk, 'TO_WORKER'); assert desk.do('moved', '아래쪽') == ''; until(desk, 'APPROACH'); assert desk.state()['going'] == '아래쪽' and ('cancel', None) in desk.nav.log


def test_wrong_person_goes_to_nobody_and_brings_the_load_back(desk):
    desk.do('call', '위쪽'); until(desk, 'LOADING'); desk.do('loaded'); until(desk, 'APPROACH'); desk.do('marker', 'none'); until(desk, 'UNLOADING'); assert desk.do('unload') == ''; until(desk, ''); assert desk.state()['last'] == '실패 (NO_MARKER)'


def test_no_call_while_stopped_or_busy(desk):
    desk.nav.locked = True; assert desk.do('call', '위쪽') == 'STOP_CMD'; desk.nav.locked = False; assert desk.do('call', '없는 곳') == 'NOT_FOUND'; desk.do('call', '위쪽'); assert desk.do('call', '위쪽') == 'WRONG_PHASE'


def test_old_marker_answer_is_not_kept(desk):
    desk.do('call', '위쪽'); until(desk, 'LOADING'); assert desk.do('marker', 'ok') == 'WRONG_PHASE'


def test_bench_only_checks_the_handover(desk):
    desk.nav.locked = True; desk.bench(); desk.step(); assert desk.state()['phase'] == 'HANDOVER' and set(desk.state()['can']) == {'receipt'}
    assert desk.do('resume') == 'WRONG_PHASE'; desk.do('receipt'); desk.step(); desk.step(); assert desk.state()['last'] == 'RECEIVED' and not [k for k, _ in desk.nav.log if k in ('drive', 'dock', 'undock')]


def test_web_needs_the_key_and_stop_goes_straight_through(desk):
    hit = []; desk.stop = lambda: hit.append(1); s = serve(desk, 'KEY', '127.0.0.1', 0); u = f'http://127.0.0.1:{s.server_address[1]}'
    def post(k, **b): return json.loads(urllib.request.urlopen(urllib.request.Request(f'{u}/do?k={k}', json.dumps(b).encode())).read())
    try:
        with desk.lock: assert post('KEY', what='stop') == {'why': ''} and hit == [1]            # 다른 일을 하는 중에도 정지는 바로 된다
        for bad in ('/state?k=no', '/state', '/?k=no'):
            with pytest.raises(urllib.error.HTTPError) as e: urllib.request.urlopen(u + bad)
            assert e.value.code == 403
        with pytest.raises(urllib.error.HTTPError): post('no', what='stop')
        assert json.loads(urllib.request.urlopen(f'{u}/state?k=KEY').read())['zones'] == ['위쪽', '아래쪽'] and post('KEY', what='call', arg='위쪽') == {'why': ''}
    finally: s.shutdown()


def test_whole_delivery_can_be_typed_in_the_terminal(desk):
    stopped = []; desk.stop = lambda: stopped.append(1); z = [k.name for k in desk.zones]
    assert '1=' + z[0] in menu(desk.state()) and typed(desk, '실음') and not desk.job                 # 지금 할 수 없는 말은 거절
    assert typed(desk, '1') == ''; until(desk, 'LOADING'); assert '실음' in menu(desk.state()) and typed(desk, ' 실음 ') == ''; until(desk, 'TO_WORKER')
    assert typed(desk, '2') == ''; until(desk, 'APPROACH'); assert desk.state()['going'] == z[1] and typed(desk, '내림') and typed(desk, '맞음') == ''
    until(desk, 'HANDOVER'); assert typed(desk, '내림') == ''; until(desk, ''); assert desk.state()['last'] == '완료'
    assert not stopped; typed(desk, ''); typed(desk, '정지'); assert len(stopped) == 2               # 그냥 엔터도 정지
    assert typed(desk, '재개') == '' and desk.want_resume and typed(desk, '3') and typed(desk, '아무말')


def test_worker_not_here_can_be_followed_to_the_next_zone_by_hand(desk):
    desk.do('call', '위쪽'); until(desk, 'LOADING'); desk.do('loaded'); until(desk, 'APPROACH'); assert desk.do('moved', '아래쪽') == ''; desk.do('marker', 'none')
    until(desk, 'TO_WORKER'); until(desk, 'APPROACH'); assert desk.state()['going'] == '아래쪽'


def test_object_near_the_robot_is_shown_and_passed_only_by_a_person(desk):
    desk.nav.near, hit = '왼쪽 뒤 0.34 m', []; desk.nav.go_anyway = lambda: hit.append(1) or ''; desk.do('call', '위쪽'); assert '출발 (' not in menu(desk.state())
    desk.nav.note = 'OBSTACLE'; assert 'go' in desk.state()['can'] and '왼쪽 뒤 0.34 m' in menu(desk.state()) and typed(desk, '출발') == '' and hit

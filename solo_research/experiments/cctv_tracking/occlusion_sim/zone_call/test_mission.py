"""mission.py 시험: 임무 순서. 주행은 정해진 시간이 지나면 도착하는 가짜를 쓴다."""
# 플로우차트에서 보는 곳: 1쪽과 4쪽의 순서
from call_data import accept, dummy_db, post_mission, zones
from mission import Mission
from helper import Helper
from zone_goal import SEEN, ZoneGoal

IN = {}


class Nav:
    """한 번에 5초 걸리는 가짜 주행"""
    def __init__(s): s.t = 0.; s.goal = None; s.out = None; s.log = []; s.xy = (2.5, 8.5, 0.); s.locked = False; s.answer = {}; s.docked = True
    def now(s): return s.t
    def pose(s): return s.xy
    def start(s, kind, goal=None): assert s.goal is None, '앞의 주행이 끝나기 전에 새 목표를 보냄'; s.goal = (kind, goal); s.end = s.t + 5; s.out = None; s.log.append((kind, goal))
    def reflex(s, on): s.log.append(('reflex', on))
    def beep(s): s.log.append(('beep', None))
    def cancel(s): s.log.append(('cancel', None)); s.goal = None; s.out = (False, 'CANCELED')
    def result(s): return s.out
    def redirect(s, goal): return False                     # 목표만 바꾸지 못하는 주행. 이때는 취소하고 다시 보낸다
    def step(s):
        s.t += .1
        if s.goal and s.locked: s.goal = None; s.out = (False, 'STOP_CMD')
        elif s.goal and s.t >= s.end:
            s.out = s.answer.get(s.goal[1], (True, 'ARRIVED'))
            if s.goal[1] and s.out[0]: s.xy = s.goal[1]
            s.goal = None


def world(where, n=2, limit=600, hook=None, nav=None, verify=None, worker='button', loader=True):
    """where: 시각 → {번호: 구역 순번}. 1번이 호출자"""
    db = dummy_db(n); q = post_mission(db, 101, 'BOLT-M12', 2, db['zone_list'][where(0)[1]]['name']); r = accept(db, q, 'T0'); Z = zones(db); nav = nav or Nav()
    seen = lambda: {k: (Z[i].stop[:2], SEEN) for k, i in where(nav.t).items()}; g = ZoneGoal(Z); g.call(0., Z[where(0)[1]].name, {k: v[0] for k, v in seen().items()})
    m = Mission(db, r['mission_id'], 'robot4', nav, g, seen, verify or (lambda zone: 'ARRIVED' if zone == Z[where(nav.t)[1]].name else 'WRONG_MARKER')); job = m.run(); helper = Helper(worker, loader)
    while nav.t < limit:
        if hook: hook(nav, m)
        helper(m, nav.t)
        try: next(job)
        except StopIteration: break
        nav.step()
    else: raise AssertionError('끝나지 않음')
    return m, nav, Z, db['delivery_log'][0]


def stops(nav): return [g for k, g in nav.log if k == 'drive']


def test_plain_delivery():
    m, nav, Z, d = world(lambda t: {1: 0, 2: 0}); assert d['status'] == '완료' and [p for p, *_ in m.log] == ['TO_LOAD', 'LOADING', 'TO_WORKER', 'APPROACH', 'HANDOVER', 'HANDOVER', 'TO_DOCK', '']
    assert nav.log[0][0] == 'undock' and nav.log[-1][0] == 'dock' and ('reflex', False) in nav.log and stops(nav)[1] == Z[0].stop and d['robot_id'] and d['departed_at'] and d['arrived_at'] and d['completed_at'] and not d['fail_reason']


def test_zone_changed_before_departure():
    m, nav, Z, d = world(lambda t: {1: 0 if t < 3 else 1}); assert stops(nav)[1] == Z[1].stop and ('cancel', None) not in nav.log and d['status'] == '완료' and d['dest_zone'] == m.zone_id(Z[1].name)


def test_zone_changed_while_driving_cancels_first():
    m, nav, Z, d = world(lambda t: {1: 0 if t < 15 else 1}); k = nav.log.index(('cancel', None)); assert nav.log[k - 1] == ('drive', Z[0].stop) and nav.log[k + 1] == ('drive', Z[1].stop) and d['status'] == '완료'


def test_goes_to_the_other_zone_when_the_caller_is_not_here():
    m, nav, Z, d = world(lambda t: {1: 0 if t < 3 else 1, 2: 0, 3: 0}); assert [s for s in stops(nav)[1:3]] == [Z[0].stop, Z[1].stop] and d['status'] == '완료'


def test_caller_not_found_returns_the_load():
    m, nav, Z, d = world(lambda t: {1: 0}, verify=lambda z: 'NO_MARKER'); assert d['status'] == '실패' and d['fail_reason'] == 'NO_MARKER' and 'TO_RETURN' in [p for p, *_ in m.log] and nav.log[-1][0] == 'dock'


def test_blocked_road_returns_the_load():
    nav = Nav(); nav.answer = {zones(dummy_db(2))[1].stop: (False, 'BLOCKED')}; m, nav, Z, d = world(lambda t: {1: 1}, nav=nav); assert d['fail_reason'] == 'BLOCKED' and nav.log[-1][0] == 'dock'


def test_lost_robot_does_not_move_again():
    nav = Nav(); nav.answer = {zones(dummy_db(2))[1].stop: (False, 'LOST')}; m, nav, Z, d = world(lambda t: {1: 1}, nav=nav); assert d['fail_reason'] == 'LOST' and nav.log[-1] == ('drive', Z[1].stop)


def test_stop_waits_for_release_then_goes_on():
    def hook(nav, m): nav.locked = 16 < nav.t < 40
    m, nav, Z, d = world(lambda t: {1: 0}, hook=hook); assert d['status'] == '완료' and ('TO_WORKER', 'STOPPED', 'STOP_CMD') in m.log and nav.log.count(('drive', Z[0].stop)) == 2


def test_no_new_goal_while_stopped_even_if_the_zone_changes():
    sent = []
    def hook(nav, m): nav.locked = 16 < nav.t < 40; sent.append(len(nav.log)) if 17 < nav.t < 39.9 else None
    m, nav, Z, d = world(lambda t: {1: 0 if t < 20 else 1}, hook=hook); assert len(set(sent)) == 1 and d['status'] == '완료' and nav.log[-2 - 1][1] != Z[0].stop


def test_goal_canceled_by_the_safety_node_just_before_the_lock_is_known():
    def hook(nav, m):
        if nav.goal and 16 < nav.t < 16.15: nav.goal = None; nav.out = (False, 'CANCELED')
        nav.locked = 16.4 < nav.t < 40
    m, nav, Z, d = world(lambda t: {1: 0}, hook=hook); assert d['status'] == '완료' and ('TO_WORKER', 'STOPPED', 'STOP_CMD') in m.log


def test_goal_canceled_without_a_lock_ends_the_mission():
    def hook(nav, m):
        if nav.goal and 16 < nav.t < 16.15: nav.goal = None; nav.out = (False, 'CANCELED')
    m, nav, Z, d = world(lambda t: {1: 0}, hook=hook); assert d['status'] == '실패' and d['fail_reason'] == 'CANCELED'


# ---- 물건 내림 확인과 복귀 (설계도 C1-3) ----
def reasons(m, phase): return [r for p, _, r in m.log if p == phase]


def test_kicking_the_bumper_twice_sends_the_robot_home():
    m, nav, Z, d = world(lambda t: {1: 0}, worker='bumper'); assert d['status'] == '완료' and reasons(m, 'HANDOVER') == ['UNLOAD_PENDING', 'RECEIVED_BUMPER'] and nav.log.count(('beep', None)) == 1 and not m.cargo and nav.log[-1][0] == 'dock' and 'TO_RETURN' not in [p for p, *_ in m.log]


def test_button_sends_the_robot_home():
    m, nav, Z, d = world(lambda t: {1: 0}, worker='button'); assert d['status'] == '완료' and reasons(m, 'HANDOVER') == ['UNLOAD_PENDING', 'RECEIVED'] and nav.log[-1][0] == 'dock'


def test_robot_stays_while_the_worker_holds_it():
    m, nav, Z, d = world(lambda t: {1: 0}, worker='hold'); assert d['status'] == '완료' and reasons(m, 'HANDOVER') == ['UNLOAD_PENDING', 'RECEIVED_BUMPER', 'UNLOAD_HELD', 'RECEIVED_BUMPER']


def test_no_answer_brings_the_load_back_and_waits_for_the_loader():
    m, nav, Z, d = world(lambda t: {1: 0}, worker='none'); assert d['status'] == '실패' and d['fail_reason'] == 'NO_RECEIPT' and d['completed_at'] and not m.cargo
    assert [p for p, *_ in m.log][-5:] == ['TO_RETURN', 'UNLOADING', 'UNLOADING', 'TO_DOCK', ''] and reasons(m, 'UNLOADING') == ['ARRIVED', 'UNLOADED'] and stops(nav)[-2] == m.pickup


def test_robot_does_not_go_charging_until_the_loader_says_it_is_empty():
    try: world(lambda t: {1: 0}, worker='none', loader=False)
    except AssertionError as e: assert '끝나지 않음' in str(e)
    else: raise AssertionError('짐이 남았는데 충전하러 감')


def test_buttons_are_refused_at_the_wrong_time_or_from_the_wrong_person():
    seen = {}
    def hook(nav, m):
        if m.phase == 'LOADING': seen['early'] = m.confirm_receipt(m.d['_id'], '101')
        if m.phase == 'HANDOVER' and 'other' not in seen: seen.update(other=m.confirm_receipt(m.d['_id'], '102'), wrong=m.confirm_receipt('x', '101'), hold=m.hold_departure(m.d['_id'], '101'), unload=m.confirm_unload(m.d['_id'], 'LOADER:1'))
    m, nav, Z, d = world(lambda t: {1: 0}, hook=hook); assert seen == dict(early='WRONG_PHASE', other='NOT_OWNER', wrong='NOT_FOUND', hold='WRONG_PHASE', unload='WRONG_PHASE') and d['status'] == '완료'


# ---- 실물용: 적재와 표식을 사람이 화면에서 확인한다 ----
def test_waits_until_loading_is_confirmed_on_the_screen():
    db = dummy_db(2); q = post_mission(db, 101, 'BOLT-M12', 2, '위쪽 방'); r = accept(db, q, 'T0'); Z = zones(db); nav = Nav(); ok = []; g = ZoneGoal(Z); g.call(0., '위쪽 방', {1: Z[0].stop[:2]})
    answer = []; m = Mission(db, r['mission_id'], 'robot4', nav, g, lambda: {1: (Z[0].stop[:2], SEEN)}, lambda z: answer.pop() if answer else None, loaded=lambda: bool(ok), home=(1., 1., 0.), dock=False); job = m.run()
    def run(s, phase):
        for _ in range(int(s * 10)):
            if next(job, 'end') == 'end': return
            nav.step()
        assert m.phase == phase
    run(100, 'LOADING'); assert not m.cargo; ok.append(1); run(100, 'APPROACH'); assert m.cargo                    # 표식 확인도 답할 때까지 기다린다
    answer.append('ARRIVED'); run(1, 'HANDOVER'); m.confirm_receipt(m.d['_id'], '101'); run(100, '')
    assert m.d['status'] == '완료' and nav.log[-1] == ('drive', (1., 1., 0.)) and 'dock' not in [k for k, _ in nav.log]

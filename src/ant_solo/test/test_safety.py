"""A4 순서와 취소 권한 시험"""
import sqlite3
from ant_solo.params import Params
from ant_solo.robot_base import RobotBase
from ant_solo.safety_logic import watch


class Fake(RobotBase):
    def __init__(s): super().__init__(Params()); s.t = 10.; s.locked = False; s.map_status = 'READY'; s.battery = .9; s.ev = []; s.active = False; s.resume = ''; s.cancel_req = False; s.dt = 0.; s.can_cancel = True; s.q = 1.; s.calls = []; s.set_match(1.)
    now = lambda s: s.t
    pose = lambda s: (0, 0, 0)
    event = lambda s, e: s.ev.append(e)
    lock_reason = lambda s: 'STOP_CMD'
    goals_active = lambda s: s.active
    driving_for = lambda s: s.dt
    nomotion_update = lambda s: s.calls.append('nomo')
    def cancel_all(s): s.calls.append('cancel'); s.active = s.active and not s.can_cancel
    def lock(s, why): s.locked = True; s.calls.append('lock')
    def unlock(s): s.calls.append('unlock'); s.locked = False; yield; return True
    def take_resume(s): v, s.resume = s.resume, ''; return v
    def take_cancel(s): v, s.cancel_req = s.cancel_req, False; return v
    def go(s, j, sec):
        for _ in range(int(sec / .05)): next(j); s.t += .05; s.set_match(s.q)


def test_stop_cancels_goals(): r = Fake(); j = watch(r); r.go(j, 1); r.active = r.locked = True; r.go(j, 1); assert r.ev == ['STOP_CMD'] and not r.active
def test_starts_locked_quietly(): r = Fake(); r.locked = True; r.go(watch(r), 1); assert r.ev == []


def test_resume_cancels_before_unlock(): r = Fake(); r.locked = True; j = watch(r); r.go(j, 1); r.active = True; r.resume = 'OP:900'; r.go(j, 1); assert r.calls == ['cancel', 'unlock'] and r.ev == ['RESUMED']
def test_resume_while_unlocked_keeps_goal(): r = Fake(); j = watch(r); r.go(j, 1); r.active = True; r.resume = 'OP:900'; r.go(j, 1); assert r.active and r.calls == [] and r.ev == []      # 승인이 두 번 와도 달리던 목표는 그대로
def test_resume_refused_if_goal_remains(): r = Fake(); r.locked = True; r.can_cancel = False; j = watch(r); r.go(j, 1); r.active = True; r.resume = 'OP:900'; r.go(j, 5); assert 'unlock' not in r.calls and r.locked
def test_resume_refused_if_lost(): r = Fake(); r.locked = True; r.q = .5; j = watch(r); r.go(j, 1); r.resume = 'OP:900'; r.go(j, 2); assert r.locked and r.ev == ['RESUME_FAILED:LOST']
def test_lost_locks_after_30s(): r = Fake(); j = watch(r); r.go(j, 1); r.q = .5; r.go(j, 20); assert not r.locked; r.go(j, 15); assert r.locked and 'nomo' in r.calls
def test_lost_recovers(): r = Fake(); j = watch(r); r.q = .5; r.go(j, 5); r.q = 1.; r.go(j, 3); assert r.ev == ['LOST', 'LOC_OK'] and not r.locked
def test_leg_timeout(): r = Fake(); j = watch(r); r.dt = 901; r.active = True; next(j); r.dt = 0; r.go(j, 1); assert r.ev == ['TIMEOUT'] and not r.active
def test_low_battery_once(): r = Fake(); j = watch(r); r.battery = .05; r.go(j, 3); assert r.ev == ['LOW_BATTERY']


def test_cancel_rights(tmp_path):
    from ant_solo.safety_watch import may_cancel
    f = str(tmp_path / 'a.db'); c = sqlite3.connect(f); c.execute('CREATE TABLE mission(mission_id, worker_id, result)'); c.executemany('INSERT INTO mission VALUES(?,?,?)', [('m1', '101', None), ('m2', '101', 'SUCCESS')]); c.commit(); c.close()
    assert [may_cancel(f, *a) for a in (('m1', '101'), ('m1', 'OP:900'), ('m1', '102'), ('m2', '101'), ('mx', '101'))] == ['', '', 'NOT_OWNER', 'ALREADY_FINISHED', 'NOT_FOUND']; assert may_cancel('/없음.db', 'm1', '101') == 'NOT_FOUND'

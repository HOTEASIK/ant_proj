"""계산 부분 시험: 경로, 시각, 추종, 장애물 판단"""
import math
import numpy as np
from ant_solo.obstacle import BLOCKED, MOVING, PASSABLE, Watcher, visible
from ant_solo.params import Params
from ant_solo.path_core import Grid, make_plan, ramp, search
from ant_solo.tracker_core import Clock, command, errors

P = Params()


def arena(gap=1.17):
    """3.05 × 8.96 m 방, y = 4.85에 칸막이. 오른쪽에 gap만큼의 틈"""
    o = np.zeros((180, 61), bool); o[[0, -1]] = o[:, [0, -1]] = True; o[97, :int((3.05 - gap) / .05)] = True; return Grid(o, .05, (0., 0.))


def box(x, y, w=.4, seen_from=None): s = np.arange(-w / 2, w / 2 + 1e-9, .025); return np.c_[x + s, np.full(len(s), y - w / 2)]


def test_ramp_reaches_distance():
    for d in (.05, .5, 3.): s, v = ramp(d, .25, .5, .02); assert abs(s[-1] - d) < 1e-6 and v.max() <= .2501 and abs(np.diff(v)).max() <= .5 * .02 + 1e-6


def test_plan_through_gap():
    g = arena(); q = make_plan(g, (.7, 1., -1.57), (2.3, 7.6, 1.57), P); assert q.ok and g.at(q.xyt).min() >= P.path_clear_m - .03
    assert math.dist(q.xyt[-1, :2], (2.3, 7.6)) < .03 and abs(q.xyt[-1, 2] - 1.57) < .01 and (q.vw[:, 0] >= 0).all()
    step = np.hypot(*np.diff(q.xyt[:, :2], axis=0).T).max() / q.step; assert step <= P.plan_vel + .01


def test_plan_reasons():
    assert make_plan(arena(.45), (.7, 1., 0), (2.3, 7.6, 0), P).reason == 'NO_PATH'; assert make_plan(arena(), (.7, 1., 0), (.1, .1, 0), P).reason == 'GOAL_BLOCKED'
    assert make_plan(arena(), (.7, 1., 0), (2.3, 7.6, 0), P, [(2.45, 4.85, .3)]).reason == 'NO_PATH'; assert make_plan(arena(), (.7, 4., 0), (.7, 5.8, 0), P, remaining=1.5).reason == 'DETOUR_TOO_LONG'


def test_plan_starts_near_wall(): assert search(arena(), (.25, 1.), (2., 2.), .3, .5)[0]


def test_detour_misses_box():
    q = make_plan(arena(), (1.5, 1., 1.57), (1.5, 4., 1.57), P, [(1.5, 2.5, .33)]); assert q.ok and np.hypot(*(q.xyt[:, :2] - (1.5, 2.5)).T).min() >= .33 + .29


def test_tracker_converges():
    q = make_plan(arena(), (.7, 1., 0.), (2.3, 7.6, 1.57), P); x = np.array([.62, 1.08, .2]); c = Clock(); v = w = 0.; far = []
    for _ in range(int((q.duration + 3) / .05)):
        ref = q.ref(c.t); ex, ey, _ = errors(x, ref); c.step(.05, 1., ex, P); a, b = command(x, ref, 1., P); v += np.clip(a - v, -.025, .025); w += np.clip(b - w, -.075, .075)
        x += .05 * np.array([v * math.cos(x[2]), v * math.sin(x[2]), w]); far.append(abs(ey)); assert 0 <= a <= P.max_vel
    assert max(far[200:]) < .10 and math.dist(x[:2], (2.3, 7.6)) < P.plan_goal_tol_m


def test_clock_waits_when_far_behind(): c = Clock(); c.step(.1, 1., -.5, P); assert c.t == 0; c.step(.1, .5, 0., P); assert abs(c.t - .05) < 1e-9


def seen(points, path_x=1.5, g=None):
    w = Watcher(P); g = g or arena(); path = np.c_[np.full(60, path_x), 1 + np.arange(60) * .05]; o = None
    for i, q in enumerate(points): o = w.update(i * .2, q, path, (path_x, 1., 1.57), g)
    return o


def test_static_box_passable(): o = seen([box(1.5, 2.6)] * 5); assert o.kind == PASSABLE and o.sure and o.gap_width >= .6 and abs(o.y - 2.6) < .05
def test_narrow_is_blocked(): assert seen([box(1.5, 2.6, 2.0)] * 5).kind == BLOCKED
def test_person_moving(): assert seen([box(1.1 + .1 * i, 2.6, .3) for i in range(5)]).kind == MOVING
def test_off_path_ignored(): assert seen([box(2.5, 2.6)] * 5) is None
def test_map_wall_ignored(): assert seen([np.c_[np.linspace(.5, 1.8, 40), np.full(40, 4.87)]] * 5, 1.5) is None
def test_blind_spot(): assert not visible((0, 0, 0), (.5, 0), P) and visible((0, 0, 0), (1.5, 0), P) and not visible((0, 0, 0), (0, 1.5), P)
def test_battery_min(): assert abs(P.battery_min(3600) - (.1 + 1.3 * 1.15 / 1.78)) < 1e-9

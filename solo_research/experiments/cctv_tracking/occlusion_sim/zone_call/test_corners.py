"""corners.py와 mission.py 시험: 중점에 물체가 있을 때 삼각형의 꼭짓점에서 찾는다. 상자는 로봇 쪽 면만 보이는 가짜 LiDAR로 잰다."""
import math

import numpy as np
import pytest

from corners import EDGE_M, NEAR_M, Corners, dist, step
from mission import Mission
from test_mission import Nav, world
from zone_goal import Zone

Z = Zone('넓은 곳', (0., 0., 3.05, 4.85), (1.6, 2.6, 0.)); REAL = Zone('실제 크기', (0., 0., 3.84, 2.45), (1.92, 1.225, 0.))


def scan(boxes, robot):
    """상자 (x, y, 한 변)마다 로봇에서 보이는 겉의 점"""
    a = np.radians(np.arange(0, 360, .5)); d = np.c_[np.cos(a), np.sin(a)]; best = np.full(len(a), np.inf)
    for x, y, w in boxes:
        with np.errstate(divide='ignore', invalid='ignore'): t = (np.array([[x - w / 2, y - w / 2], [x + w / 2, y + w / 2]])[:, None] - robot[:2]) / d
        lo, hi = t.min(0).max(1), t.max(0).min(1); best = np.where((lo <= hi) & (lo > 0), np.minimum(best, lo), best)
    ok = np.isfinite(best); return d[ok] * best[ok][:, None] + robot[:2]


def make(boxes, zone=Z, robot=(2.4, 4.6, 0.)): s = dict(boxes=boxes, robot=robot); c = Corners([zone], lambda: (scan(s['boxes'], np.array(s['robot'])), s['robot']), lambda q: 9.); c.s = s; return c


def opened(c, zone=Z, who=(.6, .9)): assert not c.blocked(zone.name, 0.) and c.blocked(zone.name, 1.); return c.open(zone.name, who)


def test_free_middle_is_not_blocked():
    c = make([(.3, .3, .3)]); assert not c.blocked(Z.name, 0.) and not c.blocked(Z.name, 5.); c.look = lambda: None; assert not c.blocked(Z.name, 9.)


def test_someone_walking_past_the_middle_is_not_an_obstacle():
    c = make([(1.6, 2.6, .4)]); assert not c.blocked(Z.name, 0.); c.s['boxes'] = []; assert not c.blocked(Z.name, .4); c.s['boxes'] = [(1.6, 2.6, .4)]; assert not c.blocked(Z.name, .8)


@pytest.mark.parametrize('w', [.1, .3, .5, .8])
def test_triangle_holds_the_whole_obstacle_and_leaves_room_to_start(w):
    c = make([(1.6, 2.6, w)]); order = opened(c); q = [c._xy(i) for i in range(3)]; corner = [(1.6 + a * w / 2, 2.6 + b * w / 2) for a in (-1, 1) for b in (-1, 1)]
    for i in range(3):                                                           # 삼각형의 세 변 안쪽에 상자의 네 모서리가 모두 있다
        (ax, ay), (bx, by) = q[i], q[(i + 1) % 3]; assert all((bx - ax) * (y - ay) - (by - ay) * (x - ax) >= 0 for x, y in corner)
    assert all(math.dist(q[i], k) >= NEAR_M for i in order for k in corner) and len(order) >= 2


def test_large_obstacle_fills_the_triangle(): c = make([(1.6, 2.6, .95)]); opened(c); assert c.far[0] == pytest.approx(2 * c.r)


@pytest.mark.parametrize('zone', [Z, REAL])
def test_corners_stay_inside_the_zone(zone):
    c = make([(*zone.stop[:2], .3)], zone, (zone.stop[0] + .6, zone.stop[1] + 1.5, 0.)); order = opened(c, zone); assert len(order) == 3
    assert all(zone.box[0] + EDGE_M <= x <= zone.box[2] - EDGE_M and zone.box[1] + EDGE_M <= y <= zone.box[3] - EDGE_M for x, y, _ in c.info())


def test_only_the_taken_corner_gets_longer():
    c = make([(1.6, 2.6, .4)]); order = opened(c); far = list(c.far); i = next(i for i in order if c._fits(c._xy(i, far[i] + .95))); x, y = c._xy(i); a = c.angle[i]
    c.s.update(boxes=[(1.6, 2.6, .4), (x, y, .3)], robot=(x - 1.2 * math.sin(a), y + 1.2 * math.cos(a), 0.)); assert c.fix(i, 0.) == '' and c.fix(i, 1.) == 'CORNER_MOVED'
    assert c.far[i] > far[i] + .5 and all(c.far[k] == far[k] for k in range(3) if k != i) and math.dist(c._xy(i), (x, y)) >= NEAR_M + .15 and c.fix(i, 2.) == '' and c.fix(i, 3.) == ''


def test_corner_without_room_is_skipped():
    c = make([(*REAL.stop[:2], .3)], REAL, (3.2, 2.2, 0.)); i = opened(c, REAL)[0]; x, y = c._xy(i); c.s.update(boxes=[(x, y, .3)], robot=(1.92, 1.225, 0.)); c.fix(i, 0.); assert c.fix(i, 1.) == 'CORNER_BLOCKED' and c.at(i, (0, 0, 0)) is None


class Map:
    """벽이 없는 지도 (둘레 3.05 x 4.85 m)"""
    res, origin = .05, (0., 0.)
    def __init__(s): y, x = np.mgrid[.025:4.85:.05, .025:3.05:.05]; s.clear = np.minimum(np.minimum(x, 3.05 - x), np.minimum(y, 4.85 - y))


def test_step_leads_through_the_gap():
    robot = (1.57, 3.3, 0.); boxes = [(1.6, 2.6, .4), (2.18, 3.6, .3), (.44, 2.6, .3)]; p = scan(boxes, np.array(robot[:2])); x, y, _ = step(Map(), p, robot, (2.18, 1.6, 0.))          # 1차 시뮬레이션에서 멈췄던 자리와 상자
    assert .5 < math.dist((x, y), robot[:2]) <= .75 and dist(p, (x, y)).min() > .29 and y < 3.2


def test_step_keeps_away_from_people():
    c = make([(1.6, 2.6, .4), (2.4, 3.6, .3)], robot=(1.57, 3.3, 0.)); c.grid = Map; assert c.tight() and c.step((2.18, 1.6, 0.)) is not None
    for who in ([(2.3, 2.9)], [(2.3, 2.9), (.7, 2.7)]): at = c.step((2.18, 1.6, 0.), who); assert at is None or min(math.dist(at[:2], q) for q in who) >= .65


def test_no_step_when_every_gap_is_too_narrow(): p = np.array([(x, 2.6) for x in np.arange(0, 3.05, .4)]); assert step(Map(), p, (1.5, 3.5, 0.), (1.5, 1.5, 0.)) is None


class Fake:
    """꼭짓점마다 정해 둔 일이 일어나는 가짜 (mission.py의 순서만 본다)"""
    def __init__(s, zone, what): s.zone, s.what, s.gone, s.moved = zone, what, set(), set()
    def blocked(s, zone, t, wait=True): return zone == s.zone
    def open(s, zone, who, person=False): return [0, 1, 2]
    def at(s, i, robot): return None if i in s.gone else (10. + i, 1. if i in s.moved else 0., 0.)
    def seen(s, i): pass
    def step(s, target, people=()): return None
    def tight(s): return False
    def middle(s, i, robot): return (9. + i, .5, 0.) if i in s.moved else None
    def drop(s, i): s.gone.add(i)
    def fix(s, i, t):
        if s.what[i] == 'taken' and i not in s.moved: s.moved.add(i); return 'CORNER_MOVED'
        if s.what[i] == 'full': s.gone.add(i); return 'CORNER_BLOCKED'
        return ''


def go(what, found, monkeypatch, where=lambda t: {1: 0}, nav=None):
    """found(m): 지금 자리에서 호출자를 찾는가"""
    from call_data import dummy_db, zones
    name = zones(dummy_db(2))[0].name; first = Mission.__init__; box = []
    monkeypatch.setattr(Mission, '__init__', lambda s, *a, **k: (first(s, *a, **k, corners=Fake(name, what)), box.append(s))[0]); asked = []
    def verify(zone): m = box[0]; asked.append((zone, m.spot and m.spot['spot'])); return 'ARRIVED' if found(m) else 'NO_MARKER'
    m, nav, Z, d = world(where, n=2, verify=verify, nav=nav); return m, nav, d, [k for _, k in asked], [g for k, g in nav.log if k == 'drive' and g[0] >= 10]


def test_goes_round_until_the_caller_is_found(monkeypatch):
    m, nav, d, asked, to = go(['', '', ''], lambda m: m.spot and m.spot['spot'] == 2, monkeypatch); assert d['status'] == '완료' and asked == [1, 2] and to == [(10., 0., 0.), (11., 0., 0.)]


def test_taken_and_full_corners(monkeypatch):
    m, nav, d, asked, to = go(['taken', 'full', ''], lambda m: m.spot and m.spot['spot'] == 3, monkeypatch); assert d['status'] == '완료' and asked == [1, 3] and (10., 1., 0.) in to


def test_nobody_after_all_three_brings_the_load_back(monkeypatch):
    m, nav, d, asked, to = go(['', '', ''], lambda m: False, monkeypatch); assert asked == [1, 2, 3] and d['fail_reason'] == 'NO_MARKER' and len(m.visited) == 1


def test_zone_that_could_not_be_seen_is_not_called_empty(monkeypatch):
    m, nav, d, asked, to = go(['full'] * 3, lambda m: False, monkeypatch); assert asked == [] and d['fail_reason'] == 'ZONE_BLOCKED'


def test_corner_with_no_way_is_skipped(monkeypatch):
    nav = Nav(); nav.answer[(10., 0., 0.)] = (False, 'BLOCKED'); m, nav, d, asked, to = go(['', '', ''], lambda m: m.spot, monkeypatch, nav=nav); assert d['status'] == '완료' and asked == [2]


def test_stuck_on_the_way_gives_up_that_corner(monkeypatch):
    class Slow(Nav):
        def start(s, kind, goal=None): super().start(kind, goal); s.end += 999 * (goal == (10., 0., 0.))
    m, nav, d, asked, to = go(['', '', ''], lambda m: m.spot, monkeypatch, nav=Slow()); assert d['status'] == '완료' and asked == [2] and ('cancel', None) in nav.log


def test_stopped_before_a_gap_uses_a_step_then_the_real_goal(monkeypatch):
    class Gap(Nav):                                                             # 징검다리를 거치기 전에는 꼭짓점 1에 닿지 못한다
        def redirect(s, goal): stuck = goal == (10., 0., 0.) and ('redirect', (9.5, 0., 0.)) not in s.log; s.log.append(('redirect', goal)); s.goal = ('drive', goal); s.end = s.t + (999 if stuck else 3); return True
    monkeypatch.setattr(Fake, 'step', lambda s, target, people=(): (9.5, 0., 0.)); m, nav, d, asked, to = go(['', '', ''], lambda m: m.spot, monkeypatch, nav=Gap()); assert d['status'] == '완료' and asked == [1]
    assert ('redirect', (9.5, 0., 0.)) in nav.log and sum(k == 'redirect' for k, _ in nav.log) <= 12


def test_worker_leaving_for_another_zone_ends_the_round(monkeypatch):
    m, nav, d, asked, to = go(['', '', ''], lambda m: m.spot is None, monkeypatch, where=lambda t: {1: 0 if t < 25 else 1}); assert d['status'] == '완료' and asked[-1] is None and len(to) < 3


def test_changing_corners_does_not_stop_the_robot(monkeypatch):
    class Turn(Nav):
        def redirect(s, goal): s.log.append(('redirect', goal)); s.goal = ('drive', goal); s.end = s.t + 5; return True
    m, nav, d, asked, to = go(['taken', 'full', ''], lambda m: m.spot and m.spot['spot'] == 3, monkeypatch, nav=Turn()); assert d['status'] == '완료' and asked == [1, 3]
    assert [g for k, g in nav.log if k == 'redirect'] and ('cancel', None) not in nav.log


def test_stopped_just_past_a_corner_counts_as_there(monkeypatch):
    class Past(Nav):                                                            # 꼭짓점 1을 0.47 m 지나쳐 등 뒤에 두고 멈춘다
        def redirect(s, goal):
            s.log.append(('redirect', goal)); s.goal = ('drive', goal); s.end = s.t + 5
            if goal == (10., 0., 0.): s.xy = (10.47, 0., 0.); s.end += 999
            return True
    m, nav, d, asked, to = go(['', '', ''], lambda m: m.spot, monkeypatch, nav=Past()); assert d['status'] == '완료' and asked == [1]


def test_middle_point_lies_between_the_two_obstacles():
    c = make([(1.6, 2.6, .4)]); order = opened(c); i = next(i for i in order if c._fits(c._xy(i, c.far[i] + .95))); x, y = c._xy(i); a = c.angle[i]; assert c.middle(i, (0., 0., 0.)) is None                      # 늘리기 전
    c.s.update(boxes=[(1.6, 2.6, .4), (x, y, .3)], robot=(x - 1.2 * math.sin(a), y + 1.2 * math.cos(a), 0.)); c.fix(i, 0.); assert c.fix(i, 1.) == 'CORNER_MOVED'
    q = c.middle(i, c.s['robot']); assert math.dist(q[:2], (1.6, 2.6)) + math.dist(q[:2], (x, y)) == pytest.approx(math.dist((x, y), (1.6, 2.6)), abs=.01) and dist(scan(c.s['boxes'], np.array(c.s['robot'][:2])), q).min() >= .25


class Via(Nav):
    """늘린 꼭짓점 (10, 1)에는 경유점 (9, .5)를 지난 뒤에만 닿는다"""
    opens = True
    def redirect(s, goal):
        s.log.append(('redirect', goal)); s.goal = ('drive', goal); s.end = s.t + 5
        if goal == (10., 1., 0.) and not (s.opens and ('redirect', (9., .5, 0.)) in s.log): s.end += 999
        if goal == (9., .5, 0.): s.xy = goal                                     # 경유점에 닿음
        return True


def test_longer_corner_is_reached_through_the_middle_point(monkeypatch):
    m, nav, d, asked, to = go(['taken', '', ''], lambda m: m.spot, monkeypatch, nav=Via()); go_to = [g for k, g in nav.log if k == 'redirect']
    assert d['status'] == '완료' and asked == [1] and go_to.index((9., .5, 0.)) > go_to.index((10., 1., 0.)) and go_to[go_to.index((9., .5, 0.)) + 1] == (10., 1., 0.) and ('cancel', None) not in nav.log


def test_middle_point_is_tried_only_once(monkeypatch):
    nav = Via(); nav.opens = False; m, nav, d, asked, to = go(['taken', '', ''], lambda m: m.spot, monkeypatch, nav=nav); assert d['status'] == '완료' and asked == [2] and sum(g == (9., .5, 0.) for _, g in nav.log) == 1


def test_arrival_far_from_the_goal_is_not_believed(monkeypatch):
    class Liar(Nav):                                                            # 도크 앞으로 가라고 했는데 제자리에서 도착했다고 한다
        def step(s):
            at = s.xy; super().step()
            if s.log[-1] == ('drive', (2.4, 7.4, 1.57)): s.xy = at
    m, nav, d, asked, to = go(['', '', ''], lambda m: m.spot, monkeypatch, nav=Liar()); assert m.state == 'STOPPED' and m.reason == 'BLOCKED' and not any(k == 'dock' for k, _ in nav.log)


@pytest.mark.parametrize('robot', [(1.7, 4.6, 0.), (2.0, 4.4, 0.), (2.4, 4.6, 0.), (1.4, 4.6, 0.)])
def test_corner_is_not_lengthened_onto_the_caller(robot):
    """호출자 쪽으로 늘리면 호출자를 물체로 보고 그 꼭짓점을 버린다. 갈 수 있는 꼭짓점의 수는 줄지 않아야 한다"""
    who = .6, .9; n = []
    for person in (False, True):
        c = make([(1.6, 2.6, .4)], robot=robot); assert not c.blocked(Z.name, 0.) and c.blocked(Z.name, 1.); n.append(len(c.open(Z.name, who, person)))
    assert n[1] == n[0]
    for i in c.order:
        q = c._xy(i, c.far[i] + .9); assert not c._fits(q) or math.dist(q, who) >= .65

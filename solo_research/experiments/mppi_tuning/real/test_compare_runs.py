"""compare_runs.py의 계산과 판정 시험. ROS 없이 돈다:  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q test_compare_runs.py"""
import math

import numpy as np

import compare_runs
from compare_runs import drive_stats, goals, judge, lost_turn, wrong_setup


def test_straight_drive_has_no_lost_turn():
    t = np.arange(0, 20, .1)
    s = drive_stats(np.c_[t, .15 * t, 0 * t, 0 * t], (2.985, 0, 0))
    assert abs(s['depart'] - 3.4) < .11 and s['depart_turn'] < 1 and s['slow'] == 0 and s['goal_cm'] < 1


def test_wandering_before_departure_is_counted():
    turn = np.r_[np.linspace(0, 2 * math.pi, 100), np.zeros(200) + 2 * math.pi]
    t = np.arange(300) * .1
    s = drive_stats(np.c_[t, np.r_[np.zeros(100), .015 * np.arange(200)], 0 * t, turn], (2.985, 0, 0))
    assert s['depart'] > 13 and abs(s['depart_turn'] - 360) < 5


def test_coming_back_to_start_counts_as_not_departed():
    x = np.r_[np.linspace(0, .6, 40), np.linspace(.6, .1, 40), np.linspace(.1, 3, 200)]
    t = np.arange(len(x)) * .1
    assert drive_stats(np.c_[t, x, 0 * t, 0 * t], (3, 0, 0))['depart'] > 10


def test_needed_turn_is_not_lost():
    assert lost_turn(np.linspace(0, math.pi / 2, 50), math.pi / 2) < .1


def test_goals_keep_first_end():
    g = goals([(1, [(b'a', 2)]), (5, [(b'a', 4)]), (6, [(b'a', 4), (b'b', 2)]), (9, [(b'a', 4), (b'b', 6)])])
    assert g == [(1, 5, 4), (6, 9, 6)]


def row(**k):
    return dict(dict(ok=True, time=60, depart=20, goal_cm=10, delay=80, object=.4), **k)


def verdict(*a):
    return [ok for _, ok in judge(*a)]


def test_shim_rule():
    assert verdict('shim', [row()] * 3, [row(depart=8, time=50)] * 3) == [None, True, True, True]
    assert verdict('shim', [row()] * 3, [row(depart=8, time=50)] * 2 + [row(depart=21, time=50)])[2] is False


def test_shift_rule_and_missing_box():
    assert verdict('shift', [row()] * 3, [row(delay=20, object=.39)] * 3)[2:] == [True, True]
    assert verdict('shift', [row()] * 3, [row(delay=20, object=.37)] * 3)[3] is False
    assert verdict('shift', [row(object=math.nan)] * 3, [row(delay=20)] * 3)[3] is None


def test_setup_must_differ_only_in_tested_value():
    a, b = dict(shim='MPPI', shift=True, speed=50), dict(shim='Shim', shift=True, speed=50)
    assert wrong_setup('shim', [a] * 3, [b] * 3) == []
    assert wrong_setup('shim', [a] * 3, [a] * 3)
    assert wrong_setup('shim', [a] * 3, [dict(b, speed=75)] * 3)
    assert wrong_setup('shim', [dict(a, shim=None)], [b])


def fake(monkeypatch, capsys, test, before, after):
    """(모드, shim, 속도, 시간, 출발)로 만든 가짜 기록으로 main을 돌린다"""
    runs = {str(i): r for i, r in enumerate(before + after)}
    monkeypatch.setattr(compare_runs, 'read', lambda p: dict(name=p, sim=False, notes=dict(speed_percent=runs[p][2], settings={
        'controller_server.FollowPath.plugin': runs[p][1], 'collision_monitor.base_shift_correction': True,
        'collision_monitor.observation_sources': ['scan', 'cloud'] if runs[p][0] == 'depth' else ['scan']})))
    monkeypatch.setattr(compare_runs, 'measure', lambda d: [row(name=d['name'], time=runs[d['name']][3], depart=runs[d['name']][4], depart_turn=0, slow=0, goal_deg=5)])
    n = len(before)
    code = compare_runs.main(['--test', test, '--before', *map(str, range(n)), '--after', *map(str, range(n, 2 * n))])
    return code, capsys.readouterr().out


def test_modes_are_judged_apart(monkeypatch, capsys):
    before = [('lidar', 'M', 50, 60, 20)] * 3 + [('depth', 'M', 50, 60, 20)] * 3
    code, text = fake(monkeypatch, capsys, 'shim', before, [('lidar', 'S', 50, 50, 8)] * 3 + [('depth', 'S', 50, 70, 25)] * 3)
    assert code == 0 and '★ 다름' in text and text.count('짝 3개') == 2
    assert '결론: 같음' in fake(monkeypatch, capsys, 'shim', before, [('lidar', 'S', 50, 50, 8)] * 3 + [('depth', 'S', 50, 50, 8)] * 3)[1]


def test_pair_across_modes_is_refused(monkeypatch, capsys):
    assert fake(monkeypatch, capsys, 'shim', [('lidar', 'M', 50, 60, 20)] * 3, [('depth', 'S', 50, 50, 8)] * 3)[0] == 2


def test_mode_and_final(monkeypatch, capsys):
    assert fake(monkeypatch, capsys, 'mode', [('lidar', 'M', 50, 60, 20)] * 3, [('depth', 'M', 50, 60, 20)] * 3)[0] == 0
    assert fake(monkeypatch, capsys, 'final', [('depth', 'M', 50, 60, 20)] * 3, [('depth', 'S', 75, 40, 8)] * 3)[0] == 0
    assert fake(monkeypatch, capsys, 'final', [('lidar', 'M', 50, 60, 20)] * 3, [('depth', 'S', 75, 40, 8)] * 3)[0] == 2

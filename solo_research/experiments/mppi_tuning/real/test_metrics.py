"""실행: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest test_metrics.py"""
from metrics import faults, jump


def test_jump_takes_largest_step():
    assert jump([(0, 0, 0, 0), (1, 0.1, 0, 0), (2, 3.1, 4.0, 0)]) == 5.0
    assert jump([(0, 0, 0, 0)]) == 0.0


def test_faults():
    good = dict(ok=True, goal_cm=20, jump=0.1)
    assert faults(good) == []
    assert faults(dict(good, goal_cm=26)) == ['도착 오차 26 cm']
    assert faults(dict(good, ok=False, goal_cm=800, jump=14.7)) == ['도착 못 함', '위치가 14.7 m 튐']

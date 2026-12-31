"""evaluate.py의 채점과 옷 색 계산 시험"""
import numpy as np
import pytest

from evaluate import clothes, score
from person_tracker import look_distance

T = np.arange(0, 10, 0.1)
W, O = np.tile([1.0, 7.0], (100, 1)), np.tile([2.5, 7.0], (100, 1))


def judge(state, xy, visible=None):
    return score(T, state, xy, W, [O], np.ones(100) if visible is None else visible)


def test_perfect_tracking_scores_full():
    r = judge(['VISIBLE'] * 100, W)
    assert r['wrong'] == 0 and r['found'] == 100 and r['err50'] == pytest.approx(0)


def test_following_another_person_counts_as_one_mistake():
    xy = W.copy(); xy[30:60] = O[30:60]
    r = judge(['VISIBLE'] * 100, xy)
    assert r['wrong'] == 1 and r['other_s'] == pytest.approx(3.0) and r['found'] == 70


def test_sticking_to_a_neighbor_less_than_a_meter_away_is_a_mistake():
    near = W + (0.7, 0); r = score(T, ['VISIBLE'] * 100, np.where(np.arange(100)[:, None] > 50, near, W), W, [near], np.ones(100))
    assert r['wrong'] == 1


def test_wrong_place_is_not_a_mistake_while_not_claimed():
    assert judge(['UNSURE'] * 100, O)['wrong'] == 0


def test_recovery_after_hiding_is_counted():
    vis = np.ones(100); vis[30:50] = 0
    good = ['VISIBLE'] * 30 + ['OCCLUDED'] * 25 + ['VISIBLE'] * 45; bad = ['VISIBLE'] * 30 + ['OCCLUDED'] * 70
    assert (judge(good, W, vis)['back'], judge(good, W, vis)['gaps']) == (1, 1) and judge(bad, W, vis)['back'] == 0


def test_clothes_separate_shirt_colors():
    im = np.zeros((200, 300, 3), np.uint8); im[:, :100] = (0, 90, 230); im[:, 100:200] = (150, 60, 90); im[:, 200:] = (10, 100, 250)
    a, b, c = (clothes(im, [x, 0, x + 100, 200]) for x in (0, 100, 200))
    assert look_distance(a, b) > 0.8 and look_distance(a, c) < 0.45


def test_small_hue_change_is_still_the_same_shirt():
    import cv2
    shirt = lambda hue: cv2.cvtColor(np.full((200, 100, 3), (hue, 200, 200), np.uint8), cv2.COLOR_HSV2BGR)
    for a, b in ((13, 17), (28, 32), (178, 2)):
        assert look_distance(clothes(shirt(a), [0, 0, 100, 200]), clothes(shirt(b), [0, 0, 100, 200])) < 0.45, (a, b)

"""zones.py 시험: 구역을 넘은 뒤에도 같은 작업자로 이어졌는지."""
import numpy as np

from zones import crossings

T = np.arange(0, 10, 0.1); W = np.c_[np.full(100, 2.3), np.linspace(7.35, 2.35, 100)]      # 약 5초에 y 4.85를 지난다


def test_followed_all_the_way_is_success_without_delay():
    c, = crossings(T, ['VISIBLE'] * 100, W, W)
    assert c['ok'] and c['delay'] == 0 and c['to'] == '아래쪽'


def test_found_again_two_seconds_after_crossing():
    st = ['VISIBLE' if t < 4.9 or t > 7 else 'OCCLUDED' for t in T]; c, = crossings(T, st, W, W)
    assert c['ok'] and 1.8 < c['delay'] < 2.3


def test_never_found_again_is_failure():
    c, = crossings(T, ['VISIBLE' if t < 4.9 else 'UNSURE' for t in T], W, W)
    assert not c['ok'] and c['delay'] is None


def test_found_after_more_than_five_seconds_is_failure():
    t = np.arange(0, 20, 0.1); w = np.c_[np.full(200, 2.3), np.where(t < 5, 6.0, 3.0)]
    c, = crossings(t, ['VISIBLE' if q < 5 or q > 11 else 'OCCLUDED' for q in t], w, w); assert not c['ok']


def test_following_someone_else_across_is_failure():
    xy = W.copy(); xy[45:, 0] -= 0.9
    c, = crossings(T, ['VISIBLE'] * 100, xy, W); assert not c['ok'] and c['bad_s'] > 4


def test_after_counts_how_long_the_worker_stays_found():
    st = ['VISIBLE' if t < 7.4 else 'OCCLUDED' for t in T]; c, = crossings(T, st, W, W)
    assert c['ok'] and 40 < c['after'] < 60

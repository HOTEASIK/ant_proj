"""scenes.py 시험: 장면이 뜻한 대로 가려지는지, 사람이 서로·벽과 겹치지 않는지."""
import math

import numpy as np
import pytest

from person_tracker import Camera
from scenes import LOW, SCENES, ZONE, make, position, visible_fraction

CAMS = [Camera('webcam_1', 2.93, 8.78, 2.0, math.radians(225), math.radians(35), math.radians(88), 1280, 720),
        Camera('webcam_2', 2.93, 4.35, 2.0, math.radians(225), math.radians(40), math.radians(88), 1280, 720)]


def seen(scene, t):
    pos = {n: position(p, t)[:2] for n, p in scene['people'].items()}
    return max(visible_fraction(c, 'worker', pos, scene['boxes']) for c in CAMS)


def hidden_time(scene):
    return sum(seen(scene, t) < 0.25 for t in np.arange(0, scene['length'], 0.2)) * 0.2


def test_position_moves_linearly_between_waypoints():
    p = dict(path=[(0, 0, 0), (2, 2, 0), (4, 2, 0)])
    assert position(p, 1) == pytest.approx((1, 0, 0)) and position(p, 3)[:2] == pytest.approx((2, 0))


def test_lone_person_is_fully_visible():
    assert visible_fraction(CAMS[0], 'worker', {'worker': (0.8, 6.6)}, []) > 0.9       # 이 자리에서는 머리끝이 화면 위로 잘린다


def test_partition_wall_hides_the_other_room():
    assert visible_fraction(CAMS[0], 'worker', {'worker': (0.8, 3.5)}, []) == 0.0


@pytest.mark.parametrize('name', [*SCENES, *('low-' + n for n in LOW)])
def test_people_do_not_touch_each_other_or_walls(name):
    for seed in range(5):
        s = make(name, seed)
        for t in np.arange(0, s['length'], 0.1):
            q = [position(p, t)[:2] for n, p in s['people'].items()]
            for i, (x, y) in enumerate(q):
                assert 0.2 < x < 2.85 and 0.2 < y < 8.76, (name, seed, t, x, y)
                assert not (x < 2.1 and 4.65 < y < 5.05), (name, seed, t, x, y)
                assert all(math.dist(q[i], q[j]) > 0.4 for j in range(i)), (name, seed, round(t, 1), q)


@pytest.mark.parametrize('name,low,high', [('clear', 0, 0), ('move', 0.4, 9), ('decoy', 4, 12), ('long', 11, 18)])
def test_scene_hides_the_worker_for_the_intended_time(name, low, high):
    for seed in range(5):
        assert low <= hidden_time(make(name, seed)) <= high, (seed, hidden_time(make(name, seed)))


@pytest.mark.parametrize('name', ['long', 'decoy'])
def test_cart_covers_even_the_shoulders(name):
    """행인으로는 몸이 삐져나와 YOLO가 작업자를 계속 찾았다. 카트는 넓은 몸(반경 0.33 m)까지 가려야 한다."""
    import scenes
    for seed in range(5):
        s = make(name, seed); pos = {n: position(p, 9.0)[:2] for n, p in s['people'].items()}
        old, scenes.VICTIM_R = scenes.VICTIM_R, 0.33
        try: assert visible_fraction(CAMS[0], 'worker', pos, []) == 0, seed
        finally: scenes.VICTIM_R = old


def test_side_view_person_hides_only_partly():
    assert 0.05 < visible_fraction(CAMS[0], 'worker', {'worker': (0.8, 6.6), 'a': (1.22, 7.03)}, []) < 0.5


def test_lower_room_scenes_happen_in_front_of_webcam_2():
    import math
    from person_tracker import Camera
    cam = Camera('webcam_2', 2.93, 4.35, 2.0, math.radians(225), math.radians(40), math.radians(88), 1280, 720)
    for name in ('clear', 'cross', 'walk', 'block', 'move', 'crate', 'crowd', 'similar', 'decoy', 'long'):
        for seed in range(3):
            s = make('low-' + name, seed); assert s['name'] == 'low-' + name
            pos = [{n: position(p, t)[:2] for n, p in s['people'].items()} for t in np.arange(0, s['length'], 0.5)]
            assert all(0.3 < x < 2.95 and 0.3 < y < 4.0 for q in pos for x, y in q.values()), (name, seed)
            seen = [visible_fraction(cam, 'worker', q, s['boxes']) for q in pos]
            assert max(seen) > 0.6, (name, seed, max(seen))
            if name in ('decoy', 'long'):
                assert min(seen) < 0.05, (name, seed, min(seen))
            if name in ('cross', 'block', 'move', 'similar', 'crate'):
                assert min(seen) < 0.75 * max(seen), (name, seed, min(seen), max(seen))


@pytest.mark.parametrize('name', [*SCENES, *('low-' + n for n in LOW)])
def test_every_scene_has_three_people(name):
    """사용자 기준 (2026-12-31): 작업자 1명 + 다른 사람 2명. 카트는 사람이 아니다."""
    for seed in range(3):
        assert len([n for n, p in make(name, seed)['people'].items() if p['look'] != 'cart']) == 3


# ---- 구역 이동 ----
@pytest.mark.parametrize('name', ZONE)
def test_worker_really_changes_zone(name):
    for seed in range(5):
        s = make(name, seed); y = [position(s['people']['worker'], t)[1] for t in np.arange(0, s['length'], 0.1)]; low = [v < 4.85 for v in y]
        n = sum(a != b for a, b in zip(low, low[1:])); assert n == (2 if name == 'round' else 1), (seed, n)
        assert low[0] == (name == 'up') and min(abs(y[0] - 4.85), abs(y[-1] - 4.85)) > 1.0


def test_blind_scene_hides_the_worker_from_both_webcams_while_crossing():
    for seed in range(5):
        s = make('blind', seed); T = [t for t in np.arange(0, s['length'], 0.1) if seen(s, t) < 0.1]
        assert T and any(position(s['people']['worker'], t)[1] < 5.6 for t in T) and 0.5 < len(T) * 0.1 < 6, (seed, len(T) * .1)


def test_other_zone_scene_has_a_person_in_same_clothes_waiting_in_the_lower_room():
    p = make('twin', 5)['people']; assert p['a']['look'] == p['worker']['look'] and all(y < 4.85 for _, _, y in p['a']['path'])

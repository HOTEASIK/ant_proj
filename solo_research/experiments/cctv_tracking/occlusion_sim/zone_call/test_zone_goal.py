"""zone_goal.py 시험: 호출한 뒤 사람들이 구역을 옮길 때 어느 구역으로 갈지."""
# 플로우차트에서 보는 곳: 1쪽의 구역 고르기
from zone_goal import LOST, SEEN, Zone, ZoneGoal

A, B, C, D = (Zone(n, (i * 3., 0., i * 3. + 2.5, 3.), (i * 3. + 1, 1., 0.)) for i, n in enumerate('ABCD'))      # 구역 사이에 0.5 m 통로
ALL = [A, B, C, D]; IN = {z.name: (z.box[0] + 1, 1.) for z in ALL}


def run(g, t0, t1, people, robot=(1., 1.), ok=True, state=SEEN):
    """t0부터 t1까지 0.1초마다 같은 자리의 사람들을 넣고 마지막 판단을 받는다."""
    for i in range(round((t1 - t0) * 10) + 1): d = g.update(t0 + i / 10, {k: (IN.get(p, p), state) for k, p in people.items()}, robot, ok)
    return d


def called(people, zones=ALL, zone='A'):
    g = ZoneGoal(zones); g.call(0., zone, {k: IN.get(p, p) for k, p in people.items()}); return g


def test_everyone_stays():
    d = run(called({1: 'A', 2: 'A'}), 0, 5, {1: 'A', 2: 'A'}); assert d.zone == 'A' and d.stop == A.stop and not d.unsure


def test_everyone_moves():
    d = run(called({1: 'A', 2: 'A'}), 0, 5, {1: 'C', 2: 'C'}); assert d.zone == 'C' and d.stop == C.stop


def test_only_people_in_the_called_zone_are_candidates():
    d = run(called({1: 'A', 2: 'B', 3: 'B'}), 0, 5, {1: 'A', 2: 'B', 3: 'B'}); assert d.zone == 'A'


def test_larger_group_first():
    d = run(called({1: 'A', 2: 'A', 3: 'A'}), 0, 5, {1: 'A', 2: 'B', 3: 'B'}); assert d.zone == 'B'


def test_tie_goes_to_the_nearer_zone_when_nothing_is_chosen_yet():
    g = called({1: 'A', 2: 'A'}); run(g, 0, 5, {1: 'B', 2: 'D'}, ok=False); g.now = None
    assert run(g, 6, 11, {1: 'B', 2: 'D'}, robot=IN['D']).zone == 'D'


def test_tie_does_not_change_the_zone_on_the_way():
    g = called({1: 'A', 2: 'A'}); run(g, 0, 5, {1: 'A', 2: 'B'}); assert run(g, 5, 9, {1: 'A', 2: 'B'}, robot=IN['B']).zone == 'A'


def test_short_step_over_the_line_is_ignored():
    g = called({1: 'A'}); assert run(g, 0, 1.5, {1: 'B'}).zone == 'A'; assert run(g, 1.6, 9, {1: 'A'}).zone == 'A'


def test_stay_time_restarts_in_each_zone():
    g = called({1: 'A'}); run(g, 0, 1.5, {1: 'B'}); assert run(g, 1.6, 3, {1: 'C'}).zone == 'A'; assert run(g, 3.1, 4, {1: 'C'}).zone == 'C'


def test_passage_belongs_to_the_previous_zone(): assert run(called({1: 'A'}), 0, 20, {1: (2.75, 1.)}).zone == 'A'


def test_hidden_person_stays_in_the_last_zone():
    g = called({1: 'A'}); run(g, 0, 3, {1: 'B'}); d = run(g, 3.1, 9, {}); assert d.zone == 'B' and not d.unsure


def test_lost_person_keeps_the_zone_but_is_unsure():
    g = called({1: 'A'}); run(g, 0, 3, {1: 'B'}); d = run(g, 3.1, 9, {1: 'B'}, state=LOST); assert d.zone == 'B' and d.unsure


def test_lost_position_does_not_move_a_person(): assert run(called({1: 'A'}), 0, 9, {1: 'B'}, state=LOST).zone == 'A'


def test_nobody_seen_at_the_call_goes_to_the_called_zone():
    d = run(called({}), 0, 5, {}); assert d.zone == 'A' and d.unsure and d.reason == 'PERSON_NOT_SEEN'


def test_camera_off_keeps_the_zone():
    g = called({1: 'A'}); run(g, 0, 3, {1: 'B'}); d = run(g, 3.1, 9, {1: 'C'}, ok=False); assert d.zone == 'B' and d.unsure and d.reason == 'CCTV_UNKNOWN'


def test_camera_gap_does_not_count_as_stay():
    g = called({1: 'A'}); run(g, 0, .5, {1: 'B'}); run(g, .6, 9, {}, ok=False); assert run(g, 9.1, 10, {1: 'B'}).zone == 'A'


def test_checked_zone_is_not_visited_again():
    g = called({1: 'A', 2: 'A', 3: 'A'}); p = {1: 'A', 2: 'A', 3: 'B'}; assert run(g, 0, 5, p).zone == 'A'
    g.not_here(5., 'A'); assert run(g, 5.1, 8, p).zone == 'B'
    g.not_here(8., 'B'); d = run(g, 8.1, 9, p); assert d.zone is None and d.reason == 'PERSON_NOT_SEEN'


def test_checked_zone_opens_again_for_an_unchecked_candidate():
    g = called({1: 'A', 2: 'A'}); run(g, 0, 5, {1: 'A', 2: 'B'}); g.not_here(5., 'A')
    assert run(g, 5.1, 9, {1: 'A', 2: 'A'}).zone == 'A'


def test_checked_person_is_not_chased():
    g = called({1: 'A', 2: 'A'}); run(g, 0, 5, {1: 'A', 2: 'B'}); g.not_here(5., 'A'); assert run(g, 5.1, 9, {1: 'C', 2: 'B'}).zone == 'B'


def test_new_person_zone_comes_after_all_candidates():
    g = called({1: 'A'}); p = {1: 'A', 9: 'D'}; assert run(g, 0, 12, p).zone == 'A'; g.not_here(12., 'A'); assert run(g, 12.1, 13, p).zone == 'D'


def test_passer_by_is_not_visited():
    g = called({1: 'A'}); run(g, 0, 5, {1: 'A'}); g.not_here(5., 'A'); assert run(g, 5.1, 14, {9: 'D'}).zone is None; assert run(g, 14.1, 16, {9: 'D'}).zone == 'D'


def test_no_more_than_three_zones():
    g = called({1: 'A', 2: 'A', 3: 'A', 4: 'A'}); p = {1: 'A', 2: 'B', 3: 'C', 4: 'D'}; t = 0.; seen = []
    for _ in range(4):
        d = run(g, t, t + 4, p); t += 4.1; seen.append(d.zone); g.not_here(t, d.zone) if d.zone else None
    assert len(set(seen[:3])) == 3 and seen[3] is None


def test_two_zones_work_the_same_way(): assert run(called({1: 'A'}, [A, B]), 0, 5, {1: 'B'}).zone == 'B'


def test_unknown_zone_is_refused():
    try: called({}, zone='Z')
    except KeyError: return
    assert False


def test_person_leaving_during_the_check_is_not_marked_as_checked():
    g = called({1: 'A'}); run(g, 0, 5, {1: 'A'}); run(g, 5.1, 6, {1: 'B'}); g.not_here(6., 'A'); assert run(g, 6.1, 7, {1: 'B'}).zone == 'B'


def test_person_near_the_border_may_be_in_the_next_zone():
    g = called({1: (2.3, 1.)}); run(g, 0, 3, {1: (2.3, 1.)}, robot=IN['A']); near = Zone('N', (2.5, 0., 5., 3.), (3., 1., 0.)); g.zones['N'] = near
    g.not_here(3., 'A'); assert run(g, 3.1, 4, {1: (2.3, 1.)}).zone == 'N'; g.not_here(4., 'N'); assert run(g, 4.1, 5, {1: (2.3, 1.)}).zone is None


def test_person_far_from_the_border_is_not_moved():
    g = called({1: (1., 1.)}); g.zones['N'] = Zone('N', (2.5, 0., 5., 3.), (3., 1., 0.)); run(g, 0, 3, {1: (1., 1.)}); g.not_here(3., 'A'); assert run(g, 3.1, 4, {1: (1., 1.)}).zone is None


def test_time_hidden_on_the_way_counts():
    g = called({1: 'A'}); run(g, 0, 1, {1: 'A'}); run(g, 1.1, 3.4, {}); assert run(g, 3.5, 3.6, {1: 'B'}).zone == 'B'


def test_new_person_does_not_count_time_before_first_seen():
    g = called({1: 'A'}); run(g, 0, 20, {1: 'A'}); g.not_here(20., 'A'); assert run(g, 20.1, 22, {9: 'D'}).zone is None


def test_guess_about_the_next_zone_holds_during_a_long_drive():
    g = called({1: (2.3, 1.)}); g.zones['N'] = Zone('N', (2.5, 0., 5., 3.), (3., 1., 0.)); run(g, 0, 3, {1: (2.3, 1.)}); g.not_here(3., 'A')
    assert run(g, 3.1, 30, {1: (2.3, 1.)}).zone == 'N'; assert run(g, 30.1, 33, {1: (.5, 1.)}).zone == 'A'

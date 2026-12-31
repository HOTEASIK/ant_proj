"""person_tracker.py 시험.  실행: PYTHONPATH= ~/YOLO/.venv/bin/python -m pytest -q"""
# 플로우차트에서 보는 곳: 2쪽의 추적
import math

import numpy as np
import pytest

from person_tracker import Camera, WorkerTracker, look_distance, observe

CAM = Camera('c', 2.93, 8.78, 2.0, math.radians(225), math.radians(35), math.radians(88), 1280, 720)
RED, BLUE = np.eye(4)[0], np.eye(4)[1]          # 전혀 다른 옷
DT = 0.1


def box(cam, x, y, h=1.7, r=0.25, foot=0.0):
    """(x, y)에 선 사람의 화면 상자. foot은 가려져 안 보이는 다리 높이(m)."""
    a = np.linspace(0, 2 * math.pi, 16, endpoint=False)
    p = cam.project([(x + r * math.cos(t), y + r * math.sin(t), z) for t in a for z in (foot, h)])
    shoe = cam.project([(x + 0.15 * math.cos(t), y + 0.15 * math.sin(t), foot) for t in a])       # 상자 아래는 카메라 쪽 신발 끝
    return [p[:, 0].min(), max(0.0, cam.project([(x, y, h)])[0, 1]), p[:, 0].max(), shoe[:, 1].max()]


def see(cam, *people):
    """people: (x, y, 옷) 또는 (x, y, 옷, 가려진 다리 높이)"""
    return observe(cam, [box(cam, p[0], p[1], foot=p[3] if len(p) > 3 else 0) for p in people], [0.9] * len(people), [p[2] for p in people])


def run(trk, t, seconds, scene, cams=(CAM,)):
    """scene(경과 시간) -> 보이는 사람 목록. 마지막 상태와 상태 목록을 돌려준다."""
    states = []
    for i in range(round(seconds / DT)):
        t += DT
        s = trk.update(t, [o for c in cams for o in see(c, *scene((i + 1) * DT))])
        states.append(s.state)
    return t, s, states


def started(x=1.0, y=7.0, scene=None):
    trk = WorkerTracker()
    trk.start(0.0, (x, y))
    t, s, _ = run(trk, 0.0, 2, scene or (lambda _: [(x, y, RED)]))
    assert s.state == 'VISIBLE'
    return trk, t


# ---- 기하 ----
def test_floor_point_survives_round_trip_through_image():
    u, v = CAM.project([(1.0, 7.0, 0.0)])[0]
    assert CAM.ground(u, v) == pytest.approx((1.0, 7.0), abs=1e-6)


def test_image_center_hits_floor_at_height_over_tan_tilt():
    x, y = CAM.ground(640, 360)
    assert math.hypot(x - 2.93, y - 8.78) == pytest.approx(2.0 / math.tan(math.radians(35)))


def test_pixel_above_horizon_has_no_floor_point():
    assert Camera('c', 0, 0, 2.0, 0, 0, math.radians(88), 1280, 720).ground(640, 100) is None


def test_cameras_are_read_from_world_file(tmp_path):
    f = tmp_path / 'w.sdf'
    f.write_text('<sdf version="1.8"><world name="w"><model name="m"><link name="l"><sensor name="webcam_9" type="camera"><pose>1 2 2.0 0 0.6 3.9</pose>'
                 '<camera><horizontal_fov>1.5</horizontal_fov><image><width>640</width><height>480</height></image></camera></sensor></link></model></world></sdf>')
    c, = Camera.from_sdf(f)
    assert (c.name, c.x, c.y, c.z, c.tilt, c.yaw, c.hfov, c.w, c.h) == ('webcam_9', 1, 2, 2.0, 0.6, 3.9, 1.5, 640, 480)


# ---- 관측 ----
def test_visible_feet_give_position():
    o, = see(CAM, (1.0, 7.0, RED))
    assert o.foot_ok and np.hypot(*(o.xy - (1.0, 7.0))) < 0.05


def test_leaning_person_at_image_side_is_located_correctly():
    for p in ((1.6, 6.2), (2.6, 6.5), (0.5, 8.3)):
        o, = see(CAM, (*p, RED))
        assert np.hypot(*(o.xy - p)) < 0.08, p


def test_height_comes_out_right_when_feet_are_visible_and_short_when_hidden():
    a, = see(CAM, (1.4, 7.4, RED)); b, = see(CAM, (1.4, 7.4, RED, 0.5))
    assert a.height == pytest.approx(1.7, abs=0.03) and b.height < 1.64


def test_box_cut_by_image_bottom_is_not_trusted_as_feet():
    o, = observe(CAM, [[600, 200, 760, 719]], [0.9], [RED])
    assert not o.foot_ok


def test_feet_covered_by_nearer_person_are_not_trusted():
    far, near = [600, 200, 680, 430], [590, 260, 700, 560]
    a, b = observe(CAM, [far, near], [0.9, 0.9], [RED, BLUE])
    assert not a.foot_ok and b.foot_ok


def test_untrusted_feet_are_uncertain_along_view_but_not_across():
    o, = observe(CAM, [[600, 200, 760, 719]], [0.9], [RED])
    ray = (o.xy - (CAM.x, CAM.y)) / np.linalg.norm(o.xy - (CAM.x, CAM.y))
    side = np.array([-ray[1], ray[0]])
    assert math.sqrt(ray @ o.cov @ ray) > 0.8 and math.sqrt(side @ o.cov @ side) < 0.3


# ---- 추적 ----
def test_walking_worker_is_followed():
    trk = WorkerTracker(); trk.start(0.0, (0.6, 7.5))
    _, s, st = run(trk, 0.0, 3, lambda t: [(0.6 + 0.4 * t, 7.5 - 0.4 * t, RED)])
    assert set(st[3:]) == {'VISIBLE'} and np.hypot(*(s.xy - (1.8, 6.3))) < 0.15      # 앞 3장은 첫 확인


def test_hidden_worker_keeps_last_position_as_occluded():
    trk, t = started()
    _, s, _ = run(trk, t, 3, lambda _: [])
    assert s.state == 'OCCLUDED' and np.hypot(*(s.xy - (1.0, 7.0))) < 0.15


def test_search_radius_grows_while_hidden():
    trk, t = started()
    t, a, _ = run(trk, t, 1, lambda _: [])
    _, b, _ = run(trk, t, 2, lambda _: [])
    assert b.radius > a.radius + 1.0


def test_worker_hidden_too_long_becomes_unsure():
    trk, t = started()
    _, s, _ = run(trk, t, 11, lambda _: [])
    assert s.state == 'UNSURE'


def test_same_clothes_reappearing_within_reach_is_the_worker():
    trk, t = started()
    t, _, _ = run(trk, t, 3, lambda _: [])
    _, s, _ = run(trk, t, 1, lambda _: [(1.6, 6.2, RED)])
    assert s.state == 'VISIBLE' and np.hypot(*(s.xy - (1.6, 6.2))) < 0.2


def test_person_with_other_clothes_never_becomes_the_worker():
    trk, t = started()
    _, s, st = run(trk, t, 4, lambda _: [(1.05, 6.95, BLUE)])
    assert 'VISIBLE' not in st[3:]


def test_reappearing_beyond_walking_reach_is_not_accepted():
    trk, t = started(0.6, 8.0)
    t, _, _ = run(trk, t, 0.6, lambda _: [])
    _, s, _ = run(trk, t, 0.6, lambda _: [(2.0, 5.2, RED)])
    assert s.state != 'VISIBLE'


def test_lookalike_seen_before_makes_reappearance_unsure():
    trk, t = started(scene=lambda _: [(1.0, 7.0, RED), (2.0, 6.0, RED)])
    t, _, _ = run(trk, t, 2, lambda _: [])
    _, s, _ = run(trk, t, 1, lambda _: [(1.4, 6.6, RED)])
    assert s.state == 'UNSURE'


def test_unsure_worker_recovers_only_after_marker_check():
    trk, t = started()
    t, _, _ = run(trk, t, 11, lambda _: [])
    t, s, _ = run(trk, t, 2, lambda _: [(1.0, 7.0, RED)])
    assert s.state == 'UNSURE'
    trk.confirm(t, (1.0, 7.0))
    _, s, _ = run(trk, t, 0.5, lambda _: [(1.0, 7.0, RED)])
    assert s.state == 'VISIBLE'


def test_feet_hidden_by_material_does_not_drag_position_away():
    trk, t = started(1.4, 7.4)      # 머리까지 보이는 가까운 자리
    _, s, _ = run(trk, t, 3, lambda _: [(1.4, 7.4, RED, 0.5)])
    assert s.state == 'VISIBLE' and np.hypot(*(s.xy - (1.4, 7.4))) < 0.3


def test_two_cameras_seeing_one_person_make_one_track():
    other = Camera('d', 0.1, 5.0, 2.0, math.radians(60), math.radians(35), math.radians(88), 1280, 720)
    trk = WorkerTracker(); trk.start(0.0, (1.2, 7.0))
    run(trk, 0.0, 2, lambda _: [(1.2, 7.0, RED)], cams=(CAM, other))
    assert len(trk.people()) == 1


def test_worker_seen_by_one_of_two_cameras_stays_visible():
    other = Camera('d', 0.1, 5.0, 2.0, math.radians(60), math.radians(35), math.radians(88), 1280, 720)
    trk = WorkerTracker(); trk.start(0.0, (1.2, 7.0))
    t, _, _ = run(trk, 0.0, 2, lambda _: [(1.2, 7.0, RED)], cams=(CAM, other))
    _, _, st = run(trk, t, 3, lambda _: [(1.2, 7.0, RED)], cams=(other,))
    assert set(st) == {'VISIBLE'}


def test_look_distance_is_zero_for_same_and_one_for_different():
    assert look_distance(RED, RED) == pytest.approx(0) and look_distance(RED, BLUE) == pytest.approx(1)


def test_height_is_unknown_when_head_is_cut_by_image_top():
    o, = observe(CAM, [[600, 0, 680, 400]], [0.9], [RED])
    assert o.height is None


def test_feet_suddenly_hidden_while_head_is_cut_keeps_position():
    trk, t = started()                                       # 이 자리는 머리가 화면 위로 잘려 키를 알 수 없다
    _, s, st = run(trk, t, 12, lambda _: [(1.0, 7.0, RED, 0.5)])
    assert set(st) == {'VISIBLE'} and np.hypot(*(s.xy - (1.0, 7.0))) < 0.3


def test_position_is_right_again_after_walking_out_from_behind_material():
    trk, t = started()
    t, _, _ = run(trk, t, 5, lambda _: [(1.0, 7.0, RED, 0.5)])
    out = lambda k: (1.0 + 0.4 * min(k, 2), 7.0 - 0.4 * min(k, 2), RED, 0.5 if k < 1 else 0)
    _, s, _ = run(trk, t, 4, lambda k: [out(k)])
    assert s.state == 'VISIBLE' and np.hypot(*(s.xy - (1.8, 6.2))) < 0.2


def test_worker_really_walking_away_is_followed():
    trk, t = started(1.6, 7.6)
    _, s, st = run(trk, t, 3, lambda k: [(1.6 - 0.4 * k, 7.6 - 0.4 * k, RED)])
    assert set(st) == {'VISIBLE'} and np.hypot(*(s.xy - (0.4, 6.4))) < 0.2


def test_turning_body_that_changes_colors_does_not_lose_a_lone_worker():
    trk, t = started()
    turned = np.array([0.45, 0.0, 0.55, 0.0])                # 같은 옷이지만 옆모습이라 색 비율이 다름 (거리 약 0.57)
    _, s, st = run(trk, t, 3, lambda k: [(1.0 + 0.4 * k, 7.0 - 0.4 * k, turned)])
    assert set(st) == {'VISIBLE'}


def test_changed_colors_are_not_forgiven_after_a_gap_when_someone_else_is_near():
    """끊김 없이 이어지면 봐주지만(test_worker_turning_to_walk...), 0.5초 놓친 뒤라면 봐주지 않는다."""
    trk, t = started(scene=lambda _: [(1.0, 7.0, RED), (1.6, 7.0, BLUE)])
    turned = np.array([0.45, 0.0, 0.55, 0.0])
    t, _, _ = run(trk, t, 0.5, lambda _: [(1.6, 7.0, BLUE)])
    _, _, st = run(trk, t, 1, lambda k: [(1.05, 7.0, turned), (1.6, 7.0, BLUE)])
    assert st[-1] != 'VISIBLE'


def test_passerby_whose_box_mixes_in_worker_colors_is_not_a_lookalike():
    mixed = 0.6 * RED + 0.4 * BLUE                            # 행인 뒤로 작업자의 옷이 삐져나와 섞임
    trk, t = started(scene=lambda _: [(1.0, 7.0, RED), (2.1, 6.4, BLUE)])
    t, _, _ = run(trk, t, 1.5, lambda k: [(2.1 - 0.5 * k, 6.4 + 0.45 * k, BLUE)] + ([(1.0, 7.0, RED)] if k < 1.2 else []))
    t, _, _ = run(trk, t, 5, lambda _: [(1.35, 7.08, mixed)])
    _, s, _ = run(trk, t, 2, lambda k: [(1.35 + 0.5 * k, 7.08 - 0.45 * k, BLUE), (1.0, 7.0, RED)])
    assert s.state == 'VISIBLE' and np.hypot(*(s.xy - (1.0, 7.0))) < 0.2


def test_blocker_with_worker_colors_showing_through_is_not_the_worker():
    """2026-12-31 seed 2에서 나온 착각: 앞을 막은 행인의 상자에 작업자의 옷이 73% 섞였다."""
    mixed = 0.73 * RED + 0.27 * BLUE; w = (0.77, 6.6)
    way = lambda k: (1.59 - 0.57 * min(k, 0.6), 6.75 + 0.63 * min(k, 0.6))
    trk, t = started(*w, scene=lambda _: [(*w, RED), (1.59, 6.75, BLUE)])
    t, _, _ = run(trk, t, 0.7, lambda k: [(*w, RED), (*way(k), BLUE if k < 0.5 else mixed)])
    for _ in range(60):
        t += DT; s = trk.update(t, see(CAM, (*way(9), mixed)))
        assert s.state != 'VISIBLE' or np.hypot(*(s.xy - w)) < 0.4, (s, t)


def test_worker_does_not_grab_a_known_person_standing_behind():
    alike = 0.77 * RED + 0.23 * BLUE; behind = (0.35, 6.4)    # 작업자와 같은 시선 위, 뒤쪽
    trk, t = started(1.2, 7.2, scene=lambda _: [(1.2, 7.2, RED), (*behind, alike)])
    for _ in range(40):
        t += DT; s = trk.update(t, see(CAM, (*behind, alike)))
        assert s.state != 'VISIBLE' or np.hypot(*(s.xy - (1.2, 7.2))) < 0.1, s


def test_thin_slice_of_a_person_is_not_used_for_colors():
    o, = observe(CAM, [[578, 58, 608, 355]], [0.9], [RED])
    assert not o.clean


def test_person_revealed_behind_the_worker_is_not_the_worker_with_hidden_feet():
    """seed 2 crowd: 작업자에게 늘 겹쳐 있던 뒷사람이, 작업자가 비켜서며 드러났다. 그 상자에는 작업자의 옷 색이 묻어 있다."""
    bleed, turned = 0.95 * RED + 0.05 * BLUE, 0.68 * RED + 0.32 * BLUE
    trk, t = started(1.4, 7.3, scene=lambda _: [(1.4, 7.3, RED), (0.55, 6.6, bleed)])
    for i in range(1, 16):
        t += DT; p = (1.4 - 0.06 * i, 7.3 + 0.05 * i)
        s = trk.update(t, see(CAM, (*p, turned), (0.55, 6.6, bleed)))
        assert s.state == 'VISIBLE' and np.hypot(*(s.xy - p)) < 0.35, (i, s, p)


# ---- block_4 (2026-12-31 seed 4): 행인이 비킬 때 짝이 뒤바뀜. 상자는 녹화에서 나온 값 ----
def test_passerby_leaving_does_not_swap_with_the_worker_behind():
    w, mixed = (0.83, 6.55), 0.65 * RED + 0.35 * BLUE                         # 행인의 상자에 뒤의 작업자 옷이 비친다
    trk, t = started(*w, scene=lambda _: [(*w, RED), (2.1, 6.3, BLUE)])
    def step(*seen):
        nonlocal t
        t += DT; s = trk.update(t, observe(CAM, [b for b, _ in seen], [0.9] * len(seen), [k for _, k in seen]))
        assert s.state != 'VISIBLE' or np.hypot(*(s.xy - w)) < 0.4, (round(t, 1), s)
    for x in range(6):                                                         # 행인이 앞으로 와서 선다
        a = 233 + (561 - 233) * (x + 1) / 6; step(([a, 1, a + 125, 438], BLUE), ([552, 0, 667, 361], RED))
    for _ in range(50):
        step(([561, 1, 681, 437], mixed), ([553, 0, 613, 131], RED))
    step(([544, 0, 667, 437], mixed))
    step(([521, 2, 657, 436], mixed), ([600, 0, 666, 127], 0.6 * RED + 0.4 * BLUE))
    step(([498, 1, 629, 435], BLUE), ([577, 0, 667, 354], 0.6 * RED + 0.4 * BLUE))
    for a in (478, 457, 436, 417, 400, 380, 360, 340, 320, 300, 280, 260, 240):
        step(([a, 1, a + 140, 438], BLUE), ([556, 0, 667, 357], RED))


def test_wrong_position_kept_without_seeing_feet_is_corrected_when_feet_appear():
    w = (0.83, 6.55); trk, t = started(*w)
    trk.worker.x[:2] = trk.worker.last = np.array((1.31, 7.03))               # 어떤 이유로든 위치가 틀어졌고
    trk.worker.boxes = {}
    for _ in range(2):                                                         # 그동안 발은 보이지 않았다
        t += DT; trk.update(t, observe(CAM, [[561, 0, 667, 356], [540, 100, 680, 500]], [0.9, 0.3], [RED, BLUE]))
    for i in range(15):
        t += DT; s = trk.update(t, see(CAM, (*w, RED)))
    assert s.state == 'VISIBLE' and np.hypot(*(s.xy - w)) < 0.2, s


# ---- 보고서 4절의 원인 A, B, C (2026-12-31 seed 5~9) ----
CAM2 = Camera('c2', 2.93, 4.35, 2.0, math.radians(225), math.radians(40), math.radians(88), 1280, 720)


def test_start_picks_the_nearest_person_over_all_cameras():
    """A: 1번 웹캠에는 통로 너머의 행인만, 2번 웹캠에는 작업자와 행인이 보인다 (low-cross)."""
    trk, w, a, t = WorkerTracker(), (0.85, 2.16), (2.05, 2.03), 0.0; trk.start(t, w)
    for _ in range(20):
        t += DT; s = trk.update(t, see(CAM, (*a, BLUE)) + see(CAM2, (*a, BLUE), (*w, RED)))
    assert s.state == 'VISIBLE' and np.hypot(*(s.xy - w)) < 0.2, s


def test_start_waits_when_nobody_stands_at_the_given_place():
    trk, t = WorkerTracker(), 0.0; trk.start(t, (0.85, 2.16))
    for _ in range(40):
        t += DT; s = trk.update(t, see(CAM2, (2.05, 2.03, BLUE))); assert s.state != 'VISIBLE', s


def test_walking_passerby_mixed_with_worker_colors_does_not_take_over():
    """B: 걷는 행인의 상자는 한 장마다 약 65%만 겹친다 (cross_5의 상자와 옷 거리)."""
    w = (0.85, 6.59); mix = lambda k: k * RED + (1 - k) * BLUE
    trk, t = started(*w, scene=lambda _: [(*w, RED), (2.05, 6.49, BLUE)])
    A = [(251, 449, 459, .3), (276, 466, 458, .3), (302, 481, 458, .3), (327, 497, 456, .3), (352, 513, 457, .33), (377, 530, 457, .33), (402, 547, 456, .35), (428, 565, 456, .35), (452, 585, 456, .38),
         (476, 609, 458, .45), (500, 643, 456, .64), (525, 653, 456, .69), (547, 669, 457, .65), (570, 697, 455, .68), (584, 719, 453, .43), (614, 744, 455, .37), (640, 768, 453, .38), (660, 788, 453, .35), (679, 816, 454, .33), (696, 832, 454, .3)]
    behind = {**{i: [564, 0, 666, 366] for i in range(12)}, 13: [563, 0, 625, 111], 14: [566, 0, 632, 185], 15: [567, 0, 656, 344], **{i: [566, 0, 665, 366] for i in range(16, 20)}}
    for i, (x1, x2, y2, k) in enumerate(A):
        t += DT; b, looks = [[x1, 3, x2, y2]], [mix(k)]
        if i in behind: b.append(behind[i]); looks.append(RED if i != 13 else mix(.68))
        s = trk.update(t, observe(CAM, b, [0.9] * len(b), looks))
        assert s.state != 'VISIBLE' or np.hypot(*(s.xy - w)) < 0.4, (i, s)
    assert s.state == 'VISIBLE'


def test_worker_turning_to_walk_is_kept_even_with_someone_near():
    """C: 걷기 시작하며 몸을 돌려 옷 색 비율이 바뀌었고, 0.8 m 옆에 사람이 있다 (follow_7)."""
    turned = 0.55 * RED + 0.45 * np.eye(4)[2]; near = (0.6, 7.31)
    trk, t = started(0.94, 6.58, scene=lambda _: [(0.94, 6.58, RED), (*near, BLUE)])
    assert look_distance(RED, turned) > 0.45
    for i in range(1, 25):
        t += DT; p = (0.94 + 0.055 * i, 6.58 - 0.04 * i); s = trk.update(t, see(CAM, (*p, turned), (*near, BLUE)))
        assert s.state == 'VISIBLE' and np.hypot(*(s.xy - p)) < 0.35, (i, s, p)
    assert look_distance(trk.worker.look, turned) < 0.45                       # 바뀐 모습도 익혔다


def test_worker_coming_closer_is_followed_while_feet_are_not_trusted():
    """crowd_5: 옆 사람과 상자가 겹쳐 발을 못 믿는 동안 카메라 쪽으로 걸어왔다. 가려진 발은 늘 더 멀리 보이므로 더 가까우면 그만큼은 맞다."""
    trk, t = started(0.7, 5.6)
    for i in range(1, 16):
        t += DT; p = (0.7 + 0.03 * i, 5.6 + 0.07 * i); b = box(CAM, *p); front = [b[0] - 80, 0, b[0] + 0.4 * (b[2] - b[0]), b[3] + 60]
        s = trk.update(t, observe(CAM, [b, front], [0.9, 0.9], [RED, BLUE]))
        assert s.state == 'VISIBLE' and np.hypot(*(s.xy - p)) < 0.35, (i, s, p)


def test_start_works_when_the_workers_feet_are_covered():
    trk, w, t = WorkerTracker(), (0.7, 6.4), 0.0; trk.start(t, w); b = box(CAM, *w, foot=0.3)
    for _ in range(6):
        t += DT; s = trk.update(t, observe(CAM, [b, [b[0] - 60, 5, b[0] + 0.5 * (b[2] - b[0]), b[3] + 200]], [0.9, 0.9], [RED, BLUE]))
    assert s.state == 'VISIBLE' and np.hypot(*(s.xy - w)) < 0.3, s
    for _ in range(3):                                                         # 앞사람이 비키면 옷을 배운다
        t += DT; s = trk.update(t, see(CAM, (*w, RED)))
    assert look_distance(trk.worker.look, RED) < 0.1


def test_blocker_does_not_learn_the_colors_of_the_hidden_worker():
    """block_1: 뒤에 완전히 가려진 작업자의 옷이 행인의 상자에 비친다."""
    trk, t = started(0.7, 6.53, scene=lambda _: [(0.7, 6.53, RED), (1.7, 6.2, BLUE)])
    for i in range(80):
        t += DT; k = min(1, i / 10); s = trk.update(t, see(CAM, (1.7 - .52 * k, 6.2 + .84 * k, 0.5 * RED + 0.5 * BLUE if k == 1 else BLUE)))
    assert s.state == 'OCCLUDED' and min(look_distance(o.look, RED) for o in trk.others) > 0.6, s


def test_box_almost_touching_image_bottom_is_not_trusted_as_feet():
    o, = observe(CAM2, [[738, 141, 1113, 711]], [0.9], [RED]); assert not o.foot_ok


def test_worker_with_covered_feet_and_changed_colors_is_kept_by_its_box():
    """follow_9: 뒤따르는 사람이 발을 가리고, 멀어지며 옷 색 비율이 바뀌었다."""
    turned = 0.6 * RED + 0.4 * np.eye(4)[2]; trk, t = started(2.2, 5.0); x = 0.0
    for i in range(12):
        t += DT; b = box(CAM, 2.2, 5.0 - .05 * i); s = trk.update(t, observe(CAM, [b, [b[0] + 40, 0, b[2] + 60, b[3] + 60]], [0.9, 0.9], [turned, BLUE]))
        assert s.state == 'VISIBLE', (i, s)


def test_bystander_does_not_take_the_box_of_someone_in_other_clothes():
    """blind_9: 구석에 선 사람(파랑)이 잠깐 안 잡힌 사이, 발이 화면 아래로 잘린 작업자(빨강)의 상자를 가져갔다."""
    trk, t = WorkerTracker(), 0.0; trk.start(t, (2.2, 7.5)); stay = [793, 0, 976, 362]
    for _ in range(20):
        t += DT; trk.update(t, see(CAM, (2.2, 7.5, RED)) + observe(CAM2, [stay], [0.9], [BLUE]))
    other = trk.others[0]; at = other.x[:2].copy()
    t += DT                                                                    # 한 장 안 잡힘
    for b in ([658, 18, 1019, 716], [648, 31, 980, 714], [619, 12, 888, 643], [609, 5, 863, 624]):
        t += DT; trk.update(t, observe(CAM2, [b], [0.9], [0.73 * RED + 0.27 * BLUE]))        # 옷 차이 0.69
    assert np.hypot(*(other.x[:2] - at)) < 0.2, other.x


# ---- 2차 평가의 실패 (2026-12-31 seed 10~14) ----
def test_feet_back_from_below_the_image_reset_a_drifted_position():
    """follow_14: 발이 화면 아래로 잘린 동안 위치가 벌어졌고(여기서는 0.57 m), 발이 다시 보인 작업자를 새 사람으로 등록했다."""
    trk, t = WorkerTracker(), 0.0; trk.start(t, (1.75, 3.9))
    for i in range(10):
        t += DT; trk.update(t, see(CAM2, (1.75, 3.9, RED)))
    cut = [653, 88, 1018, 716]; w = np.array(observe(CAM2, [[613, 23, 894, 665]], [0.9], [RED])[0].xy)
    for b in [[705, 123, 1049, 712], cut] + [[630, 54, 949, 713]] * 10:
        t += DT; trk.update(t, observe(CAM2, [b], [0.9], [RED]))
    trk.worker.x[:2] = trk.worker.last = w + (0.42, 0.38); trk.worker.x[2:] = 0; trk.worker.P[:2, :2] = np.eye(2) * 0.05 ** 2
    for b in ([613, 23, 894, 665], [606, 14, 872, 642], [599, 5, 851, 620], [592, 3, 832, 593], [585, 1, 814, 567]):
        t += DT; o = observe(CAM2, [b], [0.9], [RED]); at = o[0].xy; s = trk.update(t, o)
        assert s.state == 'VISIBLE' and np.hypot(*(s.xy - at)) < 0.3 and not trk.others, (b, s, at)            # 0.1초도 새 사람으로 보지 않는다


def test_lookalike_in_plain_view_elsewhere_does_not_block_finding_the_worker():
    """low-decoy_10: 닮은 옷의 사람이 줄곧 다른 자리에 보였다. 다시 나타난 사람은 그 사람일 수 없다."""
    trk, t = started(scene=lambda _: [(1.0, 7.0, RED), (2.0, 5.2, RED)])
    t, _, _ = run(trk, t, 4, lambda _: [(2.0, 5.2, RED)])
    _, s, _ = run(trk, t, 1, lambda _: [(1.0, 7.0, RED), (2.0, 5.2, RED)])
    assert s.state == 'VISIBLE' and np.hypot(*(s.xy - (1.0, 7.0))) < 0.3, s


def test_lookalike_who_also_vanished_still_blocks():
    trk, t = started(scene=lambda _: [(1.0, 7.0, RED), (2.0, 5.2, RED)])
    t, _, _ = run(trk, t, 2, lambda _: [(2.0, 5.2, RED)])
    t, _, _ = run(trk, t, 1.5, lambda _: [])
    _, s, _ = run(trk, t, 1, lambda _: [(1.2, 6.8, RED)])
    assert s.state == 'UNSURE', s


def test_lookalike_who_jumped_while_unseen_still_blocks():
    """닮은 사람이 잠깐 안 보인 뒤 다른 자리에서 이어졌다면, 그 자리의 사람이 작업자일 수도 있다."""
    trk, t = started(scene=lambda _: [(1.0, 7.0, RED), (1.9, 6.2, RED)])
    t, _, _ = run(trk, t, 1, lambda _: [(1.9, 6.2, RED)])
    t, _, _ = run(trk, t, 0.6, lambda _: [])
    t, _, _ = run(trk, t, 1, lambda _: [(1.4, 6.6, RED)])
    _, s, _ = run(trk, t, 1, lambda _: [(1.4, 6.6, RED), (2.1, 5.4, RED)])
    assert s.state == 'UNSURE', s


def test_person_appearing_right_beside_the_lookalike_still_blocks():
    trk, t = started(scene=lambda _: [(1.0, 7.0, RED), (2.0, 5.2, RED)])
    t, _, _ = run(trk, t, 3, lambda _: [(2.0, 5.2, RED)])
    _, s, _ = run(trk, t, 1, lambda _: [(1.4, 5.7, RED), (2.0, 5.2, RED)])
    assert s.state == 'UNSURE', s

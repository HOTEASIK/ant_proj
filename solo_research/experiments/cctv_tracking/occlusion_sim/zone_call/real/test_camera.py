"""camera.py 시험: 바닥 점으로 실물 웹캠의 자리와 방향을 구한다"""
import cv2
import numpy as np

from camera import RealCamera, solve

K, D = np.array([[720., 0, 655], [0, 725, 350], [0, 0, 1]]), np.array([-.25, .08, .001, -.001, 0.])


def truth():
    """(0.3, 4.4) 높이 2 m에서 안쪽을 내려다보는 웹캠. 옆으로 3도 기울어 있다."""
    f = np.array([.6, -.45, -.66]); f /= np.linalg.norm(f); r = np.cross(f, (0, 0, 1)); r /= np.linalg.norm(r); R = np.stack([r, np.cross(f, r), f]); a = np.radians(3)
    R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]) @ R; C = np.array([.3, 4.4, 2.]); return R, C


def see(p, noise=0., seed=0):
    R, C = truth(); q = cv2.projectPoints(np.c_[p, np.zeros(len(p))], cv2.Rodrigues(R)[0], -R @ C, K, D)[0][:, 0]; return q + np.random.default_rng(seed).normal(0, noise, q.shape)


FIT = np.array([(1.2, 3.8), (2.6, 3.9), (1.1, 2.6), (2.7, 2.4), (1.9, 3.2), (2.2, 1.6), (.9, 3.2)], float); TEST = np.array([(1.6, 3.5), (2.3, 2.9), (1.5, 2.2), (2.5, 3.3)], float)


def test_finds_where_the_camera_is():
    c = solve('1', K, D, (1280, 720), see(FIT), FIT); assert np.allclose((c.x, c.y, c.z), truth()[1], atol=.01)


def test_unused_floor_points_land_where_they_are():
    c = solve('1', K, D, (1280, 720), see(FIT, 1.), FIT); assert np.percentile(c.floor_error(see(TEST, 1., 1), TEST), 95) < .05


def test_saved_camera_is_the_same(tmp_path):
    c = solve('1', K, D, (1280, 720), see(FIT), FIT); c.save(tmp_path / 'c.json'); d = RealCamera.load(tmp_path / 'c.json'); assert np.allclose(c.project([(2, 3, 0), (2, 3, 1.7)]), d.project([(2, 3, 0), (2, 3, 1.7)]))


def test_tracker_can_place_a_person_with_it():
    """상자 → 발 위치. 휜 사진을 편 뒤의 좌표에서 계산한다."""
    c = solve('1', K, D, (1280, 720), see(FIT), FIT); g = np.array((2., 3.)); ring = [(g[0] + .2 * np.cos(a), g[1] + .2 * np.sin(a), z) for a in np.arange(12) * np.pi / 6 for z in (0, 1.7)]; q = c.project(ring)
    assert np.linalg.norm(np.array(c.foot_from_box([*q.min(0), *q.max(0)])) - g) < .15

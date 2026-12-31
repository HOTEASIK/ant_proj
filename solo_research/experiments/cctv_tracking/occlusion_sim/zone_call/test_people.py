"""people.py 시험: 추적 결과를 구역 판단에 넣을 형식으로 바꾸는지. 카메라 두 대와 상자를 만들어 넣는다."""
# 플로우차트에서 보는 곳: 2쪽의 상태를 1쪽의 후보로 옮기는 부분
import sys, pathlib
import numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from people import People
from person_tracker import Camera, observe
from zone_goal import LOST, SEEN

CAMS = [Camera(n, 2.93, y, 2.0, np.radians(225), np.radians(t), np.radians(88), 1280, 720) for n, y, t in (('webcam_1', 8.78, 35), ('webcam_2', 4.35, 40))]
LOOK = np.eye(21)[[1, 6, 12]]


def see(t, where):
    """where: (x, y, 옷 번호) 목록 → 두 카메라의 관측"""
    out = []
    for c in CAMS:
        for x, y, k in where:
            q = c.project(np.array([(x + a, y + b, z) for a in (-.2, .2) for b in (-.2, .2) for z in (0., 1.7)])); u, v = q[:, 0], q[:, 1]
            if u.min() < 0 or u.max() > 1280 or v.max() > 720 or v.min() < -200 or c is CAMS[0] and y < 4.9 or c is CAMS[1] and y > 4.8: continue
            out += observe(c, np.array([[u.min(), max(0, v.min()), u.max(), v.max()]]), np.array([.9]), LOOK[[k]])
    return out


def run(p, t0, t1, f):
    for t in np.arange(t0, t1, .1): p.update(t, see(t, f(t)))


def test_called_people_keep_their_number_and_new_people_get_another():
    p = People(); run(p, 0, 1, lambda t: [(1.0, 6.5, 0), (1.8, 5.9, 1)]); v = p.visible(); assert len(v) == 2
    k = min(v, key=lambda i: np.linalg.norm(v[i] - (1.0, 6.5))); p.call(1., [k]); run(p, 1.1, 5, lambda t: [(1.0, 6.5, 0), (1.8, 5.9, 1)]); s = p.seen()
    assert s[k][1] == SEEN and np.linalg.norm(s[k][0] - (1.0, 6.5)) < .4 and len(s) == 2


def test_hidden_person_is_left_out_then_becomes_lost():
    p = People(); run(p, 0, 1, lambda t: [(1.0, 6.5, 0)]); k, = p.visible(); p.call(1., [k]); run(p, 1.1, 3, lambda t: [(1.0, 6.5, 0)])
    run(p, 3, 6, lambda t: []); assert p.seen() == {}; run(p, 6, 15, lambda t: []); assert p.seen()[k][1] == LOST


def test_one_person_is_not_reported_twice():
    p = People(); f = lambda t: [(1.0 + .1 * min(t, 8), 6.5, 0)]; run(p, 0, 1, f); p.call(1., list(p.visible())); run(p, 1.1, 10, f); assert len(p.seen()) == 1

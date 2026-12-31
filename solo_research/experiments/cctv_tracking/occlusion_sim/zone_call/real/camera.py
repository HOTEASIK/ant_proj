"""실물 웹캠. 렌즈가 휘게 찍은 사진을 편 뒤, 편 사진에서는 person_tracker.Camera와 똑같이 계산한다."""
import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from person_tracker import Camera  # noqa: E402


# [플로우차트 2쪽] "발 위치를 지도 좌표로 바꾼다"의 실물용. 플로우차트가 말하는 "실물은 보정 파일이 필요"가 이것이다
class RealCamera(Camera):
    def __init__(self, name, K, D, size, R, xyz, check=None):
        """K, D: 렌즈 값, R: 지도 → (오른쪽, 아래, 앞), xyz: 지도에서 웹캠의 자리 m, check: 쓰지 않은 바닥 점으로 잰 오차"""
        self.name, self.K, self.D, (self.w, self.h), self.R, self.check = name, np.array(K, float), np.array(D, float).ravel(), size, np.array(R, float), check
        self.x, self.y, self.z = map(float, xyz); self.f = float((self.K[0, 0] + self.K[1, 1]) / 2); self.flat = np.array([[self.f, 0, self.w / 2], [0, self.f, self.h / 2], [0, 0, 1]]); self.maps = None

    def straight(self, im):
        """휜 사진 → 편 사진"""
        if self.maps is None: self.maps = cv2.initUndistortRectifyMap(self.K, self.D, None, self.flat, (self.w, self.h), cv2.CV_16SC2)
        return cv2.remap(im, *self.maps, cv2.INTER_LINEAR)

    def straight_points(self, px): return cv2.undistortPoints(np.asarray(px, float).reshape(-1, 1, 2), self.K, self.D, P=self.flat)[:, 0]

    def floor_error(self, px, xy):
        """찍힌 바닥 점(휜 사진의 좌표)을 지도로 옮겨 실제 위치와의 거리 m를 잰다. 바닥이 아니면 무한대"""
        g = [self.ground(*p) for p in self.straight_points(px)]; return np.array([np.inf if a is None else np.linalg.norm(np.subtract(a, b)) for a, b in zip(g, xy)])

    def save(self, f): Path(f).write_text(json.dumps(dict(camera_id=self.name, K=self.K.tolist(), D=self.D.tolist(), size=[self.w, self.h], R=self.R.tolist(), xyz=[self.x, self.y, self.z], check=self.check), indent=1))

    @classmethod
    def load(cls, f): d = json.loads(Path(f).read_text()); return cls(d['camera_id'], d['K'], d['D'], d['size'], d['R'], d['xyz'], d['check'])


def solve(name, K, D, size, px, xy):
    """바닥 점 6개 이상의 화면 좌표와 지도 좌표로 웹캠의 자리와 방향을 구한다."""
    if len(px) < 6: raise ValueError('바닥 점이 6개 이상이어야 함')
    # 한 평면의 점으로 구하면 답이 둘 나온다. 바닥 위에 있고 화면 오차가 작은 쪽을 고른다
    p = np.c_[xy, np.zeros(len(xy))].astype(float); _, rs, ts, _ = cv2.solvePnPGeneric(p, np.asarray(px, float), np.array(K, float), np.array(D, float), flags=cv2.SOLVEPNP_IPPE); best = None
    for r, t in zip(rs, ts):
        r, t = cv2.solvePnPRefineLM(p, np.asarray(px, float), np.array(K, float), np.array(D, float), r, t); R = cv2.Rodrigues(r)[0]; c = (-R.T @ t).ravel(); e = np.linalg.norm(cv2.projectPoints(p, r, t, np.array(K, float), np.array(D, float))[0][:, 0] - px, axis=1).mean()
        if c[2] > 0 and (best is None or e < best[0]): best = e, R, c
    if best is None: raise ValueError('웹캠이 바닥 위에 있는 답이 없음. 점의 순서와 좌표를 확인')
    return RealCamera(name, K, D, size, best[1], best[2])

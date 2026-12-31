"""웹캠 여러 대의 사람 상자를 지도 위에서 이어 작업자 한 명을 놓치지 않게 하는 추적기.

흐름: 상자 → 발 위치와 오차(observe) → 지도에서 사람마다 칼만 필터 → 작업자 상태
  VISIBLE   지금 보임
  OCCLUDED  가려짐. 마지막 위치를 유지하고, 걸어서 갈 수 있는 범위 안에서 같은 옷을 기다린다
  UNSURE    누구인지 확실하지 않음. 표식(ArUco) 확인(confirm) 전에는 스스로 풀지 않는다
원칙: 놓치는 것보다 다른 사람을 작업자라고 하는 것이 더 위험하다. 애매하면 UNSURE.
"""
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np
from scipy.optimize import linear_sum_assignment


@dataclass
class Config:
    # 관측 오차
    px_err: float = 6.0             # 상자 아래쪽의 오차 px
    bottom: float = 12.0            # 상자 아래가 화면 끝에서 이 안이면 발이 잘린 것으로 봄 px
    side_err: float = 0.08          # 시선에 수직인 방향의 기본 오차 m
    hidden_err: float = 1.5         # 발이 안 보일 때 시선 방향의 오차 m
    # 움직임
    accel: float = 1.5              # 사람의 가속 m/s²
    walk: float = 1.2               # 찾는 범위가 넓어지는 속도 m/s (실험계획서 3단계의 중심값)
    reach0: float = 0.5             # 찾는 범위의 처음 크기 m
    speed: float = 2.0              # 사람이 이보다 빨리 움직였다면 다른 사람이다 m/s
    slack: float = 0.3              # 위치 오차로 봐주는 이동 m
    same_box: float = 0.5           # 직전 자기 상자와 이만큼 겹치면(IoU) 옷 색이 달라져도 같은 사람. 걷는 사람은 한 장(0.1초)마다 약 0.65
    start_near: float = 0.5         # 처음 알려 준 위치에서 이 안에 있는 사람만 작업자로 정한다 m
    slice: float = 4.5              # 상자의 세로 ÷ 가로가 이보다 크면 몸 일부만 보이는 것
    # 연결
    gate: float = 13.8              # 마할라노비스 거리² 한계 (자유도 2, 99.9%)
    look_max: float = 0.45          # 옷이 이보다 다르면 다른 사람 (0 같음, 1 다름)
    look_alone: float = 0.8         # 방금까지 보였고 주변에 헷갈릴 사람이 없을 때의 한계. 몸을 돌리면 색 비율이 바뀐다
    alone: float = 1.0              # 이 안에 다른 사람이 없으면 "주변에 없음" m
    look_weight: float = 12.0       # 거리와 옷을 합칠 때 옷의 무게
    birth_conf: float = 0.5         # 새 사람을 만드는 최소 확신도
    birth_gap: float = 0.6          # 이미 있는 사람과 이보다 가까우면 새로 만들지 않음 m
    hits: int = 3                   # 이만큼 보여야 진짜 사람으로 봄
    rematch_s: float = 1.0          # 이보다 오래 안 보였으면 바로 잇지 않고 새 사람으로 본 뒤 따진다 s
    short: float = 0.06             # 평소 키보다 이만큼 작게 나오고 멀어졌으면 발이 가려진 것 m
    farther: float = 0.25           # 위에서 말하는 "멀어짐" m
    jump: float = 0.5               # 한 번에 이만큼 뒤로 튀면 걸은 것이 아니라 발이 가려진 것 m
    clear_side: float = 0.6         # 발이 가려진 뒤 옆으로 이만큼 움직이면 자재를 벗어난 것으로 봄 m
    # 작업자 상태
    blink_s: float = 0.3            # 이만큼 안 보이는 것은 가림으로 치지 않음 s
    occluded_s: float = 10.0        # person_occluded_s. 이보다 오래 안 보이면 UNSURE
    close: float = 0.6              # 닮은 사람과 이보다 가까운 채로 놓치면 UNSURE m


# [플로우차트 2쪽] "발 위치를 지도 좌표로 바꾼다: 카메라의 위치와 각도로 계산"
class Camera:
    """왜곡이 없는 고정 카메라. 각도는 라디안, yaw는 +x가 0, tilt는 아래쪽이 +."""

    def __init__(self, name, x, y, z, yaw, tilt, hfov, w, h):
        self.name, self.x, self.y, self.z, self.yaw, self.tilt, self.hfov, self.w, self.h = name, x, y, z, yaw, tilt, hfov, w, h
        self.f = w / 2 / math.tan(hfov / 2)
        cy, sy, ct, st = math.cos(yaw), math.sin(yaw), math.cos(tilt), math.sin(tilt)
        self.R = np.array([(sy, -cy, 0), (-st * cy, -st * sy, -ct), (ct * cy, ct * sy, -st)])     # 지도 → (오른쪽, 아래, 앞)

    @classmethod
    def from_sdf(cls, path):
        """월드 파일의 카메라 센서를 읽는다. 배치를 바꾸면 여기에 저절로 반영된다."""
        out = []
        for s in ET.parse(path).iter('sensor'):
            if s.get('type') == 'camera':
                x, y, z, _, tilt, yaw = map(float, s.find('pose').text.split())
                c = s.find('camera')
                out.append(cls(s.get('name'), x, y, z, yaw, tilt, float(c.find('horizontal_fov').text), int(c.find('image/width').text), int(c.find('image/height').text)))
        return out

    def project(self, points):
        """지도의 점 (m) → 화면 (px). 카메라 뒤쪽은 nan."""
        p = (np.asarray(points, float) - (self.x, self.y, self.z)) @ self.R.T
        d = np.where(p[:, 2] > 0.05, p[:, 2], np.nan)
        return np.stack([self.w / 2 + self.f * p[:, 0] / d, self.h / 2 + self.f * p[:, 1] / d], 1)

    def ground(self, u, v):
        """화면의 점 → 바닥 위치 (x, y). 지평선 위쪽이면 None."""
        r = self.R.T @ ((u - self.w / 2) / self.f, (v - self.h / 2) / self.f, 1.0)
        return None if r[2] > -1e-3 else (self.x - r[0] * self.z / r[2], self.y - r[1] * self.z / r[2])

    def foot_from_box(self, b, height=1.7, r=0.22, shoe=0.15):
        """상자 → 발의 바닥 위치. 화면 옆쪽에서는 사람이 기울어 보여 상자 가운데가 발이 아니므로 그 차이를 뺀다.
        상자 아래도 발 가운데가 아니라 카메라 쪽 신발 끝이므로, 발 반지름(shoe)만큼 뒤로 옮긴다."""
        want = np.array([(b[0] + b[2]) / 2, b[3]]); px = want.copy()
        for _ in range(4):
            g = self.ground(*px)
            if g is None:
                return None
            ring = [(g[0] + r * math.cos(a), g[1] + r * math.sin(a), z) for a in np.arange(8) * math.pi / 4 for z in (0, height)]
            u = self.project(ring)[:, 0]
            if np.isnan(u).any():
                return g
            d = math.hypot(g[0] - self.x, g[1] - self.y); toe = [(g[0] - shoe * (g[0] - self.x) / d, g[1] - shoe * (g[1] - self.y) / d, 0), (*g, 0)]
            near, mid = self.project(toe)
            px = want - ((u.min() + u.max()) / 2 - mid[0], near[1] - mid[1])
        return self.ground(*px)

    def height_at(self, xy, v):
        """바닥 위치 xy에 선 사람의 머리가 화면 높이 v에 보일 때의 키 (m)."""
        lo, hi = 0.0, 2.6
        for _ in range(24):
            mid = (lo + hi) / 2; row = self.project([(*xy, mid)])[0, 1]
            lo, hi = (mid, hi) if row > v else (lo, mid)
        return lo


@dataclass
class Obs:
    cam: Camera
    box: np.ndarray
    conf: float
    look: np.ndarray
    xy: np.ndarray
    height: float                   # 발이 상자 아래에 있다고 볼 때의 키 m. 머리가 화면 위로 잘리면 None
    cov: np.ndarray                 # foot_ok에 맞는 오차
    cov_hidden: np.ndarray          # 발이 가려졌다고 볼 때, 짝을 찾는 데 쓰는 오차
    cov_ray: np.ndarray             # 발이 가려졌을 때, 위치를 고치는 데 쓰는 오차 (방향은 믿고 거리는 그대로 둠)
    foot_ok: bool
    t: float                        # 시각 (추적기가 채움)
    clean: bool                     # 다른 사람과 겹치거나 일부만 보이지 않아 옷 색을 믿을 수 있음
    apart: bool = True              # 어떤 상자와도 닿지 않음


# [플로우차트 2쪽] "발이 제대로 보이는가?"의 화면 밖(cut)과 다른 사람(covered). 자재에 가린 것은 Track.feet_hidden이 본다
def observe(cam, boxes, confs, looks, cfg=Config()):
    """한 카메라의 사람 상자들을 지도 위 관측으로 바꾼다."""
    out = []
    for i, (b, conf, look) in enumerate(zip(boxes, confs, looks)):
        b = np.asarray(b, float); xy = cam.foot_from_box(b)
        if xy is None:
            continue
        xy = np.array(xy); d = xy - (cam.x, cam.y); dist = np.linalg.norm(d); ray = d / dist; side = np.array([-ray[1], ray[0]])
        covered = overlap = False
        for j, o in enumerate(boxes):
            if j != i and min(b[2], o[2]) > max(b[0], o[0]) and min(b[3], o[3]) > max(b[1], o[1]):
                wide = (min(b[2], o[2]) - max(b[0], o[0])) / (b[2] - b[0])
                near = o[3] > b[3]                                        # 상자 아래가 더 낮으면 더 가까운 사람
                covered |= near and wide > 0.25 and o[1] < b[3]
                overlap |= near and wide > 0.25
        # along: 시선 방향 오차(멀수록 커짐), across: 옆 방향 오차. 발이 안 보이면 along 대신 hidden_err를 쓴다
        cut = b[3] >= cam.h - cfg.bottom
        slant = math.hypot(dist, cam.z)
        along, across = cfg.px_err * slant ** 2 / (cam.f * cam.z) + 0.05, cfg.px_err * slant / cam.f + cfg.side_err
        make = lambda s: np.outer(ray, ray) * s ** 2 + np.outer(side, side) * across ** 2
        hidden, ok = make(cfg.hidden_err), not (cut or covered)
        out.append(Obs(cam, b, float(conf), np.asarray(look, float), xy, cam.height_at(xy, b[1]) if b[1] > 2 else None, make(along) if ok else hidden, hidden, make(0.5), ok, 0.0, not overlap and b[3] - b[1] < cfg.slice * (b[2] - b[0]),
                       not any(j != i and min(b[2], o[2]) > max(b[0], o[0]) and min(b[3], o[3]) > max(b[1], o[1]) for j, o in enumerate(boxes))))
    return out


def look_distance(a, b):
    """옷 색 히스토그램의 거리 (바타차리야). 0 같음, 1 다름."""
    s = math.sqrt(a.sum() * b.sum())
    return 1.0 if s == 0 else math.sqrt(max(0.0, 1 - float(np.sqrt(a * b).sum()) / s))


class Track:
    def __init__(self, t, xy, cov, look=None):
        self.x = np.array([*xy, 0, 0], float); self.P = np.zeros((4, 4)); self.P[:2, :2] = cov; self.P[2:, 2:] = np.eye(2)
        self.look, self.born, self.t, self.seen, self.hits, self.last, self.height, self.ray_only = look, t, t, t, 0, self.x[:2].copy(), None, False
        self.feet, self.jumped = t, -math.inf                              # 발을 마지막으로 본 시각, 안 보이다가 다른 자리에서 이어진 마지막 시각
        self.boxes = {}                                                    # 카메라마다 마지막 상자와 시각
        self.covered_at = None                                             # 자재에 발이 가려지기 시작한 자리

    def drift(self, t, c):
        """발을 못 본 동안 위치가 벌어졌을 수 있는 거리 m."""
        return c.walk * (t - self.feet) if t - self.feet > c.blink_s else 0.0

    # [플로우차트 2쪽] "화면 아래로 잘렸던 발이 돌아왔는가?" (follow_14 수정). 작업자에게만 쓴다
    def back_in_view(self, o, c):
        """화면 아래로 발이 잘려 있던 상자가 화면 안으로 돌아왔는지. 자재에 가려진 발은 실제보다 멀리 보이지만 이 발은 믿을 수 있다."""
        b, t = self.boxes.get(o.cam.name, (None, 0))
        return b is not None and o.foot_ok and self.covered_at is None and o.t - t <= c.blink_s and b[3] >= o.cam.h - c.bottom \
            and self.drift(o.t, c) > 0 and self.same_box(o, c) > c.same_box and self.look is not None and look_distance(self.look, o.look) < c.look_max

    def predict(self, t, accel):
        dt, self.t = t - self.t, t
        if dt <= 0:
            return
        slow = math.exp(-dt / 0.8) if t - self.seen > 0.3 or self.ray_only else 1.0     # 안 보이면 점점 멈춘다고 본다
        F = np.eye(4); F[0, 2] = F[1, 3] = dt; F[2, 2] = F[3, 3] = slow
        G = np.array([(dt * dt / 2, 0), (0, dt * dt / 2), (dt, 0), (0, dt)])
        self.x = F @ self.x; self.P = F @ self.P @ F.T + G @ G.T * accel ** 2

    def distance2(self, xy, cov):
        r = xy - self.x[:2]
        return float(r @ np.linalg.solve(self.P[:2, :2] + cov, r))

    def spread(self, cov):
        """오차가 클수록 무엇과도 잘 맞아 보이므로 그만큼 벌점을 준다 (정규분포 가능도의 로그 행렬식, 0.1 m 기준)."""
        return math.log(np.linalg.det(self.P[:2, :2] + cov) / 0.1 ** 4)

    def same_box(self, o, c):
        """방금(blink_s 안) 이 카메라에서 본 자기 상자와 겹치는 정도 (IoU)."""
        b, t = self.boxes.get(o.cam.name, (None, 0))
        if b is None or o.t - t > c.blink_s:
            return 0.0
        w, h = min(b[2], o.box[2]) - max(b[0], o.box[0]), min(b[3], o.box[3]) - max(b[1], o.box[1]); area = lambda q: (q[2] - q[0]) * (q[3] - q[1])
        return w * h / (area(b) + area(o.box) - w * h) if w > 0 and h > 0 else 0.0

    # [플로우차트 2쪽] "발이 제대로 보이는가?"의 자재
    def feet_hidden(self, o, c):
        """뒤로 물러난 것처럼 보이지만 사실은 발이 자재에 가려진 것인지. 아래 셋 중 하나면 그렇다."""
        cam = np.array((o.cam.x, o.cam.y)); d = self.x[:2] - cam; ray = d / np.linalg.norm(d); e = o.xy - cam
        back = np.linalg.norm(e) - np.linalg.norm(d); side = abs(e @ (-ray[1], ray[0])) * np.linalg.norm(d) / np.linalg.norm(e)
        if back < c.farther or side > 0.5:
            return False
        small = self.height is not None and o.height is not None and o.height < self.height - c.short       # 평소 키보다 작다
        if self.covered_at is not None:                                      # 이미 가려졌고 아직 그 자재 뒤다
            return small or np.linalg.norm(self.x[:2] - self.covered_at) < c.clear_side
        return small or (self.hits >= c.hits and not self.ray_only and o.t - self.seen < 0.35 and back > c.jump)                    # 한 번에 튀었다. 직전에 발을 봤을 때만 믿는다

    def update(self, t, o, hidden=False, crowded=False, reset=False):
        self.ray_only = hidden or not o.foot_ok
        if not self.ray_only:
            self.feet = t
        if hidden and self.covered_at is None:
            self.covered_at = self.x[:2].copy()
        # [플로우차트 2쪽] "같은 사람으로 보고 위치를 새로 잡는다"
        elif not self.ray_only and (self.covered_at is not None or reset):              # 발이 다시 보인다. 그동안 못 잰 거리를 새로 잡는다
            self.x[:2], self.P[:2, :2], self.covered_at = o.xy, o.cov, None
        xy, cov, look = o.xy, o.cov_ray if self.ray_only else o.cov, o.look if o.clean and not crowded else None
        # [플로우차트 2쪽] "방향만 쓰고 거리는 그대로 둔다"
        if self.ray_only:                                                    # 거리는 알 수 없으니 그대로 두고 방향만 새로 맞춘다
            cam = np.array((o.cam.x, o.cam.y)); e = xy - cam; xy = cam + e / np.linalg.norm(e) * min(np.linalg.norm(self.x[:2] - cam), np.linalg.norm(e))      # 가려진 발은 늘 더 멀리 보인다. 더 가까우면 그만큼은 당긴다
        if not self.ray_only and o.height is not None:
            self.height = o.height if self.height is None else 0.9 * self.height + 0.1 * o.height
        K = self.P[:, :2] @ np.linalg.inv(self.P[:2, :2] + cov)
        self.x = self.x + K @ (xy - self.x[:2]); self.P = self.P - K @ self.P[:2]
        if look is not None:
            self.look = look if self.look is None else 0.95 * self.look + 0.05 * look
        if t > self.seen or self.hits == 0:
            self.hits += 1
        self.seen, self.last = t, self.x[:2].copy(); self.boxes[o.cam.name] = o.box, t


@dataclass
class Status:
    state: str
    xy: np.ndarray                  # VISIBLE이면 지금 위치, 아니면 마지막으로 본 위치
    radius: float                   # 작업자가 있을 수 있는 반경 m
    reason: str


class WorkerTracker:
    def __init__(self, cfg=None):
        self.cfg, self.worker, self.others, self.state, self.reason, self.twins = cfg or Config(), None, [], 'UNSURE', '시작 전', []

    def start(self, t, xy):
        """누가 작업자인지 처음 알려준다 (호출 위치나 표식)."""
        self.worker = Track(t, xy, np.eye(2) * 0.3 ** 2)
        self.state, self.reason = 'OCCLUDED', '첫 확인 대기'

    def confirm(self, t, xy):
        """표식으로 작업자를 확인했다. xy에서 가장 가까운 사람을 작업자로 잡는다."""
        look = self.worker.look
        near = min((o for o in self.others if t - o.seen < 0.5), key=lambda o: np.linalg.norm(o.x[:2] - xy), default=None)
        if near is not None and np.linalg.norm(near.x[:2] - xy) < self.cfg.close:
            self.others.remove(near); self.worker = near; self.twins = [k for k in self.twins if k is not near]
        else:
            self.start(t, xy); self.worker.look = look
        self.state, self.reason = 'OCCLUDED', '표식 확인'

    def people(self):
        """지금 믿을 만한 사람 전부 (작업자 포함)."""
        return [k for k in [self.worker, *self.others] if k is not None and k.hits >= self.cfg.hits]

    def _reach(self, t):
        return self.cfg.reach0 + self.cfg.walk * (t - self.worker.seen)

    def _is_twin(self, k):
        w = self.worker
        return w.look is not None and k.look is not None and look_distance(w.look, k.look) < self.cfg.look_max

    def _near(self, k, r):
        return any(np.linalg.norm(m.x[:2] - k.x[:2]) < r for m in [self.worker, *self.others] if m is not k)

    # [플로우차트 2쪽] "모든 웹캠의 사람을 지도에서 합쳐 추적한다". 웹캠마다 차례로 같은 사람 목록에 짝지으므로 결과가 하나로 합쳐진다
    def _match(self, t, obs):
        """한 카메라의 관측을 사람들과 짝짓는다. 남은 관측을 돌려준다."""
        c = self.cfg
        tracks = ([] if self.state == 'UNSURE' or self.worker.hits == 0 or t - self.worker.seen > c.rematch_s else [self.worker]) + self.others
        if not tracks or not obs:
            return obs
        owner = []                                                           # 상자마다, 방금까지 그 자리에 이어지던 사람
        for o in obs:
            q = [(k.same_box(o, c), n) for n, k in enumerate(tracks) if k.hits >= c.hits and (k is not self.worker or not o.foot_ok or np.linalg.norm(o.xy - k.last) < c.slack + (k.drift(t, c) if k.back_in_view(o, c) else 0))]     # 작업자는 바닥 위치까지 이어져야 한다
            v, n = max(q, default=(0, 0)); owner.append(tracks[n] if v > c.same_box else None)
        cost, hidden, back = np.full((len(tracks), len(obs)), 1e6), np.zeros((len(tracks), len(obs)), bool), np.zeros((len(tracks), len(obs)), bool)
        for i, k in enumerate(tracks):
            alone = t - k.seen <= c.blink_s and not self._near(k, c.alone)
            for j, o in enumerate(obs):
                look = look_distance(k.look, o.look) if k.look is not None else 0.0
                if owner[j] is k and (k is not self.worker or look < c.look_alone):
                    look = 0.0                                               # 끊김 없이 이어진 사람은 옷 색이 달라져도(뒷사람이 비침, 몸을 돌림) 그 사람이다
                elif owner[j] is not None and owner[j] is not k and owner[j] is not self.worker:
                    continue                                                 # 방금까지 다른 사람의 것이던 상자는 빼앗지 않는다
                if look > (c.look_alone if alone and o.clean and o.foot_ok else c.look_max) and (o.clean or k is self.worker):
                    continue
                taken = any(m is not k and t - m.seen <= c.rematch_s and np.linalg.norm(m.x[:2] - o.xy) < c.slack for m in [self.worker, *self.others])
                back[i, j] = k is self.worker and owner[j] is k and k.back_in_view(o, c)
                hidden[i, j] = o.foot_ok and not back[i, j] and not taken and k.feet_hidden(o, c)                 # 그 자리에 이미 아는 사람이 있으면 그 사람이다
                room = c.slack + (k.drift(t, c) if back[i, j] else 0) + c.speed * (t - k.seen) + (0.5 if k.covered_at is not None else 0)
                if o.foot_ok and not hidden[i, j] and k.hits >= c.hits and np.linalg.norm(o.xy - k.last) > room:
                    continue
                d = k.distance2(o.xy, o.cov_hidden if hidden[i, j] else o.cov)
                if d > c.gate and not back[i, j]:
                    continue
                cost[i, j] = d + c.look_weight * look + k.spread(o.cov_hidden if hidden[i, j] else o.cov)
            if (~hidden[i] & (cost[i] < 1e6)).any():                         # 정상으로 설명되는 상자가 있으면 "발이 가려졌다"는 설명은 버린다
                cost[i, hidden[i]] = 1e6
        # 비용의 합이 가장 작은 짝을 고른다. 1e6은 "짝이 될 수 없음"
        used = set()
        for i, j in zip(*linear_sum_assignment(cost)):
            if cost[i, j] < 1e6:
                o = obs[j]; used.add(j); k = tracks[i]
                if t - k.seen > c.blink_s and np.linalg.norm(o.xy - k.last) > c.slack:
                    k.jumped = t                                             # 끊긴 뒤 다른 자리에서 이어졌다. 정말 같은 사람인지 확실하지 않다
                tracks[i].update(t, o, hidden[i, j], tracks[i].look is not None and not (o.apart and tracks[i] is self.worker) and self._near(tracks[i], c.alone), back[i, j])      # 옆 사람의 옷이 상자에 섞이면 색을 배우지 않는다
        return [o for j, o in enumerate(obs) if j not in used]

    def update(self, t, observations):
        """같은 시각의 모든 카메라 관측을 넣고 작업자 상태를 받는다."""
        c, w = self.cfg, self.worker
        for k in [w, *self.others]:
            k.predict(t, c.accel)
        if w.hits == 0 and self.state != 'UNSURE':                           # 처음에는 모든 카메라를 함께 보고, 알려 준 위치에서 가장 가까운 사람을 고른다
            first = min(observations, key=lambda o: self._from_start(o), default=None)
            if first is not None and self._from_start(first) < c.start_near:
                first.t = t; w.x[:2] = first.xy if first.foot_ok else w.last; w.update(t, first); observations = [o for o in observations if o is not first]
            elif t - w.seen > c.rematch_s:
                self.state, self.reason = 'UNSURE', '알려 준 위치에 사람이 없음'
        cams = {}
        for o in observations:
            o.t = t
            cams.setdefault(o.cam.name, []).append(o)
        # 아무와도 짝이 안 된 상자는 발과 옷이 잘 보일 때만 새 사람이 된다
        for obs in cams.values():
            for o in self._match(t, obs):
                known = [w, *self.others] if self.state == 'VISIBLE' else self.others
                if o.conf >= c.birth_conf and o.foot_ok and o.clean and all(np.linalg.norm(o.xy - k.x[:2]) > c.birth_gap for k in known):
                    k = Track(t, o.xy, o.cov, o.look); k.update(t, o); self.others.append(k)
        self.others = [k for k in self.others if t - k.seen < (c.rematch_s if k.hits >= c.hits else 0.5)]
        self._decide(t)
        shown = self.worker
        return Status(self.state, (shown.x[:2] if self.state == 'VISIBLE' else shown.last).copy(), 0.0 if self.state == 'VISIBLE' else self._reach(t), self.reason)

    def _from_start(self, o):
        """알려 준 위치와의 거리 m. 발이 안 보이면 시선에서 옆으로 벗어난 거리만 재고, 발이 보이는 사람을 먼저 고르게 0.2 m를 더한다."""
        p = self.worker.last
        if o.foot_ok:
            return np.linalg.norm(o.xy - p)
        cam = np.array((o.cam.x, o.cam.y)); e = o.xy - cam; d = p - cam; far = np.linalg.norm(e)
        return 0.2 + abs(e[0] * d[1] - e[1] * d[0]) / far if e @ d > 0 and far > np.linalg.norm(d) - self.cfg.slack else np.inf

    # [플로우차트 2쪽] "작업자가 보이는가?"부터 끝까지. 아래 if의 순서가 플로우차트의 순서다 (보임만 코드에서 뒤에 있음)
    def _decide(self, t):
        c, w = self.cfg, self.worker
        gone = t - w.seen
        twins = [k for k in self.others if k.hits >= c.hits and self._is_twin(k)]
        if self.state == 'UNSURE':
            return
        # [플로우차트 2쪽] "닮은 사람과 붙은 채로 놓쳤는가?"의 예. 이번 사진에서 놓쳤으면 0.3초를 기다리지 않는다
        if gone > 1e-6 and self.twin_near(twins):
            self.state, self.reason = 'UNSURE', '닮은 사람과 붙은 채로 놓침'
        # [플로우차트 2쪽] "가려진 지 10초가 지났는가?"의 예
        elif gone > c.occluded_s:
            self.state, self.reason = 'UNSURE', '너무 오래 안 보임'
        elif gone <= c.blink_s:
            if self.state != 'VISIBLE' and w.hits < c.hits:
                return
            self.state, self.reason = 'VISIBLE', '보임'
            self.twins += [k for k in twins if k not in self.twins]          # 작업자와 동시에 보인 닮은 사람이 있었다
        else:
            self.state, self.reason = 'OCCLUDED', '가려짐'
            # [플로우차트 2쪽] "같은 옷의 사람이 다시 나타났는가?". 작업자를 놓친 뒤에 생긴 사람만, 걸어갈 수 있는 거리 안에서 본다
            back = [k for k in twins if k.born > w.seen and np.linalg.norm(k.last - w.last) < self._reach(t)]
            # [플로우차트 2쪽] "닮은 다른 사람일 수도 있는가?". 예면 UNSURE, 아니오면 아래에서 "다시 이어 본다"
            if back and (len(back) > 1 or any(self._could_be(k, back[0]) for k in self.twins)):
                self.state, self.reason = 'UNSURE', '닮은 사람이 있어 구분할 수 없음'
            elif back:
                self.others.remove(back[0]); self.worker = back[0]; self.state, self.reason = 'VISIBLE', '같은 옷으로 다시 찾음'

    def _could_be(self, k, new):
        """닮은 사람 k가 새로 나타난 new일 수 있는지. 작업자를 놓친 뒤로 줄곧 제자리에서 이어졌고 new와 떨어져 함께 보이면 아니다."""
        return k.seen < new.seen - self.cfg.blink_s or k.jumped > self.worker.seen or np.linalg.norm(k.x[:2] - new.x[:2]) < self.cfg.alone

    def twin_near(self, twins):
        return any(np.linalg.norm(k.x[:2] - self.worker.x[:2]) < self.cfg.close and k.born < self.worker.seen for k in twins)

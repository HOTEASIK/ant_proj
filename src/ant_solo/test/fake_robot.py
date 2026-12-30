"""시험용 가짜 로봇. 바퀴 운동, 깊이 카메라의 시야(0.8~2.5 m, 약 40도), 임시 경로 생성기를 흉내 낸다. 시간은 0.05초씩 흐른다."""
import math
import numpy as np
from ant_solo.path_core import make_plan
from ant_solo.robot_base import RobotBase
from ant_solo.tracker_core import Clock, command, errors


class Status:
    def __init__(s, t, e, f): s.t = t; s.e_x, s.e_y, s.e_yaw = e; s.finished = f


class Fake(RobotBase):
    def __init__(self, p, grid, start, things=()):
        super().__init__(p); self.t = 100.; self.grid = grid; self.x = np.array(start, float); self.things = list(things)      # things: 시각 → (x, y, 반경) 또는 None
        self.battery, self.map_status, self.locked, self.docked, self.clock_offset = .9, 'READY', False, True, 0.; self.v = self.w = self.ratio = 0.; self.clk = Clock(); self.st = None; self.ans = {}; self.mem = []; self.push = None
        self.log = []; self.asked = []; self.quality = lambda t: 1.; self.camera = lambda t: True; self.beeps = 0; self.min_gap = math.inf; self.stuck = lambda t: False; self.busy_until = 0; self.dock_ok = True; self.sense(); self.set_match(1.)

    def now(self): return self.t
    def pose(self): return tuple(self.x)

    def sense(self):
        a = np.linspace(-math.pi, math.pi, 360, endpoint=False); pts = [np.zeros((0, 2))]
        for f in self.things:
            o = f(self.t)
            if o is None: continue
            self.min_gap = min(self.min_gap, math.hypot(self.x[0] - o[0], self.x[1] - o[1]) - o[2] - self.p.robot_radius); q = np.c_[o[0] + o[2] * np.cos(a), o[1] + o[2] * np.sin(a)]; pts.append(q[((q - o[:2]) @ (self.x[:2] - o[:2])) > 0])
        q = np.vstack(pts); d = q - self.x[:2]; r = np.hypot(*d.T); b = np.arctan2(d[:, 1], d[:, 0]) - self.x[2]; b = np.arctan2(np.sin(b), np.cos(b)); self.scan, self.scan_t = q, self.t
        if self.camera(self.t): self.cloud = q[(r > self.p.cloud_range_min) & (r < self.p.cloud_range_max) & (abs(b) < math.radians(self.p.cloud_fov_deg / 2))]; self.cloud_t = self.t

    def step(self, dt=.05):
        self.t += dt; a = b = 0.
        if self.plan is not None and self.tracked is self.plan:
            ref = self.plan.ref(self.clk.t); e = errors(self.x, ref); self.clk.step(dt, self.ratio, e[0], self.p); self.st = Status(self.clk.t, e, self.clk.t >= self.plan.duration)
            if self.ratio > 0: a, b = command(self.x, ref, self.ratio, self.p)
        if self.stuck(self.t) or self.locked: a = b = 0.
        self.v += np.clip(a - self.v, -.5 * dt, .5 * dt); self.w += np.clip(b - self.w, -1.5 * dt, 1.5 * dt); self.x += dt * np.array([self.v * math.cos(self.x[2]), self.v * math.sin(self.x[2]), self.w])
        if round(self.t / dt) % 4 == 0: self.sense(); self.set_match(self.quality(self.t))

    def finish(self, job, limit=900.):
        """끝날 때까지 돌린다. 결과를 돌려준다."""
        t0 = self.t
        while self.t - t0 < limit:
            try: next(job)
            except StopIteration as e: return e.value
            self.step()
        raise AssertionError(f'{limit}초 안에 끝나지 않음: {self.log[-5:]}')

    # 관제
    def request_plan(self, goal, group, obs, check, remaining):
        self.mem = [m for m in self.mem if self.t - m[0] < self.p.obstacle_expire_s]
        if obs: self.mem.append((self.t, (obs.x, obs.y, obs.radius)))
        q = make_plan(self.grid, self.pose(), goal, self.p, [m[1] for m in self.mem], remaining); i = f'r{len(self.asked)}'; q.plan_id = i; q.start = self.t + 1.; self.asked.append((check, q.ok)); self.ans[i] = q; return i

    def reply(self, i): return self.ans.get(i)
    def pushed_plan(self): q, self.push = self.push, None; return q
    def ack(self, plan): self.log.append(('ACK', plan.plan_id))

    def state(self, s, reason='', position=None):
        if (s, reason) != (self.last_state, self.reason): self.last_state, self.reason = s, reason; self.log.append((s, reason))

    def progress(self, st): pass
    # tracker
    tracked = None
    def track(self, plan): self.plan = self.tracked = plan; self.clk = Clock(); self.st = None; self.ratio = 0.
    def track_status(self): return self.st
    def run(self, k): self.ratio = k
    def pause(self): self.ratio = 0.
    # 기체
    def bumper_reflex(self): pass
    def beep(self): self.beeps += 1
    def nomotion_update(self): pass
    def send_dock(self, name): self.busy_until = self.t + 3; self.docked = (name == 'dock') if self.dock_ok else self.docked
    def dock_busy(self): return self.t < self.busy_until
    def cancel_dock(self): pass
    def states(self): return [s for s, _ in self.log]

"""케이스마다 실제 주행 순서(drive_logic.py)를 가짜 로봇으로 돌리고, 그 과정을 기록한다. ROS와 Gazebo는 쓰지 않는다.

여기서 만드는 것은 상황(물체, 정지, 고장)뿐이다. 로봇의 판단과 움직임은 모두 우리 코드가 정한다.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path[:0] = [os.path.join(HERE, '..'), os.path.join(HERE, '..', 'test')]

from fake_robot import Fake                     # noqa: E402
from ant_solo.drive_logic import drive          # noqa: E402
from ant_solo.params import Params              # noqa: E402
from ant_solo.path_core import Grid             # noqa: E402

MAP_FOLDER = os.path.expanduser('~/claude/arena_world/maps/mdf_arena')
START = (0.7, 1.0, 1.57)
GOAL = (2.3, 7.6, 1.57)
T0 = 100.0          # 가짜 로봇의 시계가 시작하는 때
SAMPLE_S = 0.2      # 이 간격으로 자세를 적는다


def load_grid():
    """경기장 지도(PGM)를 읽는다. 모르는 칸도 막힌 것으로 본다."""
    with open(os.path.join(MAP_FOLDER, 'map.pgm'), 'rb') as image_file:
        data = image_file.read()
    words = [w for line in data.split(b'\n')[:4] if not line.startswith(b'#') for w in line.split()]
    width, height = int(words[1]), int(words[2])
    image = np.frombuffer(data[-width * height:], np.uint8).reshape(height, width)[::-1]
    return Grid((255 - image) / 255 >= 0.196, 0.05, (-3.5, -3.5))


GRID = load_grid()


class Recorder(Fake):
    """무슨 일이 언제 있었는지 적는 가짜 로봇"""

    def __init__(self, things=(), start=START, **params):
        self.frames, self.events, self.plans = [], [], []
        super().__init__(Params(**params), GRID, start, things)
        self.radii = [0.2] * len(self.things)
        self.schedule = []      # (시각, 할 일)

    def seconds(self):
        return round(self.t - T0, 2)

    def note(self, text):
        """로봇이 아니라 밖에서 일어난 일을 적는다."""
        self.events.append(dict(t=self.seconds(), note=text))

    def state(self, s, reason='', position=None):
        if (s, reason) != (self.last_state, self.reason):
            self.events.append(dict(t=self.seconds(), state=s, reason=reason))
        super().state(s, reason, position)

    def request_plan(self, goal, group, obs, check, remaining):
        request_id = super().request_plan(goal, group, obs, check, remaining)
        if check:
            self.events.append(dict(t=self.seconds(), check=bool(self.ans[request_id].ok)))
        elif not self.ans[request_id].ok:
            self.events.append(dict(t=self.seconds(), noplan=self.ans[request_id].reason))
        return request_id

    def track(self, plan):
        super().track(plan)
        self.plans.append(dict(t=self.seconds(), xy=thin(plan.xyt[:, :2])))

    def step(self, dt=0.05):
        super().step(dt)
        while self.schedule and self.seconds() >= self.schedule[0][0]:
            self.schedule.pop(0)[1](self)
        if round(self.t / dt) % round(SAMPLE_S / dt) == 0:
            things = [thing(self.t) for thing in self.things]
            self.frames.append([self.seconds(), *(round(float(v), 3) for v in self.x),
                                [None if o is None else [round(float(v), 2) for v in o] for o in things]])

    def idle(self, seconds):
        end = self.t + seconds
        while self.t < end:
            self.step()

    def finish(self, job, limit=900.0):
        result = super().finish(job, limit)
        self.events.append(dict(t=self.seconds(), result=result[1], ok=result[0]))
        return result


def thin(points, gap=0.04):
    """그림에 필요한 만큼만 점을 남긴다."""
    kept = [points[0]]
    for point in points[1:]:
        if math.dist(point, kept[-1]) >= gap:
            kept.append(point)
    kept.append(points[-1])
    return [[round(float(x), 3), round(float(y), 3)] for x, y in kept]


def fixed(x, y, radius, start=0.0, end=1e9):
    """start초부터 end초까지 그 자리에 있는 물체"""
    return lambda t: (x, y, radius) if start <= t - T0 < end else None


def walker(y, start, speed=0.5, x0=0.3, x1=2.8, radius=0.15):
    """start초에 나타나 옆으로 가로지르는 사람"""
    def at(t):
        x = x0 + speed * (t - T0 - start)
        return (x, y, radius) if t - T0 >= start and x <= x1 else None
    return at


def lock(r):
    r.locked = True


def unlock_and_go(r, text):
    """관제 담당자가 재개를 승인하고, 출발 명령이 다시 온다."""
    r.locked = False
    r.note(text)
    r.finish(drive(r, GOAL))


# ---------- 케이스 ----------

def normal():
    r = Recorder()
    r.finish(drive(r, GOAL))
    return r


def person_at_start():
    r = Recorder([fixed(0.7, 1.5, 0.15, 0, 14)])
    r.schedule = [(14, lambda r: r.note('사람이 비켰다'))]
    r.finish(drive(r, GOAL))
    return r


def low_battery():
    r = Recorder()
    r.battery = 0.08
    r.finish(drive(r, GOAL))
    r.idle(3)
    return r


def box_on_path():
    r = Recorder([fixed(1.55, 3.2, 0.2)])
    r.finish(drive(r, GOAL))
    return r


def person_crossing():
    r = Recorder([walker(3.0, 5)])
    r.schedule = [(5, lambda r: r.note('사람이 앞을 가로지른다'))]
    r.finish(drive(r, GOAL))
    return r


def door_blocked_then_open():
    r = Recorder([fixed(2.45, 4.85, 0.35, 0, 70)])
    r.schedule = [(70, lambda r: r.note('누군가 문 앞의 짐을 치웠다'))]
    r.finish(drive(r, GOAL))
    return r


def door_blocked_forever():
    r = Recorder([fixed(2.45, 4.85, 0.35)])
    r.finish(drive(r, GOAL))
    return r


def unseen_object():
    r = Recorder()
    r.stuck = lambda t: 15 < t - T0 < 28
    r.schedule = [(15, lambda r: r.note('카메라에 안 보이는 가까운 물체 때문에 충돌 방지가 바퀴를 막는다')),
                  (28, lambda r: r.note('물체가 치워졌다'))]
    r.finish(drive(r, GOAL))
    return r


def stop_button():
    r = Recorder()
    r.schedule = [(12, lambda r: (lock(r), r.note('작업자가 정지 버튼을 눌렀다')))]
    r.finish(drive(r, GOAL))
    r.idle(8)
    unlock_and_go(r, '관제 담당자가 재개를 승인하고 출발 명령을 다시 보냈다')
    return r


def pc_signal_lost():
    """로봇 쪽 동작만 본다. 속도 명령은 PC에서 오므로 신호와 함께 끊긴다."""
    r = Recorder()
    silent = r.p.cmd_vel_timeout_s
    late = r.p.heartbeat_timeout_s
    r.stuck = lambda t: 12 + silent <= t - T0 < 12 + late
    r.schedule = [(12, lambda r: r.note('PC와 연결이 끊겼다. 속도 명령도 안 온다')),
                  (12 + silent, lambda r: r.note('0.5초 동안 명령이 없어 정지 잠금 노드가 속도 0을 보낸다')),
                  (12 + late, lambda r: (lock(r), r.note('1.5초 동안 신호가 없어 스스로 잠근다'))),
                  (20, lambda r: r.note('연결이 돌아왔다. 그래도 잠긴 채로 기다린다'))]
    r.finish(drive(r, GOAL))
    r.idle(12)
    unlock_and_go(r, '관제 담당자가 재개를 승인하고 출발 명령을 다시 보냈다')
    return r


def position_lost_found():
    r = Recorder()
    r.quality = lambda t: 0.4 if 12 < t - T0 < 22 else 0.95
    r.schedule = [(12, lambda r: r.note('지도와 LiDAR가 맞지 않는다 (일치율 0.4)')), (22, lambda r: r.note('일치율이 돌아왔다 (0.95)'))]
    r.finish(drive(r, GOAL))
    return r


def position_lost_forever():
    r = Recorder()
    r.quality = lambda t: 0.4 if t - T0 > 12 else 0.95
    r.schedule = [(12, lambda r: r.note('지도와 LiDAR가 맞지 않는다 (일치율 0.4)'))]
    r.finish(drive(r, GOAL))
    r.idle(4)
    return r


def camera_lost():
    r = Recorder()
    r.camera = lambda t: not 14 < t - T0 < 24
    r.schedule = [(14, lambda r: r.note('깊이 카메라 값이 안 온다')), (24, lambda r: r.note('카메라 값이 다시 온다'))]
    r.finish(drive(r, GOAL))
    return r


def pushed_aside():
    def push(r):
        r.x[0] += 0.5
        r.note('누군가 로봇을 옆으로 50 cm 밀었다')
    r = Recorder()
    r.schedule = [(18, push)]
    r.finish(drive(r, GOAL))
    return r


CASES = [normal, low_battery, person_at_start, box_on_path, person_crossing, door_blocked_then_open,
         door_blocked_forever, unseen_object, stop_button, pc_signal_lost, position_lost_found,
         position_lost_forever, camera_lost, pushed_aside]


def summary(r):
    points = np.array([frame[1:3] for frame in r.frames])
    return dict(frames=r.frames, events=r.events, plans=r.plans, time=r.seconds(),
                length=round(float(np.hypot(*np.diff(points, axis=0).T).sum()), 2) if len(points) > 1 else 0.0,
                gap=None if math.isinf(r.min_gap) else round(r.min_gap, 2), beeps=r.beeps)


if __name__ == '__main__':
    for case in CASES:
        result = summary(case())
        print('\n==', case.__name__, {k: result[k] for k in ('time', 'length', 'gap', 'beeps')}, '경로', len(result['plans']))
        print('  ', ' | '.join(f"{e['t']} " + ' '.join(str(v) for k, v in e.items() if k != 't') for e in result['events']))

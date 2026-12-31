#!/usr/bin/env python3
"""시험 2: 웹캠 녹화 + 구역 판단 + 임무 순서 + 단독 주행의 실제 순서 코드(src/ant_solo의 drive_logic.py)를 이어서 돌린다.
로봇은 src/ant_solo/test/fake_robot.py의 가짜 로봇이다(바퀴 운동과 깊이 카메라 시야를 흉내 냄). ROS와 가제보는 쓰지 않는다.
사용: PYTHONPATH= ~/YOLO/.venv/bin/python solo_eval.py --seeds 7 [--scenes room,up] [--zones 2,4] [--when TO_LOAD,LOADING,TO_WORKER] [--how button,bumper,hold,none] [--jobs 3] [--out 결과.json]
--how: 작업자가 물건을 내렸다고 알리는 방법 (helper.py). none이면 짐을 적재 위치로 되가져가야 한다
--when: 사람들이 움직이기 시작하는 임무 단계"""
import argparse
import json
import math
import sys
from pathlib import Path

ANT = Path(__file__).resolve().parents[5] / 'src/ant_solo'
sys.path[:0] = [str(ANT), str(ANT / 'test')]
from ant_solo.dock import dock  # noqa: E402
from ant_solo.drive_logic import drive  # noqa: E402
from ant_solo.params import Params  # noqa: E402
from ant_solo.undock import undock  # noqa: E402
from fake_robot import Fake  # noqa: E402
from test_core import arena  # noqa: E402

from call_data import accept, dummy_db, post_mission, zones  # noqa: E402
from helper import Helper  # noqa: E402
from mission import Mission  # noqa: E402
from people import People  # noqa: E402
from replay import CALL_AT, Replay  # noqa: E402
from zone_goal import ZoneGoal  # noqa: E402

DOCK, PARKED = (2.53, 8.53, -math.pi / 2), (1.11, 8.53, .189)          # 충전독에 있는 AMR(언독이 끝난 방향), 세워 둔 다른 로봇


class SoloNav:
    """임무 순서가 쓰는 주행. drive.py의 액션 서버처럼 한 번에 한 가지 일만 한다."""

    def __init__(self, robot): self.r, self.job, self.out, self.log = robot, None, None, []
    def now(self): return self.r.now()
    def pose(self): return self.r.pose()
    @property
    def locked(self): return self.r.locked
    def result(self): return self.out
    def reflex(self, on): self.log.append((round(self.now(), 1), 'reflex', on))
    def beep(self): self.log.append((round(self.now(), 1), 'beep', None))

    def start(self, kind, goal=None):
        assert self.job is None, '앞의 주행이 끝나기 전에 새 목표를 보냄'
        self.out = None; self.job = {'drive': lambda: drive(self.r, goal), 'dock': lambda: dock(self.r), 'undock': lambda: undock(self.r)}[kind](); self.log.append((round(self.now(), 1), kind, goal))

    # [플로우차트 1쪽] "주행을 취소하고". 액션 서버가 취소를 마친 것처럼 바로 CANCELED를 낸다
    def cancel(self):
        self.log.append((round(self.now(), 1), 'cancel', None))
        if self.job: self.job.close(); self._end((False, 'CANCELED'))

    def _end(self, out): self.job, self.out = None, out; self.r.pause(); self.r.plan = None

    def step(self):
        if self.job:
            try: next(self.job)
            except StopIteration as e: self._end(e.value)
        self.r.step()


def run(name, n_zones, when, how='button', limit=900):
    rec = Replay(name); db = dummy_db(n_zones); Z = zones(db); r = Fake(Params(), arena(), DOCK, [lambda t: PARKED]); r.docked = True; nav = SoloNav(r); t0 = r.now(); moved = [None]
    people, goal = People(), ZoneGoal(Z); clock = lambda: CALL_AT if moved[0] is None else min(CALL_AT + r.now() - moved[0], rec.length)           # 움직이기 전과 끝난 뒤에는 장면을 멈춰 둔다
    for i in range(round(CALL_AT * 10) + 1): people.update(t0 - CALL_AT + i / 10, rec.boxes(i / 10))
    start = goal.zone_of(rec.caller(CALL_AT)); q = post_mission(db, 101, 'BOLT-M12', 2, start); a = accept(db, q, t0); assert a['accepted'], a
    goal.call(t0, start, people.visible()); people.call(t0, list(goal.people)); last = [t0]

    def seen():
        if r.now() - last[0] > .0999: last[0] = r.now(); people.update(r.now(), rec.boxes(clock()))        # 웹캠은 10 Hz
        return people.seen()

    # [플로우차트 1쪽] "표식을 확인한다"의 더미. mission_node.py와 같은 규칙
    def verify(zone):
        where = [goal.zone_of(xy) for xy in rec.people(clock()).values()]
        return 'ARRIVED' if goal.zone_of(rec.caller(clock())) == zone else 'WRONG_MARKER' if zone in where else 'NO_MARKER'
    m = Mission(db, a['mission_id'], 'robot4', nav, goal, seen, verify); job = m.run(); helper = Helper(how); stood = []; wall = 9.; track = []
    # 한 바퀴: 임무 한 걸음 → 사람 대신 누르기 → 주행 한 걸음 → 벽과의 거리 기록
    while r.now() - t0 < limit:
        try: next(job)
        except StopIteration: break
        if moved[0] is None and m.phase == when and (when != 'TO_WORKER' or r.last_state == '주행 중'): moved[0] = r.now()
        helper(m, r.now()); nav.step(); wall = min(wall, r.grid.at(r.pose())[0] - r.p.robot_radius) if not r.docked else wall; track.append((round(r.now() - t0, 2), *(round(float(v), 3) for v in r.pose()), clock(), m.phase, m.reason, m.choice.zone if m.choice else None))
        if m.phase == 'HANDOVER': stood.append(r.pose()[:2])
    d = db['delivery_log'][0]; end = goal.zone_of(rec.caller(clock()))
    return dict(name=name, zones=n_zones, when=when, how=how, docked=r.docked, received=next((k[2] for k in reversed(m.log) if k[0] == 'HANDOVER'), None), stood_s=round(len(stood) * (track[1][0] - track[0][0]), 1), moved_m=round(max((math.dist(q, stood[0]) for q in stood), default=0.), 3), returned='TO_RETURN' in [k[0] for k in m.log], called=start, caller_at=end, status=d['status'], fail=d['fail_reason'], dest=next(z['name'] for z in db['zone_list'] if z['_id'] == d['dest_zone']), visited=m.visited, canceled=sum(k == 'cancel' for _, k, _ in nav.log),
                arrived_s=round(d['arrived_at'] - t0, 1) if d['arrived_at'] else None, total_s=round(r.now() - t0, 1), wall_m=round(float(wall), 3), thing_m=round(float(r.min_gap), 3)), dict(track=track, log=m.log, nav=nav.log)


def one(q): return run(*q)[0]


if __name__ == '__main__':
    from concurrent.futures import ProcessPoolExecutor
    a = argparse.ArgumentParser(); a.add_argument('--seeds', default='7'); a.add_argument('--scenes', default='room,up,round,swap,follow,blind,twin'); a.add_argument('--zones', default='2,4'); a.add_argument('--when', default='TO_LOAD,LOADING,TO_WORKER')
    a.add_argument('--how', default='button'); a.add_argument('--jobs', type=int, default=3); a.add_argument('--out', type=Path); a = a.parse_args(); todo = [(f'{s}_{k}', int(n), w, h) for h in a.how.split(',') for n in a.zones.split(',') for s in a.scenes.split(',') for k in a.seeds.split(',') for w in a.when.split(',')]; R = []
    with ProcessPoolExecutor(a.jobs) as ex:
        for q in ex.map(one, todo):
            # 통과 조건: [플로우차트 4쪽]의 이유와 결과가 맞고, 도킹했고, 기다리는 동안 안 움직였고, 호출자의 구역에 갔고, 부딪히지 않음
            R.append(q); want = ('실패', 'NO_RECEIPT', True) if q['how'] == 'none' else ('완료', 'RECEIVED' if q['how'] == 'button' else 'RECEIVED_BUMPER', False)
            good = (q['status'], q['received'], q['returned']) == want and q['docked'] and q['moved_m'] < .01 and q['dest'] == q['caller_at'] and q['wall_m'] > 0 and q['thing_m'] > 0; q['ok'] = good
            print(f"{'통과' if good else '실패'} {q['zones']}구역 {q['name']:9} {q['when']:9} {q['how']:6} {q['called']} → {q['caller_at']}  들른 곳 {q['visited']} 취소 {q['canceled']}회  도착 {q['arrived_s']}초 전체 {q['total_s']}초  벽 {q['wall_m']} 물체 {q['thing_m']} m  {q['fail'] or ''}", flush=True)
    print(f"== {sum(q['ok'] for q in R)}/{len(R)}")
    if a.out: a.out.write_text(json.dumps(R, ensure_ascii=False, indent=1))

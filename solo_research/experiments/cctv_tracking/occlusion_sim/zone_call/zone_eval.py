#!/usr/bin/env python3
"""시험 1: 녹화의 추적 결과로 구역을 고른 것을, 정답 위치로 고른 것과 비교한다.
사용: ~/YOLO/.venv/bin/python zone_eval.py --seeds 7,8,9 [--scenes room,up] [--out 결과.json]
visits: 녹화가 끝난 때부터 구역을 차례로 들러 호출자를 찾을 때까지 간 곳의 수. None이면 못 찾음"""
import argparse
import json
from pathlib import Path

from call_data import dummy_db, zones
from people import People
from replay import CALL_AT, Replay
from zone_goal import SEEN, ZoneGoal

SCENES = 'room,up,round,swap,follow,blind,twin'
AMR = (0.75, 7.6)                       # 적재 위치에 있다고 본다


def visit(goal, t, seen, where):
    """고른 구역부터 들른다. where: 호출자가 실제로 있는 구역"""
    for n in range(1, 5):
        z = goal.update(t + n / 10, seen, AMR).zone
        if z is None: return None
        if z == where: return n
        goal.not_here(t + n / 10, z)


# ours는 추적 결과로, ideal은 정답 위치로 판단한다. 둘이 같은 구역을 고른 시간을 센다
def run(name, n_zones):
    r = Replay(name); Z = zones(dummy_db(n_zones)); ours, ideal, p = ZoneGoal(Z), ZoneGoal(Z), People(); same, trace = [], []; true = lambda t: {k: (xy, SEEN) for k, xy in r.people(t).items()}
    for i in range(len(r.truth)):
        t = i / 10; p.update(t, r.boxes(t))
        if t < CALL_AT: continue
        # [플로우차트 1쪽] "호출한다". 그 구역에서 보이는 사람이 후보가 된다
        if t == CALL_AT:
            z = ours.zone_of(r.caller(t)); v = p.visible(); ours.call(t, z, v); p.call(t, list(ours.people)); ideal.call(t, z, r.people(t)); continue
        a, b = ours.update(t, p.seen(), AMR), ideal.update(t, true(t), AMR); same.append(a.zone == b.zone); trace.append((t, a.zone, b.zone, a.unsure))
    where = ours.zone_of(r.caller(t))
    return dict(name=name, zones=n_zones, called=ours.called, caller_at=where, candidates=len(ours.people), true_candidates=len(ideal.people), same=round(100 * sum(same) / len(same), 1),
                visits=visit(ours, t, p.seen(), where), ideal_visits=visit(ideal, t, true(t), where)), trace


if __name__ == '__main__':
    a = argparse.ArgumentParser(); a.add_argument('--seeds', default='7,8,9'); a.add_argument('--scenes', default=SCENES); a.add_argument('--out', type=Path); a = a.parse_args(); R = []
    for n in (2, 4):
        for s in a.scenes.split(','):
            for k in a.seeds.split(','):
                q, _ = run(f'{s}_{k}', n); R.append(q); print(f"{n}구역 {q['name']:9} {q['called']} → {q['caller_at']}  후보 {q['candidates']}/{q['true_candidates']}명  같은 판단 {q['same']}%  들른 곳 {q['visits']} (정답 위치로는 {q['ideal_visits']})", flush=True)
        g = [q for q in R if q['zones'] == n]; print(f"== {n}구역: 찾음 {sum(q['visits'] is not None and q['visits'] <= 3 for q in g)}/{len(g)}, 같은 판단 평균 {sum(q['same'] for q in g) / len(g):.1f}%")
    if a.out: a.out.write_text(json.dumps(R, ensure_ascii=False, indent=1))

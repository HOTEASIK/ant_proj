#!/usr/bin/env python3
"""가려졌다 다시 보일 때 트래커가 같은 ID를 주는지 시험한다 (가짜 사각형, 겉모습 정보 없음).
사용: python tracker_gap.py <저장 json>   (ultralytics 필요)
"""
import json, sys
from types import SimpleNamespace
import numpy as np, yaml
from ultralytics.engine.results import Boxes
from ultralytics.trackers.track import TRACKER_MAP
from ultralytics.utils import ROOT
SHAPE = (720, 1280); W, H = 80, 200; IMG = np.zeros((*SHAPE, 3), np.uint8)
FPS = 5; TRIALS = 40

def make(name, **kw):
    cfg = yaml.safe_load((ROOT / f'cfg/trackers/{name}.yaml').read_text()); cfg.update(with_reid=False, gmc_method='none'); cfg.update(kw)
    a = SimpleNamespace(**cfg); return TRACKER_MAP[a.tracker_type](args=a)

def run(name, gap, mode, occ, rng, **kw):
    """작업자가 gap초 가려진 뒤 (같은 ID로 돌아왔나, 그 ID가 다른 사람에게 붙은 적이 있나)를 돌려준다.
    occ='near': 카메라 가까이 지나가 크게 찍힌 사람, 'same': 작업자 바로 앞에 멈춰 선 같은 크기의 사람"""
    tr = make(name, **kw); n = round(gap * FPS); pre, post = 25, 15
    x = 400. if mode == 'walk' else 600.; v = 60 / FPS if mode == 'walk' else 0   # 60 px/s = 약 0.5 m/s
    wid = last = None; stolen = False; side = rng.choice([-1, 1]); x0 = None
    for f in range(pre + n + post):
        if f >= pre - 10: x += v if x < 1150 else 0
        if mode == 'shift' and f == pre: x0 = x; x += side * 120                  # 가려진 사이 약 1 m 옮김
        hid = pre <= f < pre + n; d = [] if hid else [(x, 400, W, H, 'w')]
        off = (f - pre) if f < pre else max(0, f - (pre + n) + 1)
        base = x0 if x0 is not None else x
        if occ == 'near': d.append((base + (f - pre - n / 2) * 480 / max(n, 1), 370, 400, 700, 'p'))
        else: d.append((base - side * off * 120 / FPS, 430, W, H, 'p'))
        d = [q for q in d if 0 < q[0] < 1280]
        b = np.array([[cx - w/2 + rng.normal(0, 3), cy - h/2 + rng.normal(0, 3), cx + w/2 + rng.normal(0, 3), cy + h/2 + rng.normal(0, 3), rng.uniform(.6, .9), 0] for cx, cy, w, h, _ in d], np.float32).reshape(-1, 6)
        args = dict(dt=1 / FPS) if name == 'ultralytics-tracker' else {}
        ids = {int(r[7]): int(r[4]) for r in tr.update(Boxes(b, SHAPE), IMG, **args)}
        who = {q[4]: ids.get(j) for j, q in enumerate(d)}
        if f == pre - 6: wid = who.get('w')
        if f >= pre and wid is not None and who.get('p') == wid: stolen = True
        last = who.get('w')
    return wid is not None and last == wid, stolen

R = {}
cases = [('bytetrack', {}), ('bytetrack', dict(track_buffer=150)), ('botsort', dict(track_buffer=150)), ('ocsort', dict(track_buffer=150)), ('fasttrack', dict(track_buffer=150, occ_reappear_window=150)),
         ('tracktrack', dict(track_buffer=150, lost_match_thr=.9)), ('ultralytics-tracker', {}), ('ultralytics-tracker', dict(max_age=30.))]
GAPS = (.4, 1, 2, 4, 8)
for occ, mode in (('near', 'stay'), ('near', 'walk'), ('near', 'shift'), ('same', 'stay')):
    print(f'\n가리는 사람={occ} 작업자={mode}  가려진 시간 {GAPS}초  [같은 ID %] [남에게 붙음 %]')
    for name, kw in cases:
        key = name + ''.join(f' {k}={v}' for k, v in kw.items())
        m = np.array([np.mean([run(name, g, mode, occ, np.random.default_rng(s), **kw) for s in range(TRIALS)], 0) for g in GAPS]) * 100
        R[f'{occ}|{mode}|{key}'] = m.round().tolist(); print(f'{key:52s}', m[:, 0].round().astype(int).tolist(), m[:, 1].round().astype(int).tolist())
json.dump(R, open(sys.argv[1], 'w'), indent=1)

#!/usr/bin/env python3
"""녹화한 가림 장면에서 사람을 찾고, 작업자를 추적하고, 정답과 비교한다.
사용: ~/YOLO/.venv/bin/python evaluate.py <녹화 폴더> [--seeds 0] [--scenes cross] [--weights 모델] [--video 폴더] [--out 결과.json]

방법 두 가지를 같은 검출 결과로 비교한다.
  지도   person_tracker.py: 웹캠 2대를 지도에서 합침 + 옷 색 + 모르면 모른다고 함
  기준   ByteTrack: 웹캠마다 따로, 처음 작업자의 번호를 계속 믿음 (작업자를 찾은 웹캠 1대)
작업자는 시작할 때 한 번 알려준다 (실험계획서 5절과 같음).
"""
import argparse, json, time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

from person_tracker import Camera, WorkerTracker, observe

WEIGHTS = Path.home() / 'YOLO/yolo26s.pt'
BLUR = np.exp(-2 * (np.pi * 8 * np.arange(91) / 180) ** 2)      # 색상 히스토그램을 섞는 폭 (표준편차 8단계)
KO = {'VISIBLE': '보임', 'OCCLUDED': '가려짐', 'UNSURE': '확인 필요'}


def clothes(im, b):
    """상자 안 윗옷 부분의 색 히스토그램 (색상 18칸 + 무채색 밝기 3칸). 이웃 칸과 섞어 조명이나 자세가 조금 바뀌어도 크게 변하지 않게 한다."""
    x1, y1, x2, y2 = b; w, h = x2 - x1, y2 - y1
    p = im[max(0, int(y1 + .18 * h)):max(1, int(y1 + .5 * h)), max(0, int(x1 + .25 * w)):max(1, int(x2 - .25 * w))]
    if p.size == 0:
        return np.zeros(21)
    q = cv2.cvtColor(p, cv2.COLOR_BGR2HSV).reshape(-1, 3); color = (q[:, 1] > 60) & (q[:, 2] > 40)
    a = np.histogram(q[color, 0], bins=180, range=(0, 180))[0]; a = np.fft.irfft(np.fft.rfft(a) * BLUR, 180).clip(0).reshape(18, 10).sum(1)      # 색상은 둥글게 이어진다
    return np.concatenate([a, np.histogram(q[~color, 2], bins=3, range=(0, 256))[0]]) / len(q)


# 채점. claim: "보임"이라고 낸 때, wrong: 착각한 횟수, gaps/back: 가려진 횟수와 다시 찾은 횟수
def score(t, state, xy, worker, others, visible):
    """visible: 작업자 몸이 보이는 비율(정답). found: 절반 이상 보일 때 0.5 m 안으로 맞힌 시간 %."""
    dt = t[1] - t[0]; claim = np.array([s == 'VISIBLE' for s in state]); err = np.linalg.norm(xy - worker, axis=1)
    near = np.min([np.linalg.norm(xy - o, axis=1) for o in others], axis=0) if others else np.full(len(t), 9.0)
    other = claim & (near < err) & (err > .4)
    good, far, wrong, run = claim & (err < .5), claim & (err > 1.0) | other, 0, 0
    for f in far:
        run = run + 1 if f else 0; wrong += run == round(1 / dt)            # 1.0 m 넘게 틀리거나(실험계획서 6절) 다른 사람에게 붙은 채 1초
    gaps = back = 0; i = 0; hid = visible < .25
    while i < len(t):
        if hid[i]:
            j = i
            while j < len(t) and visible[j] < .5: j += 1
            if (j - i) * dt >= .5 and i > 0 and j < len(t) and (len(t) - j) * dt >= 2:
                gaps += 1; back += bool(good[j:j + round(5 / dt)].any())
            i = j
        i += 1
    clear = visible >= .5; e = err[claim]
    return dict(wrong=wrong, other_s=round(float(other.sum() * dt), 1), found=round(100 * float(good[clear].mean()), 1), gaps=gaps, back=back,
                err50=round(float(np.median(e)), 3) if len(e) else None, err95=round(float(np.percentile(e, 95)), 3) if len(e) else None,
                hidden_s=round(float(hid.sum() * dt), 1), unsure_s=round(sum(s == 'UNSURE' for s in state) * dt, 1))


# [플로우차트 2쪽] "사람을 찾는다: YOLO26s". 결과의 열: 사진 번호, 웹캠, 상자 4개, 확신도, 옷 색 21개
def detect(d, cams, truth, weights):
    """사람 상자와 옷 색. 추적을 고칠 때 다시 검출하지 않게 저장한다."""
    f = d / f'det2_{Path(weights).stem}_{Path(weights).suffix[1:]}.npz'
    if not f.exists():
        from ultralytics import YOLO
        global MODEL
        if 'MODEL' not in globals(): MODEL = YOLO(str(weights), task='detect')
        rows, ms = [], []
        for i in range(len(truth['frames'])):
            ims = [cv2.imread(str(d / f'{i:06d}_{c.name}.jpg')) for c in cams]; a = time.perf_counter()
            res = MODEL.predict(ims, imgsz=(736, 1280), classes=[0], conf=.1, verbose=False, device=0)
            boxes = [r.boxes.data.cpu().numpy() for r in res]
            rows += [[i, k, *b[:5], *clothes(im, b[:4])] for k, (im, q) in enumerate(zip(ims, boxes)) for b in q]; ms.append(1e3 * (time.perf_counter() - a))
        np.savez_compressed(f, rows=np.array(rows, np.float32).reshape(-1, 28), ms=np.array(ms))
    z = np.load(f); return z['rows'], z['ms']


# 지도 추적기를 녹화 하나에 처음부터 끝까지 돌린다
def ours(cams, truth, rows, cfg=None):
    trk = WorkerTracker(cfg); first = truth['frames'][0]['people']['worker'][:2]; trk.start(-.1, first); out, ms, done = [], [], False
    for i, fr in enumerate(truth['frames']):
        a = time.perf_counter(); obs = []
        for k, c in enumerate(cams):
            r = rows[(rows[:, 0] == i) & (rows[:, 1] == k) & (rows[:, 6] >= .25)]; obs += observe(c, r[:, 2:6], r[:, 6], r[:, 7:], trk.cfg)
        s = trk.update(fr['t'], obs); ms.append(1e3 * (time.perf_counter() - a))
        if truth['confirm'] and fr['t'] >= truth['confirm'] and not done:   # 로봇이 표식을 읽었다고 침. 위치 오차 0.2 m
            trk.confirm(fr['t'], np.array(fr['people']['worker'][:2]) + (.14, -.14)); done = True
        out.append((s, [(k.x[:2].copy(), k is trk.worker) for k in trk.people() if fr['t'] - k.seen < .3], obs))
    return [o[0].state for o in out], np.array([o[0].xy for o in out]), out, ms


def baseline(cams, truth, rows):
    """웹캠마다 ByteTrack. 처음에 작업자와 가장 가까운 번호를 작업자로 정하고 그 번호만 믿는다."""
    from ultralytics.engine.results import Boxes
    from ultralytics.trackers.byte_tracker import BYTETracker
    args = SimpleNamespace(track_high_thresh=.25, track_low_thresh=.1, new_track_thresh=.25, track_buffer=100, match_thresh=.8, fuse_score=True)     # 10 Hz에서 10초
    trk = [BYTETracker(args) for _ in cams]; me = None; state, xy, last = [], [], np.array(truth['frames'][0]['people']['worker'][:2])
    for i, fr in enumerate(truth['frames']):
        hit = None
        for k, c in enumerate(cams):
            r = rows[(rows[:, 0] == i) & (rows[:, 1] == k)]; q = trk[k].update(Boxes(np.c_[r[:, 2:7], np.zeros(len(r))], (c.h, c.w)))
            for b in q:
                g = c.ground((b[0] + b[2]) / 2, b[3])
                if g is None: continue
                if me is None and i < 20 and np.linalg.norm(np.array(g) - last) < .5: me = (k, int(b[4]))
                if me == (k, int(b[4])): hit = np.array(g)
        last = hit if hit is not None else last; state.append('VISIBLE' if hit is not None else 'OCCLUDED'); xy.append(last)
    return state, np.array(xy)


def video(d, cams, truth, out, vis, path):
    """확인용 영상: 두 웹캠 + 지도. 초록 정답, 주황 추적 결과."""
    from PIL import Image, ImageDraw, ImageFont
    font = ImageFont.truetype('/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf', 26); col = {'VISIBLE': (40, 160, 60), 'OCCLUDED': (225, 140, 0), 'UNSURE': (210, 40, 40)}
    w = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*'mp4v'), 10, (1280, 800)); S = 78; px = lambda p: (985 + p[0] * S, 755 - p[1] * S)
    for i, (s, people, obs) in enumerate(out):
        im = Image.new('RGB', (1280, 800), 'white'); g = ImageDraw.Draw(im)
        for k, c in enumerate(cams):
            q = cv2.imread(str(d / f'{i:06d}_{c.name}.jpg'))
            for o in obs:
                if o.cam is c:
                    mine = s.state == 'VISIBLE' and np.linalg.norm(o.xy - s.xy) < .5 and min((x for x in obs), key=lambda x: np.linalg.norm(x.xy - s.xy)) is o
                    cv2.rectangle(q, tuple(map(int, o.box[:2])), tuple(map(int, o.box[2:])), (60, 160, 40) if mine else (150, 150, 150), 6 if mine else 3)
            im.paste(Image.fromarray(cv2.resize(q, (640, 360))[..., ::-1]), (0, 70 + k * 365))
        g.text((12, 18), f"{truth['scene']}  {i / 10:4.1f}초   {KO[s.state]} ({s.reason})   실제로 보이는 몸 {100 * vis[i]:.0f}%", font=font, fill=col[s.state])
        g.rectangle([*px((0, 8.96)), *px((3.05, 0))], outline='black', width=3); g.line([px((0, 4.85)), px((1.88, 4.85))], fill='black', width=6)
        for x1, x2, y1, y2, _ in truth['boxes']: g.rectangle([*px((x1, y2)), *px((x2, y1))], fill=(170, 120, 70))
        for n, p in truth['frames'][i]['people'].items():
            x, y = px(p); r = 13; g.ellipse([x - r, y - r, x + r, y + r], fill=(60, 180, 75) if n == 'worker' else (185, 185, 185))
        for p, me in people: x, y = px(p); g.ellipse([x - 6, y - 6, x + 6, y + 6], fill=(255, 120, 0) if me else (90, 90, 90))
        x, y = px(s.xy); r = max(17, min(s.radius, 4) * S); g.ellipse([x - r, y - r, x + r, y + r], outline=col[s.state], width=4)
        g.text((700, 700), '초록 점: 정답\n주황 점, 원: 추적 결과', font=ImageFont.truetype('/usr/share/fonts/truetype/nanum/NanumGothic.ttf', 20), fill='black')
        w.write(np.array(im)[..., ::-1])
    w.release()


# 녹화마다: 검출 → 두 방법으로 추적 → 채점 → (고르면) 영상
def main():
    from scenes import SCENES, visible_fraction
    a = argparse.ArgumentParser(); a.add_argument('rec', type=Path); a.add_argument('--seeds', default='0'); a.add_argument('--scenes', default=','.join(SCENES)); a.add_argument('--weights', default=str(WEIGHTS))
    a.add_argument('--video', type=Path); a.add_argument('--out', type=Path); a = a.parse_args(); R = []
    print(f"{'장면':10}{'방법':4}{'착각':>4}{'남 따라감s':>9}{'맞힌 %':>8}{'다시 이음':>7}{'오차50':>7}{'오차95':>7}{'가려짐s':>7}{'확인필요s':>8}")
    for name in a.scenes.split(','):
        for seed in a.seeds.split(','):
            d = a.rec / f'{name}_{seed}'; truth = json.loads((d / 'truth.json').read_text()); cams = Camera.from_sdf(d / 'world.sdf'); rows, dms = detect(d, cams, truth, a.weights)
            F = truth['frames']; t = np.array([f['t'] for f in F]); W = np.array([f['people']['worker'][:2] for f in F]); O = [np.array([f['people'][n][:2] for f in F]) for n in F[0]['people'] if n not in ('worker', 'cart')]
            vis = np.array([max(visible_fraction(c, 'worker', {n: p[:2] for n, p in f['people'].items()}, truth['boxes']) for c in cams) for f in F])
            st, xy, out, tms = ours(cams, truth, rows); res = {'지도': score(t, st, xy, W, O, vis), '기준': score(t, *baseline(cams, truth, rows), W, O, vis)}
            for m, r in res.items():
                R.append(dict(scene=name, seed=int(seed), method=m, **r, detect_ms=round(float(np.median(dms)), 1), track_ms=round(float(np.median(tms)), 2)))
                f = lambda v: '-' if v is None else f'{v:.2f}'
                print(f"{name + '_' + seed:12}{m:4}{r['wrong']:4}{r['other_s']:9}{r['found']:9}{r['back']:6}/{r['gaps']}{f(r['err50']):>8}{f(r['err95']):>8}{r['hidden_s']:8}{r['unsure_s']:8}", flush=True)
            if a.video: a.video.mkdir(parents=True, exist_ok=True); video(d, cams, truth, out, vis, a.video / f'{name}_{seed}.mp4')
    if a.out: a.out.write_text(json.dumps(R, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""실물 웹캠의 보정과 사람 찾기. ~/YOLO/.venv/bin/python으로 실행한다. ROS를 쓰지 않는다.

  webcam.py lens  1 /dev/video2                체커보드(안쪽 모서리 9×6)를 20번 비춘다 → 보정/1_렌즈.npz
  webcam.py floor 1 /dev/video2                바닥 점을 누르고 지도 좌표를 적는다 → 보정/1.json
  webcam.py show                               사람을 찾아 지도 좌표를 화면에 보여 준다. 줄자로 잰 곳에 서서 확인
  webcam.py detect <폴더> [1=파일 2=파일]        campeople.py가 부른다
웹캠이나 지도를 옮기면 floor를 다시 한다. 영상은 저장하지 않는다."""
import csv
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[2])]
from camera import RealCamera, solve  # noqa: E402

DIR = Path(__file__).resolve().parent / '보정'
SIZE, HZ, BOARD, FIT_N, CHECK_N, MAX_PX, MAX_M = (1280, 720), 10, (9, 6), 6, 4, 1.0, 0.3        # 통과 기준은 cctv_tracking/실험계획서.md 7절


# 장치면 1280×720 MJPG로 맞추고 자동 초점을 끈다. 파일도 받는다(시험용)
def open_cam(src):
    live = src.startswith('/dev/'); c = cv2.VideoCapture(src, cv2.CAP_V4L2) if live else cv2.VideoCapture(src)
    if live:
        c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        for k, v in ((cv2.CAP_PROP_FRAME_WIDTH, SIZE[0]), (cv2.CAP_PROP_FRAME_HEIGHT, SIZE[1]), (cv2.CAP_PROP_FPS, 30), (cv2.CAP_PROP_AUTOFOCUS, 0), (cv2.CAP_PROP_BUFFERSIZE, 1)): c.set(k, v)
    ok, im = c.read()
    if not ok or im.shape[:2] != SIZE[::-1]: sys.exit(f'{src}: 1280×720 영상이 안 옴')
    return c


# 보정 1단계: 렌즈 값 (체커보드)
def lens(name, src):
    c, got, last = open_cam(src), [], 0; grid = np.zeros((BOARD[0] * BOARD[1], 3), np.float32); grid[:, :2] = np.mgrid[:BOARD[0], :BOARD[1]].T.reshape(-1, 2); print('체커보드를 화면 구석까지, 여러 각도로 천천히 옮기세요. q: 그만')
    while len(got) < 20:
        ok, im = c.read()
        if not ok: sys.exit('영상이 끊김')
        g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY); hit, q = cv2.findChessboardCorners(g, BOARD, flags=cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_FAST_CHECK)
        if hit and time.time() - last > 1 and (not got or np.abs(q - got[-1]).mean() > 25): got.append(cv2.cornerSubPix(g, q, (7, 7), (-1, -1), (3, 30, .01))); last = time.time(); print(len(got), '/ 20', flush=True)
        cv2.drawChessboardCorners(im, BOARD, q, hit) if hit else None; cv2.imshow('lens', im)
        if cv2.waitKey(1) & 255 == ord('q'): break
    if len(got) < 12: sys.exit(f'{len(got)}장뿐. 12장 이상이어야 함')
    e, K, D, *_ = cv2.calibrateCamera([grid] * len(got), got, SIZE, None, None); print(f'재투영 오차 {e:.2f} px (기준 {MAX_PX})')
    if e > MAX_PX: sys.exit('기준을 넘음. 저장하지 않음')
    DIR.mkdir(exist_ok=True); np.savez(DIR / f'{name}_렌즈.npz', K=K, D=D); print('저장함')


# 보정 2단계: 웹캠의 자리와 방향 (바닥 점). 마지막 4점은 맞출 때 쓰지 않고 오차를 재는 데 쓴다
def floor(name, src):
    f = DIR / f'{name}_렌즈.npz'
    if not f.exists(): sys.exit('lens를 먼저 할 것')
    z = np.load(f); c = open_cam(src); [c.read() for _ in range(20)]; im = c.read()[1]; px, xy, hit = [], [], []; cv2.namedWindow('floor'); cv2.setMouseCallback('floor', lambda e, x, y, *_: hit.append((x, y)) if e == cv2.EVENT_LBUTTONDOWN else None)
    print(f'바닥 표시를 누른 뒤 여기에 지도 좌표 "x y"를 적으세요. {FIT_N}개 이상으로 맞추고 마지막 {CHECK_N}개로 확인합니다 (모두 {FIT_N + CHECK_N}개 이상, 한 줄로 늘어서지 않게). 화면에서 q: 끝')
    while True:
        v = im.copy()
        for i, p in enumerate(px): cv2.circle(v, p, 5, (0, 0, 255), 2); cv2.putText(v, str(i + 1), (p[0] + 8, p[1]), 0, .7, (0, 0, 255), 2)
        cv2.imshow('floor', v)
        if cv2.waitKey(30) & 255 == ord('q'): break
        if hit:
            p = hit.pop(); hit.clear()
            try: a, b = map(float, input(f'{len(px) + 1}번 {p} 지도 좌표 x y (그냥 엔터: 버림): ').split()); px.append(p); xy.append((a, b))
            except ValueError: print('버림')
    if len(px) < FIT_N + CHECK_N: sys.exit(f'점이 {len(px)}개뿐')
    cam = solve(name, z['K'], z['D'], SIZE, np.array(px[:-CHECK_N], float), np.array(xy[:-CHECK_N])); e = cam.floor_error(px[-CHECK_N:], xy[-CHECK_N:]); cam.check = [round(float(v), 3) for v in e]
    print(f'웹캠 자리 ({cam.x:.2f}, {cam.y:.2f}), 높이 {cam.z:.2f} m. 줄자로 잰 값과 비교하세요\n쓰지 않은 점의 오차 {cam.check} m (기준: 95% 값 {MAX_M})'); csv.writer(open(DIR / f'{name}_바닥점.csv', 'w', newline='')).writerows([*p, *q] for p, q in zip(px, xy))
    if np.percentile(e, 95) > MAX_M: sys.exit('기준을 넘음. 저장하지 않음')
    cam.save(DIR / f'{name}.json'); (DIR / f'{name}_장치.txt').write_text(src); print('저장함')


def frames(folder, source):
    """(받은 때, 편 사진들). source가 없으면 보정할 때 쓴 장치"""
    import threading
    cams = [RealCamera.load(f) for f in sorted(Path(folder).glob('*.json'))]; src = dict(s.split('=', 1) for s in source); caps = [open_cam(src.get(c.name) or (Path(folder) / f'{c.name}_장치.txt').read_text()) for c in cams]; live = not src; new = [None] * len(cams)

    def read(i):
        while True:
            ok, im = caps[i].read()
            if not ok: new[i] = 'end'; return
            new[i] = (time.monotonic(), im)
    if live: [threading.Thread(target=read, args=(i,), daemon=True).start() for i in range(len(cams))]
    nxt = time.monotonic()
    while True:
        time.sleep(max(0, nxt - time.monotonic())); nxt = max(nxt + 1 / HZ, time.monotonic())
        if not live: new = [(time.monotonic(), im) if ok else 'end' for ok, im in (c.read() for c in caps)]
        if 'end' in new: return
        if any(n is None for n in new): continue
        if time.monotonic() - min(n[0] for n in new) > .5: continue                       # 한 대라도 멈췄으면 보내지 않는다. 1초 뒤 '끊김'이 된다
        yield cams, min(n[0] for n in new), [c.straight(n[1]) for c, n in zip(cams, new)]


# [플로우차트 2쪽] "사람을 찾는다: YOLO26s"
def rows_of(model, ims):
    from evaluate import clothes
    return [[i, *map(float, q[:5]), *map(float, clothes(im, q[:4]))] for i, (im, r) in enumerate(zip(ims, model.predict(ims, imgsz=(736, 1280), classes=[0], conf=.25, verbose=False, device=0))) for q in r.boxes.data.cpu().numpy()]


def load_model():
    from evaluate import WEIGHTS
    from ultralytics import YOLO
    return YOLO(str(WEIGHTS), task='detect')


def detect(folder, *source):
    m = load_model(); m.predict([np.zeros((720, 1280, 3), np.uint8)] * 2, imgsz=(736, 1280), verbose=False, device=0)
    for _, t, ims in frames(folder, source): print(json.dumps(dict(t=t, rows=rows_of(m, ims))), flush=True)


def show(*source):
    m = load_model()
    for cams, _, ims in frames(DIR, source):
        for i, *b in (r[:5] for r in rows_of(m, ims)):
            g = cams[i].foot_from_box(b); cv2.rectangle(ims[i], (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 200, 0), 2)
            if g: cv2.putText(ims[i], f'{g[0]:.2f} {g[1]:.2f}', (int(b[0]), int(b[3]) - 8), 0, .9, (0, 0, 255), 2)
        cv2.imshow('q: quit', np.hstack([cv2.resize(v, (900, 506)) for v in ims]))
        if cv2.waitKey(1) & 255 == ord('q'): return


if __name__ == '__main__':
    k = dict(lens=lens, floor=floor, show=show, detect=detect).get(sys.argv[1] if len(sys.argv) > 1 else '')
    if not k: sys.exit(__doc__)
    k(*sys.argv[2:])

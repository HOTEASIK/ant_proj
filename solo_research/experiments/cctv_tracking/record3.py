#!/usr/bin/env python3
"""웹캠 3대를 동시에 녹화한다. 카메라마다 영상(.avi)과 장면별 촬영 시각(.csv)을 남긴다.
사용: python record3.py <장면 이름> wc1=/dev/video2 apc=/dev/video4 wc2=/dev/video6 [--sec 60] [--fps 15] [--show]
      python record3.py --check <녹화 폴더>      녹화가 쓸 만한지 다시 확인
저장: 녹화/<장면 이름>_<날짜시각>/   끝내기: Ctrl+C 또는 화면에서 q
찍히는 사람에게 먼저 알리고 동의를 받는다. 비교가 끝나면 영상을 지운다.
"""
import argparse, csv, os, sys, threading, time
from pathlib import Path
import cv2, numpy as np
W, H = 1280, 720

class Cam(threading.Thread):
    def __init__(s, name, src, out, fps, start, stop):
        super().__init__(daemon=True); s.name_, s.src, s.fps, s.go, s.stop = name, src, fps, start, stop
        s.live = src.startswith('/dev/'); s.err = None; s.n = 0; s.frame = None
        s.cap = cv2.VideoCapture(int(os.path.realpath(src).replace('/dev/video', '')), cv2.CAP_V4L2) if s.live and os.path.exists(src) else cv2.VideoCapture(src)
        if not s.cap.isOpened(): raise SystemExit(f'실패: {name} ({src})를 열 수 없음. 번호와 다른 프로그램 사용 여부를 확인')
        if s.live:
            s.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            for k, v in ((cv2.CAP_PROP_FRAME_WIDTH, W), (cv2.CAP_PROP_FRAME_HEIGHT, H), (cv2.CAP_PROP_FPS, 30)): s.cap.set(k, v)
            s.cap.set(cv2.CAP_PROP_AUTOFOCUS, 0); s.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        ok, f = s.cap.read()
        if not ok: raise SystemExit(f'실패: {name} ({src})에서 영상이 오지 않음. USB 포트를 나눠 꽂아 볼 것')
        if f.shape[:2] != (H, W): raise SystemExit(f'실패: {name}의 해상도가 {f.shape[1]}x{f.shape[0]}. {W}x{H}이어야 함')
        s.out = cv2.VideoWriter(str(out / f'{name}.avi'), cv2.VideoWriter_fourcc(*'MJPG'), fps, (W, H))
        s.csv = open(out / f'{name}.csv', 'w', newline=''); s.w = csv.writer(s.csv); s.w.writerow(['frame', 't'])
    def run(s):
        s.go.wait(); nxt = time.monotonic()
        try:
            while not s.stop.is_set():
                if not s.live: time.sleep(max(0, nxt - time.monotonic()))
                ok = s.cap.grab(); t = time.monotonic()
                if not ok: s.err = '영상이 끊김'; break
                if t < nxt - .5 / 30: continue                   # 정한 fps보다 빠른 장면은 버린다
                ok, f = s.cap.retrieve()
                if not ok: continue
                nxt = max(nxt + 1 / s.fps, t - 1 / s.fps); s.out.write(f); s.w.writerow([s.n, f'{t:.4f}']); s.n += 1; s.frame = f
        except Exception as e: s.err = repr(e)
        finally: s.out.release(); s.csv.close(); s.cap.release()

def check(d, bad=()):
    """장면 수, 실제 fps, 가장 긴 끊김, 카메라 사이 시각 차이를 확인한다."""
    T, bad = {}, list(bad)
    for c in sorted(Path(d).glob('*.csv')):
        t = np.array([float(r['t']) for r in csv.DictReader(open(c))]); v = cv2.VideoCapture(str(c.with_suffix('.avi'))); n = int(v.get(cv2.CAP_PROP_FRAME_COUNT))
        if len(t) < 2: bad.append(f'{c.stem}: 장면이 거의 없음'); print(f'{c.stem:6s} 장면 {len(t)}'); continue
        gap = np.diff(t).max(); T[c.stem] = t; print(f'{c.stem:6s} 장면 {len(t)}  {(len(t)-1)/(t[-1]-t[0]):.1f} fps  가장 긴 끊김 {gap*1000:.0f} ms')
        if gap > .5: bad.append(f'{c.stem}: {gap:.1f}초 끊김')
        if n != len(t): bad.append(f'{c.stem}: 영상 {n}장, 시각 {len(t)}개로 다름')
    if len(T) > 1:
        k = min(T, key=lambda q: len(T[q])); base = T[k]; lo, hi = max(t[0] for t in T.values()), min(t[-1] for t in T.values()); base = base[(base >= lo) & (base <= hi)]
        if not len(base): bad.append('함께 찍힌 시간이 없음')
        for q, t in T.items():
            if q != k and len(base): print(f'{k} ↔ {q} 가장 가까운 장면의 시각 차이 95%: {np.percentile(np.abs(t[None] - base[:, None]).min(1), 95)*1000:.0f} ms')
    print('결과:', '쓸 수 있음' if T and not bad else '다시 찍을 것 - ' + ', '.join(bad or ['녹화 없음'])); return bool(T) and not bad

def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('scene', nargs='?'); p.add_argument('cams', nargs='*'); p.add_argument('--sec', type=float, default=60); p.add_argument('--fps', type=float, default=15)
    p.add_argument('--show', action='store_true'); p.add_argument('--check'); p.add_argument('--out', default=str(Path(__file__).parent / '녹화')); a = p.parse_args()
    if a.check: sys.exit(not check(a.check))
    if not a.scene or not a.cams or any('=' not in c for c in a.cams): p.error('장면 이름과 이름=장치가 필요함')
    d = Path(a.out) / f'{a.scene}_{time.strftime("%m%d_%H%M%S")}'; d.mkdir(parents=True); go, stop = threading.Event(), threading.Event()
    try: cams = [Cam(*c.split('=', 1), d, a.fps, go, stop) for c in a.cams]
    except SystemExit:
        for f in d.iterdir(): f.unlink()
        d.rmdir(); raise
    for c in cams: c.start()
    print(f'녹화 시작: {a.sec:.0f}초'); go.set(); end = time.monotonic() + a.sec
    try:
        while time.monotonic() < end and all(c.is_alive() for c in cams):
            if a.show:
                f = [c.frame for c in cams]
                if all(x is not None for x in f): cv2.imshow('q: quit', np.hstack([cv2.resize(x, (480, 270)) for x in f]))
                if cv2.waitKey(30) & 255 == ord('q'): break
            else: time.sleep(.1)
    except KeyboardInterrupt: pass
    stop.set(); [c.join(3) for c in cams]
    print('저장:', d); sys.exit(not check(d, [f'{c.name_}: {c.err}' for c in cams if c.err]))
if __name__ == '__main__': main()

#!/usr/bin/env python3
"""웹캠 2장을 한꺼번에 검출하는 시간(ms)과, 모델을 바꿔도 결과가 같은지 확인.  사용: bench.py <녹화 폴더/장면> <모델.pt> <모델.engine>"""
import sys, time
from pathlib import Path
import cv2, numpy as np
from ultralytics import YOLO
d = Path(sys.argv[1]); ims = [[cv2.imread(str(d / f'{i:06d}_webcam_{c}.jpg')) for c in (1, 2)] for i in range(0, 140, 2)]; found = []
# 모델마다 처음 15번은 준비 운동으로 버리고, 같은 사진을 두 번씩 돌려 시간을 잰다
for w in sys.argv[2:]:
    m = YOLO(w, task='detect'); f = lambda q: m.predict(q, imgsz=(736, 1280), classes=[0], conf=.25, verbose=False, device=0)
    for q in ims[:15]: f(q)
    ms, out = [], []
    for _ in range(2):
        for q in ims: a = time.perf_counter(); r = f(q); [x.boxes.data.cpu() for x in r]; ms.append(1e3 * (time.perf_counter() - a)); out.append([x.boxes.xyxy.cpu().numpy() for x in r])
    found.append(out); print(f'{Path(w).name:18} 중앙값 {np.median(ms):.1f} ms, 95% {np.percentile(ms, 95):.1f} ms')
# 모델이 둘이면 찾은 상자가 같은지도 비교한다
if len(found) == 2:
    a, b = found; same = [len(x) == len(y) for p, q in zip(a, b) for x, y in zip(p, q)]
    gap = [abs(x[:, None] - y[None]).max(2).min(1).max() for p, q in zip(a, b) for x, y in zip(p, q) if len(x) == len(y) and len(x)]
    print(f'사람 수가 같은 사진 {100 * np.mean(same):.1f}%, 상자 차이 중앙값 {np.median(gap):.1f} px, 95% {np.percentile(gap, 95):.1f} px')

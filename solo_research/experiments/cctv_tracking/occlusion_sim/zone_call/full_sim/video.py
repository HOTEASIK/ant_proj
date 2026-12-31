#!/usr/bin/env python3
"""RViz 창, 위에서 본 가제보, 웹캠 2대, 지금 상태를 한 화면(1920×1080, 10 Hz)으로 녹화한다. RViz 창만 찍고 바탕화면은 찍지 않는다.
사용: video.py <폴더> <RViz 창 번호>   끝내기: SIGTERM"""
import json
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node
from PIL import Image as Pic
from PIL import ImageDraw, ImageFont

OUT, WIN, HZ, W, H, PORT = Path(sys.argv[1]), sys.argv[2], 10, 1920, 1080, 47790
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-%s.ttc'; font = lambda n, b=False: ImageFont.truetype(FONT % ('Bold' if b else 'Regular'), n, index=1)  # noqa: E731
F = {k: font(*k) for k in ((18, False), (20, False), (22, True), (26, True), (30, True))}
PHASE = {'': '대기 중', 'TO_LOAD': '적재 위치로 가는 중', 'LOADING': '싣는 중', 'TO_WORKER': '작업자에게 가는 중', 'APPROACH': '호출자 확인 (ArUco에 넘김)', 'HANDOVER': '물건 내리는 중', 'TO_RETURN': '짐을 되가져가는 중', 'UNLOADING': '되가져온 짐 내리는 중', 'TO_DOCK': '충전독으로 돌아가는 중'}
WHY = dict(DEPARTED='출발', ARRIVED='도착', LOADED='적재 끝', ZONE_MISMATCH='구역이 바뀜 → 취소하고 새 구역으로', NO_MARKER='이 구역에 호출자가 없음 → 다음 구역', CENTER_BLOCKED='중점에 물체 → 삼각형 꼭짓점에서 찾기', CORNER_MOVED='꼭짓점에 물체 → 그 꼭짓점만 바깥으로', CORNER_VIA='막힘 → 두 물체 사이의 경유점을 지나서 감', CORNER_BLOCKED='늘릴 자리 없음 → 다음 꼭짓점', ZONE_BLOCKED='물체 때문에 구역을 보지 못함', UNLOAD_PENDING='내림 확인을 기다림', RECEIVED_MOTION='모션으로 확인, 5초 뒤 출발', RECEIVED='버튼으로 확인', RECEIVED_BUMPER='범퍼로 확인')
pics, S, stop = {}, dict(rows=[], rows_at=0, state={}, count={}, seen={}, robot=None, note=''), threading.Event(); signal.signal(signal.SIGTERM, lambda *_: stop.set()); signal.signal(signal.SIGINT, lambda *_: stop.set())
node = Node(); keep = lambda k: lambda m: pics.__setitem__(k, np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)[..., ::-1])  # noqa: E731
for k in ('webcam_1', 'webcam_2', 'top_view'): node.subscribe(Image, f'/{k}/image_raw', keep(k))


def udp():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(('127.0.0.1', PORT))
    while True:
        d = json.loads(s.recv(65535)); S.update(d)
        if 'rows' in d: S['rows_at'] = time.monotonic()


def rviz():
    g = subprocess.run(['xwininfo', '-id', WIN], capture_output=True, text=True).stdout; w, h = (int(next(v.split()[-1] for v in g.splitlines() if k in v)) for k in ('Width:', 'Height:'))
    p = subprocess.Popen(['ffmpeg', '-v', 'error', '-f', 'x11grab', '-draw_mouse', '0', '-framerate', str(HZ), '-window_id', WIN, '-i', ':1' if not (d := __import__('os').environ.get('DISPLAY')) else d, '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-'], stdout=subprocess.PIPE)
    while not stop.is_set() and len(b := p.stdout.read(w * h * 3)) == w * h * 3: pics['rviz'] = np.frombuffer(b, np.uint8).reshape(h, w, 3)
    p.terminate()


for f in (udp, rviz): threading.Thread(target=f, daemon=True).start()


def fit(im, w, h):
    """비율을 지키며 칸에 맞춘다."""
    k = min(w / im.shape[1], h / im.shape[0]); v = cv2.resize(im, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)[:h, :w]; o = np.full((h, w, 3), 30, np.uint8); y, x = (h - v.shape[0]) // 2, (w - v.shape[1]) // 2; o[y:y + v.shape[0], x:x + v.shape[1]] = v; return o


def texts():
    """글자 층. 바뀔 때만 다시 그린다"""
    s = S['state']; im = Pic.new('RGB', (W, H), (18, 22, 28)); d = ImageDraw.Draw(im); t = lambda x, y, v, f=(20, False), c=(230, 230, 230): d.text((x, y), v, font=F[f], fill=c)  # noqa: E731
    t(16, 12, '구역 호출 배송: 전체 순서', (30, True)); t(430, 20, '시뮬레이션. ArUco 답, 모션 신호, 적재 확인은 가짜', (20, False), (255, 190, 90)); t(12, 62, 'RViz: 지도, LiDAR, 장애물, 경로, 추적한 후보(주황)', (18, False)); t(732, 62, '가제보 (위에서 봄)', (18, False)); t(1212, 62, '웹캠 1 (위쪽 구역): YOLO가 찾은 사람', (18, False)); t(1212, 492, '웹캠 2 (아래쪽 구역)', (18, False))
    y = 926; t(1212, y, PHASE.get(s.get('phase', ''), '준비 중') + (f"  → {s['going']}" if s.get('phase') in ('TO_WORKER', 'APPROACH', 'HANDOVER') and s.get('going') else ''), (26, True), (120, 230, 150)); why = WHY.get(s.get('reason'), s.get('reason') or ''); near = f"둘레에 물체: {s.get('near')} → 출발하지 않음" if s.get('note') == 'OBSTACLE' else ''; left = f"  ({s['left']:.0f}초 뒤 출발)" if s.get('left') is not None else ''
    t(1212, y + 36, near or (why + left if s.get('phase') else ('결과: ' + s['last'] if s.get('last') else '')), (22, True), (255, 120, 100) if near else (230, 230, 230)); t(1212, y + 68, '구역마다 확인할 후보: ' + (', '.join(f'{k} {v}명' for k, v in S['count'].items()) or '-') if s.get('phase') else '', (20, False), (170, 190, 210)); t(1212, y + 100, S['note'], (22, True), (255, 210, 120)); return np.array(im)[..., ::-1].copy()


enc = subprocess.Popen(['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{W}x{H}', '-r', str(HZ), '-i', '-', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '21', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(OUT / '전체로직_실시간.mp4')], stdin=subprocess.PIPE, start_new_session=True)
layer = key = None; t0 = time.monotonic(); i = late = 0
while not stop.is_set():
    k = json.dumps([S['state'], S['count'], S['note']], ensure_ascii=False)
    if k != key: key, layer = k, texts()
    v = layer.copy()
    if 'rviz' in pics: v[88:1072, 8:720] = fit(pics['rviz'], 712, 984)
    if 'top_view' in pics: v[88:1072, 728:1200] = fit(pics['top_view'], 472, 984)
    for j, n in enumerate(('webcam_1', 'webcam_2')):
        if n not in pics: continue
        w = pics[n].copy()
        if time.monotonic() - S['rows_at'] < 1:
            for r in S['rows']:
                if int(r[0]) == j: cv2.rectangle(w, (int(r[1]), int(r[2])), (int(r[3]), int(r[4])), (60, 220, 60), 4); cv2.putText(w, f'person {r[5]:.2f}', (int(r[1]), max(24, int(r[2]) - 8)), 0, .9, (60, 220, 60), 2)
        v[88 + j * 430:88 + j * 430 + 396, 1208:1912] = cv2.resize(w, (704, 396), interpolation=cv2.INTER_AREA)
    # 밀렸으면 같은 장면을 한 번 더 써서 영상의 시간을 실제 시간과 맞춘다
    want = int((time.monotonic() - t0) * HZ) + 1; n = max(1, want - i); late += n - 1
    for _ in range(n): enc.stdin.write(v.tobytes())
    i += n; stop.wait(max(0, t0 + i / HZ - time.monotonic()))
enc.stdin.close(); enc.wait(); print(f'영상 {i / HZ:.0f}초, 되풀이한 장면 {late}개', flush=True)

"""웹캠 추적을 임무에 잇는다. 사람 찾기(webcam.py detect)는 GPU용 파이썬에서 따로 돌고, 여기서는 상자를 받아 지도 위에서 이어 본다."""
import json
import os
import queue
import subprocess
import threading
import time
from pathlib import Path

import numpy as np

from camera import RealCamera
from people import People
from person_tracker import observe

WEBCAM = Path(__file__).parent / 'webcam.py'          # 사람을 찾는 프로그램. 시뮬레이션(full_sim)에서는 바꿔 끼운다
PY = os.path.expanduser('~/YOLO/.venv/bin/python')
STALE_S = 1.0                           # 이보다 오래 안 오면 웹캠이 끊긴 것으로 본다


# [플로우차트 2쪽]를 실시간으로 돌린다. ROS 노드는 아니고, webcam.py detect를 따로 켜 줄마다 결과를 받는다
class CamPeople:
    manual = False

    def __init__(self, folder, source=()):
        self.cams = [RealCamera.load(f) for f in sorted(Path(folder).glob('*.json'))]
        if not self.cams: raise SystemExit(f'{folder}에 보정한 웹캠이 없음. webcam.py lens와 floor를 먼저 할 것')
        self.people, self.q, self.at, self.n = People(), queue.Queue(), -1e9, 0; env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'LD_LIBRARY_PATH')}
        self.p = subprocess.Popen([PY, str(WEBCAM), 'detect', str(folder), *source], stdout=subprocess.PIPE, text=True, env=env, start_new_session=True); threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.p.stdout:
            if line.startswith('{'): self.q.put(json.loads(line))

    def wait(self, s=60):
        end = time.monotonic() + s
        while self.n < 10:
            if self.p.poll() is not None or time.monotonic() > end: self.close(); raise SystemExit('웹캠에서 사람 찾기가 시작되지 않음')
            self._take(); time.sleep(.05)

    # 쌓인 결과를 모두 추적기에 넣는다. 한 줄은 웹캠 번호, 상자 4개, 확신도, 옷 색 21개
    def _take(self):
        while not self.q.empty():
            d = self.q.get(); r = np.array(d['rows'], float).reshape(-1, 27); self.at, self.n = d['t'], self.n + 1
            self.people.update(d['t'], [o for i, c in enumerate(self.cams) for q in [r[r[:, 0] == i]] for o in observe(c, q[:, 1:5], q[:, 5], q[:, 6:])])

    def call(self, t, zone, goal): self._take(); goal.call(t, zone, self.people.visible()); self.people.call(t, list(goal.people))
    # [플로우차트 1쪽] "웹캠이 연결돼 있는가?". 1초 넘게 안 오면 None(끊김)
    def seen(self): self._take(); return self.people.seen() if time.monotonic() - self.at < STALE_S else None
    def info(self): return '웹캠이 끊김' if time.monotonic() - self.at > STALE_S else f'웹캠에 보이는 사람 {len(self.people.visible())}명'

    def close(self):
        if self.p.poll() is None: self.p.terminate(); self.p.wait(10)

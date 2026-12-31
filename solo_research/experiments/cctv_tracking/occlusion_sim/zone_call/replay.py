"""웹캠 녹화 한 개를 시각마다 다시 넣어 준다. 사람 상자는 evaluate.detect가 저장해 둔 것을 쓴다."""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from evaluate import WEIGHTS, detect  # noqa: E402
from people import People  # noqa: E402
from person_tracker import Camera, Config, observe  # noqa: E402

RECORDINGS = Path.home() / '.cache/occlusion_sim'
CALL_AT = 1.0                           # 녹화 안에서 호출하는 시각 s


class Replay:
    def __init__(self, name):
        d = RECORDINGS / name; self.truth = json.loads((d / 'truth.json').read_text())['frames']; self.cams = Camera.from_sdf(d / 'world.sdf'); self.cfg = Config()
        self.rows, _ = detect(d, self.cams, json.loads((d / 'truth.json').read_text()), WEIGHTS); self.length = len(self.truth) / 10

    # 시각 → 사진 번호 (10 Hz). 녹화 밖이면 처음이나 마지막 사진
    def frame(self, t): return min(max(0, round(t * 10)), len(self.truth) - 1)

    # [플로우차트 2쪽] "사람을 찾는다" → "발 위치를 지도 좌표로 바꾼다"까지의 결과. 확신도 0.25 미만은 버린다
    def boxes(self, t):
        i = self.frame(t); r = self.rows[(self.rows[:, 0] == i) & (self.rows[:, 6] >= .25)]
        return [o for k, c in enumerate(self.cams) for q in [r[r[:, 1] == k]] for o in observe(c, q[:, 2:6], q[:, 6], q[:, 7:], self.cfg)]

    def people(self, t):
        """정답 위치. 카트는 사람이 아니므로 뺀다."""
        return {n: np.array(p[:2]) for n, p in self.truth[self.frame(t)]['people'].items() if n != 'cart'}

    # 녹화의 작업자를 호출자로 본다
    def caller(self, t): return self.people(t)['worker']

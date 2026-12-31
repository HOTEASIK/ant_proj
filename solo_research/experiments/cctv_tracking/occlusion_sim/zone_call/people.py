"""웹캠 추적 결과를 구역 판단(zone_goal.py)에 넣을 형식으로 바꾼다.

호출한 순간의 후보마다 person_tracker.WorkerTracker를 하나씩 둔다. 그 추적기는 한 명만 끝까지 따라가게 만든 것이라 그대로 쓴다.
다른 사람(나중에 나타난 사람)은 따로 둔 추적기 하나로 본다. 이쪽은 1초 넘게 놓치면 새 번호가 된다.
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from person_tracker import WorkerTracker  # noqa: E402
from zone_goal import LOST, SEEN  # noqa: E402

SAME_M = 0.6                            # 후보와 이 안에 있는 사람은 그 후보로 본다


class People:
    def __init__(self):
        self.t, self.back, self.mine, self.ids, self.now = 0.0, WorkerTracker(), {}, {}, {}
        self.back.start(0.0, (-99.0, -99.0))                    # 찾을 작업자가 없으므로 먼 곳을 넣고 '그 밖의 사람'만 쓴다

    # 같은 관측을 "그 밖의 사람" 추적기와 후보마다의 추적기에 모두 넣는다
    def update(self, t, observations):
        self.t = t; self.back.update(t, observations)
        self.now = {k: trk.update(t, observations) for k, trk in self.mine.items()}

    def visible(self):
        """번호 → 지금 보이는 사람의 위치"""
        return {self.ids.setdefault(id(k), (len(self.ids) + 1, k))[0]: k.x[:2].copy() for k in self.back.people() if self.t - k.seen < 0.3}      # k도 함께 들고 있어야 id가 다시 쓰이지 않는다

    # [플로우차트 1쪽] "모두 후보로 기억한다". 후보 한 명마다 [플로우차트 2쪽]의 추적기를 하나씩 둔다
    def call(self, t, numbers):
        """이 번호의 사람들을 후보로 삼아 따라간다."""
        v = self.visible()
        for n in numbers: self.mine[n] = WorkerTracker(); self.mine[n].start(t, v[n])

    def seen(self):
        """번호 → (위치, SEEN 또는 LOST). 잠깐 가려진 후보는 넣지 않는다."""
        # [플로우차트 2쪽]의 상태를 옮긴다: VISIBLE → SEEN, UNSURE → LOST(구역을 옮기지 않음), OCCLUDED → 넣지 않음(마지막 구역 유지)
        out = {n: (s.xy, SEEN if s.state == 'VISIBLE' else LOST) for n, s in self.now.items() if s.state != 'OCCLUDED'}
        # 후보와 같은 자리에 있는 사람은 후보 자신이므로 두 번 넣지 않는다
        near = [xy for xy, state in out.values() if state == SEEN]
        for n, xy in self.visible().items():
            if n not in self.mine and all(np.linalg.norm(xy - q) > SAME_M for q in near): out[n] = (xy, SEEN)
        return out

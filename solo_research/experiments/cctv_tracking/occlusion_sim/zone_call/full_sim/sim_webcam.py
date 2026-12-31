"""real/webcam.py의 사람 찾기를 그대로 쓰되, 영상을 USB 웹캠 대신 가제보에서 받는다. sim_live.py가 부른다."""
import sys
import threading
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'real'))
import webcam  # noqa: E402
from gz.msgs10.image_pb2 import Image  # noqa: E402
from gz.transport13 import Node  # noqa: E402


class GzCam:
    def __init__(self, topic): self.cv, self.im, self.node = threading.Condition(), None, Node(); assert self.node.subscribe(Image, topic, self._got)

    def _got(self, m):
        with self.cv: self.im = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)[..., ::-1].copy(); self.cv.notify()

    def read(self):
        """새 사진이 올 때까지 기다린다. 10초 동안 안 오면 끊긴 것"""
        with self.cv: ok = self.cv.wait_for(lambda: self.im is not None, 10); im, self.im = self.im, None; return bool(ok), im


webcam.open_cam = lambda src: GzCam(src.removeprefix('gz:'))
webcam.detect(sys.argv[2])

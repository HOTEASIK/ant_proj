"""시뮬레이션 카메라의 영상을 파일로 남기는 별도 프로세스. 프레임은 시뮬레이션 시간에 맞춰 넣으므로 영상의 1초가 시뮬레이션의 1초다.
영상과 함께 프레임마다의 시각(.npy)도 남긴다. 나중에 달린 자취를 겹쳐 그릴 때 쓴다."""
import multiprocessing as mp, subprocess, threading
W, H, FPS, TOPIC = 1280, 720, 10, 'study_cam'


def _serve(pipe, parent):
    parent.close()
    import numpy as np
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
    node = Node(); lock = threading.Lock(); st = dict(p=None, t=[], path='', seen=0)

    def on_image(m):
        with lock:
            st['seen'] += 1
            if not st['p'] or (m.width, m.height) != (W, H): return
            t = m.header.stamp.sec + m.header.stamp.nsec / 1e9
            for _ in range(1 if not st['t'] else max(0, min(20, round((t - st['t'][-1]) * FPS)))): st['p'].stdin.write(m.data); st['t'].append(t)      # 빠진 프레임은 같은 그림으로 채운다

    def close():
        with lock:
            p, st['p'] = st['p'], None
            if p: p.stdin.close(); p.wait(); np.save(st['path'][:-4] + '.npy', st['t'])
            return len(st['t'])
    node.subscribe(Image, TOPIC, on_image)
    while True:
        try: c = pipe.recv()
        except (EOFError, KeyboardInterrupt): close(); return
        if c is None: pipe.send(close()); continue
        close()
        with lock:
            st.update(t=[], path=c, p=subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-preset', 'ultrafast', '-crf', '20', '-pix_fmt', 'yuv420p', c], stdin=subprocess.PIPE))
        pipe.send(st['seen'])


class Recorder:
    """rclpy와 gz 노드를 만들기 전에 만든다."""

    def __init__(self):
        c = mp.get_context('fork'); self.pipe, child = c.Pipe(); self.p = c.Process(target=_serve, args=(child, self.pipe), daemon=True); self.p.start(); child.close()

    def _ask(self, x):
        self.pipe.send(x); return self.pipe.recv() if self.pipe.poll(20) else None

    def start(self, path): return self._ask(path)

    def stop(self): return self._ask(None)

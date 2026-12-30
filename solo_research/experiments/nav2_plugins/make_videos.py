"""맵 단계에서 녹화한 영상에 자취와 설명을 겹쳐 완성본을 만든다.  사용: make_videos.py [결과 CSV] [출력 폴더]
  <맵>/<방식>.mp4         길만 있음 → 상자 있음을 이어 붙임 (첫 블록)
  <맵>/비교_<상황>.mp4     모든 방식을 한 화면에서 동시에 출발시킴
모두 2배속이다. 원본(1배속, 모든 회차)은 maps_video_raw/에 있다."""
import os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
import cv2, numpy as np
from PIL import Image, ImageDraw, ImageFont
import analyze, map_stage as ms
H = os.path.dirname(os.path.abspath(__file__)); CSV = sys.argv[1] if len(sys.argv) > 1 else H + '/result/maps.csv'; OUT = sys.argv[2] if len(sys.argv) > 2 else H + '/result/videos'; RAW = os.path.splitext(CSV)[0]
FPS, SPEED = 10, 2; TEXT = {'M1': '길만 있음', 'M2': '길 위에 상자'}; FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
COLOR = {'DWB': (42, 120, 214), 'MPPI_s2a5': (235, 104, 52), 'RPP': (27, 175, 122), 'Graceful': (237, 161, 0), 'ShimDWB': (232, 123, 164)}
font = lambda s, _c={}: _c.setdefault(s, ImageFont.truetype(FONT, s))


def result(r): return '충돌' if r['collision'] == '1' else '도착' if r['success'] == '1' else '시간 초과' if r['status'] == 'timeout' else '실패'


class Run:
    """한 주행의 영상과 기록"""

    def __init__(self, r):
        self.r = r; self.map, self.scene = ms.parts(r['scene']); n = f"{r['controller']}_{r['scene']}_{r['block']}"; self.path = f'{RAW}_video_raw/{n}.mp4'; self.t = np.load(self.path[:-4] + '.npy'); a = np.load(f'{RAW}_raw/{n}.npz')['rows']
        self.rows = a; self.u, self.v = ms.pixel(self.map, a[:, 1], a[:, 2], 1280, 720); self.speed = np.r_[0, np.hypot(*np.diff(a[:, 1:3], axis=0).T) / np.maximum(np.diff(a[:, 0]), 1e-3)]; self.cap = cv2.VideoCapture(self.path); self.i = 0; self.last = None

    def frame(self):
        """다음 그림에 지나온 자취를 그린다. 끝났으면 마지막 그림을 그대로 준다."""
        ok, im = self.cap.read()
        if not ok: return self.last, True
        t = self.t[min(self.i, len(self.t) - 1)]; k = int(np.searchsorted(self.rows[:, 0], t)); self.i += 1; c = COLOR.get(self.r['controller'], (90, 90, 90))[::-1]; p = np.c_[self.u[:k], self.v[:k]].round().astype(int)
        if k > 1: cv2.polylines(im, [p.reshape(-1, 1, 2)], False, (255, 255, 255), 7, cv2.LINE_AA); cv2.polylines(im, [p.reshape(-1, 1, 2)], False, c, 4, cv2.LINE_AA)
        q = max(0, min(k, len(self.rows)) - 1); self.info = (max(0., min(t, self.rows[-1, 0]) - self.rows[0, 0]), float(np.median(self.speed[max(0, q - 5):q + 1])), float(self.rows[:q + 1, 4].min())); self.last = im
        return im, False


def write_text(im, items):
    p = Image.fromarray(im[:, :, ::-1]); d = ImageDraw.Draw(p)
    for x, y, s, size, c in items: d.text((x, y), s, font=font(size), fill=c)
    return np.array(p)[:, :, ::-1]


class Out:
    def __init__(self, path, w, h):
        os.makedirs(os.path.dirname(path), exist_ok=True); self.path = path; self.p = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-threads', '3', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{w}x{h}', '-r', str(FPS * SPEED), '-i', '-', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '24', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', path], stdin=subprocess.PIPE)

    def add(self, im): self.p.stdin.write(np.ascontiguousarray(im).tobytes())

    def close(self): self.p.stdin.close(); assert self.p.wait() == 0, self.path


def one(m, c, rs):
    out = Out(f'{OUT}/{m}/{c}.mp4', 1280, 800)
    for r in rs:
        run, end = Run(r), 0
        while end < FPS * SPEED * 1.5:                   # 끝난 그림을 1.5초 보여 준다
            im, done = run.frame(); end += done; t, v, g = run.info; full = np.full((800, 1280, 3), 255, np.uint8); full[80:] = im; cl = COLOR.get(c, (90, 90, 90)); full[:80, :12] = cl[::-1]
            out.add(write_text(full, [(28, 8, f"{ms.MAPS[m]['name']}  {c}  {TEXT[run.scene]}", 30, (20, 20, 20)), (28, 48, f'{t:5.1f}초   속도 {v:.2f} m/s   가장 가까웠던 거리 {g:.2f} m   ({SPEED}배속)', 20, (90, 90, 90)), *([(1130, 20, result(r), 32, (20, 120, 60) if r['success'] == '1' else (200, 40, 40))] if done else [])]))
    out.close()


def compare(m, s, rs):
    out = Out(f'{OUT}/{m}/비교_{s}.mp4', 1920, 800); runs = [Run(r) for r in rs]; end = 0
    while end < FPS * SPEED * 2:
        full = np.full((800, 1920, 3), 255, np.uint8); text = []; alld = True
        for i, u in enumerate(runs):
            im, done = u.frame(); alld &= done; x, y = i % 3 * 640, i // 3 * 400; full[y + 40:y + 400, x:x + 640] = cv2.resize(im, (640, 360), interpolation=cv2.INTER_AREA); c = u.r['controller']; full[y:y + 40, x:x + 8] = COLOR.get(c, (90, 90, 90))[::-1]
            text += [(x + 18, y + 6, f'{c}   {u.info[0]:.1f}초' + (f'   {result(u.r)}' if done else ''), 22, (200, 40, 40) if done and u.r['success'] != '1' else (20, 20, 20))]
        end += alld; text += [(1300, 440, ms.MAPS[m]['name'], 34, (20, 20, 20)), (1300, 490, f'{TEXT[s]}, {SPEED}배속', 24, (90, 90, 90)), (1300, 530, '같은 출발 자세, 같은 목표, 같은 상자 자리', 20, (90, 90, 90))]; out.add(write_text(full, text))
    out.close()


def main():
    R = analyze.load(CSV); jobs = []; names = list(dict.fromkeys([*COLOR, *(r['controller'] for r in R)]))
    for m in ms.MAPS:
        X = [r for r in R if ms.parts(r['scene'])[0] == m]
        if not X: continue
        b = min(int(r['block']) for r in X); X = [r for r in X if int(r['block']) == b]
        for c in names:
            q = sorted((r for r in X if r['controller'] == c), key=lambda r: r['scene'])
            if q: jobs.append((one, m, c, q))
        for s in ms.SCENES:
            q = sorted((r for r in X if r['scene'] == f'{m}_{s}'), key=lambda r: names.index(r['controller']))
            if q: jobs.append((compare, m, s, q))
    with ThreadPoolExecutor(3) as ex: list(ex.map(lambda j: j[0](*j[1:]), jobs))
    print(f'{len(jobs)}개 만듦: {OUT}')


if __name__ == '__main__': main()

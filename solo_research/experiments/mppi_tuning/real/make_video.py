"""주행이 끝난 뒤 기록에서 영상을 만든다. 왼쪽 위 지도, 오른쪽 위 깊이 이미지, 아래 커널 수치. 기록은 읽기만 한다.

  make_video.py <기록 폴더> [--out 파일.mp4] [--speed 2]

같은 이름으로 옆에 있는 것을 쓴다. 없으면 그 칸에 "기록 없음"이라고 적는다.
  <기록>_depth/        깊이 이미지 (drive.py가 남김)
  <기록>.sys.jsonl     PC의 커널 수치 (drive.py가 남김)
"""
import argparse
import glob
import json
import math
import os
import subprocess

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import compare_runs as runs

FPS, W, H, TOP = 10, 1280, 900, 520
FONT = next((f for f in ('/usr/share/fonts/truetype/nanum/NanumGothic.ttf', *sorted(glob.glob('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')), *sorted(glob.glob('/usr/share/fonts/**/Nanum*.ttf', recursive=True))) if os.path.exists(f)), None)
SMALL, BIG = (ImageFont.truetype(FONT, s) if FONT else ImageFont.load_default() for s in (15, 20))
GRAPHS = [('CPU 사용 %', lambda s: s['cpu'], 100), ('CPU 대기 압박 %', lambda s: s['psi_cpu'], 20), ('디스크 압박 %', lambda s: s['psi_io'], 20),
          ('UDP 손실 (개/초)', lambda s: s['udp_drop'], 10), ('실행 대기 최대 ms', lambda s: max(s['run_wait_ms'].values(), default=0), 1)]
PC = (40, 110, 220)


def newest(times, at, limit):
    """at까지 온 것 가운데 가장 새것의 번호. limit초보다 오래됐으면 None"""
    k = int(np.searchsorted(times, at, side='right')) - 1
    return k if k >= 0 and at - times[k] <= limit else None


class MapPanel:
    """지도 위에 로봇, 지나온 길, 계획한 길, LiDAR 점, 장애물(local costmap)"""

    def __init__(self, d, extra, size):
        self.d, self.extra, self.size = d, extra, size
        info = d['map'].info
        grid = np.array(d['map'].data, dtype=np.int8).reshape(info.height, info.width)
        picture = np.full((*grid.shape, 3), 205, np.uint8)
        picture[grid == 0], picture[grid >= 65] = 255, 30
        ys, xs = np.nonzero(grid >= 65)                         # 벽이 있는 곳만 크게 보인다
        x0, x1, y0, y1 = max(xs.min() - 6, 0), min(xs.max() + 7, info.width), max(ys.min() - 6, 0), min(ys.max() + 7, info.height)
        self.scale = min(size[0] / (x1 - x0), size[1] / (y1 - y0)) / info.resolution
        self.left, self.bottom = info.origin.position.x + x0 * info.resolution, info.origin.position.y + y0 * info.resolution
        small = cv2.resize(picture[y0:y1, x0:x1][::-1], None, fx=self.scale * info.resolution, fy=self.scale * info.resolution, interpolation=cv2.INTER_NEAREST)
        self.back = np.full((size[1], size[0], 3), 205, np.uint8)
        part = small[:size[1], :size[0]]
        self.high = part.shape[0]
        self.back[:self.high, :part.shape[1]] = part
        self.mo, self.ob = np.array(d['map_odom']), np.array(d['odom_base'])
        self.turn, self.trail = np.unwrap(self.ob[:, 4]), []
        self.scan_t, self.plan_t, self.cost_t = ([x[0] for x in rows] for rows in (d['scan'], extra['plan'], extra['cost']))

    def odom(self, at):
        k = newest(self.mo[:, 0], at, 1e9)
        return self.mo[k or 0, 1:]

    def base(self, at):
        return runs.join(self.odom(at), [np.interp(at, self.ob[:, 0], self.ob[:, 2]), np.interp(at, self.ob[:, 0], self.ob[:, 3]), np.interp(at, self.ob[:, 0], self.turn)])

    def pixel(self, xy):
        xy = np.atleast_2d(xy)
        return np.c_[(xy[:, 0] - self.left) * self.scale, self.high - (xy[:, 1] - self.bottom) * self.scale].astype(np.int32)

    def dots(self, image, xy, color, r):
        for x, y in self.pixel(xy):
            if 0 <= x < self.size[0] and 0 <= y < self.size[1]:
                cv2.circle(image, (int(x), int(y)), r, color, -1)

    def draw(self, at, lidar):
        image, me = self.back.copy(), self.base(at)
        k = newest(self.cost_t, at, 3)
        if k is not None:
            m = self.extra['cost'][k][1]
            i, j = np.nonzero(np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width) >= 99)
            p = np.c_[m.info.origin.position.x + (j + .5) * m.info.resolution, m.info.origin.position.y + (i + .5) * m.info.resolution]
            o = self.odom(at)
            c, s = math.cos(o[2]), math.sin(o[2])
            self.dots(image, np.c_[o[0] + c * p[:, 0] - s * p[:, 1], o[1] + s * p[:, 0] + c * p[:, 1]], (235, 150, 40), 3)
        k = newest(self.plan_t, at, 5)
        if k is not None:
            cv2.polylines(image, [self.pixel(self.extra['plan'][k][1])], False, (30, 150, 70), 2)
        k = newest(self.scan_t, at, 1)
        if k is not None:
            when, _, m = self.d['scan'][k]
            b, r = self.base(when), np.array(m.ranges)
            angle = m.angle_min + np.arange(len(r)) * m.angle_increment + lidar[2]
            ok = np.isfinite(r) & (r > m.range_min)
            x, y = lidar[0] + r[ok] * np.cos(angle[ok]), lidar[1] + r[ok] * np.sin(angle[ok])
            c, s = math.cos(b[2]), math.sin(b[2])
            self.dots(image, np.c_[b[0] + c * x - s * y, b[1] + s * x + c * y], (210, 30, 30), 1)
        self.trail.append(me[:2])
        cv2.polylines(image, [self.pixel(np.array(self.trail))], False, (40, 110, 220), 2)
        x, y = self.pixel(me[:2])[0]
        r = max(int(runs.BODY * self.scale), 4)
        cv2.circle(image, (int(x), int(y)), r, (40, 110, 220), 2)
        cv2.line(image, (int(x), int(y)), (int(x + 1.5 * r * math.cos(me[2])), int(y - 1.5 * r * math.sin(me[2]))), (40, 110, 220), 2)
        return image


def read_extra(path):
    """compare_runs.read가 읽지 않는 것: local costmap, 계획한 길 전체, 속도"""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    info = rosbag2_py.Info().read_metadata(path, '')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=info.storage_identifier), rosbag2_py.ConverterOptions('', ''))
    kinds = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name.endswith(('/local_costmap/costmap', '/plan', '/odom'))}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(kinds)))
    out = dict(cost=[], plan=[], speed=[])
    while reader.has_next():
        topic, data, at = reader.read_next()
        m, at = deserialize_message(data, kinds[topic]), at * 1e-9
        if topic.endswith('costmap'):
            out['cost'].append((at, m))
        elif topic.endswith('plan') and len(m.poses) > 1:
            out['plan'].append((at, np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses])))
        elif topic.endswith('odom'):
            out['speed'].append((at, m.twist.twist.linear.x, m.twist.twist.angular.z))
    return out


def load_jsonl(path):
    rows = []
    if os.path.exists(path):
        with open(path, encoding='utf8') as page:
            for line in page:
                try:
                    rows.append(json.loads(line))
                except json.JSONDecodeError:            # 끄는 순간 잘린 줄
                    pass
    return rows


def depth_picture(path, size):
    """가까울수록 붉다. 0.3~4 m, 못 잰 곳은 검정"""
    mm = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if mm is None or mm.ndim != 2:
        return None
    near = np.clip((4000 - mm.astype(np.float32)) / 3700 * 255, 0, 255).astype(np.uint8)
    color = cv2.cvtColor(cv2.applyColorMap(near, cv2.COLORMAP_TURBO), cv2.COLOR_BGR2RGB)
    color[mm == 0] = 0
    k = min(size[0] / mm.shape[1], size[1] / mm.shape[0])
    return cv2.resize(color, None, fx=k, fy=k, interpolation=cv2.INTER_NEAREST)


def graph(draw, box, title, value, top, both, start, end, at):
    x0, y0, x1, y1 = box
    draw.rectangle(box, outline=(170, 170, 170))
    series = [[(s['t'], float(value(s))) for s in rows if start - 2 <= s['t'] <= end + 2] for rows in both]
    top = max([top, *(v for one in series for _, v in one)])
    x = lambda t: x0 + (t - start) / max(end - start, 1e-6) * (x1 - x0)
    words = []
    for one, color, who in zip(series, (PC,), ('PC',)):
        past = [(min(max(x(t), x0), x1), y1 - v / top * (y1 - y0 - 24)) for t, v in one if t <= at]
        if len(past) > 1:
            draw.line(past, fill=color, width=2)
        words.append((f'{who} {[v for t, v in one if t <= at][-1]:.1f}' if past else f"{who} {'–' if one else '기록 없음'}", color))
    draw.text((x0 + 5, y0 + 3), f'{title} (위 끝 {top:g})', font=SMALL, fill=(40, 40, 40))
    for n, (text, color) in enumerate(words):
        draw.text((x1 - 105, y0 + 22), text, font=SMALL, fill=color)
    draw.line([(x(at), y0), (x(at), y1)], fill=(150, 150, 150))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag')
    parser.add_argument('--out')
    parser.add_argument('--speed', type=float, default=1.0, help='몇 배 빠르게')
    args = parser.parse_args()
    path = os.path.abspath(os.path.expanduser(args.bag))
    out = os.path.abspath(args.out or path + '.mp4')
    d, extra = runs.read(path), read_extra(path)
    if d['map'] is None or not d['map_odom'] or not d['odom_base']:
        raise SystemExit('지도나 위치(tf)가 기록에 없음')
    lidar, frame = np.zeros(3), 'rplidar_link'
    while frame in d['fixed'] and frame != 'base_link':
        frame, move = d['fixed'][frame]
        lidar = runs.join(move, lidar)
    both = [load_jsonl(path + end) for end in ('.sys.jsonl',)]
    shots = sorted(glob.glob(path + '_depth/*.png'))
    shot_t = [int(os.path.basename(s)[:-4]) * 1e-9 for s in shots]
    panel, side = MapPanel(d, extra, (780, TOP - 40)), W - 800
    start, end = d['odom_base'][0][0], d['odom_base'][-1][0]
    speed = np.array(extra['speed']) if extra['speed'] else None
    s = runs.setup(d)
    note = f"{d['name']}   모드 {s['mode'] or '?'}, 속도 {s['speed'] or '?'}%, shim {'켬' if 'Shim' in str(s['shim']) else '끔' if s['shim'] else '?'}, base_shift {s['shift'] if s['shift'] is not None else '?'}"
    command = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '24', out]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as process:
        shown, picture = None, None
        for at in np.arange(start, end, args.speed / FPS):
            page = np.full((H, W, 3), 250, np.uint8)
            page[40:TOP, 10:790] = panel.draw(at, lidar)
            k = newest(shot_t, at, 2) if shots else None
            if k is not None and k != shown:
                shown, picture = k, depth_picture(shots[k], (side, TOP - 40))
            if k is not None and picture is not None:
                page[40:40 + picture.shape[0], 800:800 + picture.shape[1]] = picture
            image = Image.fromarray(page)
            draw = ImageDraw.Draw(image)
            draw.text((10, 9), note, font=BIG, fill=(20, 20, 20))
            now = '' if speed is None else f'{np.interp(at, speed[:, 0], speed[:, 1]):.2f} m/s'
            draw.text((W - 190, 9), f'{at - start:5.1f}초  {now}', font=BIG, fill=(20, 20, 20))
            if k is None:
                draw.text((830, 250), '깊이 이미지 기록 없음' if not shots else '이 시각의 깊이 이미지 없음', font=BIG, fill=(120, 120, 120))
            draw.text((14, TOP + 4), '파랑 로봇과 지나온 길 · 초록 계획 · 빨강 LiDAR · 주황 장애물 칸      깊이: 붉을수록 가깝다 (0.3~4 m), 검정은 못 잰 곳', font=SMALL, fill=(60, 60, 60))
            for n, (title, value, top) in enumerate(GRAPHS):
                x, y = 10 + (n % 3) * 422, TOP + 32 + (n // 3) * 172
                graph(draw, (x, y, x + 412, y + 164), title, value, top, both, start, end, at)
            process.stdin.write(image.tobytes())
        process.stdin.close()
        if process.wait():
            raise SystemExit('영상을 만들지 못함')
    print(out)


if __name__ == '__main__':
    main()

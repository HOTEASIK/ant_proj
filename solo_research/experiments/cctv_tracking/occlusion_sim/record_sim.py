#!/usr/bin/env python3
"""가림 장면을 가제보에서 한 장씩 넘기며 녹화한다 (웹캠 2대, 10 Hz).
사용: ~/YOLO/.venv/bin/python record_sim.py <저장 폴더> [--scenes cross,block] [--seeds 0,1] [--world 월드.sdf]
저장: <장면>_<seed>/000123_webcam_1.jpg, truth.json   (이미 있는 녹화는 건너뜀)

- 웹캠 자리와 화각은 월드 파일의 것을 그대로 쓴다.
- 사람은 서 있는 모형을 미끄러지듯 옮긴다. 걷는 다리 동작은 없다.
- 다른 시뮬레이션과 섞이지 않게 GZ_PARTITION을 따로 쓰고, 낮은 우선순위(nice)로 돈다. ROS는 쓰지 않는다.
"""
import argparse, json, math, os, re, shutil, subprocess, sys, tempfile, threading, time
from pathlib import Path

os.environ['GZ_PARTITION'] = f'occlusion_sim_{os.getpid()}'
import cv2
import numpy as np
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node

from person_tracker import Camera
from scenes import CART, SCENES, make, position

FUEL = Path.home() / '.gz/fuel/fuel.gazebosim.org'
MALE, FEMALE = FUEL / 'openrobotics/models/malevisitoronphone/2/meshes', FUEL / 'plateau/models/casual female/1'
HUE = {'orange': 10, 'green': 60, 'purple': None}       # 셔츠 색 (OpenCV 색상 값). None은 원래 색
FPS = 10


def make_models(tmp):
    """셔츠 색만 바꾼 남자 모형들과 여자 모형을 임시 폴더에 만든다. 이름 → 메시 경로"""
    out = {}
    for look, hue in HUE.items():
        d = tmp / look; d.mkdir(); f = d / f'{look}.png'       # 가제보는 이름이 같은 텍스처와 재질을 하나로 합치므로 모두 다르게 짓는다
        shutil.copy(MALE / 'MaleVisitor.png', f); shutil.copy(MALE / 'Phone.png', d / f'{look}_phone.png')
        names = lambda t: t.replace('MaleVisitorStatic.mtl', f'{look}.mtl').replace('Phone.png', f'{look}_phone.png').replace('MaleVisitor.png', f'{look}.png').replace('newmtl ', f'newmtl {look}_').replace('usemtl ', f'usemtl {look}_')
        obj = (MALE / 'MaleVisitorStatic.obj').read_text(); (d / f'{look}.obj').write_text(names(obj)); (d / f'{look}.mtl').write_text(names((MALE / 'MaleVisitorStatic.mtl').read_text()))
        v = np.array([l.split()[1:4] for l in obj.splitlines() if l.startswith('v ')], float); feet = v[v[:, 2] < .05]; mx, my = (feet.min(0) + feet.max(0))[:2] / 2     # 두 발의 가운데를 원점으로
        if hue is not None:
            im = cv2.imread(str(f)); hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV); m = (hsv[..., 0] > 115) & (hsv[..., 0] < 150) & (hsv[..., 1] > 50)
            hsv[..., 0][m] = hue; hsv[..., 1][m] = 220; hsv[..., 2][m] = np.clip(hsv[..., 2][m] * 1.7, 0, 255); cv2.imwrite(str(f), cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR))
        out[look] = (d / f'{look}.obj', f'{-mx:.3f} {-my:.3f} 0 0 0 0')
    shutil.copytree(FEMALE, tmp / 'female'); out['female'] = (tmp / 'female/meshes/casual_female.dae', '0 0 0.02 0.04 0 0')
    return out


def world_text(src, scene, models):
    """원래 월드에 사람과 상자를 더하고, 한 번에 한 장씩 찍히도록 시간 간격을 맞춘다."""
    s = Path(src).read_text(); name = re.search(r'<world name="([^"]+)"', s)[1]
    s = re.sub(r'<max_step_size>[^<]+', f'<max_step_size>{1 / FPS}', s); s = re.sub(r'<update_rate>[^<]+', f'<update_rate>{FPS}', s)
    s = re.sub(r'<gravity>[^<]+', '<gravity>0 0 0', s); s = re.sub(r'<collision .*?</collision>', '', s, flags=re.S)
    add = ''
    for n, p in scene['people'].items():
        x, y, yaw = position(p, 0)
        if p['look'] == 'cart':
            add += (f'<model name="{n}"><pose>{x} {y} 0 0 0 {yaw}</pose><link name="link"><inertial><mass>1</mass></inertial><visual name="v"><pose>0 0 {CART[2] / 2} 0 0 0</pose>'
                    f'<geometry><box><size>{2 * CART[1]} {2 * CART[0]} {CART[2]}</size></box></geometry><material><ambient>.3 .35 .4 1</ambient><diffuse>.4 .47 .55 1</diffuse></material></visual></link></model>\n')
            continue
        mesh, pose = models[p['look']]
        add += (f'<model name="{n}"><pose>{x} {y} 0 0 0 {yaw}</pose><link name="link"><inertial><mass>1</mass></inertial>'
                f'<visual name="v"><pose>{pose}</pose><geometry><mesh><uri>file://{mesh}</uri></mesh></geometry></visual></link></model>\n')
    for i, (x1, x2, y1, y2, h) in enumerate(scene['boxes']):
        add += (f'<model name="box_{i}"><static>true</static><link name="link"><visual name="v"><pose>{(x1 + x2) / 2} {(y1 + y2) / 2} {h / 2} 0 0 0</pose><geometry><box><size>{x2 - x1} {y2 - y1} {h}</size></box></geometry>'
                '<material><ambient>.5 .35 .2 1</ambient><diffuse>.6 .42 .25 1</diffuse></material></visual></link></model>\n')
    return name, s.replace('</world>', add + '</world>')


# 가제보 하나를 켜고, 한 걸음(0.1초)씩 넘기며 두 웹캠의 사진을 받는다
class Sim:
    def __init__(self, world, text, tmp, cams):
        self.f = tmp / 'world.sdf'; self.f.write_text(text); self.world, self.cams = world, cams
        env = dict(os.environ, GZ_SIM_RESOURCE_PATH=f"{Path.home()}/claude/arena_world/models:{os.environ.get('GZ_SIM_RESOURCE_PATH', '')}")
        self.log = open(tmp / 'gz.log', 'w'); self.p = subprocess.Popen(['nice', '-n', '15', 'gz', 'sim', '-s', '--headless-rendering', '-v', '2', str(self.f)], env=env, stdout=self.log, stderr=self.log, start_new_session=True)
        self.node, self.cv, self.got = Node(), threading.Condition(), {}
        for c in cams:
            self.node.subscribe(Image, f'/{c}/image_raw', lambda m, c=c: self._image(c, m))

    def _image(self, c, m):
        with self.cv:
            self.got[c] = (m.header.stamp.sec + m.header.stamp.nsec * 1e-9, np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)); self.cv.notify_all()

    def call(self, service, req, kind, wait=5000):
        ok, r = self.node.request(f'/world/{self.world}/{service}', req, kind, Boolean, wait); return ok and r.data

    def step(self, poses, timeout=60):
        """사람을 옮기고 한 걸음 넘긴 뒤, 두 웹캠의 새 사진을 받는다."""
        v = Pose_V()
        for n, (x, y, yaw) in poses.items():
            q = v.pose.add(); q.name = n; q.position.x, q.position.y = x, y; q.orientation.z, q.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        assert self.call('set_pose_vector', v, Pose_V), '사람을 옮기지 못함'
        old = {c: self.got.get(c, (-1,))[0] for c in self.cams}
        w = WorldControl(); w.pause, w.multi_step = True, 1; assert self.call('control', w, WorldControl), '한 걸음 넘기지 못함'
        end = time.time() + timeout
        with self.cv:
            while not all(c in self.got and self.got[c][0] > old[c] for c in self.cams):
                if not self.cv.wait(end - time.time()) and time.time() > end:
                    raise TimeoutError('웹캠 사진이 안 옴. ' + (self.f.parent / 'gz.log').read_text()[-800:])
            return {c: self.got[c] for c in self.cams}

    def close(self):
        os.killpg(self.p.pid, 15)                        # 여기서 켠 가제보만 끈다
        try: self.p.wait(10)
        except subprocess.TimeoutExpired: os.killpg(self.p.pid, 9)
        self.log.close()


# 장면 하나를 녹화한다. truth.json은 맨 끝에 쓰므로, 이것이 있으면 끝까지 녹화한 것이다
def record(name, seed, world_file, out):
    d = out / f'{name}_{seed}'
    if (d / 'truth.json').exists():
        return print(d.name, '이미 있음')
    d.mkdir(parents=True, exist_ok=True); scene = make(name, seed); cams = [c.name for c in Camera.from_sdf(world_file)]; t0 = time.time()
    with tempfile.TemporaryDirectory(prefix='occlusion_') as tmp:
        tmp = Path(tmp); world, text = world_text(world_file, scene, make_models(tmp)); sim = Sim(world, text, tmp, cams)
        try:
            for _ in range(60):
                if sim.call('set_pose_vector', Pose_V(), Pose_V, 1000): break
                time.sleep(.5)
            at = lambda t: {n: position(p, t) for n, p in scene['people'].items()}
            for _ in range(3): sim.step(at(0))           # 첫 사진들은 재질이 덜 올라왔을 수 있어 버린다
            frames = []
            for i in range(int(scene['length'] * FPS)):
                pos = at(i / FPS); shot = sim.step(pos); assert len({round(s[0], 3) for s in shot.values()}) == 1, '웹캠끼리 시각이 다름'
                for c, (_, im) in shot.items(): cv2.imwrite(str(d / f'{i:06d}_{c}.jpg'), im[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90])
                frames.append(dict(t=i / FPS, people={n: [round(v, 4) for v in p] for n, p in pos.items()}))
        finally:
            sim.close()
    shutil.copy(world_file, d / 'world.sdf')
    (d / 'truth.json').write_text(json.dumps(dict(scene=name, seed=seed, looks={n: p['look'] for n, p in scene['people'].items()}, boxes=[[float(v) for v in b] for b in scene['boxes']], confirm=scene['confirm'], frames=frames)))
    print(f'{d.name}: {len(frames)}장 x {len(cams)}대, {time.time() - t0:.0f}초', flush=True)


if __name__ == '__main__':
    a = argparse.ArgumentParser(); a.add_argument('out', type=Path); a.add_argument('--scenes', default=','.join(SCENES)); a.add_argument('--seeds', default='0')
    a.add_argument('--world', default=str(Path.home() / 'claude/arena_world/worlds/mdf_arena_cctv.sdf')); a.add_argument('--jobs', type=int, default=3, help='동시에 돌릴 가제보 수'); a = a.parse_args()
    todo = [(n, s) for s in a.seeds.split(',') for n in a.scenes.split(',')]
    if len(todo) == 1:
        record(todo[0][0], int(todo[0][1]), a.world, a.out); sys.exit()
    # 장면마다 프로세스를 새로 띄운다. 한 프로세스에서 이어 하면 이미 끈 가제보에 요청이 갈 수 있다
    from concurrent.futures import ThreadPoolExecutor
    run = lambda q: subprocess.run([sys.executable, __file__, str(a.out), '--scenes', q[0], '--seeds', q[1], '--world', a.world]).returncode
    with ThreadPoolExecutor(a.jobs) as ex: bad = [f'{n}_{s}' for (n, s), r in zip(todo, ex.map(run, todo)) if r]
    print('실패:', ', '.join(bad)) if bad else print('모두 녹화함'); sys.exit(bool(bad))

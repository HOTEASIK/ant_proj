"""맵 단계: Gazebo 월드 5개에서 모든 방식을 같은 조건으로 달리게 한다. 코스, 조건, 거리 계산. ROS 없이 계산만 한다.

상황은 맵마다 둘이다.  M1 길만 있음,  M2 가는 길 위에 0.4 m 상자 하나 (한쪽에 0.60 m 이상 남음)
같은 맵·상황·블록에서는 모든 방식이 같은 출발 자세, 같은 방향, 같은 상자 자리를 받는다."""
import math, os
import xml.etree.ElementTree as ET
import numpy as np, yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt
import arena
HOME = os.path.expanduser('~'); AW = HOME + '/claude/arena_world'; TB = HOME + '/turtlebot4_ws/src/turtlebot4/turtlebot4_navigation/maps'; UP, DOWN = math.pi / 2, -math.pi / 2
BLOCKS, SCENES, FOV = 4, ('M1', 'M2'), 1.2                   # FOV: 카메라 가로 화각 (rad)
# a, b: 코스의 두 끝.  dock: 시뮬레이션을 켤 때 로봇과 충전독을 두는 곳(코스 밖).  box: 상자 자리 후보 둘.  sdf: 벽을 정확한 모양으로 아는 월드
# cam: 위에서 보는 카메라 (중심 x, y, 높이). 화면 왼쪽이 +y, 위쪽이 +x
MAPS = {
    'mdf_arena': dict(name='새 경기장', yaml=AW + '/maps/mdf_arena/map.yaml', sdf=AW + '/worlds/mdf_arena.sdf', a=(.7, 1., UP), b=(2.3, 7.6, UP), dock=(2.53, 8.53, UP), box=((1.6, 3.0), (2.25, 6.2)), cam=(1.53, 4.4, 7.4)),
    'arena': dict(name='옛 경기장', yaml=HOME + '/rokey_mini_proj/maps/map.yaml', sdf=AW + '/worlds/arena.sdf', a=(-1.3, -3.2, UP), b=(-1.4, 3.6, UP), dock=(-2.8, -1.4, UP), box=((-1.9, -1.7), (-1.75, 0.1)), cam=(-1.4, .2, 7.4)),
    'depot': dict(name='창고', yaml=TB + '/depot.yaml', sdf=None, a=(.5, -6.7, 0.), b=(4.2, 1.3, UP), dock=(-4., -6., 0.), box=((3.6, -.8), (1.75, -6.4)), cam=(2.2, -2.7, 7.8)),
    'maze': dict(name='미로', yaml=TB + '/maze.yaml', sdf=None, a=(2., 1.8, UP), b=(8.3, 9.4, 0.), dock=(-3., 2., UP), box=((2.6, 3.6), (5.5, 6.9)), cam=(5.1, 5.6, 10.5)),
    'warehouse': dict(name='물류창고', yaml=TB + '/warehouse.yaml', sdf=None, a=(1.5, -6., UP), b=(0., 2.5, UP), dock=(-6., 2.5, 0.), box=((2.9, -3.4), (1.4, .9)), cam=(1.6, -1.8, 8.4)),
}
parts = lambda scene: scene.rsplit('_', 1)                       # 'depot_M1' → 맵, 상황
scenes = lambda m: tuple(f'{m}_{s}' for s in SCENES)


def condition(scene, block):
    m, s = parts(scene); M = MAPS[m]; g = np.random.default_rng([2028, list(MAPS).index(m), block]); d = block % 2
    A, B = (M['a'], M['b']) if d == 0 else ((*M['b'][:2], M['b'][2] + math.pi), (*M['a'][:2], M['a'][2] + math.pi))
    start = (A[0] + g.uniform(-.1, .1), A[1] + g.uniform(-.1, .1), A[2] + math.radians(g.uniform(-10, 10))); x, y = M['box'][block // 2 % 2]
    return dict(dir=d, goal=B, person=None, start=start, box=(x + g.uniform(-.08, .08), y + g.uniform(-.08, .08)) if s == 'M2' else None)



def pixel(m, x, y, w, h, z=.2):
    """map의 점이 영상의 어디에 보이는가"""
    cx, cy, cz = MAPS[m]['cam']; f = w / 2 / math.tan(FOV / 2) / (cz - z); return w / 2 - f * (np.asarray(y) - cy), h / 2 - f * (np.asarray(x) - cx)


class Walls:
    """로봇 중심에서 가장 가까운 벽까지의 거리. 경기장 둘은 월드의 상자를 그대로, 나머지는 지도에서 잰다."""

    def __init__(self, m):
        M = MAPS[m]; self.boxes = None; q = yaml.safe_load(open(M['yaml'])); img = np.array(Image.open(os.path.join(os.path.dirname(M['yaml']), q['image'])).convert('L')); self.res, self.o = q['resolution'], q['origin']
        occ = (255 - img) / 255 > q['occupied_thresh']; self.free = (255 - img) / 255 < q['free_thresh']; self.H = img.shape[0]; self.d = distance_transform_edt(~occ) * self.res; self.touch = -self.res      # 지도로 잴 때는 한 칸 넘게 겹쳐야 부딪힌 것으로 본다
        if M['sdf']:
            out = []
            for c in ET.parse(M['sdf']).getroot().iter('collision'):
                s = c.find('geometry/box/size')
                if s is not None: p = list(map(float, c.find('pose').text.split())); w = list(map(float, s.text.split())); out.append((p[0], p[1], w[0] / 2, w[1] / 2, p[5]))
            self.boxes = np.array(out); self.touch = 0.

    def cell(self, xy): return self.H - 1 - int((xy[1] - self.o[1]) // self.res), int((xy[0] - self.o[0]) // self.res)

    def __call__(self, xy):
        if self.boxes is None:
            r, c = self.cell(xy); return float(self.d[r, c]) - self.res / 2 if 0 <= r < self.d.shape[0] and 0 <= c < self.d.shape[1] else 9.
        b = self.boxes; dx, dy = xy[0] - b[:, 0], xy[1] - b[:, 1]; c, s = np.cos(b[:, 4]), np.sin(b[:, 4]); return float(np.hypot(np.maximum(np.abs(c * dx + s * dy) - b[:, 2], 0), np.maximum(np.abs(-s * dx + c * dy) - b[:, 3], 0)).min())


def setup(m):
    """session.py가 쓰는 arena의 값을 이 맵의 것으로 바꾼다."""
    W = Walls(m); arena.SCENES, arena.condition, arena.P2 = scenes(m), condition, MAPS[m]['a']; arena.walls = lambda: np.array([(99., 99., .1, .1)]); box_gap = arena.gap
    arena.gap = lambda xy, rects, circles=(): min(W(xy) - arena.R_ROBOT, box_gap(xy, rects, circles if m == 'mdf_arena' else ()))
    return W


def scene_file(m, folder):
    """arena_world가 읽는 설정 파일"""
    x, y, a = MAPS[m]['dock']; park = [dict(model='turtlebot4_parked', name='robot3_parked', x=1.11, y=8.53, yaw=1.5708)] if m == 'mdf_arena' else []
    path = f'{folder}/scene_{m}.yaml'; open(path, 'w').write(yaml.safe_dump(dict(world=m, objects=park, robots=[dict(name='robot4', type='real', x=x, y=y, yaw=a, camera=dict(width=32, height=32, hz=1))]))); return path

#!/usr/bin/env python3
"""실물 지도에서 잰 위치(적재, 대기, 구역의 정차 위치)를 저장하고 확인한다. 로봇을 움직이지 않는다.

  places.py here 적재            로봇이 지금 서 있는 곳을 '적재'로 저장 (대기도 같음)
  places.py here 구역:위쪽 방     지금 서 있는 곳을 구역의 정차 위치로 저장
  places.py set 적재 1.5 0.2 90  숫자로 저장. x y (m), 방향 (도)
  places.py box "위쪽 방" x1 y1 x2 y2    구역 경계의 마주 보는 두 모서리. 웹에서 받은 구역은 필요 없음
  places.py click                RViz의 2D Goal Pose로 찍어서 저장 (적재, 대기, 저장된 구역 순서). 이름을 적으면 그것만
  places.py ui 주소나 파일         웹(UI)의 구역 목록을 읽어 (http://서버:8000 또는 zone_list json) 구역의 중점과 경계를 저장. 저장된 구역은 모두 이것으로 바뀜
                                 서버 주소면 DB의 최신 맵도 확인해, 바뀌었으면 그 맵을 받아 새로 시작한다 (적재, 대기는 다시 재야 함)
      --mode 밤                  낮/밤 가운데 그 운영 모드의 구역만 저장. 없으면 서버 주소는 지금 모드, 파일은 모두
  places.py show                 저장한 것 보기와 확인
공통: --map 지도.yaml  --file 위치.yaml  --robot robot4
시뮬레이션 지도와 실물 지도는 좌표가 달라 값을 옮겨 쓸 수 없다."""
import argparse
import hashlib
import json
import math
import sys
from pathlib import Path
from urllib.request import urlopen

import cv2
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent)]
from call_data import dummy_db, zones as zones_of  # noqa: E402

MAPS = HERE.parents[5] / 'maps'; FILE, MAP = HERE / '위치.yaml', MAPS / 'arena_slam_20261230.yaml'
NEED, WALL_M = ('적재', '대기'), 0.30           # 꼭 있어야 하는 곳, 로봇 중심과 벽의 최소 거리 (path_clear_m)


# 위치는 지도 하나에만 맞으므로, 지도 그림이 바뀌면 저장한 위치를 쓰지 않는다
def digest(m):
    """지도 그림이 바뀌었는지 보는 값"""
    y = yaml.safe_load(Path(m).read_text()); return hashlib.sha256((Path(m).parent / y['image']).read_bytes()).hexdigest()[:16]


def load(f): return yaml.safe_load(Path(f).read_text()) if Path(f).exists() else {}


def _open(f, m):
    d = load(f) or dict(map=str(Path(m).resolve()), map_id=digest(m), places={}, zones={})
    if d['map'] != str(Path(m).resolve()) or d['map_id'] != digest(m): raise SystemExit(f"{f}은(는) 다른 지도({d['map']})에서 잰 것이거나 그 뒤 지도가 바뀌었음. 지도가 바뀌면 모두 다시 재야 하므로 --file로 새 파일을 쓸 것")
    return d


def _write(f, d): Path(f).write_text(yaml.safe_dump(d, allow_unicode=True, sort_keys=False))


def save_place(f, m, name, q):
    if name not in NEED: raise SystemExit(f'이름은 {", ".join(NEED)} 또는 구역:<이름>')
    d = _open(f, m); d['places'][name] = [round(float(v), 3) for v in q]; _write(f, d)


def save_zone(f, m, name, stop=None, box=None):
    d = _open(f, m); z = d['zones'].setdefault(name, {})
    if stop is not None: z['stop'] = [round(float(v), 3) for v in stop]
    if box is not None: z['box'] = box
    _write(f, d)


def get(url): return urlopen(url, timeout=5).read()


def newest(server):
    """DB에 저장된 가장 최신 맵의 정보 (id, name, resolution, origin_x ...)"""
    return json.loads(get(server.rstrip('/') + '/api/maps/latest'))


def same_map(m, server, new):
    """지도 파일 m이 DB의 최신 맵과 같은지. 그림, 해상도, 원점을 모두 본다. (같은지, 받은 그림)"""
    img = get(f"{server.rstrip('/')}/api/maps/{new['id']}/file"); y = yaml.safe_load(Path(m).read_text()) if Path(m).exists() else None
    near = y and max(abs(a - b) for a, b in zip([y['resolution'], *y['origin']], [new[k] for k in ('resolution', 'origin_x', 'origin_y', 'origin_yaw')])) < 1e-6
    return bool(near and (Path(m).parent / y['image']).read_bytes() == img), img


def use_newest(f, m, server, folder=MAPS):
    """최신 맵을 쓰게 한다. 지금 지도와 같으면 그대로, 다르면 받아서 저장하고 위치를 새로 시작한다. (쓸 지도, 최신 맵, 바뀌었는지)"""
    new = newest(server); d = load(f); now = d.get('map', m); same, img = same_map(now, server, new)
    if same: return now, new, False
    if cv2.imdecode(np.frombuffer(img, np.uint8), cv2.IMREAD_UNCHANGED) is None: raise SystemExit('받은 맵 그림을 읽을 수 없음. 아무것도 바꾸지 않음')
    # 서버는 벽과 빈 곳을 나누는 값을 주지 않아 지금까지 쓴 값을 쓴다
    out = Path(folder) / f"db_{new['id']}.yaml"; out.with_suffix('.pgm').write_bytes(img); out.write_text(f"image: {out.stem}.pgm\nmode: trinary\nresolution: {new['resolution']}\norigin: [{new['origin_x']}, {new['origin_y']}, {new['origin_yaw']}]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    if Path(f).exists(): Path(f).replace(Path(f).with_name(f"{Path(f).stem}_옛맵_{d.get('map_id', '')}.yaml"))         # 옛 맵에서 잰 위치는 지우지 않고 남겨 둔다
    return str(out.resolve()), new, True


def on_newest(d):
    """위치를 잰 지도가 아직 DB의 최신 맵인지. (문제, 알림)"""
    if not d.get('server'): return [], []
    try: same, _ = same_map(d['map'], d['server'], newest(d['server']))
    except (OSError, ValueError, KeyError): return [], [f"서버({d['server']})에 닿지 않아 최신 맵인지 확인하지 못함"]
    return ([] if same else [f"DB에 더 새로운 맵이 있음. places.py ui {d['server']} 로 받고 위치를 다시 잴 것"]), []


# MongoDB의 id 앞 8자리는 만든 시각이다. 맵보다 먼저 만든 구역은 옛 맵의 좌표라 쓸 수 없다
def made(i): return int(str(i)[:8], 16)


def box_of(v): x1, y1, x2, y2 = map(float, v); return [min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2)]


def zone_box(z):
    """구역의 경계. 직접 넣은 것이 먼저이고, 없으면 웹의 두 모서리를 쓴다. 웹의 구역은 조금 기울어 있어(지금 2.2도) 5도까지만 받는다. 없으면 None"""
    a = z.get('area') or {}
    if z.get('box') or not a: return z.get('box')
    tilt = math.degrees(a['yaw']) % 90; return box_of([a[k] for k in ('x1', 'y1', 'x2', 'y2')]) if min(tilt, 90 - tilt) <= 5 else None


def wall_distance(m):
    """지도 좌표 → 벽(또는 모르는 칸)까지의 거리 m. 지도 밖이면 None"""
    y = yaml.safe_load(Path(m).read_text()); im = cv2.imread(str(Path(m).parent / y['image']), cv2.IMREAD_UNCHANGED); r, (ox, oy) = y['resolution'], y['origin'][:2]
    p = im / 255. if y.get('negate') else 1 - im / 255.; far = cv2.distanceTransform((p < y['free_thresh']).astype(np.uint8), cv2.DIST_L2, 5) * r

    def at(x, y_):
        c, k = int((x - ox) / r), im.shape[0] - 1 - int((y_ - oy) / r); return float(far[k, c]) if x >= ox and y_ >= oy and 0 <= c < im.shape[1] and 0 <= k < im.shape[0] else None
    return at


def check(d, webcam=False):
    """문제를 글로 돌려준다. 비어 있으면 쓸 수 있다."""
    if not d: return ['저장한 위치가 없음. places.py here 로 먼저 잴 것']
    if not Path(d['map']).exists(): return [f"지도가 없음: {d['map']}"]
    if digest(d['map']) != d['map_id']: return ['위치를 잰 뒤 지도가 바뀌었음. 모두 다시 잴 것']
    bad = [f'{n} 위치가 없음' for n in NEED if n not in d['places']] + ([] if d['zones'] else ['구역이 하나도 없음']) + [f'구역 {n}의 정차 위치가 없음' for n, z in d['zones'].items() if 'stop' not in z]
    at = wall_distance(d['map'])
    for n, q in [*d['places'].items(), *((f'구역 {n}', z['stop']) for n, z in d['zones'].items() if 'stop' in z)]:
        w = at(*q[:2])
        if w is None: bad.append(f'{n}: 지도 밖')
        elif w < WALL_M: bad.append(f'{n}: 벽과 {w:.2f} m. {WALL_M} m 이상이어야 함')
    if webcam:
        box = {n: zone_box(z) for n, z in d['zones'].items()}; bad += [f'구역 {n}의 경계가 없거나 5도 넘게 기울었음 (places.py box)' for n, b in box.items() if not b]; box = {n: b for n, b in box.items() if b}
        bad += [f'구역 {n}의 정차 위치가 경계 밖' for n, b in box.items() if 'stop' in d['zones'][n] and not (b[0] <= d['zones'][n]['stop'][0] <= b[2] and b[1] <= d['zones'][n]['stop'][1] <= b[3])]
        bad += [f'구역 {n}와(과) {k}이(가) 겹침. 사람이 어느 구역에 있는지 정할 수 없음 (places.py ui --mode)' for i, n in enumerate(box) for k in list(box)[i + 1:] if min(box[n][2], box[k][2]) - max(box[n][0], box[k][0]) > .3 and min(box[n][3], box[k][3]) - max(box[n][1], box[k][1]) > .3]
    return bad


def rad(q): return q[0], q[1], math.radians(q[2])


# [플로우차트 3쪽] "구역 자료". 더미 DB의 구역과 적재 위치를 실물에서 잰 값으로 바꾼다
def real_db(d, webcam=False):
    """더미 DB에 잰 위치를 넣는다. (db, 구역 목록). 웹캠을 쓰지 않으면 웹의 경계는 쓰지 않는다. 낮과 밤의 구역이 서로 겹칠 수 있기 때문이다."""
    db = dummy_db(2); base = {k: v for k, v in db['zone_list'][0].items() if k in ('session_id', 'mode')}; db['zone_list'] = []
    for i, (n, z) in enumerate(d['zones'].items()):
        b, s = (zone_box(z) if webcam else z.get('box')) or [1000 + 10 * i, 0, 1001 + 10 * i, 1], rad(z['stop'])          # 화면에서 구역을 고를 때는 경계를 쓰지 않으므로 겹치지 않게만 한다
        db['zone_list'].append(dict(_id=z.get('id') or f'{2:08x}{i:016x}', **base, name=n, stop_x=s[0], stop_y=s[1], stop_yaw=s[2], x_min=b[0], y_min=b[1], x_max=b[2], y_max=b[3]))
    x, y, a = rad(d['places']['적재'])
    for m in db['material_list']: m.update(pickup_x=x, pickup_y=y, pickup_yaw=a)
    return db, zones_of(db)


def clicked(f, m, name, q):
    """찍은 자리를 저장한다. 로봇이 설 수 없는 자리면 저장하지 않고 까닭을 돌려준다."""
    w = wall_distance(m)(*q[:2])
    if w is None: return '지도 밖'
    if w < WALL_M: return f'벽과 {w:.2f} m. {WALL_M} m 이상이어야 함'
    save_zone(f, m, name[3:], q) if name.startswith('구역:') else save_place(f, m, name, q); return ''


# [플로우차트 3쪽] "구역 자료"의 다른 점: 웹의 실제 자료는 x_min~y_max가 아니라 x1, y1, x2, y2와 area_yaw로 온다
def from_ui(text):
    """웹에서 받은 구역(x1 y1 x2 y2 stop_yaw ...) → [{name, stop: 중점과 방향(도), off: UI의 정차 위치와의 차이, area}]. 마주 보는 두 모서리의 가운데라 구역이 기울어 있어도 중점은 같다."""
    out = json.loads(text) if text.lstrip()[:1] in ('[', '{') and 'ObjectId' not in text else []
    if isinstance(out, dict): out = [out]
    for line in [] if out else text.splitlines():
        k, _, v = line.partition(':'); k, v = k.strip(), v.strip().strip('"\'“”‘’,')
        if k == '_id' or not out and k: out.append({})
        if k: out[-1][k] = v
    r = []
    for d in out:
        x1, y1, x2, y2 = (float(d[k]) for k in ('x1', 'y1', 'x2', 'y2')); x, y = (x1 + x2) / 2, (y1 + y2) / 2; n = d['name'].strip()
        name = next((p for p in NEED if n in (p, f'{p} 구역')), f'구역:{n}'); off = math.dist((x, y), (float(d['stop_x']), float(d['stop_y']))) if 'stop_x' in d else None
        r.append(dict(name=name, stop=(x, y, math.degrees(float(d.get('stop_yaw', 0)))), off=off, area=dict(x1=x1, y1=y1, x2=x2, y2=y2, yaw=float(d.get('area_yaw', 0))), title=n, mode=d.get('mode'), id=d['_id']['$oid'] if isinstance(d.get('_id'), dict) else d.get('id')))
    return r


# 웹의 경계는 area에 적고, --webcam에서 zone_box()가 읽어 쓴다
def apply_ui(f, m, zs, server=None):
    """웹의 구역 목록으로 구역을 모두 바꾼다. 적재 구역은 적재 위치이면서 작업자가 있을 수 있는 구역이다. 대기처럼 목록에 없는 위치는 그대로 둔다."""
    d = _open(f, m); at = wall_distance(m)
    if server: d['server'] = server
    old = list(d['zones']); d['zones'] = {}
    for z in sorted(zs, key=lambda z: (old.index(z['title']) if z['title'] in old else len(old), z['name'] in NEED)):       # 터미널에 치는 번호가 바뀌지 않게 있던 구역이 먼저, 새 구역은 뒤에. 새 것끼리는 적재 구역이 뒤
        w = at(*z['stop'][:2])
        if w is None or w < WALL_M: raise SystemExit(f"{z['title']}: 중점이 {'지도 밖' if w is None else f'벽과 {w:.2f} m'}. 아무것도 저장하지 않음")
        q = [round(float(v), 3) for v in z['stop']]; d['zones'][z['title']] = dict(stop=q, id=z['id'], area=z['area'])
        if z['name'] in NEED: d['places'][z['name']] = list(q)
    _write(f, d)


def click(f, m, names, robot):
    """RViz의 2D Goal Pose(토픽 drive_goal)를 받아 저장한다. 로봇에는 아무것도 보내지 않는다."""
    import time

    import rclpy
    from geometry_msgs.msg import PoseStamped
    rclpy.init(); n = rclpy.create_node('places_click', namespace=robot); got = []; n.create_subscription(PoseStamped, 'drive_goal', got.append, 10); end = time.time() + 3
    while time.time() < end: rclpy.spin_once(n, timeout_sec=.1)
    others = sorted({i.node_name for i in n.get_subscriptions_info_by_topic(f'/{robot}/drive_goal')} - {'places_click'})
    if others: raise SystemExit(f'찍으면 로봇이 움직일 수 있는 프로그램이 켜져 있음: {others}. drive.py를 끄고 다시')
    for name in names:
        while True:
            print(f"\n[{name}] RViz에서 2D Goal Pose를 누르고, 자리를 누른 채 로봇이 볼 방향으로 끄세요", flush=True); got.clear()
            while not got: rclpy.spin_once(n, timeout_sec=.2)
            p, o = got[0].pose.position, got[0].pose.orientation; q = p.x, p.y, math.degrees(2 * math.atan2(o.z, o.w)); q = q[0], q[1], (q[2] + 180) % 360 - 180
            why = '지도(map) 좌표가 아님' if got[0].header.frame_id.strip('/') != 'map' else clicked(f, m, name, q); print(f'   {q[0]:.2f}, {q[1]:.2f}, {q[2]:.0f}도 → ' + (f'저장 안 함: {why}. 다시 찍으세요' if why else '저장함'), flush=True)
            if not why: break
    rclpy.shutdown()


def here(robot):
    """로봇이 지금 있는 곳 (지도 좌표)"""
    import time

    import rclpy
    from tf2_ros import Buffer, TransformListener
    rclpy.init(); n = rclpy.create_node('places', namespace=robot, cli_args=['--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static']); b = Buffer(); TransformListener(b, n); end = time.time() + 10
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=.1)
        if b.can_transform('map', 'base_link', rclpy.time.Time()):
            t = b.lookup_transform('map', 'base_link', rclpy.time.Time()).transform; q = t.rotation; return t.translation.x, t.translation.y, math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
    raise SystemExit('로봇 위치를 모름. Nav2가 켜졌는지, RViz에서 처음 위치를 넣었는지 확인')


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); a.add_argument('what', choices=('here', 'set', 'box', 'click', 'ui', 'show')); a.add_argument('name', nargs='?'); a.add_argument('num', nargs='*')
    a.add_argument('--map', default=str(MAP)); a.add_argument('--file', default=str(FILE)); a.add_argument('--robot', default='robot4'); a.add_argument('--mode'); a = a.parse_args()
    if a.what == 'click': click(a.file, a.map, [a.name, *a.num] if a.name else [*NEED, *(f'구역:{z}' for z in load(a.file).get('zones', {}))], a.robot)
    elif a.what == 'ui':
        web = a.name.rstrip('/') if a.name.startswith('http') else None; zs = from_ui(get(web + '/api/zones').decode() if web else Path(a.name).read_text())
        if web:
            a.map, new, changed = use_newest(a.file, a.map, web); a.mode = a.mode or json.loads(get(web + '/api/mode'))['mode']; print(f"DB의 최신 맵: {new['name']} ({new['created_at'][:16]}), 운영 모드: {a.mode}. " + ('★ 맵이 바뀌어 새로 받음. 옛 위치는 따로 남김' if changed else '지금 쓰는 지도와 같음')); print('Nav2도 이 지도로 켤 것: map:=' + a.map)
            for z in [z for z in zs if made(z['id']) < made(new['id'])]: zs.remove(z); print(f"{z['title']}: 최신 맵보다 먼저 만든 구역이라 뺌. 웹에서 다시 그릴 것")
        zs = [z for z in zs if a.mode in (None, z['mode'])]
        if not zs: raise SystemExit('저장할 구역이 없음')
        apply_ui(a.file, a.map, zs, web)
        for z in zs: print(f"{z['title']}: 중점 {z['stop'][0]:.3f}, {z['stop'][1]:.3f}, {z['stop'][2]:.1f}도 → 저장함" + (f"  (알림: UI의 정차 위치와 {z['off']:.2f} m 다름)" if (z['off'] or 0) > .05 else ''))
    elif a.what != 'show':
        if not a.name or len(a.num) != dict(here=0, set=3, box=4)[a.what]: raise SystemExit(__doc__)
        if a.what == 'box': save_zone(a.file, a.map, a.name, box=box_of(a.num))
        else:
            q = here(a.robot) if a.what == 'here' else [float(v) for v in a.num]
            save_zone(a.file, a.map, a.name[3:], q) if a.name.startswith('구역:') else save_place(a.file, a.map, a.name, q)
    d = load(a.file); print(yaml.safe_dump(d, allow_unicode=True, sort_keys=False) if d else ''); bad = check(d); print('\n'.join('문제: ' + b for b in bad) or '쓸 수 있음')


if __name__ == '__main__': main()

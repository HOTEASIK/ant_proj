"""실물 비교 시험의 기록에서 시간, 헛돈 각도, 거리, 지연을 뽑아 짝끼리 견준다. 기록은 읽기만 한다.

  compare_runs.py <기록>...                                          기록마다 표
  compare_runs.py --test shim  --before <기록>... --after <기록>...   짝 비교와 판정 (n번째끼리 짝)
      test: shim, shift, speed, inflation, depth_time = 값 하나만 다름 / mode = LiDAR와 카메라 모드 비교 / final = 고른 값을 모두 합친 것과 처음 설정 비교

LiDAR 모드와 카메라 모드(obstacles:=depth) 기록을 함께 넣으면 모드별로 따로 판정하고, 결론이 같은지 알려 준다.

달린 순서가 섞여 있어도, 앞뒤 목록의 n번째가 같은 짝이면 된다. 접촉은 기록에 없으므로 사람이 적는다.
판정 기준은 실물_비교시험.md에 있다.
"""
import argparse
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'latency'))
from latency_core import Msg, match, summary                          # noqa: E402

# 흐름: read(기록 읽기) → measure(목표마다 재기) → wrong_setup(견줘도 되는가) → judge(판정)
BODY, NEW = 0.189, 0.25         # 로봇 반지름, 지도 벽에서 이보다 떨어진 LiDAR 점은 지도에 없는 물체로 본다 (m)
NAMES = {'lidar': 'LiDAR 모드', 'depth': '카메라 모드 (obstacles:=depth)'}
SUCCESS = 4                     # action_msgs GoalStatus.STATUS_SUCCEEDED


# 각도를 -180~180도로 맞춘다
def wrap(a):
    return math.remainder(a, 2 * math.pi)


# 쿼터니언 → 방향(라디안)
def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def join(a, b):
    """좌표 a 안의 좌표 b"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])


def lost_turn(yaws, need):
    """돈 각도의 합에서 꼭 돌아야 하는 각도를 뺀 것 (도)"""
    return max(0.0, math.degrees(np.abs(np.diff(np.unwrap(yaws))).sum() - need))


def drive_stats(track, goal):
    """track: [시각, x, y, 방향] (0.1초 간격). 첫 목표 하나를 달린 구간"""
    # step: 0.1초마다 움직인 거리, away: 출발점에서, left: 목표에서 떨어진 거리
    t, p, y = track[:, 0], track[:, 1:3], np.unwrap(track[:, 3])
    step = np.hypot(*np.diff(p, axis=0).T)
    away = np.hypot(*(p - p[0]).T)
    left = np.hypot(*(p - goal[:2]).T)
    near = np.nonzero(away <= 0.5)[0]                   # 나갔다가 되돌아오는 일이 있어, 마지막으로 벗어난 때를 본다
    k = min(near[-1] + 1, len(t) - 1)
    # 출발한 쪽의 방향. 여기까지 꼭 돌아야 하는 각도를 뺀 나머지가 헛돈 것이다
    way = math.atan2(*(p[k] - p[0])[::-1])
    # 0.5초 평균 속도. 순간의 흔들림을 멈칫으로 세지 않는다
    speed = np.convolve(step / np.maximum(np.diff(t), 1e-3), np.ones(5) / 5, 'same')
    # 출발점과 도착점 0.5 m 안은 원래 느리므로 멈칫에서 뺀다
    middle = (away[1:] > 0.5) & (left[1:] > 0.5)
    return dict(time=t[-1] - t[0], length=step.sum(), depart=t[k] - t[0] if away[-1] > 0.5 else math.nan,
                depart_turn=lost_turn(y[:k + 1], abs(wrap(way - y[0]))), slow=float(np.diff(t)[middle & (speed < 0.10)].sum()),
                goal_cm=100 * left[-1], goal_deg=abs(math.degrees(wrap(y[-1] - goal[2]))))


# rosbag 하나를 읽어 재기에 필요한 것만 꺼낸다
def read(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    path = os.path.abspath(os.path.expanduser(path))
    info = rosbag2_py.Info().read_metadata(path, '')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=info.storage_identifier), rosbag2_py.ConverterOptions('', ''))
    kinds = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name.split('/')[-1] in ('scan', 'tf', 'tf_static', 'map', 'plan', 'cmd_vel_smoothed', 'cmd_vel_checked') or t.name.endswith('navigate_to_pose/_action/status')}
    # /clock이 있으면 시뮬레이션 기록이다. 실물과 섞어 견주면 안 된다
    sim = any(t.topic_metadata.name == '/clock' and t.message_count for t in info.topics_with_message_count)
    d = dict(map_odom=[], odom_base=[], fixed={}, scan=[], plan=[], status=[], map=None, cmd_vel_smoothed=[], cmd_vel_checked=[], sim=sim, name=os.path.basename(path), notes={})
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(kinds)))
    while reader.has_next():
        topic, data, at = reader.read_next()
        m, short, at = deserialize_message(data, kinds[topic]), topic.split('/')[-1], at * 1e-9
        if short in ('tf', 'tf_static'):
            for x in m.transforms:
                pair, v = (x.header.frame_id.split('/')[-1], x.child_frame_id.split('/')[-1]), x.transform        # 시뮬레이션은 robot4/odom처럼 앞에 이름이 붙는다
                row = [x.header.stamp.sec + x.header.stamp.nanosec * 1e-9, v.translation.x, v.translation.y, yaw(v.rotation)]
                if pair == ('map', 'odom'):
                    d['map_odom'].append([at] + row[1:])            # 도착한 뒤에야 쓸 수 있다
                elif pair == ('odom', 'base_link'):
                    d['odom_base'].append([at] + row)
                elif short == 'tf_static':
                    d['fixed'][pair[1]] = (pair[0], np.array(row[1:]))
        elif short == 'scan':
            d['scan'].append((at, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m))
        elif short == 'plan' and m.poses:
            last = m.poses[-1].pose
            d['plan'].append((at, (last.position.x, last.position.y, yaw(last.orientation))))
        elif short == 'map':
            d['map'] = m
        elif short == 'status':
            d['status'].append((at, [(bytes(s.goal_info.goal_id.uuid), s.status) for s in m.status_list]))
        elif short in ('cmd_vel_smoothed', 'cmd_vel_checked'):
            d[short].append(Msg(at, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9))
    # drive.py가 기록 옆에 남긴 설정과 목표
    if os.path.exists(path + '.yaml'):
        with open(path + '.yaml', encoding='utf8') as page:
            d['notes'] = yaml.safe_load(page) or {}
    return d


def goals(status):
    """목표마다 (시작, 끝, 마지막 상태). 1·2 = 받음·달리는 중, 4·5·6 = 도착·취소·실패"""
    seen = {}
    for at, rows in status:
        for key, now in rows:
            one = seen.setdefault(key, [None, None, None])
            if now in (1, 2) and one[0] is None:
                one[0] = at
            if now in (4, 5, 6) and one[1] is None:
                one[1:] = [at, now]
    return [tuple(v) for v in seen.values() if v[0] is not None and v[1] is not None]


def near_object(d, lidar, base_at, a, e):
    """LiDAR로 본, 지도에 없는 물체와 로봇 가장자리의 최소 거리 (m). 사람 다리도 센다. 물체가 없으면 nan"""
    if d['map'] is None:
        return math.nan
    from scipy.ndimage import distance_transform_edt
    info = d['map'].info
    # 지도의 모든 칸에서 가장 가까운 벽까지의 거리. 65 이상인 칸이 벽이다
    wall = distance_transform_edt(np.array(d['map'].data, dtype=np.int8).reshape(info.height, info.width) < 65) * info.resolution
    best = []
    for at, _, m in d['scan']:
        if not a <= at <= e:
            continue
        r = np.array(m.ranges)
        angle = m.angle_min + np.arange(len(r)) * m.angle_increment
        # 0.2 m 안은 로봇 자신, 2 m 밖은 부딪힐 일이 없어 뺀다
        ok = np.isfinite(r) & (r > max(m.range_min, 0.2)) & (r < 2.0)
        r, angle = r[ok], angle[ok] + lidar[2]
        x, y = lidar[0] + r * np.cos(angle), lidar[1] + r * np.sin(angle)
        # LiDAR 점을 그때의 로봇 위치로 지도 위에 옮긴다
        b = base_at(at)
        c, s = math.cos(b[2]), math.sin(b[2])
        col = ((b[0] + c * x - s * y - info.origin.position.x) / info.resolution).astype(int)
        row = ((b[1] + s * x + c * y - info.origin.position.y) / info.resolution).astype(int)
        inside = (col >= 0) & (row >= 0) & (col < info.width) & (row < info.height)
        new = np.zeros(len(r), bool)
        new[inside] = wall[row[inside], col[inside]] > NEW
        if new.sum() >= 5:                                  # 점 몇 개는 헛점일 수 있다
            # 가장 가까운 다섯째 점을 쓴다. 헛점 몇 개에 값이 흔들리지 않는다
            best.append(np.sort(np.hypot(x, y)[new])[4] - BODY)
    return min(best) if best else math.nan


def measure(d):
    """기록 하나 → 목표마다 한 줄"""
    mo, ob = np.array(d['map_odom']), np.array(d['odom_base'])
    if not len(mo) or not len(ob):
        raise ValueError(f"{d['name']}: 위치(tf)가 없음")
    # -180도와 180도 사이에서 튀지 않게 이어 붙인 방향
    turn = np.unwrap(ob[:, 4])

    def base_at(at):
        """그때 로봇이 알고 있던 지도 위 위치"""
        k = max(np.searchsorted(mo[:, 0], at) - 1, 0)
        return join(mo[k, 1:], [np.interp(at, ob[:, 0], ob[:, 2]), np.interp(at, ob[:, 0], ob[:, 3]), np.interp(at, ob[:, 0], turn)])
    # 고정 좌표를 거슬러 올라가 로봇 중심에서 본 LiDAR의 자리를 구한다
    lidar, frame = np.zeros(3), 'rplidar_link'
    while frame in d['fixed'] and frame != 'base_link':
        frame, move = d['fixed'][frame]
        lidar = join(move, lidar)
    # 충돌 방지가 명령을 붙들고 있던 시간 (ms)
    delay = summary([ms for _, ms in match(d['cmd_vel_smoothed'], d['cmd_vel_checked'])])
    rows = []
    for a, e, status in goals(d['status']):
        plans = [goal for at, goal in d['plan'] if a - 1 <= at <= e]
        if not plans or e - a < 1:
            # 경로가 없거나 1초도 안 된 목표는 달린 것으로 치지 않는다
            continue
        track = np.array([[t, *base_at(t)] for t in np.arange(a, e, 0.1)])
        rows.append(dict(name=d['name'], ok=status == SUCCESS, **drive_stats(track, plans[-1]), object=near_object(d, lidar, base_at, a, e), delay=delay['p50'] if delay else math.nan))
    return rows


COLUMNS = [('time', '시간 s', '.1f'), ('depart', '출발점 0.5 m를 벗어나기까지 s', '.1f'), ('depart_turn', '출발 때 헛돈 각도', '.0f'), ('slow', '느린 시간 s', '.1f'),
           ('goal_cm', '도착 오차 cm', '.0f'), ('goal_deg', '도착 방향 오차', '.0f'), ('object', '물체까지 최소 m', '.2f'), ('delay', '충돌 방지 지연 ms', '.0f')]


def table(rows):
    out = ['| 기록 | 도착 | ' + ' | '.join(c[1] for c in COLUMNS) + ' |', '|---' * (len(COLUMNS) + 2) + '|']
    return '\n'.join(out + [f"| {r['name']} | {'O' if r['ok'] else 'X'} | " + ' | '.join('–' if math.isnan(r[k]) else format(r[k], f) for k, _, f in COLUMNS) + ' |' for r in rows])


# 시험마다 정해 둔 기준으로 판정한다. 기준은 결과를 보기 전에 정했다
def judge(test, before, after):
    """[(기준, True/False/None)]. None은 기록만으로 알 수 없는 것"""
    gap = lambda key: np.array([b[key] - a[key] for a, b in zip(before, after)])      # 뒤 - 앞
    known = lambda g: None if np.isnan(g).any() else g
    yes = lambda g, rule: None if known(g) is None else bool(rule(g))
    rules = [('접촉 0회', None), ('모두 도착', all(r['ok'] for r in after))]
    if test == 'mode':
        rules += [('카메라 모드에서 낮은 상자를 3번 모두 피하거나 그 앞에서 멈춤 (시험 0)', None)]
    if test == 'shim':
        rules += [('출발점 0.5 m를 벗어나는 시간이 모든 짝에서 줄고, 중앙값 3초 이상 줄어듦', yes(gap('depart'), lambda g: (g < 0).all() and np.median(g) <= -3)),
                  ('전체 시간이 중앙값으로 늘지 않음', yes(gap('time'), lambda g: np.median(g) <= 0))]
    elif test == 'shift':
        rules += [('충돌 방지 지연이 모든 짝에서 30 ms 이상 줄어듦', yes(gap('delay'), lambda g: (g <= -30).all())),
                  ('상자까지 최소 거리가 모든 짝에서 2 cm 넘게 짧아지지 않음 (줄자로 확정)', yes(gap('object'), lambda g: (g >= -0.02).all()))]
    elif test in ('speed', 'final', 'inflation', 'depth_time'):
        rules += [('전체 시간이 모든 짝에서 줄어듦', yes(gap('time'), lambda g: (g < 0).all())),
                  ('상자까지 최소 거리가 모든 짝에서 5 cm 넘게 짧아지지 않음 (줄자로 확정)', yes(gap('object'), lambda g: (g >= -0.05).all())),
                  ('도착 오차가 모두 25 cm 이하', all(r['goal_cm'] <= 25 for r in after))]
    return rules


def setup(d):
    """견줄 때 같아야 하는 것과 달라야 하는 것"""
    s = d['notes'].get('settings') or {}
    sources = s.get('collision_monitor.observation_sources')
    return dict(mode=None if sources is None else 'depth' if 'cloud' in sources else 'lidar', shim=s.get('controller_server.FollowPath.plugin'), shift=s.get('collision_monitor.base_shift_correction'), speed=d['notes'].get('speed_percent'),
                inflation=s.get('local_costmap/local_costmap.inflation_layer.inflation_radius'), depth_time=s.get('collision_monitor.DepthApproach.time_before_collision'),
                profile=d['notes'].get('profile'), amcl=(s.get('amcl.update_min_d'), s.get('amcl.update_min_a')), goal=d['notes'].get('goal'), sim=d['sim'])


def wrong_setup(test, before, after):
    """시험하는 값만 다르고 나머지는 같은지 본다. 문제를 글로 돌려준다."""
    bad, every = [], before + after
    for key in every[0]:
        if test == 'mode' and key == 'depth_time':          # LiDAR 모드에는 없는 값
            continue
        if test == 'final' and key in ('shim', 'shift', 'speed', 'inflation', 'depth_time'):
            continue
        values = [s[key] for s in every]
        # 시험하는 값은 앞끼리, 뒤끼리 같고 앞뒤가 달라야 한다. 나머지 값은 모두 같아야 한다
        if key == test:
            a, b = {repr(s[key]) for s in before}, {repr(s[key]) for s in after}
            if len(a) != 1 or len(b) != 1 or a == b or None in values:
                bad.append(f'{key}: 앞뒤가 서로 다른 한 값이어야 함 ({sorted(a)} → {sorted(b)})')
        elif len({repr(v) for v in values}) > 1:
            bad.append(f'{key}: 모두 같아야 함 ({sorted({repr(v) for v in values})})')
    return bad


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bags', nargs='*')
    parser.add_argument('--test', choices=('shim', 'shift', 'speed', 'inflation', 'depth_time', 'mode', 'final'))
    parser.add_argument('--before', nargs='+', default=[])
    parser.add_argument('--after', nargs='+', default=[])
    args = parser.parse_args(argv)
    # 기록만 넣으면 표만 보인다
    if args.bags:
        print(table([row for path in args.bags for row in measure(read(path))]))
        return 0
    if not (args.test and args.before and len(args.before) == len(args.after)):
        parser.error('기록을 넣거나, --test와 같은 개수의 --before, --after를 넣는다')
    # 앞과 뒤를 읽어 잰다
    sides, setups = [], []
    for paths in (args.before, args.after):
        bags = [read(p) for p in paths]
        setups.append([setup(d) for d in bags])
        first = [measure(d)[:1] for d in bags]                       # 비교 시험은 기록 하나에 목표 하나
        if not all(first):
            sys.exit('끝난 목표가 없는 기록이 있음: ' + ', '.join(d['name'] for d, f in zip(bags, first) if not f))
        sides.append([f[0] for f in first])
    # LiDAR 모드와 카메라 모드는 따로 판정한다
    modes = [None] if args.test == 'mode' else sorted({x['mode'] for side in setups for x in side}, key=lambda m: m != 'lidar')
    results, wrong = {}, False
    for mode in modes:
        pick = [i for i, (a, b) in enumerate(zip(*setups)) if mode is None or mode in (a['mode'], b['mode'])]
        part = [[side[i] for i in pick] for side in (*sides, *setups)]
        print(f"\n# {NAMES.get(mode, 'LiDAR 모드(앞)와 카메라 모드(뒤)' if args.test == 'mode' else '장애물 모드를 모름')}\n## 앞\n{table(part[0])}\n\n## 뒤\n{table(part[1])}")
        # 설정이 맞지 않으면 판정하지 않는다. 다른 까닭으로 생긴 차이를 효과로 오해하기 때문이다
        bad = wrong_setup(args.test, *part[2:])
        if bad:
            print('\n★ 견줄 수 없음. 설정이 맞지 않음\n- ' + '\n- '.join(bad))
            wrong = True
            continue
        rules = judge(args.test, *part[:2])
        print('\n## 판정 (짝 %d개%s)' % (len(pick), '' if len(pick) >= 3 else ', 3쌍보다 적어 참고만'))
        for text, ok in rules:
            print(f"- {'통과' if ok else '사람이 확인' if ok is None else '불합격'}: {text}")
        print('- 뒤 - 앞 중앙값: ' + ', '.join(f'{title} {np.median(gap):+{form}}' for key, title, form in COLUMNS
                                          if not np.isnan(gap := np.array([b[key] - a[key] for a, b in zip(*part[:2])])).any()))
        results[mode] = all(ok is not False for _, ok in rules)
        print('→ ' + ('남은 항목을 사람이 확인하면 바꿔도 된다' if results[mode] else '바꾸지 않는다'))
    if wrong:
        return 2
    if len(results) > 1:
        print('\n# 두 모드의 결론: ' + ('같음' if len(set(results.values())) == 1 else '★ 다름. 실제로 쓸 모드의 결과를 따르고, 모드를 바꾸면 값도 함께 바꾼다'))
    return 0


if __name__ == '__main__':
    sys.exit(main())

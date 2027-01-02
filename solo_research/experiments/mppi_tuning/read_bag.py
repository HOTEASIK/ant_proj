"""rosbag 하나 또는 여럿을 읽어, 표만으로는 모르는 것을 잰다.

  /usr/bin/python3 read_bag.py result/bags/base_G4_4900 [더 ...]        표로 보기
  /usr/bin/python3 read_bag.py --plot 그림.png result/bags/base_G4_4900 result/bags/f_ad_G4_4900   그림으로 견주기
(먼저 source /opt/ros/jazzy/setup.bash)
"""
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

NS = '/robot4/'
MOVING = 0.02   # m/s. 이보다 느리면 멈춘 것으로 본다


def read(folder, topics):
    """토픽마다 [(시뮬레이션 시각 s, 메시지)]"""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=folder, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    names = {NS + t for t in topics} & set(types)
    reader.set_filter(rosbag2_py.StorageFilter(topics=[*names, '/clock']))
    # 메시지 시각 대신 그때까지의 마지막 /clock을 쓴다. 시뮬레이션이 느려져도 시간이 맞는다
    out, clock = {t: [] for t in topics}, None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        message = deserialize_message(data, types[topic])
        if topic == '/clock':
            clock = message.clock.sec + message.clock.nanosec / 1e9
        elif clock is not None:
            out[topic[len(NS):]].append((clock, message))
    return out


# 속도 메시지들 → [시각, 앞으로, 회전] 표
def twist(rows):
    return np.array([(t, m.twist.linear.x, m.twist.angular.z) for t, m in rows]).reshape(-1, 3)


def to_line(point, line):
    """점에서 꺾은선까지의 거리"""
    a, b = line[:-1], line[1:]
    d = b - a
    # 선분마다 가장 가까운 자리(0~1)를 구해, 그중 최소 거리를 낸다
    k = np.clip(((point - a) * d).sum(1) / np.maximum((d ** 2).sum(1), 1e-12), 0, 1)
    return float(np.hypot(*(a + k[:, None] * d - point).T).min())


# 기록 하나에서 잰 값들. analyze_tuning.py는 이 가운데 off_95와 still을 쓴다
def measure(folder):
    bag = read(folder, ['plan', 'sim_ground_truth_pose', 'cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel', 'collision_monitor_state'])
    want, smooth, final = (twist(bag[t]) for t in ('cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel'))
    pose = np.array([(t, m.pose.pose.position.x, m.pose.pose.position.y) for t, m in bag['sim_ground_truth_pose']])
    plans = [(t, np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses])) for t, m in bag['plan'] if len(m.poses) > 1]
    # MPPI가 속도를 낸 처음부터 끝까지만 본다
    start, end = want[0, 0], want[-1, 0]
    pose = pose[(pose[:, 0] >= start) & (pose[:, 0] <= end)]

    # 그때 받은 최신 경로에서 얼마나 떨어져 달렸나 (0.2초마다)
    off, ticks = [], np.arange(start, end, 0.2)
    for t in ticks:
        known = [line for when, line in plans if when <= t]
        if known:
            i = min(np.searchsorted(pose[:, 0], t), len(pose) - 1)
            off.append(to_line(pose[i, 1:], known[-1]))
    # 실제 자세의 변화로 구한 빠르기
    speed = np.interp(ticks, pose[1:, 0], np.hypot(*np.diff(pose[:, 1:], axis=0).T) / np.maximum(np.diff(pose[:, 0]), 1e-3))
    # 충돌 방지가 속도를 줄인 때: 들어간 속도보다 나온 속도가 작다
    after = np.interp(smooth[:, 0], final[:, 0], final[:, 1])
    cut = (smooth[:, 1] > 0.05) & (after < smooth[:, 1] - 0.03)
    # 경로 점 사이의 간격. PathAlign은 점의 개수로 켜지므로 이 값이 중요하다
    gaps = [float(np.median(np.hypot(*np.diff(line, axis=0).T))) for _, line in plans]
    # 회전 명령이 한 번에 바뀐 양. 클수록 떨린다
    turn = np.diff(want[:, 2])
    return dict(name=os.path.basename(folder.rstrip('/')), seconds=end - start, path_gap=float(np.median(gaps)), off_mid=float(np.median(off)), off_95=float(np.percentile(off, 95)),
                speed=float(np.mean(speed)), still=float(np.sum(speed < MOVING) * 0.2), cut=float(cut.mean() * 100), jitter=float(np.abs(turn).mean() / 0.05),
                size=sum(os.path.getsize(os.path.join(folder, f)) for f in os.listdir(folder)) / 1e6, pose=pose, plan=plans[0][1], want=want, final=final, start=start)


# 위에서 본 길, 앞으로 가는 속도, 회전 속도를 함께 그려 견준다
def plot(target, rows):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams['font.family'] = 'NanumGothic'
    plt.rcParams['axes.unicode_minus'] = False
    figure, axes = plt.subplots(3, 1, figsize=(10, 9), constrained_layout=True, height_ratios=(1.5, 1, 1))
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'nav2_plugins'))
    import arena
    for x, y, a, b in arena.walls():
        axes[0].add_patch(plt.Rectangle((y - b, x - a), 2 * b, 2 * a, color='#526974'))
    axes[0].plot(rows[0]['plan'][:, 1], rows[0]['plan'][:, 0], '--', color='#6d828c', lw=1.5, label='처음 받은 경로')
    for row, color in zip(rows, ('#257de0', '#f47230', '#00b894')):
        axes[0].plot(row['pose'][:, 2], row['pose'][:, 1], color=color, lw=2, label=row['name'])
        axes[1].plot(row['want'][:, 0] - row['start'], row['want'][:, 1], color=color, lw=1.3)
        axes[2].plot(row['want'][:, 0] - row['start'], row['want'][:, 2], color=color, lw=1.0)
    axes[0].set(aspect='equal', xlim=(-0.1, 9.1), ylim=(3.15, -0.1), title='달린 길 (위에서 본 경기장)')
    axes[0].legend(loc='upper right', fontsize=9)
    axes[1].set(ylabel='앞으로 (m/s)', title='MPPI가 낸 속도 (cmd_vel_nav)')
    axes[2].set(ylabel='회전 (rad/s)', xlabel='출발한 뒤 (초)')
    for axis in axes[1:]:
        axis.grid(alpha=0.3)
    figure.savefig(target, dpi=110)


def main():
    args = sys.argv[1:]
    target = args[1] if args and args[0] == '--plot' else None
    folders = args[2:] if target else args
    if not folders:
        sys.exit(__doc__)
    rows = [measure(folder) for folder in folders]
    print('| 주행 | 시간 s | 경로 점 간격 m | 경로에서 떨어짐 중앙 m | 95% m | 평균 속도 m/s | 멈춘 시간 s | 충돌 방지가 줄인 비율 % | 회전 명령 떨림 rad/s² | 크기 MB |\n' + '|---' * 10 + '|')
    for r in rows:
        print(f"| {r['name']} | {r['seconds']:.1f} | {r['path_gap']:.3f} | {r['off_mid']:.3f} | {r['off_95']:.3f} | {r['speed']:.3f} | {r['still']:.1f} | {r['cut']:.0f} | {r['jitter']:.2f} | {r['size']:.1f} |")
    if target:
        plot(target, rows)
        print('그림:', target)


if __name__ == '__main__':
    main()

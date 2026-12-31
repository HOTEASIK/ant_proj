"""실물용 도구 점검 (시뮬레이션 전용). sim.sh env로만 실행한다.
1 위치 없이는 출발 안 함  2 yes가 아니면 안 움직임  3 모든 프로필로 달려 도착, rosbag 있음  4 Ctrl+C로 멈추고 잠김  5 프로그램이 강제로 죽어도 스스로 잠김"""
import math
import os
import signal
import subprocess
import sys
import time

if os.environ.get('ROS_DOMAIN_ID') != '79':
    sys.exit('도메인 79가 아님. ./sim.sh env로 실행')

import rclpy                                                        # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped             # noqa: E402
from nav_msgs.msg import Odometry                                   # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data    # noqa: E402
from std_msgs.msg import Bool                                       # noqa: E402


rclpy.init()
node = rclpy.create_node('sim_check', namespace='robot4')
seen = dict(pose=None, speed=0.0, locked=None)
trail = []       # (시각, x, y). 이 토픽은 속도 칸이 비어 있어 위치 변화로 속도를 낸다


def on_truth(msg):
    p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.header.stamp
    trail.append((t.sec + t.nanosec / 1e9, p.x, p.y))
    while trail[-1][0] - trail[0][0] > 0.3:
        trail.pop(0)
    span = trail[-1][0] - trail[0][0]
    seen.update(pose=(p.x, p.y, 2 * math.atan2(q.z, q.w)), speed=math.dist(trail[0][1:], trail[-1][1:]) / span if span > 0.1 else seen['speed'])


node.create_subscription(Odometry, 'sim_ground_truth_pose', on_truth, qos_profile_sensor_data)
node.create_subscription(Bool, 'safety/locked', lambda m: seen.update(locked=m.data), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
first = node.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)


def spin(seconds, until=lambda: False):
    end = time.time() + seconds
    while time.time() < end and not until():
        rclpy.spin_once(node, timeout_sec=0.05)
    return until()


def start(*args, answer='yes'):
    process = subprocess.Popen(['/usr/bin/python3', '-u', 'drive.py', *map(str, args)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    process.stdin.write(answer + '\n')
    process.stdin.close()
    process.stdin = None
    return process


def finish(process, limit=120):
    spin(limit, lambda: process.poll() is not None)
    if process.poll() is None:
        process.kill()
    return process.stdout.read()


bad = 0


def check(name, ok, detail=''):
    global bad
    bad += not ok
    print('통과' if ok else '실패', name, detail, flush=True)


spin(60, lambda: seen['pose'] is not None and node.count_publishers('/robot4/cmd_vel') > 0 and node.count_services('/robot4/controller_server/set_parameters') > 0)
spin(15)
home = seen['pose']
moved = lambda a: math.dist(a[:2], seen['pose'][:2])
BASIC, CLICK = 'click' not in sys.argv, 'basic' not in sys.argv        # 하나만 볼 때: sim_check.py basic 또는 click
if BASIC:
    text = finish(start('go', 'base', 1.5, 7.0, 0))
    check('1 위치를 모르면 출발 안 함', '로봇 위치를 모름' in text and moved(home) < 0.02, text.strip()[-60:])

message = PoseWithCovarianceStamped()
message.header.frame_id = 'map'
message.pose.pose.position.x, message.pose.pose.position.y = home[:2]
message.pose.pose.orientation.z, message.pose.pose.orientation.w = math.sin(home[2] / 2), math.cos(home[2] / 2)
message.pose.covariance[0] = message.pose.covariance[7] = 0.01
message.pose.covariance[35] = 0.01
for _ in range(3):
    first.publish(message)
    spin(1.5)

goals = [(1.5, 7.0, -90), (1.5, 5.7, -90)]
if BASIC:
    text = finish(start('go', 'base', 1.5, 7.0, 0, answer='no'))
    check('2 yes가 아니면 안 움직임', '출발하지 않음' in text and moved(home) < 0.02 and seen['locked'])

    for i, (name, speed) in enumerate([('robot', 50), ('robot', 100)]):       # 실물에서 쓸 프로필과 두 속도
        x, y, a = goals[i % 2]
        text = finish(start('go', name, x, y, a, '--speed', speed))
        folder = text.rsplit('기록: ', 1)[-1].strip()
        spin(1)
        check(f'3 {name} {speed}%로 도착', '도착.' in text and math.dist((x, y), seen['pose'][:2]) < 0.45 and seen['locked'] and os.path.exists(folder + '/metadata.yaml'), text.strip().splitlines()[-1])

    for name, sign, limit in (('4 Ctrl+C로 멈춤', signal.SIGINT, 1.5), ('5 강제로 죽어도 멈춤', signal.SIGKILL, 3.0)):
        x, y, a = max(goals, key=lambda g: math.dist(g[:2], seen['pose'][:2]))
        process = start('go', 'robot', x, y, a, '--speed', 100)
        going = spin(40, lambda: seen['speed'] > 0.12)
        process.send_signal(sign)
        at, t = seen['pose'], time.time()
        stopped = spin(limit, lambda: seen['locked'] and seen['speed'] < 0.02)
        took, far = time.time() - t, moved(at)
        finish(process, 30)
        here = seen['pose']
        spin(3)
        check(name, going and stopped and seen['locked'] and moved(here) < 0.02, f'{took:.1f}초, {far:.2f} m 만에 정지' if going else '달리기 시작하지 않음')

if not CLICK:
    sys.exit(bool(bad))

# 6 RViz에서 찍기: 시작 전에 찍은 것은 무시, 찍으면 도착, 달리는 중 다시 찍으면 새 목표로, Ctrl+C로 멈춤
from geometry_msgs.msg import PoseStamped                           # noqa: E402
pub = node.create_publisher(PoseStamped, 'drive_goal', 10)


def click(x, y, degrees):
    m = PoseStamped()
    m.header.frame_id = 'map'
    m.pose.position.x, m.pose.position.y = x, y
    m.pose.orientation.z, m.pose.orientation.w = math.sin(math.radians(degrees) / 2), math.cos(math.radians(degrees) / 2)
    pub.publish(m)


near = lambda g: math.dist(g[:2], seen['pose'][:2]) < 0.45 and seen['speed'] < 0.02
goals.sort(key=lambda g: -math.dist(g[:2], seen['pose'][:2]))
at = seen['pose']
click(*goals[0])
spin(3)
check('6-1 프로그램 없이 찍으면 안 움직임', moved(at) < 0.02)
process, began = start('click', 'robot', '--speed', 100), time.time()
for _ in range(10):                 # 준비하는 5초 동안 계속 찍는다. 이것들은 모두 버려야 한다
    click(*goals[0])
    spin(0.5)
early = seen['locked']
opened = spin(40, lambda: seen['locked'] is False)
wait = time.time() - began
spin(4)
check('6-2 준비 전에 찍은 것은 버림', early and opened and moved(at) < 0.02, f'준비 {wait:.0f}초, 움직인 거리 {moved(at):.3f} m')
click(*goals[0])
check('6-3 찍은 곳에 도착', spin(60, lambda: moved(at) > 0.5 and near(goals[0])) and not seen['locked'])
spin(1.5)
click(*goals[1])
spin(20, lambda: seen['speed'] > 0.12)
click(*goals[0])
check('6-4 달리는 중 다시 찍으면 새 목표로', spin(60, lambda: near(goals[0])))
spin(1.5)
click(*goals[1])
going, at = spin(20, lambda: seen['speed'] > 0.12), seen['pose']
process.send_signal(signal.SIGINT)
stopped = spin(1.5, lambda: seen['locked'] and seen['speed'] < 0.02)
text = finish(process, 30)
check('6-5 Ctrl+C로 멈춤', going and stopped and '목표 4개' in text, f'{moved(at):.2f} m. ' + text.strip().splitlines()[-1])
print('모두 통과' if not bad else f'{bad}개 실패')
sys.exit(bool(bad))

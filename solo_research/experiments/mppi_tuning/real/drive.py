"""MPPI 프로필을 고르고 한 번 달린다. 달릴 때마다 rosbag을 남긴다.

  /usr/bin/python3 real/drive.py list                          프로필 보기
  /usr/bin/python3 real/drive.py use fast                      값만 바꾸기 (움직이지 않음)
  /usr/bin/python3 real/drive.py click fast                    ★ 로봇이 움직인다. RViz의 2D Goal Pose로 찍는 곳마다 달린다
  /usr/bin/python3 real/drive.py go fast 1.5 7.0 90            ★ 로봇이 움직인다. 지도 좌표 x y (m), 방향 (도)
      --speed 50     최고 속도를 50%로 낮춘다 (기본 50). 익숙해지면 100
      --robot robot4 로봇 이름공간

click은 mppi.rviz로 켠 RViz에서만 된다: ros2 launch real/view.launch.py
click과 go는 yes를 직접 입력해야 출발한다. Ctrl+C를 누르면 멈추고 잠근다.
이 프로그램이 죽거나 통신이 끊겨도 1.5초 뒤 정지 잠금 노드가 스스로 잠근다.
"""
import argparse
import ctypes
import math
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Header
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.realpath(__file__))
# cmd_vel로 직접 보내면 안 되는 노드
BYPASS = {'controller_server', 'behavior_server', 'velocity_smoother', 'collision_monitor', 'docking_server', 'tracker', 'drive', '_NODE_NAME_UNKNOWN_'}
BAGS = os.path.expanduser('~/bags/mppi_real')
TOPICS = ('scan odom tf tf_static map amcl_pose localization/match plan cmd_vel_nav cmd_vel_smoothed cmd_vel_checked cmd_vel safety/locked '
          'collision_monitor_state hazard_detection battery_state behavior_tree_log speed_limit local_costmap/costmap obstacle_cloud obstacle_clear_cloud oakd/depth_ok '
          'navigate_to_pose/_action/status navigate_to_pose/_action/feedback').split()


def profiles():
    folder = os.path.join(HERE, 'profiles')
    return sorted(name[:-5] for name in os.listdir(folder) if name.endswith('.yaml'))


def read_profile(name):
    """{'FollowPath.temperature': 0.1, ...}"""
    if name not in profiles():
        sys.exit(f'없는 프로필: {name}. 쓸 수 있는 것: {", ".join(profiles())}')
    with open(os.path.join(HERE, 'profiles', name + '.yaml'), encoding='utf8') as page:
        values = yaml.safe_load(page)['/**']['ros__parameters']['FollowPath']
    flat = {}
    for key, value in values.items():
        if isinstance(value, dict):
            flat.update({f'FollowPath.{key}.{k}': v for k, v in value.items()})
        else:
            flat[f'FollowPath.{key}'] = value
    return flat


class Driver(Node):
    def __init__(self, robot):
        super().__init__('mppi_drive', namespace=robot, cli_args=['--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'])
        self.robot, self.locked, self.goal, self.alive = robot, None, None, False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, 'safety/locked', self.locked_callback, latched)
        self.beat = self.create_publisher(Header, 'safety/heartbeat', qos_profile_sensor_data)
        self.speed = self.create_publisher(SpeedLimit, 'speed_limit', 10)
        self.navigate = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.clicked = None
        self.create_timer(0.2, self.beat_callback)

    def locked_callback(self, msg):
        self.locked = msg.data

    def click_callback(self, msg):
        self.clicked = msg

    def beat_callback(self):
        if self.alive:
            self.beat.publish(Header(stamp=self.get_clock().now().to_msg()))

    def wait(self, future, seconds):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        return future.result() if future.done() else None

    def call(self, kind, name, request):
        client = self.create_client(kind, name)
        try:
            return self.wait(client.call_async(request), 5.0) if client.wait_for_service(5.0) else None
        finally:
            self.destroy_client(client)

    def use(self, name):
        """값을 넣고, 정말 들어갔는지 되읽는다."""
        wanted = [Parameter(key, value=value).to_parameter_msg() for key, value in read_profile(name).items()]
        answer = self.call(SetParameters, 'controller_server/set_parameters', SetParameters.Request(parameters=wanted))
        if answer is None:
            raise SystemExit(f'/{self.robot}/controller_server가 답하지 않음. mppi.launch.py가 켜져 있는지 확인')
        read = self.call(GetParameters, 'controller_server/get_parameters', GetParameters.Request(names=[p.name for p in wanted]))
        if not all(r.successful for r in answer.results) or read is None or list(read.values) != [p.value for p in wanted]:
            raise SystemExit(f'값이 바뀌지 않음: {name}')
        print(f'프로필 {name} 적용:', ', '.join(f"{k.removeprefix('FollowPath.')}={v}" for k, v in read_profile(name).items()))

    def pose(self):
        """지도 위 로봇 위치. 모르면 None"""
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            try:
                move = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform.translation
                return move.x, move.y
            except Exception:       # tf는 준비 전 여러 종류의 오류를 낸다
                time.sleep(0.1)
        return None

    def check_chain(self):
        """정지 잠금이 정확히 하나 있고, 그것을 건너뛰어 바퀴로 속도를 보내는 주행 노드가 없는지 본다."""
        names, end = [], time.monotonic() + 10.0
        while time.monotonic() < end:
            names = [p.node_name for p in self.get_publishers_info_by_topic(f'/{self.robot}/cmd_vel')]
            if 'safety_lock' in names:
                break
            time.sleep(0.2)
        time.sleep(2.0)             # 늦게 보이는 노드까지 기다린다
        names = [p.node_name for p in self.get_publishers_info_by_topic(f'/{self.robot}/cmd_vel')]
        if names.count('safety_lock') != 1:
            raise SystemExit(f"정지 잠금이 {names.count('safety_lock')}개 (1개여야 함). 출발하지 않음")
        bypass = sorted(set(names) & BYPASS)
        if bypass:
            raise SystemExit(f'정지 잠금을 건너뛰는 노드: {bypass}. 다른 Nav2나 ant_solo를 끄고 다시. 출발하지 않음')
        others = sorted(set(names) - {'safety_lock'})
        if others:
            print(f'알림: cmd_vel을 보낼 수 있는 다른 노드가 있음: {others}. 조이스틱 같은 것이면 건드리지 않는다')

    def ready(self, name):
        """달릴 준비가 됐는지 보고, 지금 위치를 돌려준다."""
        self.check_chain()
        self.use(name)
        here = self.pose()
        if here is None:
            raise SystemExit('로봇 위치를 모름. RViz의 2D Pose Estimate로 처음 위치를 넣어야 함')
        if not self.navigate.wait_for_server(timeout_sec=5.0):
            raise SystemExit('navigate_to_pose가 준비되지 않음')
        return here

    def drop_old_goals(self):
        """전에 보낸 목표가 Nav2에 남아 있으면 취소한다. 앞 프로그램이 강제로 죽으면 목표는 그대로 남아,
        잠금을 푸는 순간 로봇이 옛 목표로 달린다 (2026-12-31 시뮬레이션에서 확인)."""
        answer = self.call(CancelGoal, 'navigate_to_pose/_action/cancel_goal', CancelGoal.Request())    # 빈 요청 = 모두 취소
        if answer is None:
            raise SystemExit('남은 목표가 있는지 확인하지 못함. 출발하지 않음')
        if answer.goals_canceling:
            print(f'전에 남은 목표 {len(answer.goals_canceling)}개를 취소함')
        end = time.monotonic() + 5.0
        while answer.goals_canceling and time.monotonic() < end:
            time.sleep(0.2)
            answer = self.call(CancelGoal, 'navigate_to_pose/_action/cancel_goal', CancelGoal.Request())
            if answer is None:
                break
        if answer is None or answer.goals_canceling:
            raise SystemExit('남은 목표가 취소되지 않음. 출발하지 않음')

    def unlock(self, percent):
        self.drop_old_goals()
        self.speed.publish(SpeedLimit(percentage=True, speed_limit=float(percent)))
        self.alive = True
        time.sleep(0.6)
        answer = self.call(Trigger, 'safety/unlock', Trigger.Request())
        if answer is None or not answer.success:
            raise SystemExit('정지 잠금을 풀지 못함: ' + (answer.message if answer else '답 없음'))
        end = time.monotonic() + 3.0        # 풀렸다는 소식이 올 때까지 기다린다
        while self.locked is not False and time.monotonic() < end:
            time.sleep(0.02)
        if self.locked is not False:
            raise SystemExit('정지 잠금이 풀렸는지 확인하지 못함')

    def send(self, pose):
        """목표를 보내고, 끝나면 알 수 있는 것을 돌려준다."""
        handle = self.wait(self.navigate.send_goal_async(NavigateToPose.Goal(pose=pose)), 10.0)
        if handle is None or not handle.accepted:
            raise SystemExit('목표가 거절됨')
        self.goal = handle
        return handle.get_result_async()

    @staticmethod
    def ending(done):
        return {GoalStatus.STATUS_SUCCEEDED: '도착', GoalStatus.STATUS_CANCELED: '취소됨'}.get(done.result().status, '실패')

    def go(self, name, x, y, degrees, percent):
        here = self.ready(name)
        print(f'/{self.robot}: 지금 ({here[0]:.2f}, {here[1]:.2f}) → 목표 ({x:.2f}, {y:.2f}), 방향 {degrees:.0f}도, 직선 {math.dist(here, (x, y)):.1f} m, 최고 속도 {0.3 * percent / 100:.2f} m/s')
        if input('로봇이 움직입니다. 주변에 사람이 없고 바로 멈출 수 있으면 yes 입력: ').strip() != 'yes':
            print('출발하지 않음')
            return
        bag = Bag(self.robot, name)
        start, result = time.monotonic(), '중단'
        try:
            self.unlock(percent)
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(math.radians(degrees) / 2), math.cos(math.radians(degrees) / 2)
            done = self.send(pose)
            print('출발. 멈추려면 Ctrl+C')
            while not done.done():
                if self.locked:
                    result = '정지 잠금이 걸림'
                    return
                time.sleep(0.05)
            result, self.goal = self.ending(done), None
        finally:
            self.close(bag)
            print(f'{result}. {time.monotonic() - start:.1f}초. 기록: {bag.folder}')

    def click(self, name, percent):
        """RViz에서 목표를 찍을 때마다 달린다. Ctrl+C까지 rosbag 하나에 이어서 남긴다."""
        here = self.ready(name)
        print(f'/{self.robot}: 지금 ({here[0]:.2f}, {here[1]:.2f}), 최고 속도 {0.3 * percent / 100:.2f} m/s. 이제부터 RViz에서 찍으면 묻지 않고 바로 달립니다')
        if input('주변에 사람이 없고 바로 멈출 수 있으면 yes 입력: ').strip() != 'yes':
            print('시작하지 않음')
            return
        bag = Bag(self.robot, name)
        done, start, count = None, 0.0, 0
        try:
            self.unlock(percent)
            # 풀린 뒤에야 받기 시작한다. 미리 받으면 풀기 전에 찍은 것이 밀려 있다가 뒤늦게 들어와 출발할 수 있다
            self.create_subscription(PoseStamped, 'drive_goal', self.click_callback, 10)
            time.sleep(0.5)
            print('준비됨. RViz의 2D Goal Pose로 목표를 찍으세요. 달리는 중에 다시 찍으면 새 목표로 갑니다. 끝내려면 Ctrl+C')
            while not self.locked:
                goal, self.clicked = self.clicked, None
                if goal is not None:
                    where = goal.pose.position
                    if goal.header.frame_id != 'map':
                        print(f'무시함: 지도 좌표가 아님 ({goal.header.frame_id}). RViz의 Fixed Frame을 map으로')
                    else:
                        goal.header.stamp = rclpy.time.Time().to_msg()
                        done, start, count = self.send(goal), time.monotonic(), count + 1
                        here = self.pose()
                        print(f'{count}번 목표 ({where.x:.2f}, {where.y:.2f})로 출발' + (f', 직선 {math.dist(here, (where.x, where.y)):.1f} m' if here else ''))
                if done is not None and done.done():
                    print(f'{count}번 목표: {self.ending(done)}. {time.monotonic() - start:.1f}초. 다음 목표를 찍거나 Ctrl+C')
                    done, self.goal = None, None
                time.sleep(0.05)
            print('정지 잠금이 걸림')
        finally:
            self.close(bag)
            print(f'끝. 목표 {count}개. 기록: {bag.folder}')

    def close(self, bag):
        signal.signal(signal.SIGINT, signal.SIG_IGN)        # 멈추는 동안 다시 눌러도 끝까지 멈춘다
        self.finish()
        bag.stop()

    def finish(self):
        """잠그기 → 목표 취소. 잠그기가 먼저다."""
        answer = self.call(Trigger, 'safety/stop', Trigger.Request())
        self.alive = False          # 답이 없어도 신호가 끊겨 1.5초 뒤 스스로 잠긴다
        print('잠금' if answer and answer.success else '★ 잠금 답이 없음. 로봇이 멈췄는지 눈으로 확인')
        if self.goal is not None:
            self.wait(self.goal.cancel_goal_async(), 5.0)
        self.speed.publish(SpeedLimit(percentage=True, speed_limit=100.0))
        time.sleep(0.5)


LIBC = ctypes.CDLL(None)


def die_with_parent():
    """drive.py가 강제로 죽으면 기록도 스스로 끝난다 (Linux의 PR_SET_PDEATHSIG)."""
    LIBC.prctl(1, signal.SIGINT)


class Bag:
    """이 PC에 rosbag을 남긴다."""

    def __init__(self, robot, name):
        os.makedirs(BAGS, exist_ok=True)
        self.folder = os.path.join(BAGS, time.strftime(f'%Y%m%d_%H%M%S_{name}'))
        with open(self.folder + '.yaml', 'w', encoding='utf8') as page:
            yaml.safe_dump(dict(profile=name, values=read_profile(name)), page, allow_unicode=True)
        self.log = open(self.folder + '.log', 'w', encoding='utf8')
        with open(os.path.join(HERE, 'bag_qos.yaml'), encoding='utf8') as page:
            qos = page.read().replace('/robot4/', f'/{robot}/')
        with open(self.folder + '_qos.yaml', 'w', encoding='utf8') as page:
            page.write(qos)
        command = ['ros2', 'bag', 'record', '-s', 'mcap', '--storage-preset-profile', 'zstd_fast', '--include-hidden-topics', '--qos-profile-overrides-path', self.folder + '_qos.yaml', '-o', self.folder,
                   '--topics', '/clock', *(f'/{robot}/{topic}' for topic in TOPICS)]
        self.process = subprocess.Popen(command, stdout=self.log, stderr=self.log, start_new_session=True, preexec_fn=die_with_parent)
        time.sleep(3.0)
        if self.process.poll() is not None:
            raise SystemExit('rosbag 기록이 시작되지 않음: ' + self.folder + '.log')

    def stop(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(20)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
        self.log.close()


def percent(text):
    value = int(text)
    if not 20 <= value <= 100:
        raise argparse.ArgumentTypeError('20~100')
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='what', required=True)
    sub.add_parser('list')
    use = sub.add_parser('use')
    go = sub.add_parser('go')
    click = sub.add_parser('click')
    for one in (use, go, click):
        one.add_argument('profile')
        one.add_argument('--robot', default='robot4')
    for name in ('x', 'y', 'degrees'):
        go.add_argument(name, type=float)
    for one in (go, click):
        one.add_argument('--speed', type=percent, default=50)
    args = parser.parse_args()
    if args.what == 'list':
        for name in profiles():
            with open(os.path.join(HERE, 'profiles', name + '.yaml'), encoding='utf8') as page:
                print(f'{name:10}', page.readline().strip('# \n'))
        return
    read_profile(args.profile)
    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)     # Ctrl+C를 우리가 받아 멈추는 일을 끝까지 한다
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    node = Driver(args.robot.strip('/'))

    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    try:
        if args.what == 'use':
            node.use(args.profile)
        elif args.what == 'click':
            node.click(args.profile, args.speed)
        else:
            node.go(args.profile, args.x, args.y, args.degrees, args.speed)
    except KeyboardInterrupt:
        print('사용자가 멈춤')
    finally:
        rclpy.shutdown()
        thread.join(2)


if __name__ == '__main__':
    main()

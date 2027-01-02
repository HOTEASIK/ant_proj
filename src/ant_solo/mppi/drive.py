"""MPPI 프로필을 고르고 한 번 달린다. 달릴 때마다 rosbag을 남긴다.

  /usr/bin/python3 drive.py list                          프로필 보기
  /usr/bin/python3 drive.py use fast                      값만 바꾸기 (움직이지 않음)
  /usr/bin/python3 drive.py click fast                    ★ 로봇이 움직인다. RViz의 2D Goal Pose로 찍는 곳마다 달린다
  /usr/bin/python3 drive.py go fast 1.5 7.0 90            ★ 로봇이 움직인다. 지도 좌표 x y (m), 방향 (도)
  /usr/bin/python3 drive.py dock robot                    ★ 로봇이 움직인다. 독 앞(--at)으로 돌아가 독에 들어간다
      --speed 50     최고 속도를 50%로 낮춘다 (기본 50). 익숙해지면 100
      --robot robot4 로봇 이름공간
      --guard        정지 담당자가 stop_guard.py를 켜 두어야만 출발한다. 그 프로그램이 꺼지면 멈춘다
      --flame        플레임그래프 자료도 남긴다. 측정이 조금 더해지므로 비교 시험에는 쓰지 않는다
      --label 이름   비교 시험의 이름. 기록 폴더 이름 끝에 붙는다 (예: shim_on_1)

click은 mppi.rviz로 켠 RViz에서만 된다: ros2 launch ant_solo view.launch.py
충전독에 있으면 먼저 내린다 (뒤로 빠져나와 돈다. 뒤쪽 1 m를 비운다). 내리기 전과 달리기 전에 따로 묻는다.
click과 go는 yes를 직접 입력해야 출발한다. Ctrl+C를 누르면 멈추고 잠근다.
이 프로그램이 죽거나 통신이 끊겨도 1.5초 뒤 정지 잠금 노드가 스스로 잠근다.
"""
# 전체 흐름 (go 기준)
#   1. ready   : 정지 잠금이 하나뿐인가 → 정지 요청에 답하는가 → 독에서 내리기 → 프로필 넣기 → 위치를 아는가
#   2. yes     : 사람이 yes를 입력해야 다음으로 간다
#   3. Bag     : 기록을 켜고, 중요한 토픽이 파일에 들어올 때까지 기다린다
#   4. unlock  : 남은 옛 목표 취소 → 속도 제한 → 신호 시작 → 잠금 풀기. 여기서부터 로봇이 움직일 수 있다
#   5. send    : Nav2에 목표를 보내고 끝날 때까지 지켜본다
#   6. close   : 어떻게 끝나든(도착, 실패, Ctrl+C) 잠그기 → 목표 취소 → 기록 끝내기
# 속도를 직접 보내지 않는다. 이 프로그램이 죽으면 신호가 끊겨 정지 잠금이 스스로 잠근다.
#
import argparse
import ctypes
import math
import os
import re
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
from irobot_create_msgs.action import Dock, Undock
from irobot_create_msgs.msg import DockStatus
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Header
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from mcap_peek import counts
from perfmon import flame_block

# 이 파일이 있는 폴더. realpath라서 링크(mppi_tuning/real/drive.py)로 켜도 진짜 폴더를 찾는다
HERE = os.path.dirname(os.path.realpath(__file__))
# cmd_vel로 직접 보내면 안 되는 노드
BYPASS = {'controller_server', 'behavior_server', 'velocity_smoother', 'collision_monitor', 'docking_server', 'tracker', 'drive', '_NODE_NAME_UNKNOWN_'}
FIND = 40.0             # 새로 켠 프로그램이 다른 노드를 찾을 때까지 기다리는 시간 (초). 실물 와이파이에서 8~11초 걸렸다 (2027-01-02)
MUST = 'scan odom tf tf_static cmd_vel safety/locked'.split()      # 이것들이 기록 파일에 정말 들어온 뒤에 출발한다
DRIVEN = 'cmd_vel_nav cmd_vel_checked plan'.split()                # 달렸으면 있어야 하는 것
DOCK_FRONT = (-0.09, -1.50, 0.0)        # 독 앞 자리와 독을 보는 방향 (m, 도). robot4가 독에서 내린 자리 (2027-01-02)
# 기록을 두는 곳. 저장소 밖이라 git에 올라가지 않는다. 지우면 되살릴 수 없다
BAGS = os.path.expanduser('~/bags/mppi_real')
# 기록할 토픽. 센서 → 위치 → 계획 → 속도가 지나는 네 단계 → 상태 순이다. /_action/ 토픽은 목표의 시작과 끝을 알기 위해 넣는다
TOPICS = ('scan odom tf tf_static map amcl_pose localization/match plan cmd_vel_nav cmd_vel_smoothed cmd_vel_checked cmd_vel safety/locked '
          'collision_monitor_state hazard_detection battery_state behavior_tree_log speed_limit local_costmap/costmap obstacle_cloud obstacle_clear_cloud oakd/depth_ok '
          'navigate_to_pose/_action/status navigate_to_pose/_action/feedback').split()


# rosbag에 남지 않아 따로 읽어 두는 설정값: {노드: [값 이름]}. compare_runs.py가 두 주행의 설정이 같은지 볼 때 쓴다
SETTINGS = {'controller_server': ['FollowPath.plugin'], 'collision_monitor': ['base_shift_correction', 'observation_sources'], 'amcl': ['update_min_d', 'update_min_a'],
            'local_costmap/local_costmap': ['inflation_layer.inflation_radius']}
DEPTH_SETTINGS = {'collision_monitor': ['DepthApproach.time_before_collision']}         # 카메라 모드에만 있다
# PC 커널 수치를 재는 프로그램
PROBE = os.path.join(HERE, 'sysprobe.py')
WATCH = ['controller_server', 'velocity_smoother', 'collision_monitor', 'nav2_amcl', 'safety_lock']     # 실행 대기를 잴 프로세스


# profiles/ 폴더에 있는 이름들 (확장자를 뺀 것)
def profiles():
    folder = os.path.join(HERE, 'profiles')
    return sorted(name[:-5] for name in os.listdir(folder) if name.endswith('.yaml'))


# 프로필 yaml을 읽어, Nav2에 넣을 수 있게 점으로 이은 이름으로 편다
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


# 로봇 하나를 달리게 하는 노드. 통신은 다른 스레드(main의 spin)에서 돌고, 여기 함수들은 답을 기다리며 차례로 진행한다
class Driver(Node):
    def __init__(self, robot, guard=False, flame=False):
        # tf는 /robot4/tf를 받는다
        super().__init__('mppi_drive', namespace=robot, cli_args=['--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'])
        self.flame = flame
        # locked: 잠금 상태 (None = 아직 모름), goal: 달리는 중인 목표, alive: 살아 있다는 신호를 보낼까
        self.robot, self.locked, self.goal, self.alive = robot, None, None, False
        # 늦게 켜도 마지막 값을 바로 받는 방식
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, 'safety/locked', self.locked_callback, latched)
        # guard: 정지 담당자가 꼭 있어야 하는가 (--guard), guard_time: 그 신호를 마지막으로 받은 때
        self.guard, self.guard_time = guard, -1e9
        self.create_subscription(Header, 'safety/guard', self.guard_callback, qos_profile_sensor_data)
        # PC가 살아 있다는 신호. 정지 잠금은 이것이 1.5초 끊기면 잠근다
        self.beat = self.create_publisher(Header, 'safety/heartbeat', qos_profile_sensor_data)
        # 최고 속도를 %로 줄이는 명령. controller_server가 받는다
        self.speed = self.create_publisher(SpeedLimit, 'speed_limit', 10)
        self.navigate = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # 쓸 연결을 모두 처음에 만든다. 요청 직전에 만들면 상대가 우리를 아직 몰라 답을 보내지 못한다
        # (2027-01-02 실물: controller_server 로그에 "client will not receive response")
        kinds = {'safety/stop': Trigger, 'safety/unlock': Trigger, 'navigate_to_pose/_action/cancel_goal': CancelGoal, 'controller_server/set_parameters': SetParameters}
        kinds.update({f'{where}/get_parameters': GetParameters for where in SETTINGS})
        self.kept = {name: self.create_client(kind, name) for name, kind in kinds.items()}
        # 독에서 내리기와 들어가기는 로봇 기체가 스스로 한다. docked: 독에 있나 (None = 모름), dock_seen: 독이 보이나
        self.undocking, self.docking, self.docked, self.dock_seen = ActionClient(self, Undock, 'undock'), ActionClient(self, Dock, 'dock'), None, False
        self.create_subscription(DockStatus, 'dock_status', self.dock_callback, qos_profile_sensor_data)
        # 지도 위 로봇 위치를 읽는 데 쓴다
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        # RViz에서 찍은 목표 (click에서만)
        self.clicked = None
        # 0.2초마다 = 초당 5번
        self.create_timer(0.2, self.beat_callback)

    def locked_callback(self, msg):
        self.locked = msg.data

    def dock_callback(self, msg):
        self.docked, self.dock_seen = msg.is_docked, msg.dock_visible

    # 정지 담당자의 신호가 1초 넘게 끊겼나. --guard가 없으면 늘 아니다
    def guard_lost(self):
        return self.guard and time.monotonic() - self.guard_time > 1.0

    def guard_callback(self, msg):
        self.guard_time = time.monotonic()

    def halted(self):
        """멈춰야 하는 까닭. 없으면 None"""
        if self.locked:
            return '정지 잠금이 걸림'
        if self.guard_lost():
            return '정지 담당 프로그램이 끊김'
        return None

    def click_callback(self, msg):
        self.clicked = msg

    # alive일 때만 신호를 보낸다. finish가 alive를 끄면 신호가 끊긴다
    def beat_callback(self):
        if self.alive:
            self.beat.publish(Header(stamp=self.get_clock().now().to_msg()))

    # 답이 올 때까지 기다린다. 시간이 지나면 None. 답을 받는 일은 통신 스레드가 한다
    def wait(self, future, seconds):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        return future.result() if future.done() else None

    def call(self, name, request, tries=1):
        """답. 없으면 None. tries는 여러 번 보내도 결과가 같은 요청에만 쓴다 (잠금 풀기에는 쓰지 않는다)"""
        client = self.kept[name]
        for _ in range(tries):
            answer = self.wait(client.call_async(request), 5.0 / tries) if client.wait_for_service(5.0 / tries) else None
            if answer is not None:
                return answer
        return None

    def lock_answers(self):
        """정지 요청을 실제로 보내 답이 오는지 본다. 아직 잠겨 있으므로 로봇에는 정지(0)만 간다."""
        answer = self.call('safety/stop', Trigger.Request(), 5)
        if answer is None or not answer.success or not self.kept['safety/unlock'].service_is_ready():
            raise SystemExit('정지 잠금이 요청에 답하지 않음 (통신 연결이 빠짐). 출발하지 않음. 다시 실행해 볼 것')

    # 이름이 name인 프로필을 controller_server에 넣는다
    def use(self, name):
        """값을 넣고, 정말 들어갔는지 되읽는다."""
        wanted = [Parameter(key, value=value).to_parameter_msg() for key, value in read_profile(name).items()]
        answer = self.call('controller_server/set_parameters', SetParameters.Request(parameters=wanted), 3)
        if answer is None:
            raise SystemExit(f'/{self.robot}/controller_server가 답하지 않음. mppi.launch.py가 켜져 있는지 확인')
        # 넣었다는 답만 믿지 않고 다시 읽어 같은지 본다
        read = self.call('controller_server/get_parameters', GetParameters.Request(names=[p.name for p in wanted]), 3)
        if not all(r.successful for r in answer.results) or read is None or list(read.values) != [p.value for p in wanted]:
            raise SystemExit(f'값이 바뀌지 않음: {name}')
        print(f'프로필 {name} 적용:', ', '.join(f"{k.removeprefix('FollowPath.')}={v}" for k, v in read_profile(name).items()))

    def settings(self):
        """rosbag에는 남지 않는 값. 어떤 설정으로 달렸는지 기록 옆의 yaml에 적는다. 못 읽은 값은 None"""
        found = {}
        for where, names in [*SETTINGS.items(), *DEPTH_SETTINGS.items()]:
            if (where, names) in DEPTH_SETTINGS.items() and 'cloud' not in (found.get('collision_monitor.observation_sources') or []):
                continue
            read = self.call(f'{where}/get_parameters', GetParameters.Request(names=names), 3)
            values = [list(v) if isinstance(v, (list, tuple)) else v for v in map(parameter_value_to_python, read.values)] if read and len(read.values) == len(names) else [None] * len(names)
            found.update({f'{where}.{name}': value for name, value in zip(names, values)})
        print('설정:', ', '.join(f'{k}={v}' for k, v in found.items()))
        if None in found.values():
            print('★ 읽지 못한 설정이 있음. 비교 시험이면 다시 확인')
        return found

    def pose(self):
        """지도 위 로봇 위치. 모르면 None"""
        end = time.monotonic() + 10.0
        while time.monotonic() < end:
            try:
                move = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform.translation
                return move.x, move.y
            except Exception:       # tf는 준비 전 여러 종류의 오류를 낸다
                time.sleep(0.1)
        return None

    # 속도가 나가는 길이 정지 잠금 하나뿐인지 확인한다. 안전의 첫 번째 관문이다
    def check_chain(self):
        """정지 잠금이 정확히 하나 있고, 그것을 건너뛰어 바퀴로 속도를 보내는 주행 노드가 없는지 본다."""
        names, end = [], time.monotonic() + FIND
        print('노드를 찾는 중 (약 10초)')
        while time.monotonic() < end:
            names = [p.node_name for p in self.get_publishers_info_by_topic(f'/{self.robot}/cmd_vel')]
            if 'safety_lock' in names:
                break
            time.sleep(0.2)
        time.sleep(4.0)             # 늦게 보이는 노드까지 기다린다
        names = [p.node_name for p in self.get_publishers_info_by_topic(f'/{self.robot}/cmd_vel')]
        if names.count('safety_lock') != 1:
            raise SystemExit(f"정지 잠금이 {names.count('safety_lock')}개 (1개여야 함). 출발하지 않음")
        bypass = sorted(set(names) & BYPASS)
        if bypass:
            raise SystemExit(f'정지 잠금을 건너뛰는 노드: {bypass}. 다른 Nav2나 ant_solo를 끄고 다시. 출발하지 않음')
        others = sorted(set(names) - {'safety_lock'})
        if others:
            print(f'알림: cmd_vel을 보낼 수 있는 다른 노드가 있음: {others}. 조이스틱 같은 것이면 건드리지 않는다')

    # 출발 전 점검. 앞의 것이 통과해야 다음으로 간다. 이 안에서 독에 있으면 내린다
    def ready(self, name):
        """달릴 준비가 됐는지 보고, 지금 위치를 돌려준다."""
        self.check_chain()
        self.lock_answers()
        self.leave_dock()
        self.use(name)
        here = self.pose()
        if here is None:
            raise SystemExit('로봇 위치를 모름. RViz의 2D Pose Estimate로 처음 위치를 넣어야 함')
        if not self.navigate.wait_for_server(timeout_sec=5.0):
            raise SystemExit('navigate_to_pose가 준비되지 않음')
        return here

    def leave_dock(self):
        """독에 있으면 내린다. 기체가 스스로 움직여 잠금을 거치지 않지만, 잠그기 요청이 이 동작도 취소한다 (safety_lock)."""
        end = time.monotonic() + 5.0
        # dock_status는 1초에 한 번 온다
        while self.docked is None and time.monotonic() < end:
            time.sleep(0.05)
        if self.docked is None:
            raise SystemExit('독에 있는지 알 수 없음 (dock_status가 안 옴). 출발하지 않음')
        if not self.docked:
            return
        if input('충전독에 있습니다. 뒤로 빠져나와 돕니다. 뒤쪽 1 m가 비었고 바로 멈출 수 있으면 yes 입력: ').strip() != 'yes':
            raise SystemExit('독에서 내리지 않음')
        self.base_moves(self.undocking, Undock.Goal(), '독에서 내리기', False, 40.0)
        print('독에서 내림')
        input('RViz에서 LiDAR 점이 벽과 겹치는지 보고, 아니면 2D Pose Estimate로 위치를 다시 찍은 뒤 Enter: ')

    # client: 시킬 동작, docked: 끝났을 때 독에 있어야 하는가, limit: 제한 시간 (초)
    def base_moves(self, client, goal, what, docked, limit):
        """기체가 스스로 하는 동작 (독에서 내리기, 들어가기). 끝나면 독에 있는지까지 확인한다."""
        if not client.wait_for_server(timeout_sec=5.0):
            raise SystemExit(f'{what}가 준비되지 않음')
        if self.guard_lost():
            raise SystemExit(f'정지 담당자의 stop_guard.py가 켜져 있지 않음. {what} 안 함')
        why = '답 없음'
        try:
            handle = self.wait(client.send_goal_async(goal), 10.0)
            if handle is not None and handle.accepted:
                print(f'{what} 시작. 멈추려면 Ctrl+C')
                done, end = handle.get_result_async(), time.monotonic() + limit
                while not done.done() and not self.guard_lost() and time.monotonic() < end:
                    time.sleep(0.05)
                why = self.ending(done) if done.done() else '정지 담당 프로그램이 끊김' if self.guard_lost() else f'{limit:.0f}초 넘음'
        finally:
            if why != '도착':       # 실패, 취소, Ctrl+C. 늦게 받아들여져도 멈추도록 잠그기로 취소한다
                signal.signal(signal.SIGINT, signal.SIG_IGN)        # 멈추는 동안 다시 눌러도 끝까지 멈춘다
                answer = self.call('safety/stop', Trigger.Request(), 5)
                print(f'{what}를 멈춤' if answer else '★ 정지 답이 없음. 로봇을 손으로 멈추세요')
        end = time.monotonic() + 3.0        # dock_status는 1초에 한 번 온다
        while self.docked is not docked and time.monotonic() < end:
            time.sleep(0.05)
        if why != '도착' or self.docked is not docked:
            raise SystemExit(f'{what} 못 함: {why}')

    # 독 앞까지는 go로 달리고, 독이 보일 때만 기체에 들어가기를 시킨다
    def dock(self, name, x, y, degrees, percent, label=''):
        """독 앞으로 가서 들어간다. 달리는 부분만 기록한다."""
        if self.go(name, x, y, degrees, percent, label) != '도착':
            return
        end = time.monotonic() + 5.0        # close가 이미 잠갔다. 잠금이 0을 보내는 1초도 지나간다
        time.sleep(1.5)
        while not self.dock_seen and time.monotonic() < end:
            time.sleep(0.05)
        if not self.dock_seen:
            raise SystemExit('독 앞에 왔지만 독이 안 보임. 들어가지 않음. --at으로 독 앞 자리와 방향을 고칠 것')
        self.base_moves(self.docking, Dock.Goal(), '독에 들어가기', True, 60.0)
        print('독에 들어감')

    def drop_old_goals(self):
        """전에 보낸 목표가 Nav2에 남아 있으면 취소한다. 앞 프로그램이 강제로 죽으면 목표는 그대로 남아,
        잠금을 푸는 순간 로봇이 옛 목표로 달린다 (2026-12-31 시뮬레이션에서 확인)."""
        answer = self.call('navigate_to_pose/_action/cancel_goal', CancelGoal.Request(), 3)    # 빈 요청 = 모두 취소
        if answer is None:
            raise SystemExit('남은 목표가 있는지 확인하지 못함. 출발하지 않음')
        if answer.goals_canceling:
            print(f'전에 남은 목표 {len(answer.goals_canceling)}개를 취소함')
        end = time.monotonic() + 5.0
        while answer.goals_canceling and time.monotonic() < end:
            time.sleep(0.2)
            answer = self.call('navigate_to_pose/_action/cancel_goal', CancelGoal.Request(), 3)
            if answer is None:
                break
        if answer is None or answer.goals_canceling:
            raise SystemExit('남은 목표가 취소되지 않음. 출발하지 않음')

    # ★ 이 함수가 끝나면 로봇이 움직일 수 있다. 순서를 바꾸면 안 된다
    def unlock(self, percent):
        if self.guard_lost():
            raise SystemExit('정지 담당자의 stop_guard.py가 켜져 있지 않음. 출발하지 않음')
        # 1) 옛 목표가 남아 있으면 푸는 순간 그쪽으로 달린다
        self.drop_old_goals()
        # 2) 속도 제한을 먼저 보낸다
        self.speed.publish(SpeedLimit(percentage=True, speed_limit=float(percent)))
        # 3) 신호가 살아 있어야 잠금이 풀린다. 몇 번 나갈 때까지 잠깐 기다린다
        self.alive = True
        time.sleep(0.6)
        # 4) 풀기. 늦게 도착한 요청이 나중에 다시 풀지 않도록 한 번만 보낸다
        answer = self.call('safety/unlock', Trigger.Request())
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
    # Nav2의 끝난 상태 번호 → 우리말
    def ending(done):
        return {GoalStatus.STATUS_SUCCEEDED: '도착', GoalStatus.STATUS_CANCELED: '취소됨'}.get(done.result().status, '실패')

    # 목표 하나로 달린다
    def go(self, name, x, y, degrees, percent, label=''):
        """끝난 까닭('도착', '실패' 등). 출발하지 않았으면 None"""
        here = self.ready(name)
        # 기록 옆의 yaml에 적을 내용. 나중에 같은 조건이었는지 확인한다
        notes = dict(label=label, speed_percent=percent, goal=[x, y, degrees], start=list(here), settings=self.settings())
        print(f'/{self.robot}: 지금 ({here[0]:.2f}, {here[1]:.2f}) → 목표 ({x:.2f}, {y:.2f}), 방향 {degrees:.0f}도, 직선 {math.dist(here, (x, y)):.1f} m, 최고 속도 {0.3 * percent / 100:.2f} m/s')
        if input('로봇이 움직입니다. 주변에 사람이 없고 바로 멈출 수 있으면 yes 입력: ').strip() != 'yes':
            print('출발하지 않음')
            return
        bag = Bag(self.robot, name, notes, self.lock_answers, self.flame)
        start, result = time.monotonic(), '중단'
        try:
            self.unlock(percent)
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x, pose.pose.position.y = x, y
            # 각도(도) → 쿼터니언. 평면에서는 z와 w만 쓴다
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(math.radians(degrees) / 2), math.cos(math.radians(degrees) / 2)
            done = self.send(pose)
            # 아래에서 0.05초마다 본다. 잠기거나 정지 담당자가 끊기면 그만두고, finally가 멈추는 일을 한다
            print('출발. 멈추려면 Ctrl+C')
            while not done.done():
                if self.halted():
                    result = self.halted() or '멈춤'
                    return result
                time.sleep(0.05)
            result, self.goal = self.ending(done), None
            return result
        finally:
            # 도착, 실패, Ctrl+C, 오류 모두 여기를 지난다
            self.close(bag)
            print(f'{result}. {time.monotonic() - start:.1f}초. 기록: {bag.folder}')
            # 달렸는데 기록이 비었으면 알린다
            missing = bag.empty(MUST + DRIVEN)
            if missing:
                print(f'★ 기록에 없는 토픽: {missing}. 비교에 쓰지 말 것')

    # RViz에서 찍는 대로 여러 번 달린다
    def click(self, name, percent, label=''):
        """RViz에서 목표를 찍을 때마다 달린다. Ctrl+C까지 rosbag 하나에 이어서 남긴다."""
        here = self.ready(name)
        notes = dict(label=label, speed_percent=percent, start=list(here), settings=self.settings())
        print(f'/{self.robot}: 지금 ({here[0]:.2f}, {here[1]:.2f}), 최고 속도 {0.3 * percent / 100:.2f} m/s. 이제부터 RViz에서 찍으면 묻지 않고 바로 달립니다')
        if input('주변에 사람이 없고 바로 멈출 수 있으면 yes 입력: ').strip() != 'yes':
            print('시작하지 않음')
            return
        bag = Bag(self.robot, name, notes, self.lock_answers, self.flame)
        done, start, count = None, 0.0, 0
        try:
            self.unlock(percent)
            # 풀린 뒤에야 받기 시작한다. 미리 받으면 풀기 전에 찍은 것이 밀려 있다가 뒤늦게 들어와 출발할 수 있다
            self.create_subscription(PoseStamped, 'drive_goal', self.click_callback, 10)
            time.sleep(0.5)
            print('준비됨. RViz의 2D Goal Pose로 목표를 찍으세요. 달리는 중에 다시 찍으면 새 목표로 갑니다. 끝내려면 Ctrl+C')
            while not self.halted():
                # 꺼내면서 비운다. 같은 목표를 두 번 보내지 않는다
                goal, self.clicked = self.clicked, None
                if goal is not None:
                    where = goal.pose.position
                    if goal.header.frame_id != 'map':
                        print(f'무시함: 지도 좌표가 아님 ({goal.header.frame_id}). RViz의 Fixed Frame을 map으로')
                    else:
                        # 시각 0 = 가장 최근 위치를 쓰라는 뜻. 찍은 시각의 tf를 기다리다 실패하지 않게 한다
                        goal.header.stamp = rclpy.time.Time().to_msg()
                        done, start, count = self.send(goal), time.monotonic(), count + 1
                        here = self.pose()
                        print(f'{count}번 목표 ({where.x:.2f}, {where.y:.2f})로 출발' + (f', 직선 {math.dist(here, (where.x, where.y)):.1f} m' if here else ''))
                if done is not None and done.done():
                    print(f'{count}번 목표: {self.ending(done)}. {time.monotonic() - start:.1f}초. 다음 목표를 찍거나 Ctrl+C')
                    done, self.goal = None, None
                time.sleep(0.05)
            print(self.halted() or '멈춤')
        finally:
            self.close(bag)
            print(f'끝. 목표 {count}개. 기록: {bag.folder}')

    # 멈추기가 먼저, 기록 끝내기는 나중이다. 멈추는 모습까지 기록에 남는다
    def close(self, bag):
        signal.signal(signal.SIGINT, signal.SIG_IGN)        # 멈추는 동안 다시 눌러도 끝까지 멈춘다
        self.finish()
        bag.stop()

    def finish(self):
        """잠그기 → 목표 취소. 잠그기가 먼저다."""
        self.alive = False          # 먼저 신호를 끊는다. 아래 요청이 닿지 않아도 1.5초 뒤 스스로 잠긴다
        answer = self.call('safety/stop', Trigger.Request(), 5)
        print('잠금' if answer and answer.success else '★ 잠금 답이 없음. 로봇이 멈췄는지 눈으로 확인')
        if self.goal is not None:
            self.wait(self.goal.cancel_goal_async(), 5.0)
        # 속도 제한을 풀어 다음 프로그램에 남지 않게 한다. 이미 잠겨 있어 움직이지 않는다
        self.speed.publish(SpeedLimit(percentage=True, speed_limit=100.0))
        time.sleep(0.5)


# 파이썬에 없는 prctl을 부르기 위한 C 라이브러리
LIBC = ctypes.CDLL(None)


def die_with_parent():
    """drive.py가 강제로 죽으면 기록도 스스로 끝난다 (Linux의 PR_SET_PDEATHSIG)."""
    LIBC.prctl(1, signal.SIGINT)


# 프로그램 넷을 함께 켠다: rosbag, sysprobe(커널 수치), perfmon(CPU·GPU), depth_snap(깊이 영상)
class Bag:
    """이 PC에 rosbag을 남긴다."""

    def __init__(self, robot, name, notes, lock_answers, flame=False):
        self.robot = robot
        os.makedirs(BAGS, exist_ok=True)
        # 예: 20270102_153437_robot_inf38_L1 = 날짜_시각_프로필_이름
        self.folder = os.path.join(BAGS, time.strftime('%Y%m%d_%H%M%S_') + name + (f"_{notes['label']}" if notes['label'] else ''))
        with open(self.folder + '.yaml', 'w', encoding='utf8') as page:
            yaml.safe_dump(dict(profile=name, values=read_profile(name), **notes), page, allow_unicode=True)
        self.log = open(self.folder + '.log', 'w', encoding='utf8')
        # 받는 방식 설정을 로봇 이름에 맞게 고쳐 쓴다
        with open(os.path.join(HERE, 'bag_qos.yaml'), encoding='utf8') as page:
            qos = page.read().replace('/robot4/', f'/{robot}/')
        with open(self.folder + '_qos.yaml', 'w', encoding='utf8') as page:
            page.write(qos)
        # zstd로 압축한 mcap 파일. 숨은 토픽(/_action/)도 포함한다
        command = ['ros2', 'bag', 'record', '-s', 'mcap', '--storage-preset-profile', 'zstd_fast', '--include-hidden-topics', '--qos-profile-overrides-path', self.folder + '_qos.yaml', '-o', self.folder,
                   '--topics', '/clock', *(f'/{robot}/{topic}' for topic in TOPICS)]
        # start_new_session: 터미널의 Ctrl+C가 기록에 바로 가지 않게 한다. 로봇이 멈춘 뒤 우리가 끝낸다
        self.process = subprocess.Popen(command, stdout=self.log, stderr=self.log, start_new_session=True, preexec_fn=die_with_parent)
        # 이 PC의 커널 수치(1초마다)와 깊이 이미지(초당 2장). 깊이는 pc_sensors.launch.py가 켜져 있을 때만 쌓인다
        self.probe = subprocess.Popen(['/usr/bin/python3', PROBE, self.folder + '.sys.jsonl', *WATCH], stdout=self.log, stderr=self.log, start_new_session=True, preexec_fn=die_with_parent)

        # 프로세스별 CPU와 GPU (profile_report.py로 본다)
        self.monitor = subprocess.Popen(['/usr/bin/python3', os.path.join(HERE, 'perfmon.py'), self.folder, '--robot', robot, *(['--flame'] if flame else [])],
                                        stdout=self.log, stderr=self.log, start_new_session=True, preexec_fn=die_with_parent)
        self.snap = subprocess.Popen(['/usr/bin/python3', os.path.join(HERE, 'depth_snap.py'), self.folder + '_depth', '--ros-args', '-r', f'__ns:=/{robot}', '-r', 'oakd/stereo/image_raw:=pc/depth'],
                                     stdout=self.log, stderr=self.log, start_new_session=True, preexec_fn=die_with_parent)
        try:
            self.wait_ready(robot, lock_answers)
        except BaseException:       # Ctrl+C도 포함. 아직 잠겨 있으므로 기록만 끝낸다
            self.stop()
            raise

    def wait_ready(self, robot, lock_answers):
        """중요한 토픽을 모두 받기 시작할 때까지 기다린다. 먼저 출발하면 출발 부분이 기록에 없다."""
        print('기록 준비 중 (약 10초). ★ 준비되면 바로 출발한다. 그만두려면 Ctrl+C')
        end, missing = time.monotonic() + FIND, MUST
        while missing and time.monotonic() < end:
            if self.process.poll() is not None:
                raise SystemExit('rosbag 기록이 시작되지 않음: ' + self.folder + '.log')
            with open(self.folder + '.log', encoding='utf8', errors='replace') as page:
                text = page.read()
            missing = [t for t in MUST if f"Subscribed to topic '/{robot}/{t}'" not in text]
            time.sleep(0.2)
        if missing:
            raise SystemExit(f'기록이 찾지 못한 토픽: {missing}. 출발하지 않음')
        # 구독했다고 나와도 하나도 안 들어올 수 있다. 파일에서 센다. cmd_vel은 정지 요청 때 잠금이 보내는 0이 들어온다
        end, missing = time.monotonic() + 15.0, MUST
        while missing and time.monotonic() < end:
            if 'cmd_vel' in missing:
                lock_answers()
            time.sleep(1.0)
            missing = self.empty(MUST)
        if missing:
            raise SystemExit(f'기록에 들어오지 않는 토픽: {missing}. 출발하지 않음. 다시 실행할 것')

    # topics 가운데 파일에 하나도 안 들어온 것
    def empty(self, topics):
        found = counts(self.folder)
        return [topic for topic in topics if not found.get(f'/{self.robot}/{topic}')]

    # 보조 프로그램을 먼저 끝내고 rosbag을 마지막에 끝낸다. INT를 보내야 파일이 제대로 닫힌다. 안 끝나면 강제로 끝낸다
    def stop(self):
        for helper in (self.probe, self.snap, self.monitor):
            if helper.poll() is None:
                helper.send_signal(signal.SIGINT)
                try:
                    helper.wait(12)
                except subprocess.TimeoutExpired:
                    helper.kill()
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(20)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
        self.log.close()


# --speed의 범위를 막는다
def percent(text):
    value = int(text)
    if not 20 <= value <= 100:
        raise argparse.ArgumentTypeError('20~100')
    return value


# --label은 폴더 이름이 되므로 안전한 글자만 받는다
def label(text):
    if not re.fullmatch(r'[0-9A-Za-z_]*', text):
        raise argparse.ArgumentTypeError('영문, 숫자, _만')
    return text


# 명령줄을 읽어 list, use, go, click, dock 가운데 하나를 한다
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='what', required=True)
    sub.add_parser('list')
    use = sub.add_parser('use')
    go = sub.add_parser('go')
    click = sub.add_parser('click')
    dock = sub.add_parser('dock')
    dock.add_argument('--at', type=float, nargs=3, default=DOCK_FRONT, metavar=('X', 'Y', '방향'))
    for one in (use, go, click, dock):
        one.add_argument('profile')
        one.add_argument('--robot', default='robot4')
    for name in ('x', 'y', 'degrees'):
        go.add_argument(name, type=float)
    for one in (go, click, dock):
        one.add_argument('--speed', type=percent, default=50)
        one.add_argument('--label', type=label, default='')
        one.add_argument('--guard', action='store_true')
        one.add_argument('--flame', action='store_true')
    args = parser.parse_args()
    if args.what == 'list':
        for name in profiles():
            with open(os.path.join(HERE, 'profiles', name + '.yaml'), encoding='utf8') as page:
                print(f'{name:10}', page.readline().strip('# \n'))
        return
    read_profile(args.profile)
    if getattr(args, 'flame', False) and flame_block():
        raise SystemExit(flame_block())
    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)     # Ctrl+C를 우리가 받아 멈추는 일을 끝까지 한다
    # kill로 끝내도 Ctrl+C와 같은 길로 멈추게 한다
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    node = Driver(args.robot.strip('/'), getattr(args, 'guard', False), getattr(args, 'flame', False))

    # 통신(구독, 신호, 답 받기)을 맡는 스레드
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
            node.click(args.profile, args.speed, args.label)
        elif args.what == 'dock':
            node.dock(args.profile, *args.at, args.speed, args.label)
        else:
            node.go(args.profile, args.x, args.y, args.degrees, args.speed, args.label)
    except KeyboardInterrupt:
        print('사용자가 멈춤')
    finally:
        rclpy.shutdown()
        thread.join(2)


if __name__ == '__main__':
    main()

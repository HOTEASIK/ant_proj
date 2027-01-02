"""스크립트 3. 지도, 위치 추정, 속도 제한, 충돌 방지와 주행 노드를 한 번에 켠다.

  ros2 launch ant_solo nav2.launch.py db:=<ant.db> namespace:=robot4

  drive:=false         위치 추정만 켠다 (로봇이 움직이지 않음)
  lock:=true           정지 잠금 노드도 이 PC에서 켠다. 실제 로봇에서는 라즈베리 파이에서 따로 켠다
  solo_planner:=false  관제의 fleet_planner.py를 쓸 때
  base_shift_correction:=false  비교 시험용. 충돌 방지가 로봇 위치(odom)를 기다리지 않는다. 빨라지는 대신 센서 점의 위치가 덜 정확하다

obstacle_cloud, obstacle_clear_cloud(깊이 카메라 → 점)를 만드는 노드는 여기서 켜지 않는다. ant_obstacle_cloud를 먼저 켠다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

import ant_solo

# 켤 때 바꿀 수 있는 값과 기본값
ARGUMENTS = {
    'db': '',                       # 지도가 든 DB
    'map': '',                      # DB 대신 지도 파일(yaml)을 바로 쓸 때
    'namespace': 'robot4',
    'use_sim_time': 'false',        # 시뮬레이션이면 true
    'drive': 'true',
    'lock': 'false',
    'solo_planner': 'true',
    'params': '',                   # 다른 설정 파일을 쓸 때
    'cache': '~/.cache/ant_maps',   # DB에서 꺼낸 지도를 두는 곳
    'base_shift_correction': 'true',  # 충돌 방지: 센서를 잰 뒤 로봇이 움직인 만큼 점을 옮긴다
}

# tf를 로봇마다 따로 쓴다 (/robot4/tf). 두 로봇의 위치가 섞이지 않는다
TF_REMAP = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


def full_path(path):
    """~와 상대 경로를 전체 경로로 바꾼다. 비어 있으면 그대로 둔다."""
    return os.path.abspath(os.path.expanduser(path)) if path else ''


def launch_setup(context):
    """켤 때 받은 값을 보고 노드 목록을 만든다."""
    args = {name: context.launch_configurations[name] for name in ARGUMENTS}
    if not args['db'] and not args['map']:
        raise RuntimeError('db:=<ant.db> 또는 map:=<map.yaml>이 필요함')
    if args['base_shift_correction'] not in ('true', 'false'):
        raise RuntimeError('base_shift_correction은 true 또는 false')

    namespace = args['namespace'].strip('/')
    db = full_path(args['db'])
    sim_time = {'use_sim_time': args['use_sim_time'] == 'true'}

    def params(path):
        """설정 파일의 값을 이 로봇의 이름 아래로 넣는다."""
        yaml_file = RewrittenYaml(source_file=path, root_key=namespace, convert_types=True,
                                  param_rewrites={'base_shift_correction': args['base_shift_correction']})
        return ParameterFile(yaml_file, allow_substs=True)

    def node(package, executable, *parameters, name=None, remap=()):
        """모든 노드에 같은 이름공간, tf, 시간 설정을 준다."""
        return Node(package=package, executable=executable, name=name or executable, namespace=namespace,
                    output='screen', parameters=[*parameters, sim_time], remappings=[*TF_REMAP, *remap])

    def lifecycle_manager(name, node_names):
        """Nav2 노드들을 차례로 켜고 살아 있는지 지켜보는 노드"""
        settings = {'autostart': True, 'node_names': node_names, 'bond_timeout': 10.0}
        return node('nav2_lifecycle_manager', 'lifecycle_manager', settings, name=name)

    def script(file_name, *parameters):
        """파이썬 파일을 바로 실행한다."""
        path = os.path.join(os.path.dirname(ant_solo.__file__), file_name)
        ros_args = ['--ros-args', '-r', f'__ns:=/{namespace}', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static',
                    '-p', f"use_sim_time:={args['use_sim_time']}"]
        for parameter in parameters:
            ros_args += ['-p', parameter]
        return ExecuteProcess(cmd=['/usr/bin/python3', path, *ros_args], output='screen')

    config_dir = os.path.join(get_package_share_directory('ant_solo'), 'config')
    localization_yaml = os.path.join(config_dir, 'localization.yaml')
    solo_yaml = os.path.join(config_dir, 'nav2_solo.yaml')
    nav_params = params(full_path(args['params']) or solo_yaml)

    # ---------- 1) 지도와 위치 추정 ----------
    map_settings = {'yaml_filename': full_path(args['map']), 'topic_name': 'map', 'frame_id': 'map'}
    actions = [
        node('nav2_map_server', 'map_server', map_settings),
        node('nav2_amcl', 'amcl', params(localization_yaml)),
        lifecycle_manager('lifecycle_manager_localization', ['map_server', 'amcl']),
        script('match_node.py'),
    ]
    if db:
        actions.append(script('map_loader.py', f'db:={db}', f"cache:={args['cache']}"))

    # ---------- 2) 정지 잠금 (시뮬레이션에서만 PC에서 켠다) ----------
    if args['lock'] == 'true':
        actions.append(node('ant_solo', 'safety_lock'))

    if args['drive'] != 'true':
        return actions

    # ---------- 3) 속도가 지나는 길과 예상 시간 계산 ----------
    # cmd_vel_nav → 속도 제한 → cmd_vel_smoothed → 충돌 방지 → cmd_vel_checked → 정지 잠금
    costmap_cloud = [(f'/{namespace}/global_costmap/{topic}', f'/{namespace}/{topic}')
                     for topic in ('obstacle_cloud', 'obstacle_clear_cloud')]
    actions += [
        node('nav2_velocity_smoother', 'velocity_smoother', nav_params, remap=[('cmd_vel', 'cmd_vel_nav')]),
        node('nav2_collision_monitor', 'collision_monitor', nav_params),
        node('nav2_planner', 'planner_server', nav_params, remap=costmap_cloud),
        lifecycle_manager('lifecycle_manager_navigation',
                          ['velocity_smoother', 'collision_monitor', 'planner_server']),
    ]

    # ---------- 4) 우리 주행 노드 ----------
    robot = {'robot': namespace}
    actions += [
        node('ant_solo', 'tracker', robot),
        node('ant_solo', 'drive', robot),
        node('ant_solo', 'safety_watch', robot, {'db': db}),
    ]
    if args['solo_planner'] == 'true':
        actions.append(node('ant_solo', 'solo_planner', robot))
    return actions


def generate_launch_description():
    arguments = [DeclareLaunchArgument(name, default_value=value) for name, value in ARGUMENTS.items()]
    return LaunchDescription(arguments + [OpaqueFunction(function=launch_setup)])

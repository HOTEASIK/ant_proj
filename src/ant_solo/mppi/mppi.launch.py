"""실물에서 MPPI로 달리기 위한 Nav2. 켜는 것만으로는 움직이지 않는다 (목표와 잠금 풀기가 있어야 움직인다).

  ros2 launch ant_solo mppi.launch.py map:=<map.yaml> namespace:=robot4        (또는 db:=<ant.db>)

  lock:=true          정지 잠금도 이 PC에서 켠다. 라즈베리 파이에서 켰으면 false로 둔다 (둘 다 켜면 안 됨)
  obstacles:=lidar    장애물을 LiDAR로 본다 (기본)
  obstacles:=depth    장애물을 깊이 카메라의 점(obstacle_cloud, obstacle_clear_cloud)으로 본다. 점을 만드는 노드를 먼저 켜야 한다.
                      점이 안 오면 움직이지 않는다. LiDAR는 충돌 감시에만 남는다
  use_sim_time:=true  시뮬레이션일 때
  shim:=true          비교 시험용. 경로가 45도 넘게 옆이나 뒤에 있으면 먼저 제자리에서 돈 뒤 MPPI로 달린다 (Rotation Shim)
  base_shift_correction:=false  비교 시험용. 충돌 방지가 로봇 위치(odom)를 기다리지 않는다. 빨라지는 대신 센서 점의 위치가 덜 정확하다
  inflation:=0.45     값 조정용. 벽에서 띄우는 거리 inflation_radius (m, 0.25~0.60). 두 비용 지도에 함께 넣는다
  depth_time:=4.5     값 조정용. 카메라 점에 부딪히기 몇 초 전부터 느려지나 (2.0~6.0). obstacles:=depth일 때만 쓰인다

속도가 지나는 길: MPPI → cmd_vel_nav → 속도 제한 → cmd_vel_smoothed → 충돌 방지 → cmd_vel_checked → 정지 잠금 → cmd_vel
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

# 이 파일이 있는 폴더. realpath라서 링크(mppi_tuning/real)로 켜도 진짜 폴더의 설정을 읽는다
HERE = os.path.dirname(os.path.realpath(__file__))
# launch 인자와 기본값. 모두 글자(문자열)로 들어온다
ARGUMENTS = {'map': '', 'db': '', 'namespace': 'robot4', 'use_sim_time': 'false', 'lock': 'false', 'obstacles': 'lidar',
             'base_shift_correction': 'true', 'shim': 'false', 'inflation': '0.45', 'depth_time': '4.5'}
# Rotation Shim이 MPPI를 감싼다. MPPI의 값은 그대로 FollowPath 아래에 있어 프로필도 똑같이 쓴다
SHIM = {'FollowPath.plugin': 'nav2_rotation_shim_controller::RotationShimController',
        'FollowPath.primary_controller': 'nav2_mppi_controller::MPPIController',
        'FollowPath.angular_dist_threshold': 0.785, 'FollowPath.angular_disengage_threshold': 0.3925, 'FollowPath.forward_sampling_distance': 0.5,
        'FollowPath.rotate_to_heading_angular_vel': 0.5, 'FollowPath.max_angular_accel': 1.5, 'FollowPath.simulate_ahead_time': 1.0,
        'FollowPath.rotate_to_goal_heading': True, 'FollowPath.rotate_to_heading_once': False,
        'FollowPath.closed_loop': False}        # odom이 0.2초 늦다. MPPI의 open_loop와 같은 이유로 마지막 명령에서 이어 간다
# 켤 Nav2 노드: (패키지, 실행 파일 = 노드 이름, 속도를 만드는가)
NODES = [('nav2_controller', 'controller_server', True), ('nav2_planner', 'planner_server', False), ('nav2_behaviors', 'behavior_server', True),
         ('nav2_velocity_smoother', 'velocity_smoother', True), ('nav2_collision_monitor', 'collision_monitor', False), ('nav2_bt_navigator', 'bt_navigator', False)]


# 인자를 읽어 켤 것의 목록을 만든다. OpaqueFunction이 launch가 시작될 때 부른다
def launch_setup(context):
    args = {name: context.launch_configurations[name] for name in ARGUMENTS}
    namespace = args['namespace'].strip('/')
    sim_time = {'use_sim_time': args['use_sim_time'] == 'true'}
    # 잘못 적은 값은 켜기 전에 막는다. 글자 'False' 같은 것이 조용히 다른 뜻이 되지 않게 한다
    if args['obstacles'] not in ('lidar', 'depth'):
        raise ValueError('obstacles는 lidar 또는 depth')
    for name in ('base_shift_correction', 'shim'):
        if args[name] not in ('true', 'false'):
            raise ValueError(f'{name}은 true 또는 false')
    for name, low, high in (('inflation', 0.25, 0.60), ('depth_time', 2.0, 6.0)):
        if not low <= float(args[name]) <= high:
            raise ValueError(f'{name}은 {low}~{high}')
    # 카메라 모드면 설정과 행동 트리를 모두 _depth 파일로 바꾼다. 둘은 짝이다
    end = '_depth' if args['obstacles'] == 'depth' else ''
    # yaml을 읽어 로봇 이름(/robot4) 아래로 넣고, launch 인자로 받은 값만 바꿔 임시 파일로 만든다. 원본은 그대로다.
    # param_rewrites의 이름이 짧으면(inflation_radius) 같은 이름의 값을 모두 바꾼다. 점으로 이은 긴 이름은 그 자리만 바꾼다
    rewritten = RewrittenYaml(source_file=os.path.join(HERE, f'nav2_mppi{end}.yaml'), root_key=namespace, convert_types=True,
                              param_rewrites={'default_nav_to_pose_bt_xml': os.path.join(HERE, f'no_backup{end}.xml'),
                                              'base_shift_correction': args['base_shift_correction'],
                                              'inflation_radius': str(float(args['inflation'])),
                                              'collision_monitor.ros__parameters.DepthApproach.time_before_collision': str(float(args['depth_time']))})
    params = ParameterFile(rewritten, allow_substs=True)
    # 토픽 이름 바꾸기. tf는 로봇마다 따로 쓴다 (/robot4/tf).
    # 비용 지도는 자기 이름 아래(/robot4/local_costmap/scan)에서 센서를 찾으므로, 실제 토픽(/robot4/scan)으로 돌려준다
    remap = [('/tf', 'tf'), ('/tf_static', 'tf_static'),
             *[(f'/{namespace}/{where}_costmap/{topic}', f'/{namespace}/{topic}')
               for where in ('global', 'local') for topic in ('scan', 'obstacle_cloud', 'obstacle_clear_cloud')]]

    # 지도와 위치 추정은 ant_solo의 것을 그대로 쓴다 (주행 노드는 끈다)
    # lock:=true면 여기서 정지 잠금(safety_lock)도 켜진다
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ant_solo'), 'launch', 'nav2.launch.py')),
        launch_arguments={**{name: args[name] for name in ('map', 'db', 'use_sim_time', 'lock')}, 'namespace': namespace, 'drive': 'false', 'params': ''}.items())

    actions = [localization]
    # Shim 값은 params 뒤에 넣는다. 나중 값이 앞의 값을 덮어쓴다
    for package, name, speed in NODES:      # speed: 속도를 만드는 노드는 cmd_vel 대신 cmd_vel_nav를 쓴다
        actions.append(Node(package=package, executable=name, name=name, namespace=namespace, output='screen',
                            parameters=[params, sim_time, *([SHIM] if name == 'controller_server' and args['shim'] == 'true' else [])],
                            remappings=remap + ([('cmd_vel', 'cmd_vel_nav')] if speed else [])))
    # 차례로 켜는 일은 up.py가 한다. Nav2의 관리 노드는 답을 한 번 놓치면 포기한다 (2026-12-31 실물에서 확인)
    actions.append(ExecuteProcess(cmd=['/usr/bin/python3', '-u', os.path.join(HERE, 'up.py'), namespace], output='screen'))
    return actions


# ros2 launch가 부르는 함수. 인자를 선언하고 나머지는 launch_setup에 맡긴다
def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(name, default_value=value) for name, value in ARGUMENTS.items()] + [OpaqueFunction(function=launch_setup)])

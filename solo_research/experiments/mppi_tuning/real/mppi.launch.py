"""실물에서 MPPI로 달리기 위한 Nav2. 켜는 것만으로는 움직이지 않는다 (목표와 잠금 풀기가 있어야 움직인다).

  ros2 launch real/mppi.launch.py map:=<map.yaml> namespace:=robot4        (또는 db:=<ant.db>)

  lock:=true          정지 잠금도 이 PC에서 켠다. 라즈베리 파이에서 켰으면 false로 둔다 (둘 다 켜면 안 됨)
  obstacles:=lidar    장애물을 LiDAR로 본다 (기본)
  obstacles:=depth    장애물을 깊이 카메라의 점(obstacle_cloud, obstacle_clear_cloud)으로 본다. 점을 만드는 노드를 먼저 켜야 한다.
                      점이 안 오면 움직이지 않는다. LiDAR는 충돌 감시에만 남는다
  use_sim_time:=true  시뮬레이션일 때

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

HERE = os.path.dirname(os.path.realpath(__file__))
ARGUMENTS = {'map': '', 'db': '', 'namespace': 'robot4', 'use_sim_time': 'false', 'lock': 'false', 'obstacles': 'lidar'}
NODES = [('nav2_controller', 'controller_server', True), ('nav2_planner', 'planner_server', False), ('nav2_behaviors', 'behavior_server', True),
         ('nav2_velocity_smoother', 'velocity_smoother', True), ('nav2_collision_monitor', 'collision_monitor', False), ('nav2_bt_navigator', 'bt_navigator', False)]


def launch_setup(context):
    args = {name: context.launch_configurations[name] for name in ARGUMENTS}
    namespace = args['namespace'].strip('/')
    sim_time = {'use_sim_time': args['use_sim_time'] == 'true'}
    if args['obstacles'] not in ('lidar', 'depth'):
        raise ValueError('obstacles는 lidar 또는 depth')
    end = '_depth' if args['obstacles'] == 'depth' else ''
    rewritten = RewrittenYaml(source_file=os.path.join(HERE, f'nav2_mppi{end}.yaml'), root_key=namespace, convert_types=True,
                              param_rewrites={'default_nav_to_pose_bt_xml': os.path.join(HERE, f'no_backup{end}.xml')})
    params = ParameterFile(rewritten, allow_substs=True)
    remap = [('/tf', 'tf'), ('/tf_static', 'tf_static'),
             *[(f'/{namespace}/{where}_costmap/{topic}', f'/{namespace}/{topic}')
               for where in ('global', 'local') for topic in ('scan', 'obstacle_cloud', 'obstacle_clear_cloud')]]

    # 지도와 위치 추정은 ant_solo의 것을 그대로 쓴다 (주행 노드는 끈다)
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ant_solo'), 'launch', 'nav2.launch.py')),
        launch_arguments={**{name: args[name] for name in ('map', 'db', 'use_sim_time', 'lock')}, 'namespace': namespace, 'drive': 'false', 'params': ''}.items())

    actions = [localization]
    for package, name, speed in NODES:      # speed: 속도를 만드는 노드는 cmd_vel 대신 cmd_vel_nav를 쓴다
        actions.append(Node(package=package, executable=name, name=name, namespace=namespace, output='screen', parameters=[params, sim_time],
                            remappings=remap + ([('cmd_vel', 'cmd_vel_nav')] if speed else [])))
    # 차례로 켜는 일은 up.py가 한다. Nav2의 관리 노드는 답을 한 번 놓치면 포기한다 (2026-12-31 실물에서 확인)
    actions.append(ExecuteProcess(cmd=['/usr/bin/python3', '-u', os.path.join(HERE, 'up.py'), namespace], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(name, default_value=value) for name, value in ARGUMENTS.items()] + [OpaqueFunction(function=launch_setup)])

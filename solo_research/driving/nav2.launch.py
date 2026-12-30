"""지도(DB) + AMCL + Nav2 실행.
  ros2 launch nav2.launch.py db:=$PWD/ant.db namespace:=robot4
  drive:=false 면 위치 추정만 켠다 (경로 생성, 주행 없음)"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml
HERE = os.path.dirname(os.path.abspath(__file__)); ARGS = dict(db='', namespace='', use_sim_time='false', drive='true', params='', cache='~/.cache/ant_maps')
def setup(ctx):
    g = {k: ctx.launch_configurations[k] for k in ARGS}; ns = g['namespace'].strip('/'); tb = get_package_share_directory('turtlebot4_navigation'); sim = {'use_sim_time': g['use_sim_time'] == 'true'}
    loc = ParameterFile(RewrittenYaml(source_file=os.path.join(tb, 'config', 'localization.yaml'), root_key=ns, param_rewrites={}, convert_types=True), allow_substs=True); tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    ros = ['--ros-args', '-r', f'__ns:=/{ns}', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static', '-p', f"use_sim_time:={g['use_sim_time']}"]
    out = [Node(package='nav2_map_server', executable='map_server', name='map_server', namespace=ns, output='screen', parameters=[{'yaml_filename': '', 'topic_name': 'map', 'frame_id': 'map'}, sim], remappings=tf),
        Node(package='nav2_amcl', executable='amcl', name='amcl', namespace=ns, output='screen', parameters=[loc, sim], remappings=tf),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization', namespace=ns, output='screen', parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}, sim]),
        ExecuteProcess(cmd=['/usr/bin/python3', os.path.join(HERE, 'map_loader.py'), *ros, '-p', 'db:=' + os.path.abspath(os.path.expanduser(g['db'])), '-p', 'cache:=' + g['cache']], output='screen'),
        ExecuteProcess(cmd=['/usr/bin/python3', os.path.join(HERE, 'match_node.py'), *ros], output='screen')]
    if g['drive'] == 'true':
        out.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(tb, 'launch', 'nav2.launch.py')), launch_arguments={'namespace': ns, 'use_sim_time': g['use_sim_time'], 'params_file': g['params'] or os.path.join(tb, 'config', 'nav2.yaml')}.items()))
    return out
def generate_launch_description(): return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()] + [OpaqueFunction(function=setup)])

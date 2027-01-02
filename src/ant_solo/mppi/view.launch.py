"""목표를 찍는 버튼이 drive.py로 이어지는 RViz.  ros2 launch ant_solo view.launch.py namespace:=robot4"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# mppi.rviz를 찾을 폴더
HERE = os.path.dirname(os.path.realpath(__file__))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot4'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # 로봇 이름공간 안에서 켠다. mppi.rviz의 토픽이 scan, plan처럼 앞에 /가 없어 /robot4/scan으로 이어진다.
        # tf도 /robot4/tf를 받게 바꾼다. 이 창은 로봇을 직접 움직이지 않는다. 목표는 drive_goal로 나가고 drive.py click이 켜져 있을 때만 쓰인다
        Node(package='rviz2', executable='rviz2', name='rviz2', namespace=LaunchConfiguration('namespace'), arguments=['-d', os.path.join(HERE, 'mppi.rviz')],
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}], remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')], output='screen')])

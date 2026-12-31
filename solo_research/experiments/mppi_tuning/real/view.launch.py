"""목표를 찍는 버튼이 drive.py로 이어지는 RViz.  ros2 launch real/view.launch.py namespace:=robot4"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot4'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='rviz2', executable='rviz2', name='rviz2', namespace=LaunchConfiguration('namespace'), arguments=['-d', os.path.join(HERE, 'mppi.rviz')],
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}], remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')], output='screen')])

"""깊이 카메라 처리를 모두 이 PC에서 한다. 로봇에는 아무것도 켜지 않는다. 로봇은 움직이지 않는다.

  ros2 launch ant_solo pc_sensors.launch.py namespace:=robot4

압축 깊이 영상 → pc/depth → 장애물 점(depth_cloud) → obstacle_cloud, obstacle_clear_cloud, oakd/depth_ok
LiDAR 모드로 비교할 때도 켜 둔다. 두 모드의 와이파이 사용량을 같게 하고, 영상에 넣을 깊이 이미지도 남기기 위해서다.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# depth_from_robot.py를 찾을 폴더
HERE = os.path.dirname(os.path.realpath(__file__))


def generate_launch_description():
    robot = LaunchConfiguration('namespace')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot4'),
        # 1) 와이파이로 온 압축 영상을 푼다 → pc/depth
        ExecuteProcess(cmd=['/usr/bin/python3', os.path.join(HERE, 'depth_from_robot.py'), '--ros-args', '-r', ['__ns:=/', robot]], output='screen'),
        # 2) 영상을 점으로 바꾼다. 원래 로봇에서 도는 노드지만 여기서는 PC에서 켜므로, 원본 영상 대신 pc/depth를 받게 한다
        Node(package='ant_obstacle_cloud', executable='depth_to_cloud', namespace=robot, output='screen', remappings=[('oakd/stereo/image_raw', 'pc/depth')]),
        # 3) 점을 장애물용과 지우기용으로 나눈다. 카메라가 달린 높이를 tf로 알아낸다
        Node(package='ant_obstacle_cloud', executable='cloud_split', namespace=robot, output='screen', remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
    ])

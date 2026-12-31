from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Launch PC4 central nodes (fleet_planner, webcam_node).

    Note: Start rosbridge_server alongside or via rosbridge_websocket_launch.xml.
    """
    return LaunchDescription([
        Node(
            package='amr_central',
            executable='fleet_planner',
            name='fleet_planner',
            output='screen',
        ),
        Node(
            package='amr_central',
            executable='webcam_node',
            name='webcam_node',
            output='screen',
        ),
    ])

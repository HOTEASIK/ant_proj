from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description() -> LaunchDescription:
    """Launch PC1 (/robot4) or PC2 (/robot5) AMR stack."""
    namespace = LaunchConfiguration('namespace')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='robot4',
            description='AMR namespace (robot4 for PC1, robot5 for PC2)',
        ),
        GroupAction([
            PushRosNamespace(namespace),
            Node(
                package='amr_navigation',
                executable='map_loader',
                name='map_loader',
                output='screen',
            ),
            # TODO: Include nav2_bringup / map_server / match_node / depth_to_cloud
            Node(
                package='amr_mission',
                executable='stop_lock_node',
                name='stop_lock_node',
                output='screen',
            ),
            Node(
                package='amr_vision',
                executable='marker_node',
                name='marker_node',
                output='screen',
            ),
            Node(
                package='amr_vision',
                executable='amr_aruco_tracker_node',
                name='amr_aruco_tracker_node',
                output='screen',
            ),
            Node(
                package='amr_mission',
                executable='mission_node',
                name='mission_node',
                output='screen',
                parameters=[{'robot_id': namespace}],
            ),
        ]),
    ])

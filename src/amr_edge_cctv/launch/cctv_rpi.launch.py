from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    """Launch edge RPi webcam node (v4l2_camera / usb_cam -> cctv/image_raw/compressed)."""
    camera_id = LaunchConfiguration('camera_id')

    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_id',
            default_value='cam1',
            description='Unique camera identifier (cam1, cam2, cam3)',
        ),
        # TODO: Add v4l2_camera or usb_cam Node with QoS BEST_EFFORT, KEEP_LAST(1)
        # publishing to /<camera_id>/cctv/image_raw/compressed or remapped topic
    ])

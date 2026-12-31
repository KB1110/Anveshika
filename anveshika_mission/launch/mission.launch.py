"""Start the mission node and the detector. SLAM in 3D mode and the navigator must run as well."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    def share(package, *path):
        return os.path.join(get_package_share_directory(package), *path)

    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=share('anveshika_mission', 'config', 'mission.yaml'),
            description='File with the sites and distances'),
        DeclareLaunchArgument(
            'aligned_depth', default_value='realsense_d435i/depth/depth_image',
            description='Depth image with the same view as the colour image. On the real rover: '
                        'realsense_d435i/aligned_depth_to_color/image_raw'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                share('anveshika_detection', 'launch', 'detection.launch.py')),
            launch_arguments={'aligned_depth': LaunchConfiguration('aligned_depth')}.items()),
        Node(
            package='anveshika_mission',
            executable='mission_node',
            name='mission',
            parameters=[LaunchConfiguration('config')],
            output='screen',
        ),
    ])

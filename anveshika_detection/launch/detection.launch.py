import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    camera = 'realsense_d435i'
    return LaunchDescription([
        DeclareLaunchArgument(
            'aligned_depth', default_value=f'{camera}/depth/depth_image',
            description='Depth image with the same view as the colour image. On the real rover: '
                        f'{camera}/aligned_depth_to_color/image_raw'),
        Node(
            package='anveshika_detection',
            executable='detection_node',
            name='detection',
            parameters=[os.path.join(
                get_package_share_directory('anveshika_detection'), 'config', 'detection.yaml')],
            remappings=[
                ('image', f'{camera}/color/image'),
                ('camera_info', f'{camera}/color/camera_info'),
                ('aligned_depth', LaunchConfiguration('aligned_depth')),
            ],
            output='screen',
        ),
    ])

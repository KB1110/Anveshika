import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('anveshika_navigation')
    return LaunchDescription([
        Node(
            package='anveshika_navigation',
            executable='navigator_node',
            name='navigator',
            parameters=[os.path.join(share, 'config', 'navigation.yaml')],
            output='screen',
        ),
    ])

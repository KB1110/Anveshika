"""Start the real rover: STM32, drive control, lidar and depth camera."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationNotEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def share(package, *path):
        return os.path.join(get_package_share_directory(package), *path)

    def argument(name, default, description, **kwargs):
        return DeclareLaunchArgument(
            name, default_value=default, description=description, **kwargs)

    def include(package, launch_file, condition, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share(package, 'launch', launch_file)),
            launch_arguments=arguments.items(), condition=condition)

    camera = '/realsense_d435i'
    return LaunchDescription([
        argument('stm32_port', '/dev/ttyTHS1', 'Serial port of the STM32'),
        argument('lidar_port', '/dev/ttyUSB0', 'Serial port of the lidar'),
        argument('lidar', 'true', 'Start the lidar if true'),
        argument('camera', 'true', 'Start the depth camera if true'),
        argument(
            'slam', 'none', 'Also start SLAM, 2d is without the camera and for flat ground only',
            choices=['none', '2d', '3d']),
        argument(
            'arm', 'false', 'Also start the arm if true. It moves at once: fold it up by hand '
            'before, see anveshika_hardware/README.md'),
        argument('navigation', 'false', 'Also start the navigator if true. Needs slam:=3d'),
        argument(
            'mission', 'false', 'Also start the detector and the mission node if true. Needs '
            'navigation:=true arm:=true'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': ParameterValue(
                Command(['xacro ', share('anveshika_description', 'urdf', 'anveshika.urdf.xacro')]),
                value_type=str)}],
            output='screen',
        ),
        Node(
            package='anveshika_hardware',
            executable='stm32_node',
            name='stm32',
            parameters=[
                share('anveshika_hardware', 'config', 'stm32.yaml'),
                {'port': LaunchConfiguration('stm32_port')},
            ],
            output='screen',
        ),
        Node(
            package='anveshika_drive',
            executable='drive_node',
            name='drive',
            parameters=[share('anveshika_drive', 'config', 'drive.yaml')],
            output='screen',
        ),
        Node(
            package='anveshika_arm',
            executable='arm_node',
            name='arm',
            parameters=[share('anveshika_arm', 'config', 'arm.yaml')],
            condition=IfCondition(LaunchConfiguration('arm')),
            output='screen',
        ),
        Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_ros2_driver_node',
            parameters=[
                share('anveshika_bringup', 'params', 'ydlidar_x4_pro.yaml'),
                {'port': LaunchConfiguration('lidar_port')},
            ],
            condition=IfCondition(LaunchConfiguration('lidar')),
            respawn=True,  # it ends when it does not find the lidar
            respawn_delay=3.0,
            output='screen',
        ),
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='realsense_d435i',
            namespace='/',  # its own default is /camera
            parameters=[share('anveshika_bringup', 'params', 'realsense_rover.yaml')],
            remappings=[
                ('~/color/image_raw', f'{camera}/color/image'),
                ('~/depth/image_rect_raw', f'{camera}/depth/depth_image'),
            ],
            condition=IfCondition(LaunchConfiguration('camera')),
            output='screen',
        ),
        include(
            'anveshika_slam', 'anveshika_slam.launch.py',
            LaunchConfigurationNotEquals('slam', 'none'),
            mode=LaunchConfiguration('slam'), use_sim_time='false', use_rviz='false',
            aligned_depth=f'{camera}/aligned_depth_to_color/image_raw'),
        include(
            'anveshika_navigation', 'navigation.launch.py',
            IfCondition(LaunchConfiguration('navigation'))),
        include(
            'anveshika_mission', 'mission.launch.py',
            IfCondition(LaunchConfiguration('mission')),
            aligned_depth=f'{camera}/aligned_depth_to_color/image_raw'),
    ])

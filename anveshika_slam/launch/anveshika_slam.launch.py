import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('anveshika_slam')
    mode = LaunchConfiguration('mode')
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    only_2d = LaunchConfigurationEquals('mode', '2d')
    only_3d = LaunchConfigurationEquals('mode', '3d')
    odometry_config = os.path.join(share, 'config', 'odometry.yaml')
    camera = 'realsense_d435i'

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='3d', choices=['3d', '2d'],
            description='3d: depth camera, lidar and IMU. 2d: lidar and IMU, flat ground only'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true', description='Use sim time if true'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true', description='Show the map in rviz2 if true'),
        # Publishes map -> odom
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            parameters=[sim_time],
            arguments=[
                '-configuration_directory', os.path.join(share, 'config'),
                '-configuration_basename', ['anveshika_', mode, '.lua'],
            ],
            remappings=[('points2', 'depth/points'), ('odom', 'odometry/filtered')],
            output='screen',
        ),
        # 3D: small point clouds from the depth image, and a 3D map built from them
        Node(
            package='anveshika_slam',
            executable='depth_to_points.py',
            name='depth_to_points',
            remappings=[
                ('depth_image', f'{camera}/depth/depth_image'),
                ('camera_info', f'{camera}/depth/camera_info'),
            ],
            condition=only_3d,
            output='screen',
        ),
        Node(
            package='octomap_server',
            executable='octomap_server_node',
            name='octomap_server',
            parameters=[sim_time, {
                'resolution': 0.1,
                'frame_id': 'map',
                'base_frame_id': 'base_footprint',
                'sensor_model.max_range': 5.0,
            }],
            remappings=[('cloud_in', 'depth/points')],
            condition=only_3d,
            output='screen',
        ),
        # 3D: marks steep slopes and ditches (terrain/cost)
        Node(
            package='anveshika_terrain',
            executable='terrain_node',
            name='terrain',
            # Without use_sim_time: it needs no clock, and following Gazebo's is expensive
            parameters=[os.path.join(
                get_package_share_directory('anveshika_terrain'), 'config', 'terrain.yaml')],
            condition=only_3d,
            output='screen',
        ),
        # 3D: motion estimate from the camera, wheels and IMU
        Node(
            package='rtabmap_odom',
            executable='rgbd_odometry',
            name='visual_odometry',
            parameters=[odometry_config, sim_time],
            remappings=[
                ('rgb/image', f'{camera}/color/image'),
                ('rgb/camera_info', f'{camera}/color/camera_info'),
                ('depth/image', f'{camera}/depth/depth_image'),
                ('odom', 'visual_odom/raw'),
            ],
            condition=only_3d,
            output='screen',
        ),
        Node(
            package='anveshika_slam',
            executable='visual_odom_gate.py',
            name='visual_odom_gate',
            parameters=[odometry_config],
            condition=only_3d,
            output='screen',
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='odometry_filter',
            parameters=[odometry_config, sim_time],
            condition=only_3d,
            output='screen',
        ),
        # 2D: publishes map (nav_msgs/OccupancyGrid)
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            parameters=[sim_time],
            arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
            condition=only_2d,
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_slam',
            parameters=[sim_time],
            arguments=['-d', [os.path.join(share, 'rviz', 'slam_'), mode, '.rviz']],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            output='screen',
        ),
    ])

import os
import launch.logging
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource

def hide_magnetometer_location_warning():
    """
    Drop one harmless Gazebo warning, which otherwise repeats for every magnetometer reading.

    The world has no geographic location on purpose, so Gazebo uses the world's own magnetic field.
    """
    def keep(record):
        message = record.getMessage()
        return not ('Magnetometer' in message and 'Spherical coordinates not set' in message)

    config = launch.logging.launch_config
    for handler in (config.get_screen_handler(), config.get_log_file_handler()):
        handler.addFilter(keep)


def physics_engine():
    """Return the engine with fixed contacts from docker/Dockerfile if installed, else the stock one."""
    fixed = 'libanveshika-bullet-featherstone-plugin.so'
    for path in os.environ.get('GZ_SIM_PHYSICS_ENGINE_PATH', '').split(':'):
        if os.path.isfile(os.path.join(path, fixed)):
            return fixed
    launch.logging.get_logger('anveshika_gz').warning(
        'Using the stock physics engine: hard tyres, and hardly any turning in differential mode')
    return 'gz-physics-bullet-featherstone-plugin'


def generate_launch_description():
    hide_magnetometer_location_warning()

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    headless = LaunchConfiguration('headless')

    description_pkg = 'anveshika_description'
    bringup_pkg = 'anveshika_bringup'
    
    world = PathJoinSubstitution([
        FindPackageShare(bringup_pkg), 'worlds', LaunchConfiguration('world')
    ])
    
    # Gazebo resolves model://<package>/... relative to the parent of the package share
    gz_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.pathsep.join(
            os.path.dirname(FindPackageShare(package=pkg).find(pkg))
            for pkg in (description_pkg, bringup_pkg))
    )
    
    urdf_file_path = os.path.join(
        FindPackageShare(package=description_pkg).find(description_pkg),
        'urdf',
        'anveshika.urdf.xacro'
    )

    gazebo_launch_file_path = os.path.join(
        FindPackageShare(package='ros_gz_sim').find('ros_gz_sim'),
        'launch',
        'gz_sim.launch.py'
    )

    rviz_config_file_path = os.path.join(
        FindPackageShare(package=bringup_pkg).find(bringup_pkg),
        'rviz',
        'gz_config.rviz'
    )

    bridge_params = os.path.join(
        FindPackageShare(package=bringup_pkg).find(bringup_pkg),
        'params',
        'anveshika_gz_bridge.yaml'
    )

    robot_description_config = ParameterValue(Command(['xacro ', urdf_file_path]), value_type=str)

    # Server only, rendering sensors offscreen, when headless
    gz_mode = PythonExpression(["'-s --headless-rendering ' if '", headless, "'.lower() == 'true' else ''"])

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            gazebo_launch_file_path
        ),
        launch_arguments={'gz_args': [gz_mode, '-r -v4 ', world, ' --physics-engine ', physics_engine()], 
        'on_exit_shutdown': 'true'}.items()
    )

    gazebo_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'anveshika',
            '-x', "0.0",
            '-y', "0.0",
            '-z', '0.0'
        ],
        output='screen',
    )

    # name, model, x, y, z and roll: on rough_terrain.sdf, some way from the rover. The first
    # sample stands, the second lies
    samples = [
        Node(
            package='ros_gz_sim',
            executable='create',
            name=f'create_{name}',
            arguments=[
                '-file', os.path.join(
                    FindPackageShare(package=bringup_pkg).find(bringup_pkg), 'models', model),
                '-name', name, '-x', x, '-y', y, '-z', z, '-R', roll],
            condition=IfCondition(LaunchConfiguration('samples')),
            output='screen',
        )
        for name, model, x, y, z, roll in (
            ('sample_1', 'red_sample', '2.6', '-0.4', '0.26', '0'),
            ('sample_2', 'red_sample', '2.9', '0.7', '0.24', '1.5708'),
            ('container', 'blue_container', '0.5', '2.9', '-0.13', '0'),
        )
    ]

    start_gazebo_ros_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '--ros-args',
            '-p',
            f'config_file:={bridge_params}',
        ],
        output='screen',
    )

    imu_orientation_noise = Node(
        package=bringup_pkg,
        executable='imu_orientation_noise',
        name='imu_orientation_noise',
        parameters=[os.path.join(
            FindPackageShare(package=bringup_pkg).find(bringup_pkg),
            'params',
            'imu_orientation_noise.yaml'
        )],
        output='screen',
    )

    arm_servos = Node(
        package=bringup_pkg,
        executable='arm_servos',
        name='arm_servos',
        output='screen',
    )

    drive = Node(
        package='anveshika_drive',
        executable='drive_node',
        name='drive',
        parameters=[os.path.join(
            FindPackageShare(package='anveshika_drive').find('anveshika_drive'),
            'config',
            'drive.yaml'
        )],
        output='screen',
    )

    arm = Node(
        package='anveshika_arm',
        executable='arm_node',
        name='arm',
        parameters=[
            os.path.join(
                FindPackageShare(package='anveshika_arm').find('anveshika_arm'),
                'config',
                'arm.yaml'
            ),
            {'use_sim_time': use_sim_time},
        ],
        output='screen',
    )

    robot_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[{"robot_description": robot_description_config, 'use_sim_time': use_sim_time}],
        output="screen"
    )

    rviz2_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=['-d', rviz_config_file_path],
        condition = IfCondition(use_rviz)
    )

    ld = LaunchDescription()

    ld.add_action(DeclareLaunchArgument(name = 'use_sim_time',
                                        default_value='true',
                                        description='Use sim time if true'
                                        ))  
    ld.add_action(DeclareLaunchArgument(name = 'use_rviz',
                                        default_value='true',
                                        description='Uses rviz2 if true'
                                        ))
    
    ld.add_action(DeclareLaunchArgument(name = 'world',
                                        default_value='flat.sdf',
                                        description='World file in anveshika_bringup/worlds: flat.sdf, arena.sdf or rough_terrain.sdf'
                                        ))
    ld.add_action(DeclareLaunchArgument(name = 'headless',
                                        default_value='false',
                                        description='Runs Gazebo without its GUI if true'
                                        ))

    ld.add_action(DeclareLaunchArgument(name = 'samples',
                                        default_value='false',
                                        description='Adds two red samples and the blue container if true'
                                        ))

    ld.add_action(gz_resource_path)
    ld.add_action(robot_publisher_node)
    ld.add_action(gazebo_launch)
    ld.add_action(gazebo_spawn_entity)
    for sample in samples:
        ld.add_action(sample)
    ld.add_action(start_gazebo_ros_bridge)
    ld.add_action(imu_orientation_noise)
    ld.add_action(drive)
    ld.add_action(arm)
    ld.add_action(arm_servos)
    ld.add_action(rviz2_node)
        
    return ld
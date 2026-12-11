"""Start sensors, localization and motors for a physical Stinger."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from rclpy.validate_node_name import validate_node_name


def launch_hardware(context):
    boat = LaunchConfiguration('vehicle_namespace').perform(context).strip('/')
    if boat:
        validate_node_name(boat)
    prefix = f'{boat}_' if boat else ''
    robot_name = boat or 'stinger'
    launch_dir = PathJoinSubstitution([FindPackageShare('stinger_bringup'), 'launch'])

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([launch_dir, 'sensors.launch.py'])
            ),
            launch_arguments={'vehicle_namespace': boat, 'frame_prefix': prefix}.items(),
            condition=IfCondition(LaunchConfiguration('sensors')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([launch_dir, 'localization.launch.py'])
            ),
            launch_arguments={
                'robot_name': robot_name,
                'prefix': prefix,
                'topic_prefix': robot_name,
                'use_sim_time': 'false',
                'publish_robot_description': 'true',
            }.items(),
            condition=IfCondition(LaunchConfiguration('localization')),
        ),
        Node(
            package='stinger_bringup',
            executable='motor-node',
            name='esc_control_node',
            namespace=f'/{boat}' if boat else '/',
            output='screen',
            condition=IfCondition(LaunchConfiguration('motors')),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'vehicle_namespace', default_value='',
            description='Per-boat topic namespace and TF prefix. Empty uses single-boat names.',
        ),
        DeclareLaunchArgument('sensors', default_value='true',
                              description='Start the IMU, GPS, camera and LiDAR'),
        DeclareLaunchArgument('localization', default_value='true',
                              description='Start localization (EKF, navsat, robot frames)'),
        DeclareLaunchArgument('motors', default_value='true',
                              description='Start the motor driver (motor-node)'),
        OpaqueFunction(function=launch_hardware),
    ])

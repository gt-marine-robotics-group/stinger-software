"""Start the physical IMU, GPS, camera and LiDAR."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def launch_sensors(context):
    boat = LaunchConfiguration('vehicle_namespace').perform(context)
    prefix = LaunchConfiguration('frame_prefix').perform(context)
    drivers = [
        ('imu-node', 'imu_node', 'imu/data', 'imu_link', 'imu_link'),
        ('gps-node', 'gps_node', 'gps/fix', 'gps_link', 'gps_link'),
        ('camera-node', 'camera_node', 'camera_0/image_raw', 'camera_0', 'camera_link'),
    ]
    actions = [
        Node(
            package='stinger_bringup',
            executable=executable,
            name=name,
            namespace=f'/{boat}' if boat else '/',
            parameters=[{'frame_id': f'{prefix}{frame}' if boat else legacy_frame}],
            remappings=[(f'/stinger/{topic}', f'/{boat}/{topic}')] if boat else [],
        )
        for executable, name, topic, frame, legacy_frame in drivers
    ]
    lidar_launch = PathJoinSubstitution([
        FindPackageShare('sllidar_ros2'), 'launch', 'sllidar_c1_launch.py',
    ])
    actions.append(GroupAction([
        PushRosNamespace(f'/{boat}' if boat else '/'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(lidar_launch),
            launch_arguments={'frame_id': f'{prefix}lidar'}.items() if boat else [],
        ),
    ]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_namespace', default_value=''),
        DeclareLaunchArgument('frame_prefix', default_value=''),
        OpaqueFunction(function=launch_sensors),
    ])

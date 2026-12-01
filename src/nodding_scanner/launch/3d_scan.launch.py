import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('rplidar_ros'), 'launch', 'rplidar_a1_launch.py')
        )
    )

    return LaunchDescription([
        rplidar_launch,

        # IMU Filter: ensure use_mag is False if not using compass
        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='imu_filter',
            parameters=[{
                'use_mag': False,
                'fixed_frame': 'base_link',
                'publish_tf': True,
                'constant_dt': 0.02,
                'stateless': False
            }],
            remappings=[('/imu/data_raw', '/imu/data_raw')]
        ),

        # Static TF: Link 'imu_link' to 'laser'
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['--x', '0', '--y', '0', '--z', '0', 
                       '--yaw', '0', '--pitch', '0', '--roll', '0', 
                       '--frame-id', 'imu_link', '--child-frame-id', 'laser']
        ),

        Node(
            package='nodding_scanner',
            executable='assembler',
            name='nodding_assembler',
            output='screen'
        )
    ])

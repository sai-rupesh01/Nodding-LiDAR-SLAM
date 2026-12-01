import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    common_params = {
        'frame_id': 'base_link',
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'subscribe_scan': False,       # FIX 1: Explicitly tell it to ignore 2D scans
        'subscribe_scan_cloud': True,
        'approx_sync': True,
        'wait_for_transform': 0.2,
    }

    remappings = [
        ('scan_cloud', '/cloud_3d'),
        ('scan', '/dummy_scan'),       # FIX 1: Reroute the 2D scan to a black hole so it doesn't freeze ICP
    ]

    return LaunchDescription([
        # 1. ICP Odometry Node
        Node(
            package='rtabmap_odom', 
            executable='icp_odometry', 
            output='screen',
            name='icp_odometry',
            parameters=[common_params, {
                'Icp/PointToPlane': 'true',     
                'Icp/VoxelSize': '0.2',         # Your updated voxel size
                'Odom/GuessMotion': 'true',     
                'Odom/ScanKeyFrameThr': '0.8',
                'Odom/Strategy': '1',           # FIX 2: Ensure odometry engine strictly uses ICP
            }],
            remappings=remappings
        ),

        # 2. Core RTAB-Map SLAM Node
        Node(
            package='rtabmap_slam', 
            executable='rtabmap', 
            output='screen',
            name='rtabmap',
            parameters=[common_params, {
                'Mem/IncrementalMemory': 'true', 
                'Mem/InitWMWithAllNodes': 'true',
                'Grid/3D': 'true',              
                'Grid/RayTracing': 'true',
                'Reg/Strategy': '1',            
                'RGBD/NeighborLinkRefining': 'true',
                
                # FIX 2: Make RTAB-Map highly sensitive so it ACCUMULATES the map instead of refreshing
                'RGBD/LinearUpdate': '0.01',    # Save a new map chunk every 1 centimeter
                'RGBD/AngularUpdate': '0.02',   # Save a new map chunk every ~1 degree of rotation
            }],
            remappings=remappings,
            arguments=['-d'] # Clears the map database on startup
        )
    ])

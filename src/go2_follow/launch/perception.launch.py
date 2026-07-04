"""3D point cloud accumulation + PointCloud2 to LaserScan (slam-toolbox style)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('go2_follow')
    params_file = os.path.join(pkg_share, 'config', 'follow_params.yaml')

    cloud_in_arg = DeclareLaunchArgument(
        'cloud_in',
        default_value='/utlidar/cloud_deskewed',
        description='GO2 3D lidar input (/utlidar/cloud_deskewed or /utlidar/cloud_base)',
    )

    return LaunchDescription([
        cloud_in_arg,
        Node(
            package='go2_follow',
            executable='cloud_accumulation',
            name='cloud_accumulation',
            output='screen',
            parameters=[
                params_file,
                {'cloud_in': LaunchConfiguration('cloud_in')},
            ],
        ),
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan_node',
            output='screen',
            remappings=[
                ('cloud_in', '/go2_follow/cloud_accumulated'),
                ('scan', '/scan'),
            ],
            parameters=[params_file],
        ),
    ])
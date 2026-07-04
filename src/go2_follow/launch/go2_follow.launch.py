"""Full GO2 follow stack: perception + tracker + SDK bridge."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('go2_follow')
    params_file = os.path.join(pkg_share, 'config', 'follow_params.yaml')

    active_arg = DeclareLaunchArgument(
        'active', default_value='true', description='Enable follow logic',
    )
    moving_arg = DeclareLaunchArgument(
        'moving_enabled', default_value='false',
        description='Allow publishing cmd_vel (set true after target is set)',
    )
    cloud_in_arg = DeclareLaunchArgument(
        'cloud_in', default_value='/utlidar/cloud_deskewed',
        description='GO2 lidar cloud topic',
    )
    use_sdk_arg = DeclareLaunchArgument(
        'use_sdk_bridge', default_value='true',
        description='Launch unitree_sdk2_python SDK bridge (recommended)',
    )
    use_sport_arg = DeclareLaunchArgument(
        'use_sport_ctrl', default_value='false',
        description='Legacy ROS /api/sport/request bridge (conflicts with sdk_bridge)',
    )
    enable_web_arg = DeclareLaunchArgument(
        'enable_web', default_value='true',
        description='Enable jie_deamon-style HTTP/WebSocket web UI',
    )
    bind_host_arg = DeclareLaunchArgument(
        'bind_host', default_value='0.0.0.0',
        description='Web server bind address (0.0.0.0 = all interfaces)',
    )

    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'perception.launch.py'),
        ),
        launch_arguments={'cloud_in': LaunchConfiguration('cloud_in')}.items(),
    )

    follow_node = Node(
        package='go2_follow',
        executable='follow_node',
        name='go2_follow',
        output='screen',
        parameters=[
            params_file,
            {
                'active': LaunchConfiguration('active'),
                'moving_enabled': LaunchConfiguration('moving_enabled'),
            },
        ],
    )

    sdk_bridge = Node(
        package='go2_follow',
        executable='sdk_bridge',
        name='go2_sdk_bridge',
        output='screen',
        parameters=[params_file],
        condition=IfCondition(LaunchConfiguration('use_sdk_bridge')),
    )

    sport_ctrl = Node(
        package='go2_cmd_processor',
        executable='sport_ctrl',
        name='sport_ctrl',
        output='screen',
        parameters=[params_file],
        condition=IfCondition(LaunchConfiguration('use_sport_ctrl')),
    )

    web_server = Node(
        package='go2_follow',
        executable='web_server',
        name='go2_follow_web',
        output='screen',
        parameters=[
            params_file,
            {
                'enable_web': LaunchConfiguration('enable_web'),
                'bind_host': LaunchConfiguration('bind_host'),
            },
        ],
        condition=IfCondition(LaunchConfiguration('enable_web')),
    )

    return LaunchDescription([
        active_arg,
        moving_arg,
        cloud_in_arg,
        use_sdk_arg,
        use_sport_arg,
        enable_web_arg,
        bind_host_arg,
        perception_launch,
        follow_node,
        sdk_bridge,
        sport_ctrl,
        web_server,
    ])
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

from kybot_nav2.kybot_bringup import base_nodes, enabled, fastlio_nodes, share


def configure(context):
    args = context.launch_configurations
    nodes = base_nodes(args, use_ekf=False) + fastlio_nodes(args, mapping=False)
    if enabled(args, 'rviz'):
        config = share('fast_lio_localization') / 'rviz' / 'fastlio_localization.rviz'
        nodes.append(Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', str(config)], output='screen',
        ))
    return nodes


def generate_launch_description():
    project = Path(os.environ.get('ROBOT_PROJECT_ROOT') or Path.home() / 'Remote_ctrol')
    lidar_config = share('kybot_nav2') / 'config' / 'kybot' / 'rslidar.yaml'
    bool_values = ['true', 'false']
    return LaunchDescription([
        DeclareLaunchArgument(
            'pcd_map', default_value=str(project / 'maps' / 'fastlio' / 'map.pcd'),
            description='FAST-LIO 全局定位使用的 PCD 地图',
        ),
        DeclareLaunchArgument('lidar_config', default_value=str(lidar_config)),
        DeclareLaunchArgument('start_sensors', default_value='true', choices=bool_values),
        DeclareLaunchArgument('start_chassis', default_value='true', choices=bool_values),
        DeclareLaunchArgument('enable_control', default_value='true', choices=bool_values),
        DeclareLaunchArgument('rviz', default_value='true', choices=bool_values),
        OpaqueFunction(function=configure),
    ])

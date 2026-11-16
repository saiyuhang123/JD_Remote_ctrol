import os
from functools import partial
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from kybot_nav2.kybot_bringup import configure_2d


def generate_launch_description():
    nav = Path(get_package_share_directory('kybot_nav2'))
    project = Path(os.environ.get('ROBOT_PROJECT_ROOT') or Path.home()/'Remote_ctrol').expanduser()
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='slam_toolbox', choices=['slam_toolbox', 'cartographer']),
        DeclareLaunchArgument('lidar_config', default_value=str(Path(get_package_share_directory('kybot_nav2'))/'config/kybot/rslidar.yaml')),
        DeclareLaunchArgument('map', default_value=str(project/'maps/slam_toolbox/map.yaml')),
        DeclareLaunchArgument('map_file', default_value=str(project/'maps/slam_toolbox/map')),
        DeclareLaunchArgument('nav2_params', default_value=str(nav/'config/kybot/nav2.yaml')),
        DeclareLaunchArgument('start_sensors', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_chassis', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('enable_control', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('enable_patrol', default_value='false'),
        DeclareLaunchArgument('enable_polish', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('enable_recorded_routes', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=partial(configure_2d, mapping=False)),
    ])

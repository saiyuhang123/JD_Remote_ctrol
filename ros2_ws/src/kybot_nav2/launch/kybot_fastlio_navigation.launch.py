import os
from functools import partial
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable

from kybot_nav2.kybot_bringup import configure_fastlio


def generate_launch_description():
    nav = Path(get_package_share_directory('kybot_nav2'))
    project = Path(os.environ.get('ROBOT_PROJECT_ROOT') or Path.home()/'Remote_ctrol').expanduser()
    return LaunchDescription([
        DeclareLaunchArgument('lidar_config', default_value=str(Path(get_package_share_directory('kybot_nav2'))/'config/kybot/rslidar.yaml')),
        DeclareLaunchArgument('pcd_map', default_value=str(project/'maps/fastlio/map.pcd')),
        DeclareLaunchArgument('map', default_value=str(project/'maps/fastlio/map.yaml')),
        DeclareLaunchArgument('nav2_params', default_value=str(nav/'config/kybot/nav2.yaml')),
        DeclareLaunchArgument('start_sensors', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_chassis', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('enable_control', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('enable_patrol', default_value='false'),
        DeclareLaunchArgument(
            'enable_precision_parking', choices=['true', 'false'],
            default_value=EnvironmentVariable('KYBOT_PRECISION_PARKING', default_value='false'),
            description='巡检中，在到点拍照、抓取、放置和打磨前执行精停',
        ),
        DeclareLaunchArgument('precision_parking_approach_distance', default_value='1.5'),
        DeclareLaunchArgument('enable_polish', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('enable_recorded_routes', default_value='false'),
        DeclareLaunchArgument('odom_source', default_value='lio', choices=['lio']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=partial(configure_fastlio, mapping=False)),
    ])

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory('ptz_pelco'))/'config/ptz_pelco.yaml'
    return LaunchDescription([
        Node(
            package='ptz_pelco',
            executable='ptz_pelco_node',
            name='ptz_pelco',
            output='screen',
            parameters=[str(config)],
        ),
    ])

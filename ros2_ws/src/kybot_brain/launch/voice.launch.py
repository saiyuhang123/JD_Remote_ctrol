from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    brain = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            get_package_share_directory('kybot_brain'), 'launch', 'kybot_brain.launch.py'])),
        launch_arguments={'end_effector_mode': LaunchConfiguration('end_effector_mode')}.items())
    aiui = IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
        get_package_share_directory('robot_aiui'), 'launch', 'robot_aiui.launch.py'])))
    return LaunchDescription([
        DeclareLaunchArgument('end_effector_mode', default_value='twofinger', choices=[
            'twofinger', 'softtouch', 'linkerhand', 'polish']),
        brain, aiui,
    ])

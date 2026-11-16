from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('my_elite_robot_cell_control'), 'launch', 'start_robot.launch.py'])),
        launch_arguments={
            'cs_type': 'cs66',
            'robot_ip': LaunchConfiguration('robot_ip'),
            'local_ip': LaunchConfiguration('local_ip'),
            'launch_rviz': 'false',
            'headless_mode': 'true',
            'use_fake_hardware': 'false',
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_robot')))
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('percipio_camera'), 'launch', 'percipio_camera.launch.py'])),
        launch_arguments={
            'device_ip': '',
            'color_resolution': '1280x960',
            'depth_resolution': '1280x960',
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_camera')))
    aruco = Node(package='kybot_grasp', executable='handeye_aruco', output='screen', parameters=[{
        'marker_size': LaunchConfiguration('marker_size'),
        'marker_id': LaunchConfiguration('marker_id'),
    }])
    calibration = IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('easy_handeye2'), 'launch', 'elite_handeye_calibrate.launch.py'])))
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.212'),
        DeclareLaunchArgument('local_ip', default_value='192.168.1.102'),
        DeclareLaunchArgument('start_robot', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('marker_size', default_value='0.123'),
        DeclareLaunchArgument('marker_id', default_value='0'),
        robot,
        camera,
        aruco,
        calibration,
    ])

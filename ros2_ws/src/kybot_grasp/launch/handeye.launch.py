"""Start the KYBOT CS66 eye-in-hand calibration workflow."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('my_elite_robot_cell_control'), 'launch', 'start_robot.launch.py'])),
        launch_arguments={
            'cs_type': 'cs66',
            'robot_ip': LaunchConfiguration('robot_ip'),
            'local_ip': LaunchConfiguration('local_ip'),
            'launch_rviz': LaunchConfiguration('launch_rviz'),
            'headless_mode': LaunchConfiguration('headless_mode'),
            'use_fake_hardware': LaunchConfiguration('use_fake_hardware'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_robot')))
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('percipio_camera'), 'launch', 'percipio_camera.launch.py'])),
        launch_arguments={
            'device_ip': LaunchConfiguration('camera_ip'),
            'color_resolution': '1280x960',
            'depth_enable': 'false',
            'depth_registration_enable': 'false',
            'point_cloud_enable': 'false',
            'color_point_cloud_enable': 'false',
            # The RGB stream at 3 FPS fits the shared 100 Mb/s robot link.
            'frame_rate_control': 'true',
            'frame_rate': '3.0',
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_camera')))
    aruco = Node(
        package='kybot_grasp',
        executable='handeye_aruco',
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_aruco')),
        parameters=[{
            'marker_size': ParameterValue(LaunchConfiguration('marker_size'), value_type=float),
            'marker_id': ParameterValue(LaunchConfiguration('marker_id'), value_type=int),
            'marker_dict': ParameterValue(LaunchConfiguration('marker_dict'), value_type=str),
        }],
    )
    calibration = IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('easy_handeye2'), 'launch', 'elite_handeye_calibrate.launch.py'])))
    bool_choices = ['true', 'false']
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.212', description='CS66 控制柜 IP'),
        DeclareLaunchArgument('camera_ip', default_value='192.168.1.171', description='Percipio 相机 IP'),
        DeclareLaunchArgument('local_ip', default_value='192.168.1.102', description='Jetson 有线网口 IP'),
        DeclareLaunchArgument('start_robot', default_value='true', choices=bool_choices,
                              description='启动 CS66 驱动。复用已运行的驱动时设为 false。'),
        DeclareLaunchArgument('start_camera', default_value='true', choices=bool_choices,
                              description='启动标定相机。复用已运行的相机时设为 false。'),
        DeclareLaunchArgument('start_aruco', default_value='true', choices=bool_choices,
                              description='启动 ArUco 检测。复用已运行的检测节点时设为 false。'),
        DeclareLaunchArgument('launch_rviz', default_value='false', choices=bool_choices,
                              description='随机械臂驱动打开 RViz。'),
        DeclareLaunchArgument('headless_mode', default_value='false', choices=bool_choices,
                              description='设为 true 时由驱动下发 External Control 脚本。'),
        DeclareLaunchArgument('use_fake_hardware', default_value='false', choices=bool_choices,
                              description='使用模拟 CS66 检查启动流程。'),
        DeclareLaunchArgument('marker_size', default_value='0.123', description='ArUco 黑色方块边长，单位为米。'),
        DeclareLaunchArgument('marker_id', default_value='0', description='要检测的 ArUco 标记 ID。'),
        DeclareLaunchArgument('marker_dict', default_value='DICT_6X6_250', description='ArUco 标记字典。'),
        robot,
        camera,
        aruco,
        calibration,
    ])

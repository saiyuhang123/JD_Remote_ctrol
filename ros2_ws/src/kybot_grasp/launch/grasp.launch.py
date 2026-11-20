from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('my_elite_robot_cell_control'), 'launch', 'start_robot.launch.py'])),
        launch_arguments={
            'cs_type': 'cs66', 'robot_ip': LaunchConfiguration('robot_ip'),
            'local_ip': LaunchConfiguration('local_ip'), 'launch_rviz': 'false',
            'headless_mode': 'true',
            'use_fake_hardware': LaunchConfiguration('use_fake_hardware'),
        }.items())
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('percipio_camera'), 'launch', 'percipio_camera.launch.py'])),
        launch_arguments={'device_ip': LaunchConfiguration('camera_ip'), 'color_resolution': '1280x960',
                          'depth_resolution': '1280x960'}.items())
    manager = Node(package='kybot_grasp', executable='kybot_grasp_manager',
                   name='kybot_grasp_manager', output='screen', parameters=[{
                       'auto_probe': LaunchConfiguration('auto_probe'),
                       'target_class': LaunchConfiguration('target_class'),
                       'end_effector': LaunchConfiguration('end_effector'),
                       'perception_mode': LaunchConfiguration('perception_mode'),
                   }])
    polishing = IfCondition(PythonExpression([
        "'", LaunchConfiguration('end_effector'), "' == 'polish'"]))
    polish_app = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('elite_polish_app'), 'launch', 'elite_polish.launch.py'])),
        launch_arguments={'interactive': 'false'}.items(), condition=polishing)
    polish_bridge = Node(package='kybot_brain', executable='polish_bridge',
                         name='elite_polish_bridge', output='screen', condition=polishing)
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.212'),
        DeclareLaunchArgument('camera_ip', default_value='192.168.1.171', description='Percipio 相机 IP'),
        DeclareLaunchArgument('local_ip', default_value='0.0.0.0',
                              description='0.0.0.0 使用驱动连接机械臂时的本地地址'),
        DeclareLaunchArgument('use_fake_hardware', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('auto_probe', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('target_class', default_value='apple'),
        DeclareLaunchArgument('end_effector', default_value='auto', choices=[
            'auto', 'linkerhand', 'two_finger', 'soft_touch', 'polish']),
        DeclareLaunchArgument('perception_mode', default_value='auto', choices=['auto', 'rgbd'],
                              description='rgbd 使用灵巧手的 YOLO 深度定位。auto 按夹爪选择。'),
        robot, camera, manager, polish_app, polish_bridge,
    ])

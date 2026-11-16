"""
Elite CS66 机器人 + Percipio 相机(camport_ros2) + ArUco 手眼标定 (Eye-in-Hand)

用法:
  终端1: 机械臂驱动
    ros2 launch eli_cs_robot_driver elite_control.launch.py robot_ip:=192.168.1.212 cs_type:=cs66

  终端2: 相机（分辨率必须与实际抓取时一致，标定结果绑定该组内参）
    ros2 launch percipio_camera percipio_camera.launch.py color_resolution:=1280x960 depth_resolution:=1280x960

  终端3: ArUco 检测 + TF
    ros2 run kybot_grasp handeye_aruco

  终端4: 标定服务
    ros2 launch easy_handeye2 elite_handeye_calibrate.launch.py

  采集/计算/保存 (任意终端):
    ros2 service call /easy_handeye2/calibration/take_sample easy_handeye2_msgs/srv/TakeSample
    ros2 service call /easy_handeye2/calibration/compute_calibration easy_handeye2_msgs/srv/ComputeCalibration
    ros2 service call /easy_handeye2/calibration/save_calibration easy_handeye2_msgs/srv/SaveCalibration
"""

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    handeye_server = Node(
        package='easy_handeye2',
        executable='handeye_server',
        name='handeye_server',
        parameters=[{
            'name': 'elite_cs66_handeye',
            'calibration_type': 'eye_in_hand',
            'tracking_base_frame': 'camera_color_optical_frame',
            'tracking_marker_frame': 'aruco_marker_frame',
            'robot_base_frame': 'base',
            'robot_effector_frame': 'tool0',
        }],
    )
    handeye_rqt_calibrator = Node(
        package='easy_handeye2',
        executable='rqt_calibrator.py',
        name='handeye_rqt_calibrator',
        # rqt 插件发现有缓存，老缓存里没有本插件，必须强制重新扫描
        arguments=['--force-discover'],
        parameters=[{
            'name': 'elite_cs66_handeye',
            'calibration_type': 'eye_in_hand',
            'tracking_base_frame': 'camera_color_optical_frame',
            'tracking_marker_frame': 'aruco_marker_frame',
            'robot_base_frame': 'base',
            'robot_effector_frame': 'tool0',
        }],
    )
    return LaunchDescription([handeye_server, handeye_rqt_calibrator])

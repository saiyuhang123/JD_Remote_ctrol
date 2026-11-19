"""
Elite CS66 机器人 + Percipio 相机(camport_ros2) + ArUco 手眼标定 (Eye-in-Hand)

加载工作区后，可以用下面的入口一键启动驱动、相机、ArUco 和 rqt。
    ros2 launch kybot_grasp handeye.launch.py

坐标系说明（重要）：
  本仓库用 start_robot.launch.py 起机械臂时，tf_prefix = cs_type + "_" = "cs66_"，
  所以 URDF 里的坐标系是 cs66_base_link / cs66_tool0（不是 base / tool0）。
  如果直接用 eli_cs_robot_driver elite_control.launch.py 起（tf_prefix 为空），
  则是 base_link / tool0 —— 那种情况请覆盖参数：
      robot_base_frame:=base_link robot_effector_frame:=tool0

用法:
  终端1: 机械臂驱动（推荐用这个，坐标系与 joint_jog_gui 一致）
    ros2 launch my_elite_robot_cell_control start_robot.launch.py \
        robot_ip:=192.168.1.212 cs_type:=cs66 launch_rviz:=true

  终端2启动标定相机。RGB 分辨率需与抓取时一致，标定时只采 RGB，以减轻百兆链路负载。
    ros2 launch percipio_camera percipio_camera.launch.py \
        color_resolution:=1280x960 depth_enable:=false depth_registration_enable:=false \
        point_cloud_enable:=false color_point_cloud_enable:=false \
        frame_rate_control:=true frame_rate:=3.0

  终端3: ArUco 检测 + TF（需要图形界面，SSH 时加 DISPLAY=:0）
    ros2 run kybot_grasp handeye_aruco --ros-args -p marker_size:=0.123

  终端4: 标定服务 + rqt
    ros2 launch easy_handeye2 elite_handeye_calibrate.launch.py

  摆位辅助（可选，摆机械臂到不同姿态）
    ros2 run kybot_grasp joint_jog_gui

  采集/计算/保存 (任意终端):
    ros2 service call /easy_handeye2/calibration/take_sample easy_handeye2_msgs/srv/TakeSample
    ros2 service call /easy_handeye2/calibration/compute_calibration easy_handeye2_msgs/srv/ComputeCalibration
    ros2 service call /easy_handeye2/calibration/save_calibration easy_handeye2_msgs/srv/SaveCalibration

  导出给抓取程序（写入 kybot_grasp/config/hand_eye_result.json）:
    ros2 run kybot_grasp handeye_export

配套标记图（打印后黑方块边长必须等于 marker_size）:
    ros2_ws/src/kybot_grasp/config/aruco_ref_id0_6x6_250.png
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    calibration_name = LaunchConfiguration('calibration_name')
    tracking_base_frame = LaunchConfiguration('tracking_base_frame')
    tracking_marker_frame = LaunchConfiguration('tracking_marker_frame')
    robot_base_frame = LaunchConfiguration('robot_base_frame')
    robot_effector_frame = LaunchConfiguration('robot_effector_frame')

    common_params = {
        'name': calibration_name,
        'calibration_type': 'eye_in_hand',
        'tracking_base_frame': tracking_base_frame,
        'tracking_marker_frame': tracking_marker_frame,
        'robot_base_frame': robot_base_frame,
        'robot_effector_frame': robot_effector_frame,
    }

    handeye_server = Node(
        package='easy_handeye2',
        executable='handeye_server',
        name='handeye_server',
        parameters=[common_params],
    )
    handeye_rqt_calibrator = Node(
        package='easy_handeye2',
        executable='rqt_calibrator.py',
        name='handeye_rqt_calibrator',
        # rqt 插件发现有缓存，老缓存里没有本插件，必须强制重新扫描
        arguments=['--force-discover'],
        parameters=[common_params],
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'calibration_name', default_value='elite_cs66_handeye',
            description='标定结果文件名（保存为 ~/.ros2/easy_handeye2/calibrations/<name>.calib）'),
        DeclareLaunchArgument(
            'robot_base_frame', default_value='cs66_base_link',
            description='机械臂基座坐标系；用 elite_control.launch.py 起驱动时改成 base_link'),
        DeclareLaunchArgument(
            'robot_effector_frame', default_value='cs66_tool0',
            description='末端法兰坐标系（URDF 的 tool0）；空 tf_prefix 时改成 tool0'),
        DeclareLaunchArgument(
            'tracking_base_frame', default_value='camera_color_optical_frame',
            description='相机光学坐标系，由 percipio_camera 发布'),
        DeclareLaunchArgument(
            'tracking_marker_frame', default_value='aruco_marker_frame',
            description='ArUco 标记坐标系，由 handeye_aruco 发布'),
        handeye_server, handeye_rqt_calibrator,
    ])

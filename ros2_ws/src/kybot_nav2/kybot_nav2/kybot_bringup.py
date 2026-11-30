import os
import shutil
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import tf_transformations


def existing_file(value, label):
    path = Path(value).expanduser()
    if not value or not path.is_file():
        raise ValueError(f'{label}文件不存在：{value!r}')
    return str(path.resolve())


def transform(translation, rpy):
    matrix = tf_transformations.euler_matrix(*rpy)
    matrix[:3, 3] = translation
    return matrix


def static_tf(matrix, parent, child):
    x, y, z = matrix[:3, 3]
    qx, qy, qz, qw = tf_transformations.quaternion_from_matrix(matrix)
    arguments = []
    for key, value in zip(('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'),
                          (x, y, z, qx, qy, qz, qw)):
        arguments += ['--' + key, str(float(value))]
    arguments += ['--frame-id', parent, '--child-frame-id', child]
    return Node(package='tf2_ros', executable='static_transform_publisher',
                name=f'tf_{parent}_to_{child}', arguments=arguments, output='screen')


def share(package):
    return Path(get_package_share_directory(package))


def enabled(args, name):
    return args.get(name, 'false').lower() == 'true'


def reject_recorded_routes(args):
    if enabled(args, 'enable_recorded_routes'):
        raise ValueError('KYBOT 仅启用普通 Nav2 点位巡航和返航，不支持录制路网')


def sensor_nodes(lidar_config):
    scan_parameters = {
        'frame_name': 'laser_fe',
        'topic_name': 'scan_fe',
        'service_name': 'HinsfeSrv',
        'laser_type': 2,
        'laser_ip': '192.168.1.88',
        'port': 8080,
        'use_udp': False,
        'synctype': False,
        'block_enable': False,
        'change_param': True,
        'angle_increment': '0.100',
        'spin_frequency_Hz': 25,
        'noise_filter_level': 1,
        'start_angle': -30.0,
        'end_angle': 30.0,
        'offset_angle': 0.0,
        'shadows_filter_level': 0,
        'shadows_filter_max_angle': 175.0,
        'shadows_filter_min_angle': 5.0,
        'shadows_filter_neighbors': 1,
        'shadows_filter_window': 5,
        'shadows_filter_traverse_step': 1,
    }
    return [
        Node(package='hi_ros2', executable='hi_ros2_node', name='hi_ros2_node',
             parameters=[scan_parameters], remappings=[('scan_fe', '/scan')], output='screen'),
        Node(package='rslidar_sdk', executable='rslidar_sdk_node', name='rslidar_sdk_node',
             parameters=[{'config_path': existing_file(lidar_config, '速腾配置')}], output='screen'),
        Node(package='rs_to_velodyne', executable='rs_to_velodyne', name='rs_to_velodyne', output='screen'),
        Node(package='wit_ros2_imu', executable='wit_ros2_imu', name='imuDriverNode',
             parameters=[{'port': '/dev/ttyIMU', 'baudrate': 921600, 'use_sim_time': False}], output='log'),
    ]


def base_nodes(args, use_ekf=True):
    nodes = []
    if enabled(args, 'start_sensors'):
        nodes += sensor_nodes(args['lidar_config'])
    if enabled(args, 'start_chassis'):
        nodes.append(Node(package='yhs_can_control', executable='yhs_can_control_node',
                          name='yhs_can_control_node',
                          parameters=[str(share('kybot_nav2')/'config/kybot/can.yaml')], output='screen'))
    if enabled(args, 'enable_control'):
        nodes.append(Node(package='kybot_nav2', executable='kybot_cmd_vel_bridge',
                          name='kybot_cmd_vel_bridge',
                          parameters=[str(share('kybot_nav2')/'config/kybot/control.yaml')], output='screen'))
    if enabled(args, 'enable_control') or enabled(args, 'enable_patrol'):
        mux = 'twist_mux_patrol.yaml' if enabled(args, 'enable_patrol') else 'twist_mux.yaml'
        nodes.append(Node(package='twist_mux', executable='twist_mux', name='twist_mux',
                          parameters=[str(share('kybot_nav2')/'config/kybot'/mux)],
                          remappings=[('cmd_vel_out', '/cmd_vel')], output='screen'))
    description = (share('yhs_chassis_description')/'urdf/MK-mid.urdf').read_text()
    nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                      name='robot_state_publisher',
                      parameters=[{'robot_description': description, 'use_sim_time': False}], output='screen'))
    nodes += [
        static_tf(transform([0.7295, 0.0, 0.1885], [0.0, 0.0, 0.0]),
                          'base_link', 'laser_fe'),
        static_tf(transform([0.2, 0.0, 0.5], [0.0, 0.0, 0.0]),
                          'base_link', 'velodyne'),
    ]
    if use_ekf:
        nodes.append(Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                          parameters=[str(share('kybot_nav2')/'config/kybot/ekf.yaml'),
                                      {'use_sim_time': False}], output='screen'))
    return nodes


def prepare_fastlio_output(value):
    if not value:
        raise ValueError('FAST-LIO 建图需要 pcd_map:=/绝对路径/site.pcd')
    output = Path(value).expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    stamp = f'{datetime.now():%Y%m%d_%H%M%S}'
    for path in (output, output.with_suffix('.validation.json')):
        if path.exists():
            backup = path.with_name(f'{path.stem}_{stamp}{path.suffix}')
            shutil.copy2(path, backup)
    return output


def fastlio_nodes(args, mapping):
    nav_share = share('kybot_nav2')
    profile = nav_share/'config/kybot'/('fastlio_mapping.yaml' if mapping else 'fastlio_localization.yaml')
    parameters = {
        'use_sim_time': False,
        'lio_odom_frame': 'lio_odom',
        'lio_body_frame': 'imu_link',
        'broadcast_lio_frame': True,
        'odom_source': 'lio' if mapping else args.get('odom_source', 'lio'),
        'base_from_body_translation': [0.0, 0.0, 0.0],
        'base_from_body_quaternion': [0.0, 0.0, 0.0, 1.0],
        'initial_base_z': 0.0,
        'gravity_aid.enable': False,
    }
    nodes = []
    if mapping:
        output = prepare_fastlio_output(args.get('pcd_map', ''))
        raw_output = output.with_name(f'{output.stem}_fastlio_raw{output.suffix}')
        parameters['map_file_path'] = str(raw_output)
        nodes.append(Node(package='fastlio_loop_closure', executable='live_loop_closure',
                          name='fastlio_loop_closure', output='screen',
                          additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '3'},
                          parameters=[{
                              'use_sim_time': False,
                              'output_map_path': str(output),
                              'keyframe_distance': 0.8,
                              'keyframe_angle_deg': 10.0,
                              'keyframe_max_gap_sec': 2.0,
                              'stationary_distance': 0.12,
                              'stationary_angle_deg': 2.0,
                              'search_radius': 12.0,
                              'min_time_diff_sec': 60.0,
                              'min_index_diff': 30,
                              'submap_half_window': 3,
                              'overlap_spacing_m': 1.0,
                              'map_voxel': 0.10,
                          }]))
    else:
        map_path = Path(existing_file(args['pcd_map'], '定位 PCD 地图'))
        if map_path.stat().st_size == 0:
            raise ValueError(f'定位 PCD 地图为空：{map_path}')
        parameters['map_file_path'] = str(map_path)
    nodes.append(Node(package='fast_lio_localization', executable='fastlio_mapping',
                      name='fast_lio_mapping', parameters=[str(profile), parameters], output='screen',
                      remappings=[('/map_save', '/fastlio/raw_map_save')] if mapping else []))
    if not mapping:
        for executable, name in [('global_map_publisher.py', 'global_map_publisher'),
                                 ('global_localization.py', 'global_localization'),
                                 ('transform_fusion.py', 'transform_fusion')]:
            nodes.append(Node(package='fast_lio_localization', executable=executable, name=name,
                              parameters=[str(profile), parameters], output='screen',
                              additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '2'}))
    return nodes


def nav2_nodes(map_yaml, amcl=False, params_file=None, odom_topic='/odometry/filtered',
               precision_parking=False):
    nav_share = share('kybot_nav2')
    params = existing_file(params_file, 'Nav2 参数') if params_file else str(nav_share/'config/kybot/nav2.yaml')
    nodes = [Node(package='nav2_map_server', executable='map_server', name='map_server',
                  parameters=[params, {'yaml_filename': existing_file(map_yaml, 'Nav2 栅格地图'),
                                       'use_sim_time': False}], output='screen')]
    localization_names = ['map_server']
    if amcl:
        nodes.append(Node(package='nav2_amcl', executable='amcl', name='amcl',
                          parameters=[str(nav_share/'config/kybot/amcl.yaml'),
                                      {'use_sim_time': False}], output='screen'))
        localization_names.append('amcl')
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_localization',
                      parameters=[{'use_sim_time': False, 'autostart': True,
                                   'node_names': localization_names, 'bond_timeout': 15.0}], output='screen'))
    names = []
    for package, executable in [('nav2_controller', 'controller_server'),
                                ('nav2_smoother', 'smoother_server'),
                                ('nav2_planner', 'planner_server'),
                                ('nav2_behaviors', 'behavior_server'),
                                ('nav2_bt_navigator', 'bt_navigator'),
                                ('nav2_waypoint_follower', 'waypoint_follower'),
                                ('nav2_velocity_smoother', 'velocity_smoother')]:
        remappings = []
        overrides = {'odom_topic': odom_topic}
        if executable in ('controller_server', 'behavior_server'):
            remappings = [('cmd_vel', '/cmd_vel_nav')]
        elif executable == 'velocity_smoother':
            remappings = [('cmd_vel', '/cmd_vel_nav'), ('cmd_vel_smoothed', '/cmd_vel_auto')]
        if executable == 'controller_server' and precision_parking:
            overrides.update({
                'goal_checker.xy_goal_tolerance': 0.15,
                'goal_checker.yaw_goal_tolerance': 0.26179939,
            })
        nodes.append(Node(package=package, executable=executable, name=executable,
                          parameters=[params, overrides],
                          remappings=remappings, output='screen'))
        names.append(executable)
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_navigation',
                      parameters=[{'use_sim_time': False, 'autostart': True,
                                   'node_names': names, 'bond_timeout': 15.0}], output='screen'))
    return nodes


def patrol_nodes(args, odom_topic='/odometry/filtered', precision_parking=False):
    if not enabled(args, 'enable_patrol'):
        return []
    launch = share('robot_patrol')/'launch/patrol.launch.py'
    return [
        # 多视角拍照需要云台停转占用服务。云台自转默认关闭。
        Node(package='kybot_nav2', executable='ptz_patrol', name='ptz_patrol',
             parameters=[{'enabled': False}], output='screen'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch)),
            launch_arguments={'enable_recorded_routes': 'false', 'enable_guard': 'true',
                              'start_deepseek_vision': 'false',
                              'enable_precision_parking': 'true' if precision_parking else 'false',
                              'precision_parking_approach_distance':
                                  args.get('precision_parking_approach_distance', '1.5'),
                              'odom_topic': odom_topic}.items()),
    ]


def polish_nodes(args):
    if not enabled(args, 'enable_polish'):
        return []
    # robot_platform=kybot 只选择这些 KYBOT 入口，不会隐式启用打磨；
    # 仅 enable_polish=true 时加载 CS66 应用和服务桥接，默认不影响巡检。
    launch = share('elite_polish_app')/'launch/elite_polish.launch.py'
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch)),
            launch_arguments={'interactive': 'false'}.items()),
        Node(package='kybot_brain', executable='polish_bridge',
             name='elite_polish_bridge', output='screen'),
    ]


def backend_nodes(args, backend, mapping):
    nav_share = share('kybot_nav2')
    if backend == 'slam_toolbox':
        if not mapping:
            return []
        return [Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                     parameters=[str(nav_share/'config/kybot/slam_toolbox_mapping.yaml'),
                                 {'use_sim_time': False}], output='screen')]
    if backend != 'cartographer':
        raise ValueError(f'未知 KYBOT 2D 后端：{backend}')
    arguments = ['-configuration_directory', str(nav_share/'config/kybot/cartographer')]
    if mapping:
        arguments += ['-configuration_basename', 'mapping_2d.lua']
    else:
        state = existing_file(args['map_file'] + '.pbstream', 'Cartographer 序列化地图')
        arguments += ['-configuration_basename', 'localization_2d.lua', '-load_state_filename', state]
    nodes = [Node(package='cartographer_ros', executable='cartographer_node', name='cartographer_node',
                  parameters=[{'use_sim_time': False}], arguments=arguments,
                  remappings=[('scan', '/scan'), ('odom', '/odometry/filtered'), ('imu', '/imu/data')],
                  output='screen')]
    if mapping:
        nodes.append(Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
                          name='cartographer_occupancy_grid_node', parameters=[{'use_sim_time': False}],
                          arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'], output='screen'))
    return nodes


def rviz_node(args, mapping, backend):
    if not enabled(args, 'rviz'):
        return []
    project = Path(os.environ.get('ROBOT_PROJECT_ROOT') or Path.home()/'Remote_ctrol').expanduser()
    rviz_share = project/'desktop_ui/config/rviz'
    if mapping:
        config = rviz_share/'mapping_2d.rviz'
    else:
        name = {'fastlio': 'navigation_fastlio.rviz', 'slam_toolbox': 'navigation_amcl.rviz',
                'cartographer': 'navigation.rviz'}[backend]
        config = rviz_share/name
    if backend == 'fastlio' and mapping:
        config = share('fast_lio_localization')/'rviz/fastlio.rviz'
    return [Node(package='rviz2', executable='rviz2', arguments=['-d', str(config)],
                 parameters=[{'use_sim_time': False}], output='screen')]


def configure_fastlio(context, mapping):
    args = context.launch_configurations
    reject_recorded_routes(args)
    odom_source = args.get('odom_source', 'lio')
    if not mapping and odom_source != 'lio':
        raise ValueError('KYBOT FAST-LIO 定位导航固定使用 lio（FAST-LIO 自身 odom → base_link）')
    nodes = base_nodes(args, use_ekf=mapping) + fastlio_nodes(args, mapping)
    precision_parking = (not mapping and enabled(args, 'enable_patrol')
                         and enabled(args, 'enable_precision_parking'))
    if not mapping:
        nodes += nav2_nodes(args['map'], params_file=args.get('nav2_params'),
                            odom_topic='/Odometry', precision_parking=precision_parking)
    if precision_parking:
        nodes.append(Node(
            package='kybot_precision_parking', executable='precision_parking',
            parameters=[{'pcd_map': existing_file(args['pcd_map'], '定位 PCD 地图')}],
            output='screen',
        ))
    # 巡检到点和 guard 停稳检查需要 YHS 实测车速，位姿仍由 FAST-LIO 的 TF 提供。
    nodes += patrol_nodes(args, odom_topic='/odom', precision_parking=precision_parking)
    nodes += polish_nodes(args)
    nodes += rviz_node(args, mapping, 'fastlio')
    return nodes


def configure_2d(context, backend=None, mapping=False):
    args = context.launch_configurations
    backend = backend or args['backend']
    reject_recorded_routes(args)
    if mapping:
        project = Path(os.environ.get('ROBOT_PROJECT_ROOT') or Path.home()/'Remote_ctrol').expanduser()
        (project/'maps'/backend).mkdir(parents=True, exist_ok=True)
    nodes = base_nodes(args) + backend_nodes(args, backend, mapping)
    if not mapping:
        nodes += nav2_nodes(args['map'], amcl=backend == 'slam_toolbox',
                            params_file=args.get('nav2_params'))
    nodes += patrol_nodes(args)
    nodes += polish_nodes(args)
    nodes += rviz_node(args, mapping, backend)
    return nodes

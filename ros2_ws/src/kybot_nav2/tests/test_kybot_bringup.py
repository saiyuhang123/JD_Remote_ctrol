import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from kybot_nav2 import kybot_bringup as kybot


SRC = Path(__file__).resolve().parents[1]


@pytest.fixture
def launch_env(monkeypatch, tmp_path):
    lidar = tmp_path/'lidar.yaml'
    lidar.write_text('config: true\n')
    urdf = tmp_path/'yhs_chassis_description/urdf/MK-mid.urdf'
    urdf.parent.mkdir(parents=True)
    urdf.write_text('<robot name="kybot"><link name="base_link"/></robot>')

    def fake_share(package):
        if package == 'kybot_nav2':
            return SRC
        if package == 'yhs_chassis_description':
            return urdf.parents[1]
        return tmp_path/package

    monkeypatch.setattr(kybot, 'share', fake_share)
    monkeypatch.setattr(kybot, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(kybot, 'IncludeLaunchDescription',
                        lambda source, **kwargs: {'include': source, **kwargs})
    args = {
        'lidar_config': str(lidar),
        'start_sensors': 'true',
        'start_chassis': 'true',
        'enable_control': 'true',
        'enable_patrol': 'false',
        'enable_recorded_routes': 'false',
        'rviz': 'false',
    }
    return args


def context(args):
    return SimpleNamespace(launch_configurations=args)


def test_base_pipeline_uses_yhs_native_scan_and_one_ekf(launch_env):
    nodes = kybot.base_nodes(launch_env)
    names = {node.get('name') for node in nodes}
    assert {'yhs_can_control_node', 'kybot_cmd_vel_bridge', 'hi_ros2_node',
            'rs_to_velodyne', 'ekf_filter_node'} <= names
    assert not any('jd03' in str(node.get('name', '')) for node in nodes)
    assert sum(node.get('package') == 'robot_localization' for node in nodes) == 1
    scan = next(node for node in nodes if node.get('name') == 'hi_ros2_node')
    assert scan['remappings'] == [('scan_fe', '/scan')]
    imu = next(node for node in nodes if node.get('name') == 'imuDriverNode')
    assert imu['output'] == 'log'
    assert not any(node.get('package') == 'pointcloud_to_laserscan' for node in nodes)


def test_fastlio_mapping_uses_kybot_32_line_config_and_loop_closure(launch_env, tmp_path):
    args = launch_env | {'pcd_map': str(tmp_path/'maps/site.pcd')}
    nodes = kybot.configure_fastlio(context(args), mapping=True)
    assert any(node.get('name') == 'fastlio_loop_closure' for node in nodes)
    fastlio = next(node for node in nodes if node.get('name') == 'fast_lio_mapping')
    assert fastlio['remappings'] == [('/map_save', '/fastlio/raw_map_save')]
    config = yaml.safe_load((SRC/'config/kybot/fastlio_mapping.yaml').read_text())
    preprocess = config['/**']['ros__parameters']['preprocess']
    assert preprocess['scan_line'] == 32
    assert preprocess['timestamp_unit'] == 2
    assert not any(node.get('name') == 'map_server' for node in nodes)


def test_fastlio_navigation_uses_own_odometry_without_ekf(launch_env, tmp_path):
    pcd = tmp_path/'map.pcd'
    pcd.write_bytes(b'pcd')
    grid = tmp_path/'map.yaml'
    grid.write_text('image: map.pgm\n')
    args = launch_env | {'pcd_map': str(pcd), 'map': str(grid), 'odom_source': 'lio'}
    nodes = kybot.configure_fastlio(context(args), mapping=False)
    names = {node.get('name') for node in nodes}
    assert {'global_map_publisher', 'global_localization', 'transform_fusion', 'map_server'} <= names
    assert 'amcl' not in names
    assert 'lio_odometry' not in names
    assert 'ekf_filter_node' not in names
    assert 'ptz_patrol' not in names
    fusion = next(node for node in nodes if node.get('name') == 'transform_fusion')
    assert fusion['parameters'][1]['odom_source'] == 'lio'
    for name in ('controller_server', 'velocity_smoother'):
        node = next(node for node in nodes if node.get('name') == name)
        assert node['parameters'][1]['odom_topic'] == '/Odometry'
    patrol_nodes = kybot.configure_fastlio(
        context(args | {'enable_patrol': 'true'}), mapping=False)
    ptz_nodes = [node for node in patrol_nodes if node.get('name') == 'ptz_patrol']
    assert len(ptz_nodes) == 1
    assert ptz_nodes[0]['package'] == 'kybot_nav2'
    assert ptz_nodes[0]['executable'] == 'ptz_patrol'
    assert ptz_nodes[0]['parameters'] == [{'enabled': False}]
    patrol = next(node for node in patrol_nodes if 'include' in node)
    assert dict(patrol['launch_arguments'])['odom_topic'] == '/odom'
    with pytest.raises(ValueError, match='FAST-LIO 自身'):
        kybot.configure_fastlio(context(args | {'odom_source': 'wheel_imu'}), mapping=False)


def test_slam_toolbox_mapping_and_amcl_navigation_are_distinct(launch_env, tmp_path):
    mapping = kybot.configure_2d(context(launch_env), 'slam_toolbox', mapping=True)
    assert sum(node.get('name') == 'slam_toolbox' for node in mapping) == 1
    assert not any(node.get('name') == 'amcl' for node in mapping)
    grid = tmp_path/'map.yaml'
    grid.write_text('image: map.pgm\n')
    navigation = kybot.configure_2d(context(launch_env | {'map': str(grid)}),
                                    'slam_toolbox', mapping=False)
    assert sum(node.get('name') == 'amcl' for node in navigation) == 1
    assert not any(node.get('name') == 'slam_toolbox' for node in navigation)


def test_cartographer_mapping_and_pure_localization_use_separate_state(launch_env, tmp_path):
    mapping = kybot.configure_2d(context(launch_env), 'cartographer', mapping=True)
    cartographer = next(node for node in mapping if node.get('name') == 'cartographer_node')
    assert 'mapping_2d.lua' in cartographer['arguments']
    assert any(node.get('name') == 'cartographer_occupancy_grid_node' for node in mapping)
    state = tmp_path/'map.pbstream'
    state.write_bytes(b'state')
    grid = tmp_path/'map.yaml'
    grid.write_text('image: map.pgm\n')
    args = launch_env | {'map': str(grid), 'map_file': str(tmp_path/'map')}
    navigation = kybot.configure_2d(context(args), 'cartographer', mapping=False)
    cartographer = next(node for node in navigation if node.get('name') == 'cartographer_node')
    assert 'localization_2d.lua' in cartographer['arguments']
    assert str(state) in cartographer['arguments']
    assert not any(node.get('name') == 'amcl' for node in navigation)


def test_launch_context_selects_2d_backend(launch_env):
    nodes = kybot.configure_2d(context(launch_env | {'backend': 'cartographer'}), mapping=True)
    assert any(node.get('name') == 'cartographer_node' for node in nodes)


def test_kybot_patrol_uses_nav2_mux_and_guard(launch_env, tmp_path):
    grid = tmp_path/'map.yaml'
    grid.write_text('image: map.pgm\n')
    args = launch_env | {'map': str(grid), 'enable_patrol': 'true'}
    nodes = kybot.configure_2d(context(args), 'slam_toolbox', mapping=False)
    mux = next(node for node in nodes if node.get('name') == 'twist_mux')
    assert mux['parameters'][0].endswith('twist_mux_patrol.yaml')
    assert mux['remappings'] == [('cmd_vel_out', '/cmd_vel')]
    smoother = next(node for node in nodes if node.get('name') == 'velocity_smoother')
    assert ('cmd_vel_smoothed', '/cmd_vel_auto') in smoother['remappings']
    patrol = next(node for node in nodes if 'include' in node)
    arguments = dict(patrol['launch_arguments'])
    assert arguments['enable_recorded_routes'] == 'false'
    assert arguments['enable_guard'] == 'true'
    assert arguments['start_deepseek_vision'] == 'false'
    assert arguments['odom_topic'] == '/odometry/filtered'


def test_kybot_rejects_recorded_routes(launch_env):
    with pytest.raises(ValueError, match='录制路网'):
        kybot.configure_2d(context(launch_env | {'enable_recorded_routes': 'true'}),
                           'slam_toolbox', mapping=False)


def test_kybot_rslidar_config_is_installed_with_the_adapter():
    config_path = SRC/'config/kybot/rslidar.yaml'
    config = yaml.safe_load(config_path.read_text())
    driver = config['lidar'][0]['driver']
    assert driver['lidar_type'] == 'RSHELIOS'
    assert driver['msop_port'] == 6699
    assert config['lidar'][0]['ros']['ros_send_point_cloud_topic'] == '/rslidar_points'


def test_kybot_ackermann_steering_preserves_reverse_sign():
    script = SRC/'kybot_nav2/kybot_cmd_vel_bridge.py'
    spec = importlib.util.spec_from_file_location('kybot_cmd_vel_bridge', script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    forward = module.steering_degrees(0.2, 0.2, 0.6, 45.0)
    reverse = module.steering_degrees(-0.2, 0.2, 0.6, 45.0)
    assert forward > 0
    assert reverse == -forward
    assert module.steering_degrees(0.0, 0.2, 0.6, 45.0) == 0.0

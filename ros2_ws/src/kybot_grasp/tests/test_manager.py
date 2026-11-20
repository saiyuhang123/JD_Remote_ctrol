from types import SimpleNamespace

import pytest
import rclpy
from rclpy.parameter import Parameter

from kybot_grasp import manager as manager_module


class FakeGripper:
    def __init__(self, ready):
        self.ready = ready

    def detect(self):
        return self.ready


def run_probe(monkeypatch, ready_names, mode='auto', *, soft_touch_unavailable=False):
    manager = manager_module.GripperManager(parameter_overrides=[
        Parameter('auto_probe', value=False), Parameter('probe_timeout_sec', value=0.0),
        Parameter('end_effector', value=mode),
    ])
    monkeypatch.setattr(manager, 'ensure_driver', lambda name: None)
    def make_gripper(name, _node):
        if soft_touch_unavailable and name == 'soft_touch':
            return SimpleNamespace(detect=lambda: None, last_error='设备未连接')
        return FakeGripper(name in ready_names)

    monkeypatch.setattr(manager_module, 'create_gripper', make_gripper)
    started = []
    monkeypatch.setattr(manager, 'start_tasks', lambda: started.append(manager.selected))
    manager.start_probe()
    manager._worker.join(timeout=3.0)
    assert not manager._worker.is_alive()
    return manager, started


@pytest.mark.parametrize('name', ['linkerhand', 'two_finger', 'soft_touch'])
def test_unique_gripper_response_selects_and_starts(monkeypatch, name):
    rclpy.init()
    manager = None
    try:
        manager, started = run_probe(monkeypatch, {name})
        assert manager.selected == name
        assert manager.detected_grippers == (name,)
        assert started == [name]
        assert not manager.busy
    finally:
        if manager is not None:
            manager.destroy_node()
        rclpy.shutdown()


def test_multiple_gripper_responses_are_rejected(monkeypatch):
    rclpy.init()
    manager = None
    try:
        manager, started = run_probe(monkeypatch, {'linkerhand', 'two_finger'})
        assert not manager.selected
        assert manager.detected_grippers == ('linkerhand', 'two_finger')
        assert not started
        assert '末端冲突' in manager.message
    finally:
        if manager is not None:
            manager.destroy_node()
        rclpy.shutdown()


def test_completed_detection_without_grippers_starts_polish(monkeypatch):
    rclpy.init()
    manager = None
    try:
        manager, started = run_probe(monkeypatch, set())
        assert manager.selected == 'polish'
        assert started == ['polish']
        assert not manager.detected_grippers
    finally:
        if manager is not None:
            manager.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize(('ready_names', 'selected'), [
    (set(), ''), ({'two_finger'}, 'two_finger'),
])
def test_unfinished_soft_touch_probe_does_not_start_polish(monkeypatch, ready_names, selected):
    rclpy.init()
    manager = None
    try:
        manager, started = run_probe(monkeypatch, ready_names, soft_touch_unavailable=True)
        assert manager.selected == selected
        assert started == ([selected] if selected else [])
        if not selected:
            assert '柔触试压未完成：设备未连接' in manager.message
    finally:
        if manager is not None:
            manager.destroy_node()
        rclpy.shutdown()


def test_completed_probe_with_insufficient_pressure_change_finishes():
    results = iter([False])
    gripper = SimpleNamespace(detect=lambda: next(results))
    manager = SimpleNamespace(_closing=False,
                              get_parameter=lambda _name: SimpleNamespace(value=8.0))

    assert manager_module.GripperManager.wait_detected(manager, gripper) is False


def test_explicit_gripper_mode_does_not_fall_back_to_polish(monkeypatch):
    rclpy.init()
    manager = None
    try:
        manager, started = run_probe(monkeypatch, set(), mode='two_finger')
        assert not manager.selected
        assert not started
        assert '未检测到夹爪响应' in manager.message
    finally:
        if manager is not None:
            manager.destroy_node()
        rclpy.shutdown()


def test_polish_starts_its_backend_instead_of_grasp_tasks(monkeypatch):
    rclpy.init()
    manager = manager_module.GripperManager(parameter_overrides=[Parameter('auto_probe', value=False)])
    commands = {}

    def record_process(key, command):
        commands[key] = command
        process = SimpleNamespace(poll=lambda: 0)
        manager.processes[key] = process
        return process

    try:
        manager.selected = 'polish'
        monkeypatch.setattr(manager, 'node_present', lambda _name: False)
        monkeypatch.setattr(manager, 'start_process', record_process)
        manager.start_tasks()
        assert commands == {
            'polish_core': ['ros2', 'launch', 'elite_polish_app', 'elite_polish.launch.py', 'interactive:=false'],
            'polish_bridge': ['ros2', 'run', 'kybot_brain', 'polish_bridge'],
        }
    finally:
        manager.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize(('perception_mode', 'node_mode'), [
    ('rgbd', 'linkerhand'),
    ('auto', 'two_finger'),
])
def test_two_finger_can_choose_rgbd_perception(monkeypatch, perception_mode, node_mode):
    rclpy.init()
    manager = manager_module.GripperManager(parameter_overrides=[
        Parameter('auto_probe', value=False),
        Parameter('perception_mode', value=perception_mode),
    ])
    commands = {}

    def record_process(key, command):
        commands[key] = command
        manager.processes[key] = SimpleNamespace(poll=lambda: 0)

    try:
        manager.selected = 'two_finger'
        monkeypatch.setattr(manager, 'start_process', record_process)
        manager.start_tasks()
        assert commands['perception'][-4:] == ['--target-class', 'apple', '--mode', node_mode]
        assert commands['grasp_main'][-5:] == ['--gripper', 'two_finger', '--target-class', 'apple', '--headless']
    finally:
        manager.destroy_node()
        rclpy.shutdown()

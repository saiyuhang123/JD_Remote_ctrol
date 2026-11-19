from types import SimpleNamespace

import pytest
import rclpy
from rclpy.parameter import Parameter

from kybot_grasp import manager as manager_module


class FakeGripper:
    def __init__(self, ready):
        self.ready = ready

    def wait_ready(self, timeout):
        return self.ready


def run_probe(monkeypatch, ready_names):
    manager = manager_module.GripperManager(parameter_overrides=[Parameter('auto_probe', value=False)])
    monkeypatch.setattr(manager, 'ensure_driver', lambda name: None)
    monkeypatch.setattr(manager_module, 'create_gripper',
                        lambda name, node: FakeGripper(name in ready_names))
    started = []
    monkeypatch.setattr(manager, 'start_tasks', lambda: started.append(manager.selected))
    manager.start_probe()
    manager._worker.join(timeout=3.0)
    assert not manager._worker.is_alive()
    return manager, started


def test_unique_gripper_response_selects_and_starts(monkeypatch):
    rclpy.init()
    manager = None
    try:
        manager, started = run_probe(monkeypatch, {'two_finger'})
        assert manager.selected == 'two_finger'
        assert started == ['two_finger']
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
        assert not started
        assert '拒绝自动选择' in manager.message
    finally:
        if manager is not None:
            manager.destroy_node()
        rclpy.shutdown()


def test_no_gripper_response_does_not_start_tasks(monkeypatch):
    rclpy.init()
    manager = None
    try:
        manager, started = run_probe(monkeypatch, set())
        assert not manager.selected
        assert not started
        assert '未检测到夹爪响应' in manager.message
    finally:
        if manager is not None:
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

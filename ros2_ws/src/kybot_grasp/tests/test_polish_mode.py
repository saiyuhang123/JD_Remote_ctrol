import rclpy
from rclpy.parameter import Parameter

from kybot_grasp.manager import GripperManager


def test_polish_mode_never_probes_grippers():
    rclpy.init()
    manager = None
    try:
        manager = GripperManager(parameter_overrides=[
            Parameter('auto_probe', value=False),
            Parameter('end_effector', value='polish'),
        ])
        manager.ensure_driver = lambda _name: (_ for _ in ()).throw(
            AssertionError('打磨模式不得启动夹爪驱动'))
        manager.start_probe()
        manager._worker.join(timeout=2.0)
        assert not manager._worker.is_alive()
        assert manager.selected == 'polish'
        assert not manager.busy
        assert not manager.processes
        assert not manager.task_processes
    finally:
        if manager is not None:
            manager.destroy_node()
        rclpy.shutdown()

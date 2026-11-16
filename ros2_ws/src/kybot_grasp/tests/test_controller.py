from types import SimpleNamespace

import numpy as np

from kybot_grasp.grasp_controller import YoloGrasp
from kybot_grasp.grasp_workflow import GraspPhase


def make_controller(name='two_finger'):
    return YoloGrasp(robot=object(), gripper=SimpleNamespace(name=name),
                     configure_ros=False)


def test_controller_accepts_business_inputs_without_ros_callbacks():
    controller = make_controller()
    controller.update_target([0.3, -0.1, 0.2], [0.0, 0.0, 0.0, 1.0])
    controller.update_force([1.0, 2.0, 3.0])
    np.testing.assert_array_equal(controller.latest_target, [0.3, -0.1, 0.2])
    np.testing.assert_array_equal(controller.latest_force, [1.0, 2.0, 3.0])
    assert controller._observe_pose() == list(
        controller.workflow.observation_poses[0])


def test_grasp_hold_keeps_holding_state():
    controller = make_controller()
    controller._run_grasp = lambda release_after: (True, '抓取完成')
    assert controller.grasp(release_after=False) == (True, '抓取完成')
    assert controller.run_state.phase == GraspPhase.HOLDING


def test_failed_grasp_records_failure():
    controller = make_controller()
    controller._run_grasp = lambda release_after: (False, '无目标')
    assert controller.grasp() == (False, '无目标')
    assert controller.run_state.phase == GraspPhase.FAILED
    assert controller.run_state.message == '无目标'

import numpy as np
import pytest

from kybot_grasp.grasp_workflow import GraspPhase, GraspRunState, workflow_for
from kybot_grasp.target_state import TargetState


def test_three_workflows_keep_their_distinct_policies():
    linkerhand = workflow_for('linkerhand')
    two_finger = workflow_for('two_finger')
    soft_touch = workflow_for('soft_touch')
    assert linkerhand.observation_poses == (linkerhand.home2_joints,)
    assert two_finger.home2_joints == linkerhand.home2_joints
    assert two_finger.observation_poses == (two_finger.home2_joints,)
    assert not linkerhand.alternate_observation_poses
    assert not two_finger.alternate_observation_poses
    assert not soft_touch.alternate_observation_poses
    assert not linkerhand.joint_space_motion
    assert two_finger.joint_space_motion
    assert soft_touch.joint_space_motion
    assert two_finger.side_approach
    assert not linkerhand.require_grasp_confirmation
    assert two_finger.require_grasp_confirmation
    assert soft_touch.require_grasp_confirmation
    assert soft_touch.top_down_reshoot
    assert soft_touch.pressure_confirmation
    assert soft_touch.force_dive_total > two_finger.force_dive_total
    assert soft_touch.home_joints != two_finger.home_joints


def test_unknown_workflow_fails_explicitly():
    with pytest.raises(ValueError):
        workflow_for('unknown')


def test_target_state_rejects_stale_data_and_returns_a_copy():
    state = TargetState(clock=lambda: 10.0)
    state.update([1.0, 2.0, 3.0], [0.0, 0.0, 0.0, 1.0])
    result = state.fresh_position(max_age=5.0, now=14.0)
    np.testing.assert_array_equal(result, [1.0, 2.0, 3.0])
    result[0] = 99.0
    np.testing.assert_array_equal(state.position, [1.0, 2.0, 3.0])
    assert state.fresh_position(max_age=5.0, now=16.0) is None
    state.clear()
    assert state.position is None
    assert state.quaternion is None


def test_run_state_records_success_and_failure():
    state = GraspRunState()
    state.start()
    assert state.phase == GraspPhase.OBSERVING
    state.advance(GraspPhase.APPROACHING)
    state.finish(False, 'no contact')
    assert state.phase == GraspPhase.FAILED
    assert state.message == 'no contact'

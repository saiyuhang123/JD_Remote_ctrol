import numpy as np

from kybot_grasp import yolo_grasp
from kybot_grasp import yolo_grasp_perception


def test_grasp_and_perception_share_upright_world_axis():
    np.testing.assert_array_equal(yolo_grasp.V_UP_IN_BASE, [0.0, 0.0, 1.0])
    np.testing.assert_array_equal(yolo_grasp_perception.V_UP_IN_BASE, [0.0, 0.0, 1.0])
    np.testing.assert_array_equal(yolo_grasp.WORLD_X_IN_BASE, [1.0, 0.0, 0.0])
    np.testing.assert_array_equal(yolo_grasp.WORLD_Y_IN_BASE, [0.0, 1.0, 0.0])


def test_packaged_paths_do_not_use_original_workspace():
    assert '/home/nvidia/Documents/elite_robot_ws' not in yolo_grasp.HAND_EYE_JSON
    assert '/home/nvidia/Documents/elite_robot_ws' not in yolo_grasp_perception.HAND_EYE_JSON

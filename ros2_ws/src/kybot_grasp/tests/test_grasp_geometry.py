import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from kybot_grasp.grasp_geometry import (
    nearest_vertical_down_rotation, select_grasp_rotation)


UP = np.array([0.0, 0.0, 1.0])
X = np.array([1.0, 0.0, 0.0])
Y = np.array([0.0, 1.0, 0.0])


def test_soft_touch_rotation_preserves_yaw_and_points_down():
    current = Rotation.from_euler('z', 37, degrees=True).as_matrix()
    result = nearest_vertical_down_rotation(current, UP)
    np.testing.assert_allclose(result[:, 2], [0.0, 0.0, -1.0], atol=1e-9)
    yaw = Rotation.from_matrix(result).as_euler('xyz', degrees=True)[2]
    assert yaw == pytest.approx(37)
    np.testing.assert_allclose(result.T @ result, np.eye(3), atol=1e-9)


def test_two_finger_rotation_is_perpendicular_to_bottle_axis():
    bottle = Rotation.from_euler('z', 30, degrees=True).as_quat()
    current = Rotation.from_euler('z', 20, degrees=True).as_matrix()
    result = select_grasp_rotation(
        'two_finger', np.eye(3), current, bottle, UP, X, Y)
    bottle_x = Rotation.from_quat(bottle).as_matrix()[:, 0]
    assert abs(float(result[:, 1] @ bottle_x)) < 1e-9
    np.testing.assert_allclose(result[:, 2], [0.0, 0.0, -1.0], atol=1e-9)


def test_missing_orientation_falls_back_to_current_downward_yaw():
    current = (Rotation.from_euler('x', 180, degrees=True).as_matrix()
               @ Rotation.from_euler('z', 65, degrees=True).as_matrix())
    result = select_grasp_rotation(
        'two_finger', np.eye(3), current, None, UP, X, Y)
    np.testing.assert_allclose(result, current)


def test_soft_touch_requires_current_orientation():
    with pytest.raises(ValueError):
        select_grasp_rotation(
            'soft_touch', np.eye(3), None, None, UP, X, Y)

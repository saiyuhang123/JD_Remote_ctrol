import math

import pytest

from kybot_precision_parking.trajectory import (
    Pose, approach_speed, braking_distance, plan_path, pose_error, pursuit_curvature,
)


def bearing(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def test_plan_uses_actual_heading_and_goal_heading():
    start = Pose(0.0, -0.15, math.radians(12))
    goal = Pose(1.0, 0.0, 0.0)
    path = plan_path(start, goal, 0.8, 2.5)
    assert path.points[0] == (start.x, start.y)
    assert path.points[-1] == (goal.x, goal.y)
    assert bearing(*path.points[:2]) == pytest.approx(start.yaw, abs=0.02)
    assert bearing(*path.points[-2:]) == pytest.approx(goal.yaw, abs=0.02)
    assert all(a[0] < b[0] for a, b in zip(path.points, path.points[1:]))
    assert path.project(start) == (0.0, 0.0)
    assert path.project(goal) == (path.length, 0.0)
    assert path.lookahead(path.length + 0.3) == pytest.approx((1.3, 0.0))


@pytest.mark.parametrize('goal', [Pose(-1, 0, 0), Pose(0.05, 0.3, 0), Pose(3, 0, 0)])
def test_rejects_unsupported_forward_paths(goal):
    with pytest.raises(ValueError):
        plan_path(Pose(0, 0, 0), goal, 0.8, 2.5)


def test_turn_and_braking_limits():
    assert pursuit_curvature(Pose(0, 0, 0), (0.2, 0.2), 0.8) == 1.25
    with pytest.raises(ValueError):
        pursuit_curvature(Pose(0, 0, 0), (-0.1, 0), 0.8)
    assert approach_speed(1.0, 0.1, 0.04, 0.35) == 0.1
    assert approach_speed(0.04, 0.1, 0.04, 0.35) == 0.04
    assert braking_distance(0.1, 0.2, 0.25) == pytest.approx(0.04)


def test_error_reports_in_goal_frame_and_wraps_heading():
    goal = Pose(0.9, 0.4, math.pi - 0.01)
    pose = Pose(0.9, 0.5, -math.pi + 0.01)
    assert pose_error(pose, goal) == pytest.approx((0.001, -0.1, 0.02), abs=0.00001)

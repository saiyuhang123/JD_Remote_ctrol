import math
from types import SimpleNamespace

import pytest
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose

from robot_patrol.engine import ControlFlags
from robot_patrol.nav2_client import Nav2Driver, quaternion_to_yaw
from robot_patrol.precision_parking_driver import PrecisionParkingDriver


def make_driver(monkeypatch, nav_state='SUCCEEDED', parking_state='SUCCEEDED'):
    driver = object.__new__(PrecisionParkingDriver)
    driver.approach_distance = 1.5
    driver.map_frame = 'map'
    clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: PoseStamped().header.stamp))
    driver.node = SimpleNamespace(get_clock=lambda: clock)
    sent = []

    def navigate(_driver, step, flags, _status):
        goal = NavigateToPose.Goal()
        goal.pose.pose.position.x, goal.pose.pose.position.y = step.x, step.y
        driver.prepare_goal(step, goal, flags)
        sent.append(('nav', goal))
        return nav_state

    monkeypatch.setattr(Nav2Driver, 'navigate', navigate)
    driver.parking = SimpleNamespace(
        wait_for_server=lambda **kwargs: True,
        send_goal_async=lambda goal, **kwargs: sent.append(('park', goal)),
    )
    driver._run_goal = lambda *_: parking_state
    return driver, sent


@pytest.mark.parametrize('action', ['photo', 'grasp', 'place', 'polish'])
def test_precision_parking_sends_coarse_and_final_poses(monkeypatch, action):
    driver, sent = make_driver(monkeypatch)
    step = SimpleNamespace(x=2.0, y=3.0, yaw=math.pi / 2, action=action, point_name='A')
    assert driver.navigate(step, ControlFlags(), lambda **_: None) == 'SUCCEEDED'
    assert [item[0] for item in sent] == ['nav', 'park']
    coarse, final = sent[0][1].pose, sent[1][1].pose
    assert coarse.pose.position.x == pytest.approx(2.0)
    assert coarse.pose.position.y == pytest.approx(1.5)
    assert final.header.frame_id == 'map'
    assert (final.pose.position.x, final.pose.position.y) == (2.0, 3.0)
    assert quaternion_to_yaw(final.pose.orientation) == pytest.approx(math.pi / 2)
    assert driver.current_nav_goal_id == ''


@pytest.mark.parametrize('action', ['none', ''])
def test_arrival_only_drives_to_saved_goal_without_parking(monkeypatch, action):
    driver, sent = make_driver(monkeypatch)
    driver.parking = None
    step = SimpleNamespace(x=2.0, y=3.0, yaw=math.pi / 2, action=action, point_name='A')
    assert driver.navigate(step, ControlFlags(), lambda **_: None) == 'SUCCEEDED'
    assert [item[0] for item in sent] == ['nav']
    position = sent[0][1].pose.pose.position
    assert (position.x, position.y) == (step.x, step.y)


@pytest.mark.parametrize('action,nav_state,parking_state,expected,goals', [
    ('grasp', 'ABORTED', 'SUCCEEDED', 'ABORTED', ['nav']),
    ('place', 'SUCCEEDED', 'ABORTED', 'PARKING_ABORTED', ['nav', 'park']),
    ('polish', 'SUCCEEDED', 'REJECTED', 'PARKING_REJECTED', ['nav', 'park']),
    ('photo', 'SUCCEEDED', 'CANCEL_UNCONFIRMED', 'PARKING_CANCEL_UNCONFIRMED', ['nav', 'park']),
])
def test_precision_parking_gates_actions(monkeypatch, action, nav_state, parking_state, expected, goals):
    driver, sent = make_driver(monkeypatch, nav_state, parking_state)
    step = SimpleNamespace(x=2.0, y=3.0, yaw=0.0, action=action, point_name='A')
    assert driver.navigate(step, ControlFlags(), lambda **_: None) == expected
    assert [item[0] for item in sent] == goals


@pytest.mark.parametrize('action,pose,expected', [
    ('photo', (2.03, 3.0, math.radians(3)), 'OK'),
    ('photo', (2.13, 3.0, 0.0), 'PARKING_OFF_POINT'),
    ('grasp', (2.0, 3.0, math.radians(6)), 'PARKING_OFF_POINT'),
    ('place', (2.13, 3.0, 0.0), 'PARKING_OFF_POINT'),
    ('polish', (2.0, 3.0, math.radians(6)), 'PARKING_OFF_POINT'),
    ('none', (2.13, 3.0, 0.0), 'OK'),
])
def test_precision_parking_rechecks_final_pose_before_actions(monkeypatch, action, pose, expected):
    driver, _ = make_driver(monkeypatch)
    step = SimpleNamespace(x=2.0, y=3.0, yaw=0.0, action=action)
    monkeypatch.setattr(Nav2Driver, 'settle', lambda *_: ('OK', pose))
    assert driver.settle(step, ControlFlags(), lambda **_: None) == (expected, pose)

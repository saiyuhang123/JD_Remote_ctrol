from contextlib import nullcontext
from types import SimpleNamespace

import numpy as np
import pytest

from kybot_grasp import grasp_controller, motion_confirmation
from kybot_grasp.grasp_controller import YoloGrasp
from kybot_grasp.grasp_workflow import GraspPhase


def make_controller(name='two_finger'):
    return YoloGrasp(robot=object(), gripper=SimpleNamespace(name=name),
                     configure_ros=False)

@pytest.fixture(autouse=True)
def use_temporary_home_poses(tmp_path, monkeypatch):
    monkeypatch.setattr(grasp_controller, 'HOME_POSES_FILE', tmp_path / 'home_poses.json')


@pytest.mark.parametrize('feedback, expected, detail', [
    ('stopped', True, '已保存观察 Home2'),
    ('moving', False, '未停稳'),
    ('stale', False, '反馈缺失或过期'),
])
def test_save_home2_only_records_fresh_stopped_joints(monkeypatch, feedback, expected, detail):
    controller = make_controller('soft_touch')
    starting_workflow = controller.workflow
    joints = (0.1, -0.2, -0.3, -0.4, 0.5, 0.6)
    now = 10.0
    stamp = 0

    def sleep(duration):
        nonlocal now, stamp
        now += duration
        stamp += 1
        velocities = (0.1 if feedback == 'moving' else 0.0,) * 6
        controller.motion_feedback.record(
            'joints', joints, velocities, stamp, source_age=1.0 if feedback == 'stale' else 0.0)

    clock = SimpleNamespace(monotonic=lambda: now, sleep=sleep)
    monkeypatch.setattr(grasp_controller, 'time', clock)
    monkeypatch.setattr(motion_confirmation, 'time', clock)
    success, message = controller.save_home_pose('home2')

    assert success is expected
    assert detail in message
    if expected:
        assert controller.workflow.home_joints == starting_workflow.home_joints
        assert controller._observe_pose() == list(joints)
        assert controller.home_poses.load('soft_touch').home2_joints == joints
    else:
        assert controller.workflow == starting_workflow
        assert not controller.home_poses.path.exists()


def test_controller_accepts_business_inputs_without_ros_callbacks():
    controller = make_controller()
    controller.update_target([0.3, -0.1, 0.2], [0.0, 0.0, 0.0, 1.0])
    controller.update_force([1.0, 2.0, 3.0])
    np.testing.assert_array_equal(controller.latest_target, [0.3, -0.1, 0.2])
    np.testing.assert_array_equal(controller.latest_force, [1.0, 2.0, 3.0])
    assert controller._observe_pose() == list(
        controller.workflow.observation_poses[0])


@pytest.mark.parametrize('tool,force_delta,expect_contact', [
    ('soft_touch', (8.0, 0.0, 0.0), False),
    ('soft_touch', (0.0, 0.0, 8.0), False),
    ('soft_touch', (8.0, 0.0, -4.9), False),
    ('soft_touch', (0.0, 0.0, -5.0), True),
    ('linkerhand', (8.0, 0.0, 0.0), True),
])
def test_slow_descent_contact_for_each_end_effector(monkeypatch, tool, force_delta, expect_contact):
    controller = make_controller(tool)
    baseline = np.array([2.0, -3.0, 1.0])
    controller._force_baseline = lambda: baseline
    controller.update_force(baseline + force_delta)
    controller.robot = SimpleNamespace(get_tcp_pose=lambda: ([0.5, 0.0, 0.4], None))
    controller.move_keep_orientation = lambda *_args, **_kwargs: True
    stops = []
    controller.send_stopj = lambda: stops.append('stopj')
    controller.send_stopl = lambda: stops.append('stopl')
    monkeypatch.setattr(grasp_controller, 'MotionCheck',
                        lambda *_args, **_kwargs: SimpleNamespace(poll=lambda: 'done'))
    monkeypatch.setattr(grasp_controller, 'time',
                        SimpleNamespace(time=lambda: 0.0, sleep=lambda _seconds: None))

    # 法兰 Z 朝下，负的法兰 Z 分量才代表世界系向上的力。
    result = controller.force_guided_descend(
        -grasp_controller.V_UP_IN_BASE, grasp_controller.FORCE_DIVE_STEP,
        contact_dir_flange=np.array([0.0, 0.0, -1.0]),
        joint_space=controller.workflow.joint_space_motion,
        upward_contact_threshold=controller.workflow.upward_contact_threshold)

    assert result is expect_contact
    expected_stop = 'stopj' if tool == 'soft_touch' else 'stopl'
    assert stops == ([expected_stop] if expect_contact else [])


def test_two_finger_grasp_hold_returns_home2():
    controller = make_controller()
    moves = []

    def detect_target(_timeout):
        controller.update_target([0.7, 0.0, 0.25], [0.0, 0.0, 0.0, 1.0])
        return True

    controller._get_backend = lambda: 'yolo'
    controller._set_perception = lambda _enabled: True
    controller._wait_target = detect_target
    controller._grasp_impl = lambda: (True, '抓取完成')
    controller.send_movej = lambda goal: moves.append(tuple(goal))
    controller.wait_motion_done = lambda **_kwargs: True
    controller.spin = lambda *_args: None

    assert controller.grasp(release_after=False) == (True, '抓取完成')
    assert controller.run_state.phase == GraspPhase.HOLDING
    assert moves == [controller.workflow.home2_joints] * 2


@pytest.mark.parametrize('tool,length', [
    ('linkerhand', 0.13), ('soft_touch', 0.19), ('two_finger', 0.15),
])
@pytest.mark.parametrize('failure', [None, 'home2', 'no_bottle', 'unreachable', 'motion', 'open'])
def test_place_releases_only_at_confirmed_bottle_offset(tool, length, failure):
    controller = make_controller(tool)
    events = []
    home2 = controller.workflow.home2_joints
    tcp = np.eye(4)
    tcp[2, 3] = length
    home2_pos, rotation = grasp_controller.cs66_forward_kinematics(home2)
    target = home2_pos + rotation @ tcp[:3, 3] + [0.02, 0.0, 0.0]

    def locate():
        events.append('detect')
        if failure == 'no_bottle':
            return None, '未检测到 bottle'
        return (np.array([2.0, 0.0, 0.0]) if failure == 'unreachable' else target), ''

    def send(joints):
        events.append('home2' if tuple(joints) == home2 else 'move')
        if events[-1] == 'move':
            position, rotation = grasp_controller.cs66_forward_kinematics(joints)
            np.testing.assert_allclose(position + rotation @ tcp[:3, 3], target, atol=0.003)

    def wait(target_joints, **_kwargs):
        is_home2 = tuple(target_joints) == home2
        events.append('home2_feedback' if is_home2 else 'position_feedback')
        return failure != ('home2' if is_home2 else 'motion')

    controller.ros = SimpleNamespace(
        placement=nullcontext, find_placement_target=locate,
        begin_placement_release=lambda: events.append('release_gate'))
    controller.gripper.tcp_transform = tcp
    controller.gripper.last_error = '无张开反馈'
    controller.gripper.open = lambda: events.append('open') or failure != 'open'
    controller.spin = lambda *_args: None
    controller.send_movej = send
    controller.wait_motion_done = wait

    success, _ = controller.place()
    assert success is (failure is None)
    expected = ['home2', 'home2_feedback']
    if failure != 'home2':
        expected += ['detect']
    if failure in (None, 'motion', 'open'):
        expected += ['move', 'position_feedback']
    if failure in (None, 'open'):
        expected += ['release_gate', 'open']
    assert events == expected


def test_failed_grasp_records_failure():
    controller = make_controller()
    controller._run_grasp = lambda release_after: (False, '无目标')
    assert controller.grasp() == (False, '无目标')
    assert controller.run_state.phase == GraspPhase.FAILED
    assert controller.run_state.message == '无目标'


def test_grasp_closes_perception_after_missing_enable_confirmation():
    controller = make_controller('linkerhand')
    calls = []

    def switch_perception(enabled):
        calls.append(enabled)
        return not enabled

    controller._get_backend = lambda: 'yolo'
    controller._set_perception = switch_perception
    controller.send_movej = lambda _goal: None
    controller.wait_motion_done = lambda **_kwargs: True
    controller.spin = lambda *_args: None
    controller._wait_target = lambda _timeout: pytest.fail('capture started without enable confirmation')

    success, message = controller.grasp(release_after=False)

    assert not success and '未收到感知开启确认' in message
    assert calls == [True, False]


@pytest.mark.parametrize('guard_status', ['done', 'triggered'])
def test_two_finger_approaches_along_positive_x(monkeypatch, guard_status):
    controller = make_controller('two_finger')
    controller.robot = SimpleNamespace(get_joint_positions=lambda: controller.workflow.home2_joints)
    moves, close_at = [], []

    def close():
        close_at.append(len(moves))
        return True

    controller.gripper = SimpleNamespace(
        name='two_finger', grasp_offset_world=np.zeros(3), tool_length=0.12,
        open=lambda: True, close=close, close_delay=0, is_grasping=lambda: True)
    controller.spin = lambda *_args: None
    controller.send_movej = lambda joints, **_kwargs: moves.append(joints)
    controller.wait_motion_done = lambda **_kwargs: True
    controller._force_baseline = lambda: np.zeros(3)
    controller.wait_motion_done_force_guarded = lambda *_args, **_kwargs: guard_status
    controller.update_target([0.791, -0.068, 0.24], [0.0, 0.0, 0.0, 1.0])
    monkeypatch.setattr(grasp_controller, 'time', SimpleNamespace(sleep=lambda _delay: None))

    success, message = controller._grasp_impl()

    pos, rot = grasp_controller.cs66_forward_kinematics(moves[0])
    np.testing.assert_allclose(pos, [0.551, -0.068, 0.24], atol=0.001)
    np.testing.assert_allclose(rot[:, 2], [1.0, 0.0, 0.0], atol=0.001)
    np.testing.assert_allclose(rot[:, 1], [0.0, 1.0, 0.0], atol=0.001)
    if guard_status == 'triggered':
        assert not success and '力保护' in message
        assert controller._suppress_auto_home
        assert len(moves) == 2 and not close_at
        return
    assert success and close_at == [5]
    positions = [grasp_controller.cs66_forward_kinematics(goal)[0] for goal in moves[:5]]
    np.testing.assert_allclose(positions, np.linspace(pos, [0.671, -0.068, 0.24], 5), atol=0.001)
    assert moves[5:] == moves[3::-1]

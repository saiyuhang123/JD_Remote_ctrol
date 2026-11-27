from threading import Lock
from types import SimpleNamespace

import pytest

from kybot_grasp import grasp_ros_interface, motion_confirmation
from kybot_grasp.grasp_ros_interface import ArmStopped, GraspRosInterface


class FakeRobot:
    def __init__(self):
        self.services = {}
        self.subscriptions = {}

    def create_publisher(self, *_args):
        return SimpleNamespace(publish=lambda _message: None)

    def create_subscription(self, _type, name, callback, _qos, **_kwargs):
        self.subscriptions[name] = callback

    def create_client(self, *_args):
        return SimpleNamespace()

    def create_service(self, _type, name, callback, callback_group=None):
        self.services[name] = callback


def test_existing_topics_and_services_remain_registered():
    robot = FakeRobot()
    controller = SimpleNamespace(robot=robot, gripper=SimpleNamespace(name='two_finger'))
    GraspRosInterface(controller)
    assert set(robot.services) == {
        '/yolo_grasp/grasp', '/yolo_grasp/grasp_hold', '/yolo_grasp/open',
        '/yolo_grasp/close', '/yolo_grasp/home', '/yolo_grasp/home2',
        '/yolo_grasp/stow', '/yolo_grasp/ready', '/yolo_grasp/place', '/yolo_grasp/status',
        '/yolo_grasp/at_home', '/yolo_grasp/cancel_place',
        '/yolo_grasp/two_finger/save_home', '/yolo_grasp/two_finger/save_home2',
    }
    assert set(robot.subscriptions) == {
        '/target_object_pose', '/qwen/perception_done',
        '/force_torque_sensor_broadcaster/wrench',
        '/joint_states', '/tcp_pose_broadcaster/pose',
        '/elite_arm/emergency_stopped', '/yolo/placement_target',
    }


def test_pose_service_saves_only_while_arm_command_slot_is_idle():
    robot = FakeRobot()
    saved = []

    def save_pose(pose):
        saved.append(pose)
        return True, 'saved'

    controller = SimpleNamespace(
        robot=robot, gripper=SimpleNamespace(name='soft_touch'), command_lock=Lock(),
        save_home_pose=save_pose)
    GraspRosInterface(controller)
    callback = robot.services['/yolo_grasp/soft_touch/save_home2']
    with controller.command_lock:
        response = callback(None, SimpleNamespace())
        assert not response.success
        assert not saved
    response = callback(None, SimpleNamespace())
    assert response.success
    assert saved == ['home2']


def test_arm_emergency_stop_blocks_grasp_and_script_resend():
    robot = FakeRobot()
    controller = SimpleNamespace(
        robot=robot, gripper=SimpleNamespace(name='two_finger'), command_lock=Lock())
    interface = GraspRosInterface(controller)
    stopped = robot.subscriptions['/elite_arm/emergency_stopped']
    stopped(SimpleNamespace(data=True))
    stopped(SimpleNamespace(data=False))

    for service in ('home', 'grasp_hold', 'open'):
        result = robot.services['/yolo_grasp/' + service](None, SimpleNamespace())
        assert result.success is False
        assert '软件急停保持中' in result.message
    with pytest.raises(ArmStopped):
        interface.publish_script('motion would follow')
    interface.resend_external_script()


def test_grasp_service_cannot_confirm_success_after_emergency_stop():
    robot = FakeRobot()
    controller = SimpleNamespace(
        robot=robot, gripper=SimpleNamespace(name='two_finger'), command_lock=Lock())
    robot.get_logger = lambda: SimpleNamespace(info=lambda _message: None)
    GraspRosInterface(controller)

    def interrupted_grasp(**_kwargs):
        robot.subscriptions['/elite_arm/emergency_stopped'](SimpleNamespace(data=True))
        return True, '动作结束'

    controller.grasp = interrupted_grasp
    result = robot.services['/yolo_grasp/grasp_hold'](None, SimpleNamespace())
    assert result.success is False
    assert '软件急停保持中' in result.message


def test_cancel_place_blocks_motion_and_release_before_acknowledging():
    robot = FakeRobot()
    controller = SimpleNamespace(robot=robot, gripper=SimpleNamespace(name='two_finger'))
    interface = GraspRosInterface(controller)
    scripts = []
    interface.script_pub = SimpleNamespace(publish=lambda msg: scripts.append(msg.data))
    cancel = robot.services['/yolo_grasp/cancel_place']
    assert not cancel(None, SimpleNamespace()).success
    with pytest.raises(ArmStopped, match='放置已取消'):
        with interface.placement():
            assert cancel(None, SimpleNamespace()).success
            with pytest.raises(ArmStopped):
                interface.publish_script('move')
            interface.begin_placement_release()
    assert scripts == ['def prog():\n    stopj(0.5)\nend']
    with interface.placement():
        interface.begin_placement_release()
        assert not cancel(None, SimpleNamespace()).success


@pytest.mark.parametrize('delay, accepted, success, timed_out', [
    (9.7, True, True, False),
    (0.1, False, False, False),
    (16.0, True, False, True),
])
def test_enable_perception_waits_for_a_successful_response(
        monkeypatch, delay, accepted, success, timed_out):
    now = 0.0

    def sleep(seconds):
        nonlocal now
        now += seconds

    monkeypatch.setattr(grasp_ros_interface, 'time',
                        SimpleNamespace(monotonic=lambda: now, sleep=sleep))
    robot = FakeRobot()
    robot.get_logger = lambda: SimpleNamespace(warning=lambda _message: None)
    controller = SimpleNamespace(robot=robot, gripper=SimpleNamespace(name='linkerhand'))
    interface = GraspRosInterface(controller)
    future = SimpleNamespace(done=lambda: now >= delay,
                             result=lambda: SimpleNamespace(success=accepted, message=''))
    sent, removed = [], []

    def call_async(request):
        sent.append(request.data)
        return future

    interface.perception_enable = SimpleNamespace(service_is_ready=lambda: False)
    interface.yolo_perception_enable = SimpleNamespace(
        service_is_ready=lambda: True, call_async=call_async, remove_pending_request=removed.append)

    assert interface.set_perception(True) is success
    assert sent == [True]
    assert removed == ([future] if timed_out else [])


@pytest.mark.parametrize('position,speed,update,success,detail', [
    (0.2, 0.0, True, True, '已在导航 Home 并停稳'),
    (0.0, 0.0, True, False, '未在导航 Home'),
    (0.2, 0.2, True, False, '仍在移动'),
    (0.2, 0.0, False, False, '缺少新鲜有效的六轴关节反馈'),
])
def test_at_home_uses_live_joints_without_sending_motion(
        monkeypatch, position, speed, update, success, detail):
    now = 1.0
    feedback = motion_confirmation.MotionFeedback()

    def sleep(seconds):
        nonlocal now
        now += seconds
        if update:
            feedback.record('joints', [position] * 6, [speed] * 6, round(now * 1e9))

    clock = SimpleNamespace(monotonic=lambda: now, sleep=sleep)
    monkeypatch.setattr(grasp_ros_interface, 'time', clock)
    monkeypatch.setattr(motion_confirmation, 'time', clock)
    feedback.record('joints', [0.2] * 6, [0.0] * 6, 1_000_000_000)
    robot = FakeRobot()
    controller = SimpleNamespace(
        robot=robot, gripper=SimpleNamespace(name='two_finger'), command_lock=Lock(),
        workflow=SimpleNamespace(home_joints=(0.2,) * 6), motion_feedback=feedback)
    GraspRosInterface(controller)
    response = robot.services['/yolo_grasp/at_home'](None, SimpleNamespace())
    assert response.success is success
    assert detail in response.message

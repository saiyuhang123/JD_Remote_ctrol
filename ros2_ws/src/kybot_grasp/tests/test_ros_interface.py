from threading import Lock
from types import SimpleNamespace

from kybot_grasp.grasp_ros_interface import GraspRosInterface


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
        '/yolo_grasp/two_finger/save_home', '/yolo_grasp/two_finger/save_home2',
    }
    assert set(robot.subscriptions) == {
        '/target_object_pose', '/qwen/perception_done',
        '/force_torque_sensor_broadcaster/wrench',
        '/joint_states', '/tcp_pose_broadcaster/pose',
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

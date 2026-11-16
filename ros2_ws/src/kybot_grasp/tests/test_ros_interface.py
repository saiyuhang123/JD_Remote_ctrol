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
    controller = SimpleNamespace(robot=robot)
    GraspRosInterface(controller)
    assert set(robot.services) == {
        '/yolo_grasp/grasp', '/yolo_grasp/grasp_hold', '/yolo_grasp/open',
        '/yolo_grasp/close', '/yolo_grasp/home', '/yolo_grasp/home2',
        '/yolo_grasp/ready', '/yolo_grasp/place', '/yolo_grasp/status',
    }
    assert set(robot.subscriptions) == {
        '/target_object_pose', '/qwen/perception_done',
        '/force_torque_sensor_broadcaster/wrench',
        '/joint_states', '/tcp_pose_broadcaster/pose',
    }

"""Run directly with Python; extract business methods without importing ROS."""

import ast
from contextlib import contextmanager
import importlib.util
import math
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from abc import ABC, abstractmethod

import numpy as np


PACKAGE = Path(__file__).resolve().parents[1] / 'kybot_grasp'
spec = importlib.util.spec_from_file_location('motion_confirmation_tested', PACKAGE / 'motion_confirmation.py')
motion = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = motion
spec.loader.exec_module(motion)


class Clock:
    def __init__(self):
        self.now = 10.0
        self.on_sleep = lambda: None

    def monotonic(self):
        return self.now

    def time(self):
        return self.now

    def sleep(self, duration):
        self.now += duration
        self.on_sleep()


def business_class(path, name, clock, methods=None, **injected):
    """Execute original class/method AST only; no production imports or nodes."""
    tree = ast.parse((PACKAGE / path).read_text(encoding='utf-8'))
    namespace = dict(np=np, time=clock, threading=threading, ABC=ABC, contextmanager=contextmanager,
                     abstractmethod=abstractmethod, MotionCheck=motion.MotionCheck,
                     MotionFeedback=motion.MotionFeedback)
    for node in tree.body:
        if isinstance(node, ast.Assign):
            try:
                value = ast.literal_eval(node.value)
            except (ValueError, TypeError):
                continue
            for target in node.targets:
                if isinstance(target, ast.Name):
                    namespace[target.id] = value
    namespace.update(injected)
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == name)
    if methods is not None:
        cls.body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in methods]
    exec(compile(ast.Module(body=[cls], type_ignores=[]), str(PACKAGE / path), 'exec'), namespace)
    return namespace[name]


def logger():
    return SimpleNamespace(info=lambda *_: None, warn=lambda *_: None, error=lambda *_: None)


class MotionReliabilityTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.patch = patch.object(motion, 'time', self.clock)
        self.patch.start()
        self.addCleanup(self.patch.stop)
        self.feedback = motion.MotionFeedback()
        self.seq = 0

    def frame(self, joints=None, velocities=None, tcp=None, source_age=0.0):
        self.clock.sleep(0.1)
        self.seq += 1
        self.feedback.record('joints', [0.0] * 6 if joints is None else joints,
                             [0.0] * 6 if velocities is None else velocities,
                             self.seq, source_age)
        if tcp is not None:
            self.feedback.record('tcp', tcp, stamp=self.seq, source_age=source_age)

    def settle(self, check, **kwargs):
        for _ in range(8):
            self.frame(**kwargs)
            status = check.poll()
        return status

    def test_stationary_wrong_goal_is_failure(self):
        check = motion.MotionCheck(self.feedback, target_joints=[1.0] * 6)
        self.assertEqual(self.settle(check), 'target_error')

    def test_fresh_goal_and_stopped_velocities_are_required(self):
        check = motion.MotionCheck(self.feedback, target_joints=[0.0] * 6)
        self.assertEqual(self.settle(check, velocities=[0.1] * 6), 'moving')
        self.assertEqual(self.settle(check), 'done')

    def test_tcp_orientation_and_quaternion_sign(self):
        target = ([0.0] * 3, [0.0, 0.0, 0.0, 1.0])
        check = motion.MotionCheck(self.feedback, target_tcp=target)
        self.assertEqual(self.settle(check, tcp=[0, 0, 0, 1, 0, 0, 0]), 'target_error')
        self.assertEqual(self.settle(check, tcp=[0, 0, 0, 0, 0, 0, -1]), 'done')

    def test_frozen_duplicate_old_and_missing_feedback_fail(self):
        check = motion.MotionCheck(self.feedback, target_joints=[0.0] * 6)
        self.assertEqual(check.poll(), 'feedback_stale')
        self.frame()
        self.assertEqual(check.poll(), 'settling')
        for _ in range(8):
            self.clock.sleep(0.1)
            self.feedback.record('joints', [0] * 6, [0] * 6, stamp=self.seq)
            self.assertNotEqual(check.poll(), 'done')
        self.assertEqual(check.poll(), 'feedback_stale')
        self.frame(source_age=2.0)
        self.assertEqual(check.poll(), 'feedback_stale')

    def test_incomplete_velocity_and_nonfinite_goal_fail(self):
        check = motion.MotionCheck(self.feedback, target_joints=[0.0] * 6)
        self.frame(velocities=[])
        self.assertEqual(check.poll(), 'feedback_stale')
        check = motion.MotionCheck(self.feedback, target_joints=[float('nan')] * 6)
        self.assertEqual(check.poll(), 'invalid_target')

    def test_no_target_is_explicit_weak_confirmation(self):
        self.assertEqual(self.settle(motion.MotionCheck(self.feedback)), 'stable_only')
        cls = business_class('grasp_controller.py', 'YoloGrasp', self.clock,
                             methods={'wait_motion_done', '_check_arm_stop'})
        controller = cls.__new__(cls)
        controller.ros = None
        controller.motion_feedback = self.feedback

        def feed():
            self.seq += 1
            self.feedback.record('joints', [0] * 6, [0] * 6, stamp=self.seq)

        self.clock.on_sleep = feed
        self.assertIs(controller.wait_motion_done(2.0, 0.0008), False)
        self.assertEqual(controller.last_motion_status, 'stable_only')
        self.assertIs(controller.wait_motion_done(2.0, target_joints=[0] * 6), True)

    def test_home_helpers_return_failure_and_pass_the_goal(self):
        cls = business_class('grasp_controller.py', 'YoloGrasp', self.clock,
                             methods={'home', 'home2', 'go_ready'})
        controller = cls.__new__(cls)
        controller.workflow = SimpleNamespace(home_joints=[1] * 6, home2_joints=[2] * 6,
                                               observation_label='观察位')
        controller._observe_pose = lambda: [3] * 6
        controller.send_movej = lambda _q: None
        goals = []
        controller.wait_motion_done = lambda **kw: goals.append(kw['target_joints']) or False
        for action in (controller.home, controller.home2, controller.go_ready):
            self.assertIs(action(), False)
        self.assertEqual(goals, [[1] * 6, [2] * 6, [3] * 6])

    def test_services_only_accept_true_and_preserve_failure_reason(self):
        cls = business_class('grasp_ros_interface.py', 'GraspRosInterface', self.clock)
        interface = cls.__new__(cls)
        interface.robot = SimpleNamespace(get_logger=logger)
        gripper = SimpleNamespace(open=lambda: None, close=lambda: None, last_error='无反馈')
        interface.controller = SimpleNamespace(
            gripper=gripper, home=lambda: False, home2=lambda: None, go_ready=lambda: False,
            workflow=SimpleNamespace(observation_label='观察位'), last_motion_error='反馈过期')
        for name in ('_open', '_close', '_home', '_home2', '_ready'):
            response = getattr(interface, name)(None, SimpleNamespace())
            self.assertIs(response.success, False)
            self.assertIn('无反馈' if name in ('_open', '_close') else '反馈过期', response.message)
        gripper.open = lambda: True
        self.assertIs(interface._open(None, SimpleNamespace()).success, True)

    def gripper(self, filename, name):
        base = business_class('grippers/base.py', 'GripperBase', self.clock)
        cls = business_class('grippers/' + filename, name, self.clock, GripperBase=base,
                             finite_vector=motion.finite_vector)
        node = SimpleNamespace(get_logger=logger)
        return cls, node

    def test_two_finger_missing_feedback_and_missing_ack_fail(self):
        cls, node = self.gripper('two_finger.py', 'TwoFingerGripper')
        gripper = cls(node)
        gripper.get_aperture = lambda **_kw: None
        self.assertIs(gripper.wait_opened(), False)
        gripper._close_confirmed = True
        gripper.get_status = lambda **_kw: None
        self.assertIs(gripper.is_grasping(), False)
        readings = iter([(4, 0, 25), None])
        gripper.get_status = lambda **_kw: next(readings)
        self.assertIs(gripper.is_grasping(), False)
        gripper._ensure_clients = lambda: True
        gripper._rc_call = lambda *_args: SimpleNamespace()
        self.assertIs(gripper._call_client(object(), object(), 'accepted'), False)
        gripper._ensure_clients = lambda: False
        self.assertIs(gripper.close(), False)

    def test_two_finger_zero_stale_and_valid_feedback(self):
        cls, node = self.gripper('two_finger.py', 'TwoFingerGripper')
        gripper = cls(node)
        gripper._ensure_clients = lambda: True
        gripper._Getcopen = SimpleNamespace(Request=SimpleNamespace)
        gripper._rc_call = lambda *_args: SimpleNamespace(copen=0.0)
        self.assertIsNone(gripper.get_aperture())

        def delayed(*_args):
            self.clock.sleep(2.0)
            return SimpleNamespace(copen=950.0)

        gripper._rc_call = delayed
        self.assertIsNone(gripper.get_aperture())
        gripper._rc_call = lambda *_args: SimpleNamespace(copen=500.0)
        self.assertEqual(gripper.get_aperture(), 500.0)
        gripper._Getstatus = SimpleNamespace(Request=SimpleNamespace)
        gripper._rc_call = lambda *_args: SimpleNamespace(status=0, error=0, temp=0)
        self.assertIsNone(gripper.get_status())

        def delayed_status(*_args):
            self.clock.sleep(2.0)
            return SimpleNamespace(status=6, error=0, temp=25)

        gripper._rc_call = delayed_status
        self.assertIsNone(gripper.get_status())
        gripper._rc_call = lambda *_args: SimpleNamespace(status=6, error=0, temp=25)
        self.assertIs(gripper.wait_closed(), True)
        gripper._close_confirmed = True
        self.assertIs(gripper.is_grasping(), True)

    def test_two_finger_force_stop_confirms_grasp_at_large_opening(self):
        cls, node = self.gripper('two_finger.py', 'TwoFingerGripper')
        gripper = cls(node)
        gripper.get_aperture = lambda **_kw: 950.0
        readings = iter([(4, 0, 25), (6, 0, 25), None, (6, 0, 25), (6, 0, 25)])
        gripper.get_status = lambda **_kw: next(readings)
        self.assertTrue(gripper.wait_closed())
        self.assertIsNone(next(readings, None))
        gripper._close_confirmed = True
        gripper.get_status = lambda **_kw: (6, 0, 25)
        self.assertTrue(gripper.is_grasping())

    def test_two_finger_empty_closed_and_fault_are_distinct(self):
        cls, node = self.gripper('two_finger.py', 'TwoFingerGripper')
        gripper = cls(node)
        gripper.get_status = lambda **_kw: (2, 0, 25)
        self.assertTrue(gripper.wait_closed())
        gripper._close_confirmed = True
        self.assertFalse(gripper.is_grasping())
        self.assertIn('最小开口', gripper.last_error)

        gripper.get_status = lambda **_kw: (6, 4, 25)
        self.assertFalse(gripper.wait_closed())
        self.assertFalse(gripper.is_grasping())
        self.assertIn('0x04', gripper.last_error)

    def test_two_finger_closing_state_does_not_confirm_before_timeout(self):
        cls, node = self.gripper('two_finger.py', 'TwoFingerGripper')
        gripper = cls(node)
        gripper.get_status = lambda **_kw: (4, 0, 25)
        self.assertFalse(gripper.wait_closed(timeout=0.5))
        self.assertIn('状态码 4', gripper.last_error)

    def test_two_finger_both_close_commands_and_feedback_required(self):
        cls, node = self.gripper('two_finger.py', 'TwoFingerGripper')
        gripper = cls(node)
        gripper._ensure_clients = lambda: True
        gripper._Setmovemin = gripper._Setmoveminhold = SimpleNamespace(Request=SimpleNamespace)
        for acknowledgements in ([False], [True, False], [True, True]):
            replies = iter(acknowledgements)
            gripper._send_with_retry = lambda *_args: next(replies)
            gripper.wait_closed = lambda: False
            self.assertIs(gripper.close(), False)
        gripper._send_with_retry = lambda *_args: True
        gripper.wait_closed = lambda: True
        self.assertIs(gripper.close(), True)

    def test_soft_touch_pressure_must_be_new_fresh_and_confirmed(self):
        cls, node = self.gripper('soft_touch.py', 'SoftTouchGripper')
        gripper = cls.__new__(cls)
        gripper._node, gripper._cmd_lock = node, threading.RLock()
        gripper._pressure_limit = 280
        gripper._pressure_seq, gripper._pressure_value = 1, 280.0
        gripper._pressure_time = self.clock.now
        gripper._call_gripper = lambda *_args: True
        self.assertIs(gripper.wait_pressure_ready(timeout=0.3), False)
        gripper.wait_pressure_ready = lambda: False
        self.assertIs(gripper.close(), False)
        gripper._pressure_time = self.clock.now - 2.0
        self.assertIs(gripper.is_grasping(), False)

    def test_linkerhand_publication_without_new_feedback_fails(self):
        cls, node = self.gripper('linkerhand.py', 'LinkerHandGripper')
        cls._publish_positions.__globals__['JointState'] = SimpleNamespace
        cls._publish_positions.__globals__['String'] = SimpleNamespace
        node.create_publisher = lambda *_args: SimpleNamespace(publish=lambda _msg: None)
        node.create_subscription = lambda *_args: None
        node.count_subscribers = lambda *_args: 1
        gripper = cls(node, confirm_timeout=0.3)
        self.assertIs(gripper.open(), False)
        self.assertIs(gripper.close(), False)
        self.assertIs(gripper.is_grasping(), False)

    def test_linkerhand_stable_feedback_confirms_calibrated_poses(self):
        cls, node = self.gripper('linkerhand.py', 'LinkerHandGripper')
        cls._publish_positions.__globals__.update(JointState=SimpleNamespace, String=SimpleNamespace)
        goals = []
        node.create_publisher = lambda *_args: SimpleNamespace(
            publish=lambda msg: goals.append(tuple(msg.position)))
        node.create_subscription = lambda *_args: None
        node.count_subscribers = lambda *_args: 1
        node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            nanoseconds=int(self.clock.now * 1e9)))
        gripper = cls(node, confirm_timeout=1.0)

        def feedback(positions):
            stamp = SimpleNamespace(sec=int(self.clock.now),
                                    nanosec=int((self.clock.now % 1) * 1e9))
            gripper._on_hand_state(SimpleNamespace(
                position=positions, header=SimpleNamespace(stamp=stamp)))

        self.clock.on_sleep = lambda: feedback([254.0] * 6)
        self.assertIs(gripper.open(), True)
        self.assertEqual(goals[-1], (255.0,) * 6)

        self.clock.on_sleep = lambda: feedback([7.0, 4.0, 79.0, 67.0, 50.0, 50.0])
        self.assertIs(gripper.close(), True)
        self.assertEqual(goals[-1], (0.0, 5.0, 79.0, 67.0, 50.0, 50.0))

        tolerance = gripper.CLOSE_POSITION_TOLERANCE
        close_edge = list(gripper.HAND_CLOSE_POSE)
        close_edge[0] += tolerance
        self.clock.on_sleep = lambda: feedback(close_edge)
        self.assertIs(gripper.close(), True)

        wrong_pose = close_edge.copy()
        wrong_pose[0] += 1.0
        self.clock.on_sleep = lambda: feedback(wrong_pose)
        self.assertIs(gripper.close(), False)
        self.assertIn(f'最后反馈 {wrong_pose}', gripper.last_error)
        self.assertIn(f'容差 ±{tolerance:g}', gripper.last_error)

        self.clock.on_sleep = lambda: feedback([244.0, 254.0, 254.0, 254.0, 254.0, 254.0])
        self.assertIs(gripper.open(), False)
        self.assertIn('容差 ±10', gripper.last_error)


if __name__ == '__main__':
    unittest.main()

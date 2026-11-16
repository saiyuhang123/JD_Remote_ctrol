"""ROS-independent checks for fresh, stopped feedback at a commanded pose."""

import math
import threading
import time
from dataclasses import dataclass


JOINT_NAMES = (
    'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
    'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint',
)


def finite_vector(values, size):
    try:
        result = tuple(float(v) for v in values)
        return result if len(result) == size and all(map(math.isfinite, result)) else None
    except (TypeError, ValueError, OverflowError):
        return None


def quaternion_distance(first, second):
    norms = [math.sqrt(sum(v * v for v in q)) for q in (first, second)]
    if min(norms) < 1e-9:
        return math.inf
    dot = abs(sum(a * b for a, b in zip(first, second))) / (norms[0] * norms[1])
    return 2.0 * math.acos(min(1.0, dot))


@dataclass(frozen=True)
class FeedbackSample:
    values: tuple
    velocities: tuple
    sequence: int
    received_at: float
    source_age: float


class MotionFeedback:
    def __init__(self):
        self._lock = threading.Lock()
        self._samples = {'joints': None, 'tcp': None}
        self._stamps = {'joints': 0, 'tcp': 0}
        self._sequence = 0

    def record(self, kind, values, velocities=(), stamp=0, source_age=0.0):
        """Only advancing, timestamped source frames count as new feedback."""
        size = 6 if kind == 'joints' else 7
        values = finite_vector(values, size)
        velocities = finite_vector(velocities, 6) if kind == 'joints' else ()
        with self._lock:
            if (values is None or velocities is None or stamp <= 0
                    or not math.isfinite(source_age) or source_age < -0.05):
                self._samples[kind] = None
                return
            if stamp <= self._stamps[kind]:
                return
            self._stamps[kind] = stamp
            self._sequence += 1
            self._samples[kind] = FeedbackSample(
                values, velocities, self._sequence, time.monotonic(), max(0.0, source_age))

    def snapshot(self):
        with self._lock:
            return self._samples['joints'], self._samples['tcp']


class MotionCheck:
    def __init__(self, feedback, target_joints=None, target_tcp=None,
                 settle_eps=0.0008, joint_tolerance=0.01,
                 position_tolerance=0.003, orientation_tolerance=0.02,
                 feedback_max_age=0.5, velocity_tolerance=0.01):
        self.feedback = feedback
        self.target_joints = None if target_joints is None else finite_vector(target_joints, 6)
        self.target_tcp = None
        if target_tcp is not None:
            try:
                self.target_tcp = finite_vector(tuple(target_tcp[0]) + tuple(target_tcp[1]), 7)
            except (IndexError, TypeError):
                pass
        self.invalid_target = (
            (target_joints is not None and self.target_joints is None)
            or (target_tcp is not None and (self.target_tcp is None or
                quaternion_distance(self.target_tcp[3:], self.target_tcp[3:]) == math.inf)))
        self.settle_eps = settle_eps
        self.joint_tolerance = joint_tolerance
        self.position_tolerance = position_tolerance
        self.orientation_tolerance = orientation_tolerance
        self.feedback_max_age = feedback_max_age
        self.velocity_tolerance = velocity_tolerance
        self.started = time.monotonic()
        self.last_sequences = tuple(s.sequence if s else 0 for s in feedback.snapshot())
        self.last = None
        self.stable_since = None
        self.stable = 0

    def _reset(self, reason):
        self.last = None
        self.stable_since = None
        self.stable = 0
        return reason

    def poll(self):
        if self.invalid_target:
            return self._reset('invalid_target')
        joints, tcp = self.feedback.snapshot()
        now = time.monotonic()
        needed = (joints, tcp) if self.target_tcp is not None else (joints,)
        if any(s is None or s.received_at <= self.started
               or now - s.received_at + s.source_age > self.feedback_max_age for s in needed):
            return self._reset('feedback_stale')
        if any(s.sequence == previous for s, previous in zip(needed, self.last_sequences)):
            return 'waiting_feedback'
        self.last_sequences = tuple(s.sequence for s in needed)
        if max(map(abs, joints.velocities)) > self.velocity_tolerance:
            return self._reset('moving')
        if self.target_joints is not None and max(
                abs(a - b) for a, b in zip(joints.values, self.target_joints)) > self.joint_tolerance:
            return self._reset('target_error')
        if self.target_tcp is not None:
            if (math.dist(tcp.values[:3], self.target_tcp[:3]) > self.position_tolerance
                    or quaternion_distance(tcp.values[3:], self.target_tcp[3:]) > self.orientation_tolerance):
                return self._reset('target_error')
        current = (joints.values, tcp.values if self.target_tcp is not None else None)
        stable = self.last is not None and max(
            abs(a - b) for a, b in zip(current[0], self.last[0])) <= 0.002
        if stable and self.target_tcp is not None:
            stable = (math.dist(current[1][:3], self.last[1][:3]) < self.settle_eps
                      and quaternion_distance(current[1][3:], self.last[1][3:]) < 0.005)
        self.stable = self.stable + 1 if stable else 0
        self.stable_since = self.stable_since if stable else now
        self.last = current
        if self.stable >= 5 and now - self.stable_since >= 0.4:
            return 'done' if self.target_joints is not None or self.target_tcp is not None else 'stable_only'
        return 'settling'

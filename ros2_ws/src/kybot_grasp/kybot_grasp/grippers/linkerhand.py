#!/usr/bin/env python3
"""LinkerHand O6 灵巧手控制。"""

import json
import threading
import time
import numpy as np
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .base import GripperBase
from kybot_grasp.motion_confirmation import finite_vector


class LinkerHandGripper(GripperBase):
    """LinkerHand O6 六指灵巧手。

    控制通道:
      - /cb_right_hand_control_cmd   (JointState, 0~255)
      - /cb_hand_setting_cmd         (String, JSON，SDK 的公共设置入口)
      - /cb_right_hand_state         (JointState，SDK/CAN 实时状态)
    """

    HAND_TYPE = "right"
    HAND_CMD_TOPIC = "/cb_right_hand_control_cmd"
    HAND_SETTING_TOPIC = "/cb_hand_setting_cmd"
    HAND_STATE_TOPIC = "/cb_right_hand_state"

    # 关节顺序: [大拇指弯曲, 大拇指横摆, 食指, 中指, 无名指, 小拇指]
    HAND_OPEN_POSE = [255.0] * 6                    # 五指张开
    HAND_CAGE_POSE = [180.0, 25.0, 180.0, 180.0, 180.0, 180.0]  # 半闭合成笼（不发力）
    # 食指和中指采用本机右手空载闭合后停稳的位置。
    HAND_CLOSE_POSE = [0.0, 5.0, 79.0, 67.0, 50.0, 50.0]
    CLOSE_POSITION_TOLERANCE = 200.0

    def __init__(self, robot_node, speed: int = 40, torque: int = 30,
                 feedback_max_age: float = 1.0, confirm_timeout: float = 8.0,
                 position_tolerance: float = 10.0):
        self._node = robot_node
        self._speed = speed
        self._torque = torque
        self._last_state_at = 0.0
        self._last_state = None
        self._last_state_stamp = 0
        self._last_state_seq = 0
        self._state_lock = threading.Lock()
        self._cmd_lock = threading.RLock()
        self._feedback_max_age = feedback_max_age
        self._confirm_timeout = confirm_timeout
        self._position_tolerance = position_tolerance
        self.last_error = ''
        self._hand_pub = robot_node.create_publisher(
            JointState, self.HAND_CMD_TOPIC, 10)
        self._setting_pub = robot_node.create_publisher(
            String, self.HAND_SETTING_TOPIC, 10)
        self._state_sub = robot_node.create_subscription(
            JointState, self.HAND_STATE_TOPIC, self._on_hand_state, 10)

    def default_grasp_rotation(self, v_up_in_base):
        return None  # 灵巧手必须手动示教，不能自动构造

    def grasp_rotation(self, world_x_in_base, v_up_in_base):
        """灵巧手固定抓取姿态：法兰面（法兰 Z）朝世界 X+，
        手沿法兰 Z 水平伸出；法兰 Y = 世界正下方 → 手心朝下。"""
        z = np.asarray(world_x_in_base, dtype=float)
        z /= np.linalg.norm(z)
        y = -np.asarray(v_up_in_base, dtype=float)
        y /= np.linalg.norm(y)
        x = np.cross(y, z)
        return np.column_stack([x, y, z])

    @property
    def needs_orientation_calibration(self) -> bool:
        return True  # 手心朝向有要求，必须示教

    @property
    def name(self) -> str:
        return "linkerhand"

    @property
    def ik_mode(self) -> str:
        return "6dof"  # 手心朝向重要 

    @property
    def close_delay(self) -> float:
        """闭合后等待手指抓稳，再允许机械臂上抬。"""
        return 5.0

    @property
    def grasp_offset_world(self) -> np.ndarray:
        # 掌心 Z 偏移（相对 YOLO 检测到的物体上表面）。
        # 手水平伸出、手心朝下姿态下，握拳后指尖会低于手心平面，
        # 偏移太小会压住物体。苹果可先试 0.06，压物就调大、抓空就调小。
        return np.array([0.0, 0.0, 0.03])  # 手心在物体上表面上方 6cm

    @property
    def tool_length(self) -> float:
        return 0.13

    def setup(self):
        # 当前 LinkerHand SDK 的设置入口要求 params.hand_type，并使用
        # set_max_torque_limits 作为扭矩命令名。
        for cmd, values in (
                ("set_speed", {"speed": [self._speed] * 6}),
                ("set_max_torque_limits",
                 {"torque": [self._torque] * 6})):
            msg = String()
            params = {"hand_type": self.HAND_TYPE}
            params.update(values)
            msg.data = json.dumps({"setting_cmd": cmd, "params": params})
            self._setting_pub.publish(msg)
        return True

    def open(self):
        return self._publish_positions(self.HAND_OPEN_POSE, self._position_tolerance)

    def close_cage(self):
        """半闭合成笼：手指弯成笼子罩住物体但不发力，
        用于两段式闭合的第一段（笼住→抬起→攥紧）。"""
        return self._publish_positions(self.HAND_CAGE_POSE, self._position_tolerance)

    def close(self):
        return self._publish_positions(self.HAND_CLOSE_POSE, self.CLOSE_POSITION_TOLERANCE)

    def _publish_positions(self, positions, position_tolerance):
        with self._cmd_lock:
            self.last_error = ''
            if self._node.count_subscribers(self.HAND_CMD_TOPIC) <= 0:
                self.last_error = '灵巧手命令通道无订阅者'
                return False
            with self._state_lock:
                last_seq = self._last_state_seq
            msg = JointState()
            msg.position = [float(p) for p in positions]
            try:
                self._hand_pub.publish(msg)
            except Exception as exc:
                self.last_error = '灵巧手命令发布失败：' + str(exc)
                return False
            deadline = time.monotonic() + self._confirm_timeout
            last, hits = None, 0
            while time.monotonic() < deadline:
                with self._state_lock:
                    state, seq, at = self._last_state, self._last_state_seq, self._last_state_at
                if state is None or time.monotonic() - at > self._feedback_max_age:
                    last, hits = None, 0
                elif seq != last_seq:
                    last_seq = seq
                    at_target = all(abs(a - b) <= position_tolerance
                                    for a, b in zip(state, positions))
                    stable = last is not None and all(abs(a - b) <= 2.0 for a, b in zip(state, last))
                    hits = hits + 1 if at_target and stable else 0
                    if hits >= 3:
                        return True
                    last = state
                time.sleep(0.05)
            if last is None:
                self.last_error = '灵巧手命令后未收到有效的新关节反馈'
            else:
                self.last_error = (f'灵巧手到位或停稳超时（目标 {list(positions)}，'
                                   f'最后反馈 {list(last)}，容差 ±{position_tolerance:g}）')
            return False

    def _on_hand_state(self, msg):
        state = finite_vector(msg.position, 6)
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        age = (self._node.get_clock().now().nanoseconds - stamp) / 1e9
        with self._state_lock:
            if (state is None or any(v < 0.0 or v > 255.0 for v in state)
                    or stamp <= 0 or not -0.05 <= age <= self._feedback_max_age):
                self._last_state = None
                return
            if stamp <= self._last_state_stamp:
                return
            self._last_state = state
            self._last_state_stamp = stamp
            self._last_state_at = time.monotonic() - max(0.0, age)
            self._last_state_seq += 1

    def validate(self) -> bool:
        """命令有 SDK 接收且持续收到状态帧，才认为 SDK/CAN 已就绪。"""
        with self._state_lock:
            state_age = time.monotonic() - self._last_state_at
            valid = self._last_state is not None and state_age <= self._feedback_max_age
        return bool(self._node.count_subscribers(self.HAND_CMD_TOPIC) > 0
                and self._last_state_at > 0.0
                and valid)

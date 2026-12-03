#!/usr/bin/env python3
"""Inspire 4B4C 二指夹爪控制。

控制通道：12 个 ROS 2 服务（串口→ROS 桥接节点 inspire_gripper）。
读写命令统一走 rclpy 持久化 client（首次使用时创建，之后复用），
避免每次命令启动 ros2 CLI 子进程。开口度用于张开确认，运行状态码用于
闭合确认和空夹检测。反馈通道不可用时返回失败。

重试策略：开/合命令无应答（回执丢失）或未确认到位时自动重发，
最多 COMMAND_RETRIES 次。重发幂等（重复开/合无副作用），
成功必须同时有命令回执和有效的动作反馈。
"""

import threading
import time
import numpy as np

from .base import GripperBase

# ---- 动作确认阈值（按本台夹爪实测/经验值，不准时改这里）----
APERTURE_OPEN_MIN = 900     # 开口度 ≥ 此值认为已张开到位
CONFIRM_OPEN_TIMEOUT = 4.0  # 每次张开尝试的到位确认窗口（秒）
CONFIRM_CLOSE_TIMEOUT = 4.0
CONFIRM_POLL = 0.15         # 确认轮询间隔（秒）
COMMAND_RETRIES = 10        # 开/合无应答或未到位时的最大尝试次数
CMD_ACK_TIMEOUT = 3.0       # 单次发令回执等待（秒）: 回执仅用于尽早发现
                            # 死服务, 丢了靠重发补上

# Inspire 4B4C 用户手册 2.4.11，读取运行状态（0x41）。
STATUS_AT_MINIMUM = 0x02
STATUS_CLOSING = 0x04
STATUS_FORCE_STOP = 0x06


class TwoFingerGripper(GripperBase):
    """Inspire 4B4C 二指电动夹爪。

    依赖: inspire_gripper 包的 Gripper_control_node 已运行。
    串口由驱动按设备别名或 USB 物理口查找，115200 baud，gripper_id=1。

    参数:
        gripper_id:  夹爪 ID (1-254)
        open_speed:  张开速度 (1-1000)
        close_speed: 闭合速度 (1-1000)
        close_force: 闭合力度 (50-1000)
        tip_length:  法兰面到指尖中点的工具偏移（米）
        feedback_max_age: 单次反馈读取允许的最大延迟（秒）
    """

    def __init__(self, robot_node,
                 gripper_id: int = 1,
                 open_speed: int = 400,
                 close_speed: int = 500,
                 close_force: int = 600,
                 tip_length: float = 0.15,
                 feedback_max_age: float = 1.0):
        self._node = robot_node
        self._id = gripper_id
        self._open_speed = open_speed
        self._close_speed = close_speed
        self._close_force = close_force
        self._tip_length = tip_length
        self._feedback_max_age = feedback_max_age
        self._last_aperture_at = 0.0
        self._close_confirmed = False
        self.last_error = ''
        # 夹爪 service 请求串行锁（RLock：open 内部轮询开口度时同线程可重入）
        self._cmd_lock = threading.RLock()
        # 直接 rclpy 客户端（读写均用，首次使用时惰性创建）
        self._cli_ready = None
        self._getcopen_cli = None
        self._getstatus_cli = None
        self._setclearerror_cli = None
        self._setmovemax_cli = None
        self._setmovemin_cli = None
        self._setmoveminhold_cli = None
        self._Getcopen = None
        self._Getstatus = None
        self._Setclearerror = None
        self._Setmovemax = None
        self._Setmovemin = None
        self._Setmoveminhold = None

    @property
    def name(self) -> str:
        return "two_finger"

    @property
    def ik_mode(self) -> str:
        return "6dof"  # 二指方向重要（指缝朝向）

    @property
    def close_delay(self) -> float:
        return 1.0

    @property
    def grasp_offset_world(self) -> np.ndarray:
        # 指尖中点相对目标向下偏移 1.5cm
        return np.array([0.0, 0.0, -0.015])

    @property
    def tool_length(self) -> float:
        return self._tip_length

    # ---------------- 持久化 service client 管理 ----------------

    def _ensure_clients(self) -> bool:
        """惰性创建读写服务客户端，之后复用。失败时当前命令返回失败。"""
        if self._cli_ready is True:
            return True
        with self._cmd_lock:
            if self._cli_ready is True:
                return True
            try:
                from service_interfaces.srv import (
                    Getcopen, Getstatus,
                    Setclearerror, Setmovemax, Setmovemin, Setmoveminhold,
                )
                self._Getcopen = Getcopen
                self._Getstatus = Getstatus
                self._Setclearerror = Setclearerror
                self._Setmovemax = Setmovemax
                self._Setmovemin = Setmovemin
                self._Setmoveminhold = Setmoveminhold
            except Exception as exc:
                self._node.get_logger().warn(
                    f"[{self.name}] service_interfaces 导入失败({exc})")
                self._cli_ready = False
                return False

            try:
                if self._getcopen_cli is None:
                    self._getcopen_cli = self._node.create_client(
                        Getcopen, '/Getcopen')
                if self._getstatus_cli is None:
                    self._getstatus_cli = self._node.create_client(
                        Getstatus, '/Getstatus')
                if self._setclearerror_cli is None:
                    self._setclearerror_cli = self._node.create_client(
                        Setclearerror, '/Setclearerror')
                if self._setmovemax_cli is None:
                    self._setmovemax_cli = self._node.create_client(
                        Setmovemax, '/Setmovemax')
                if self._setmovemin_cli is None:
                    self._setmovemin_cli = self._node.create_client(
                        Setmovemin, '/Setmovemin')
                if self._setmoveminhold_cli is None:
                    self._setmoveminhold_cli = self._node.create_client(
                        Setmoveminhold, '/Setmoveminhold')
                self._cli_ready = True
            except Exception as exc:
                self._node.get_logger().warn(
                    f"[{self.name}] 夹爪服务客户端创建失败({exc})")
                self._cli_ready = False
            return self._cli_ready

    def _rc_call(self, client, req, timeout=1.5):
        """阻塞等响应（后台 MultiThreadedExecutor 在 spin），超时返回 None。

        夹爪所有 service 请求通过 _cmd_lock 串行发送，避免开/合命令穿插。
        """
        if client is None:
            return None
        with self._cmd_lock:
            try:
                fut = client.call_async(req)
            except Exception:
                return None
            t0 = time.monotonic()
            while not fut.done():
                if time.monotonic() - t0 > timeout:
                    fut.cancel()
                    return None
                time.sleep(0.02)
            if time.monotonic() - t0 > timeout:
                return None
            try:
                return fut.result()
            except Exception:
                return None

    def _call_client(self, client, request, ack_field,
                     timeout=CMD_ACK_TIMEOUT) -> bool:
        """调用持久化 client，并检查服务端 ack 字段。"""
        if not self._ensure_clients() or client is None:
            return False
        res = self._rc_call(client, request, timeout)
        if res is None:
            return False
        try:
            ack = getattr(res, ack_field) is True
        except AttributeError:
            ack = False
        return ack

    # ---------------- 读反馈 ----------------

    def get_aperture(self, timeout=1.5):
        """读当前开口度（0~1000）。失败返回 None。"""
        self._last_aperture_at = 0.0
        if not self._ensure_clients():
            return None
        req = self._Getcopen.Request()
        req.gripper_id = self._id
        req.status = 'get_copen'
        started = time.monotonic()
        res = self._rc_call(self._getcopen_cli, req, min(timeout, self._feedback_max_age))
        if res is None:
            self.last_error = '开口度反馈无响应或超时'
            return None
        try:
            aperture = float(res.copen)
        except (AttributeError, TypeError, ValueError):
            aperture = float('nan')
        # 串口桥读取失败也可能返回默认 0；无有效性字段时不能把它当作到位。
        if (not np.isfinite(aperture) or not 0.0 < aperture <= 1000.0
                or time.monotonic() - started > self._feedback_max_age):
            self.last_error = '开口度反馈无效、默认零值或过期'
            return None
        self._last_aperture_at = time.monotonic()
        return aperture

    def get_status(self, timeout=1.5):
        """读状态码/故障码/温度。失败返回 None。"""
        if not self._ensure_clients():
            return None
        req = self._Getstatus.Request()
        req.gripper_id = self._id
        req.status = 'get_status'
        started = time.monotonic()
        res = self._rc_call(self._getstatus_cli, req, min(timeout, self._feedback_max_age))
        if res is None:
            self.last_error = '二指夹爪状态反馈无响应或超时'
            return None
        try:
            status = (int(res.status), int(res.error), int(res.temp))
        except (AttributeError, TypeError, ValueError, OverflowError):
            self.last_error = '二指夹爪状态反馈格式无效'
            return None
        if (status == (0, 0, 0) or any(v < 0 or v > 255 for v in status)
                or time.monotonic() - started > self._feedback_max_age):
            self.last_error = '状态反馈无效、默认零值或过期'
            return None
        return status

    def wait_opened(self, timeout=CONFIRM_OPEN_TIMEOUT) -> bool:
        """轮询有效开口度直到 ≥ APERTURE_OPEN_MIN；缺反馈返回 False。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            a = self.get_aperture(timeout=min(1.5, deadline - time.monotonic()))
            if a is None:
                return False
            elif a >= APERTURE_OPEN_MIN:
                self._node.get_logger().info(
                    f"[{self.name}] 张开到位（开口度 {a:.0f}）")
                return True
            time.sleep(CONFIRM_POLL)
        self.last_error = '张开反馈未在超时内达到目标开口度'
        return False

    def wait_closed(self, timeout=CONFIRM_CLOSE_TIMEOUT) -> bool:
        """同一闭合终态连续返回两次，才确认闭合动作完成。"""
        deadline = time.monotonic() + timeout
        previous, last_status = None, None
        while (remaining := deadline - time.monotonic()) > 0.0:
            feedback = self.get_status(timeout=remaining)
            if feedback is None:
                previous = None
            else:
                status, error, _ = feedback
                if error:
                    self.last_error = f'二指夹爪故障码 0x{error:02X}'
                    return False
                if status == previous and status in (STATUS_AT_MINIMUM, STATUS_FORCE_STOP):
                    self.last_error = ''
                    self._node.get_logger().info(f'[{self.name}] 闭合已确认（状态码 {status}）')
                    return True
                previous = last_status = status
            time.sleep(min(CONFIRM_POLL, max(0.0, deadline - time.monotonic())))
        self.last_error = (f'闭合状态确认超时（最后状态码 {last_status}）' if last_status is not None
                           else '闭合状态反馈缺失或无效')
        return False

    def is_grasping(self) -> bool:
        """用新读到的力控停止状态确认夹持。"""
        if not self._close_confirmed:
            self.last_error = '闭合动作尚未确认，夹持状态未知'
            return False
        feedback = self.get_status()
        # 保持过程中，夹爪可能短暂收紧以恢复夹持力。
        if feedback is None or (feedback[0] == STATUS_CLOSING and feedback[1] == 0):
            time.sleep(0.4)
            feedback = self.get_status()
        if feedback is None:
            return False
        status, error, _ = feedback
        if error:
            self.last_error = f'二指夹爪故障码 0x{error:02X}'
            return False
        if status == STATUS_FORCE_STOP:
            self.last_error = ''
            return True
        self.last_error = ('已闭到最小开口，未确认夹到物体' if status == STATUS_AT_MINIMUM
                           else f'未确认力控夹持（状态码 {status}）')
        return False

    # ---------------- 指令（写命令） ----------------

    def _send_with_retry(self, service_name, client, request, ack_field,
                         retries=COMMAND_RETRIES) -> bool:
        """发命令，无应答/未确认时自动重发，最多 retries 次。"""
        for attempt in range(1, retries + 1):
            if self._call_client(client, request, ack_field):
                return True
            if attempt < retries:
                self._node.get_logger().warn(
                    f"[{self.name}] {service_name} 无应答/未确认，重发 "
                    f"{attempt}/{retries - 1}...")
        return False

    def setup(self):
        """清除故障（如需开口限位，请另行调用 Setopenlimit 服务）。"""
        with self._cmd_lock:
            if not self._ensure_clients():
                self._node.get_logger().error(
                    f"[{self.name}] 夹爪服务客户端不可用，无法执行 setup")
                return False
            req = self._Setclearerror.Request()
            req.gripper_id = self._id
            req.status = 'set_clearerror'
            if self._call_client(self._setclearerror_cli, req,
                                 'clearerror_accepted'):
                self._node.get_logger().info(f"[{self.name}] 已清除故障")
                return True
            else:
                self._node.get_logger().warn(f"[{self.name}] 清除故障失败")
                return False

    def open(self):
        """张开并确认到位；未确认自动重发重试，最多 COMMAND_RETRIES 次。
        返回是否最终确认命令回执和到位反馈，禁止自动盲发放行。"""
        with self._cmd_lock:
            self.last_error = ''
            self._close_confirmed = False
            if not self._ensure_clients():
                self.last_error = '夹爪服务客户端不可用'
                self._node.get_logger().error(
                    f"[{self.name}] 夹爪服务客户端不可用，无法张开")
                return False
            for attempt in range(1, COMMAND_RETRIES + 1):
                req = self._Setmovemax.Request()
                req.speed = self._open_speed
                req.gripper_id = self._id
                req.status = 'set_movemax'
                ack_ok = self._call_client(self._setmovemax_cli, req,
                                           'movemax_accepted')
                if not ack_ok:
                    self._node.get_logger().warn(
                        f"[{self.name}] Setmovemax 无应答/未确认"
                        f"（第 {attempt}/{COMMAND_RETRIES} 次）")
                if ack_ok and self.wait_opened():
                    if attempt > 1:
                        self._node.get_logger().info(
                            f"[{self.name}] 第 {attempt} 次尝试张开到位")
                    self.last_error = ''
                    return True
                self._node.get_logger().warn(
                    f"[{self.name}] 张开未到位，重试 "
                    f"{attempt}/{COMMAND_RETRIES}...")
            self._node.get_logger().warn(
                f"[{self.name}] 张开未确认到位（已重试 {COMMAND_RETRIES} 次）")
            self.last_error = self.last_error or '张开命令回执未确认'
            return False

    def close(self):
        # 闭到最小位置（力度 600，范围 50~1000；原来 200 偏小，瓶子容易滑）
        with self._cmd_lock:
            self.last_error = ''
            self._close_confirmed = False
            if not self._ensure_clients():
                self.last_error = '夹爪服务客户端不可用'
                self._node.get_logger().error(
                    f"[{self.name}] 夹爪服务客户端不可用，无法闭合")
                return False
            req = self._Setmovemin.Request()
            req.speed = self._close_speed
            req.power = self._close_force
            req.gripper_id = self._id
            req.status = 'set_movemin'
            ok = self._send_with_retry(
                "/Setmovemin", self._setmovemin_cli, req, 'movemin_accepted')
            if not ok:
                self._node.get_logger().warn(
                    f"[{self.name}] 闭合命令无应答/未确认"
                    f"（已重试 {COMMAND_RETRIES} 次）")
                self.last_error = '闭合命令回执未确认'
                return False
            # 闭合后持续保持抓取力，防止搬运/放置过程中回退松手
            time.sleep(0.1)
            req = self._Setmoveminhold.Request()
            req.speed = self._close_speed
            req.power = self._close_force
            req.gripper_id = self._id
            req.status = 'set_moveminhold'
            ok = self._send_with_retry(
                "/Setmoveminhold", self._setmoveminhold_cli, req,
                'moveminhold_accepted')
            if not ok:
                self._node.get_logger().warn(
                    f"[{self.name}] 保持力命令无应答/未确认"
                    f"（已重试 {COMMAND_RETRIES} 次）")
                self.last_error = '保持力命令回执未确认'
                return False
            self._close_confirmed = self.wait_closed()
            return self._close_confirmed

    def detect(self) -> bool | None:
        return True if self.get_status() is not None else None

    def validate(self) -> bool:
        """检查夹爪服务是否在线。"""
        with self._cmd_lock:
            if not self._ensure_clients():
                self._node.get_logger().warn(
                    f"[{self.name}] service_interfaces 不可用，"
                    "请确认已安装并 source install/setup.bash")
                return False
            status = self.get_status(timeout=10.0)
            if status is not None and status[1] == 0:
                self._node.get_logger().info(f"[{self.name}] 服务在线")
                return True
            self.last_error = self.last_error or '夹爪状态反馈缺失或存在故障'
            self._node.get_logger().warn(
                f"[{self.name}] 服务不在线，请确认 Gripper_control_node 已启动")
            return False

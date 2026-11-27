import threading
import time
from contextlib import contextmanager
from functools import partial

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from kybot_grasp.motion_confirmation import JOINT_NAMES, MotionCheck, finite_vector


class ArmStopped(RuntimeError):
    """The arm's software stop is latched."""


class GraspRosInterface:
    def __init__(self, controller):
        self.controller = controller
        self.robot = controller.robot
        self.callback_group = ReentrantCallbackGroup()
        self._arm_stop_latched = False
        self._script_lock = threading.Lock()
        self._placing = False
        self._place_canceled = False
        self._release_started = False
        self._placement_target = None
        self._arm_stop_sub = self.robot.create_subscription(
            Bool, '/elite_arm/emergency_stopped', self._on_arm_stop,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=self.callback_group)
        self.script_pub = self.robot.create_publisher(
            String, '/script_sender/script_command', 10)
        self.target_class_pub = self.robot.create_publisher(
            String, '/yolo/target_class', 10)
        self.robot.create_subscription(
            PoseStamped, '/target_object_pose', self._target_callback, 10)
        self.robot.create_subscription(
            PoseStamped, '/yolo/placement_target', self._placement_target_callback, 10)
        self.robot.create_subscription(
            String, '/qwen/perception_done', self._qwen_done_callback, 10)
        self.robot.create_subscription(
            WrenchStamped, '/force_torque_sensor_broadcaster/wrench',
            self._wrench_callback, 10)
        self._joint_feedback_sub = self.robot.create_subscription(
            JointState, '/joint_states', self._joint_feedback_callback, qos_profile_sensor_data,
            callback_group=self.callback_group)
        self._tcp_feedback_sub = self.robot.create_subscription(
            PoseStamped, '/tcp_pose_broadcaster/pose', self._tcp_feedback_callback, 10,
            callback_group=self.callback_group)
        self.perception_enable = self.robot.create_client(
            SetBool, '/vision_perception/set_enabled')
        self.yolo_perception_enable = self.robot.create_client(
            SetBool, '/yolo_perception/set_enabled')
        self.placement_perception_enable = self.robot.create_client(
            SetBool, '/yolo_perception/set_placement_enabled')
        self.qwen_perception_enable = self.robot.create_client(
            SetBool, '/qwen_perception/set_enabled')
        self.vision_backend = self.robot.create_client(
            Trigger, '/vision_perception/backend')
        for name, callback in (
                ('grasp', self._grasp), ('grasp_hold', self._grasp_hold),
                ('open', self._open), ('close', self._close),
                ('home', self._home), ('home2', self._home2), ('stow', self._home),
                ('at_home', self._at_home),
                ('ready', self._ready), ('place', self._place),
                ('status', self._status)):
            if name != 'status':
                callback = self._guard_arm_stop(callback)
            if name not in ('open', 'close', 'status'):
                callback = self._exclusive_motion(callback)
            self.robot.create_service(
                Trigger, '/yolo_grasp/' + name, callback,
                callback_group=self.callback_group)
        self.robot.create_service(Trigger, '/yolo_grasp/cancel_place', self._cancel_place,
                                  callback_group=self.callback_group)
        for pose in ('home', 'home2'):
            name = f'/yolo_grasp/{controller.gripper.name}/save_{pose}'
            self.robot.create_service(
                Trigger, name, self._exclusive_motion(partial(self._save_home_pose, pose)),
                callback_group=self.callback_group)

    def _exclusive_motion(self, callback):
        def handle(request, response):
            lock = self.controller.command_lock
            if not lock.acquire(blocking=False):
                response.success = False
                response.message = '机械臂正在执行动作或保存位姿'
                return response
            try:
                return callback(request, response)
            finally:
                lock.release()
        return handle

    def _save_home_pose(self, pose, _request, response):
        response.success, response.message = self.controller.save_home_pose(pose)
        return response

    def _on_arm_stop(self, message):
        if message.data:
            with self._script_lock:
                self._arm_stop_latched = True

    def check_arm_running(self):
        if self._arm_stop_latched:
            raise ArmStopped('机械臂软件急停保持中，动作已中止')
        if self._place_canceled:
            raise ArmStopped('放置已取消')

    @contextmanager
    def placement(self):
        with self._script_lock:
            self.check_arm_running()
            self._placing = True
        try:
            yield
            self.check_arm_running()
        finally:
            with self._script_lock:
                self._placing = self._place_canceled = self._release_started = False

    def begin_placement_release(self):
        with self._script_lock:
            self.check_arm_running()
            self._release_started = True

    def _cancel_place(self, _request, response):
        with self._script_lock:
            if not self._placing or self._release_started:
                response.success = False
                response.message = '已开始松爪' if self._release_started else '当前未执行放置'
                return response
            self._place_canceled = True
            if not self._arm_stop_latched:
                self.script_pub.publish(String(data='def prog():\n    stopj(0.5)\nend'))
        response.success = True
        response.message = '已请求停止放置'
        return response

    def _guard_arm_stop(self, callback):
        def handle(request, response):
            try:
                self.check_arm_running()
                result = callback(request, response)
                self.check_arm_running()
                return result
            except ArmStopped as error:
                response.success = False
                response.message = str(error)
                return response
        return handle

    def publish_script(self, script):
        with self._script_lock:
            self.check_arm_running()
            self.script_pub.publish(String(data=script))

    def set_target_class(self, class_name):
        self.target_class_pub.publish(String(data=class_name))

    def _target_callback(self, message):
        position = message.pose.position
        orientation = message.pose.orientation
        self.controller.update_target(
            (position.x, position.y, position.z),
            (orientation.x, orientation.y, orientation.z, orientation.w))

    def _placement_target_callback(self, message):
        if message.header.frame_id != 'cs66_base_link':
            return
        stamp = message.header.stamp
        p = message.pose.position
        target = finite_vector((p.x, p.y, p.z), 3)
        if target is not None:
            self._placement_target = (stamp.sec * 1000000000 + stamp.nanosec, target)

    def _qwen_done_callback(self, message):
        self.controller.update_qwen_done(message.data)

    def _wrench_callback(self, message):
        force = message.wrench.force
        self.controller.update_force((force.x, force.y, force.z))

    def _feedback_stamp(self, message):
        stamp = message.header.stamp
        ns = stamp.sec * 1000000000 + stamp.nanosec
        age = (self.robot.get_clock().now().nanoseconds - ns) / 1e9
        return ns, age

    def _joint_feedback_callback(self, message):
        names = [next((n for n in message.name if n == expected or
                       n.endswith('_' + expected)), None) for expected in JOINT_NAMES]
        positions = dict(zip(message.name, message.position))
        velocities = dict(zip(message.name, message.velocity))
        stamp, age = self._feedback_stamp(message)
        self.controller.motion_feedback.record(
            'joints', [positions.get(n, float('nan')) for n in names],
            [velocities.get(n, float('nan')) for n in names], stamp, age)

    def _tcp_feedback_callback(self, message):
        p, q = message.pose.position, message.pose.orientation
        stamp, age = self._feedback_stamp(message)
        self.controller.motion_feedback.record(
            'tcp', (p.x, p.y, p.z, q.x, q.y, q.z, q.w), stamp=stamp, source_age=age)

    def _control_response(self, response, action, owner, success_message, failure_message):
        try:
            response.success = action() is True
            detail = (getattr(owner, 'last_motion_error', '')
                      or getattr(owner, 'last_error', '') or '控制函数未返回 True，动作未确认')
            response.message = success_message if response.success else failure_message + '：' + detail
        except Exception as exc:
            response.success = False
            response.message = failure_message + '：控制异常 ' + str(exc)
        return response

    def _grasp(self, _request, response):
        self.robot.get_logger().info('[服务] 收到抓取指令')
        response.success, response.message = self.controller.grasp()
        return response

    def _grasp_hold(self, _request, response):
        self.robot.get_logger().info('[服务] 收到抓取保持指令 (grasp_hold)')
        response.success, response.message = self.controller.grasp(release_after=False)
        return response

    def _open(self, _request, response):
        self.robot.get_logger().info('[服务] 收到张开指令')
        return self._control_response(
            response, self.controller.gripper.open, self.controller.gripper,
            '已张开', '夹爪张开失败（命令回执或张开/松气反馈未确认）')

    def _close(self, _request, response):
        self.robot.get_logger().info('[服务] 收到闭合指令')
        return self._control_response(
            response, self.controller.gripper.close, self.controller.gripper,
            '已闭合', '夹爪闭合失败（命令回执或闭合反馈未确认）')

    def _home(self, _request, response):
        self.robot.get_logger().info('[服务] 收到回导航 Home 指令')
        return self._control_response(
            response, self.controller.home, self.controller, '已到导航 Home 位姿', '回导航 Home 失败')

    def _at_home(self, _request, response):
        """用新的关节反馈查询导航 Home，success 表示已在 Home 且停稳。"""
        check = MotionCheck(self.controller.motion_feedback,
                            target_joints=self.controller.workflow.home_joints)
        deadline = time.monotonic() + 1.0
        while True:
            status = check.poll()
            if (status in ('done', 'moving', 'target_error', 'invalid_target')
                    or time.monotonic() >= deadline):
                break
            time.sleep(0.05)
        response.success = status == 'done'
        response.message = {
            'done': '实时关节反馈确认已在导航 Home 并停稳',
            'moving': '实时关节反馈显示机械臂仍在移动',
            'target_error': '实时关节反馈显示机械臂未在导航 Home',
            'invalid_target': '导航 Home 位姿配置无效',
            'settling': '机械臂到达导航 Home，停稳待确认',
        }.get(status, '缺少新鲜有效的六轴关节反馈（/joint_states）')
        return response

    def _home2(self, _request, response):
        self.robot.get_logger().info('[服务] 收到回 Home2 指令')
        return self._control_response(
            response, self.controller.home2, self.controller, '已回 Home2 位姿', '回 Home2 失败')

    def _ready(self, _request, response):
        self.robot.get_logger().info('[服务] 收到观察位姿指令')
        return self._control_response(
            response, self.controller.go_ready, self.controller,
            '已到' + self.controller.workflow.observation_label, '到观察位姿失败')

    def _place(self, _request, response):
        self.robot.get_logger().info('[服务] 收到放置指令')
        response.success, response.message = self.controller.place()
        return response

    def _status(self, _request, response):
        if self.controller.latest_target is None:
            response.success = False
            response.message = '无目标（感知节点未检测到物体）'
        else:
            target = self.controller.latest_target
            age = time.time() - self.controller.latest_target_time
            response.success = True
            response.message = (
                f'目标: [{target[0]:.4f}, {target[1]:.4f}, {target[2]:.4f}]（{age:.1f}s 前）')
        return response

    def set_perception(self, enabled):
        wait_sec = 60.0 if enabled else 1.0
        client = None
        waited = False
        deadline = time.monotonic() + wait_sec
        while time.monotonic() < deadline:
            if self.perception_enable.service_is_ready():
                client = self.perception_enable
                break
            if self.yolo_perception_enable.service_is_ready():
                client = self.yolo_perception_enable
                break
            if not waited:
                waited = True
                print(f'   [感知] 正在等待感知节点上线（最多 {int(wait_sec)}s）...')
            time.sleep(0.2)
        if client is None:
            self.robot.get_logger().warning('感知开关服务未就绪')
            return False
        return self._switch_perception(client, enabled, 15.0 if enabled else 3.0)

    def _switch_perception(self, client, enabled, timeout):
        action = '开启' if enabled else '关闭'
        # A genuine YOLO-World category change can spend about 10 seconds
        # rebuilding the text embeddings before the enable service runs.
        deadline = time.monotonic() + timeout
        try:
            future = client.call_async(SetBool.Request(data=bool(enabled)))
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            if not future.done():
                client.remove_pending_request(future)
                self.robot.get_logger().warning(f'感知{action}确认超时')
                return False
            response = future.result()
        except Exception as error:
            self.robot.get_logger().warning(f'感知{action}请求异常 {error}')
            return False
        if not response.success:
            self.robot.get_logger().warning(f'感知{action}被拒绝 {response.message}')
        return response.success

    def find_placement_target(self, timeout=12.0):
        client = self.placement_perception_enable
        if not client.wait_for_service(timeout_sec=3.0):
            return None, '放置参照物识别服务未就绪'
        self.check_arm_running()
        self._placement_target = None
        started_ns = self.robot.get_clock().now().nanoseconds
        target = None
        try:
            if not self._switch_perception(client, True, timeout=15.0):
                return None, '开启放置参照物识别失败'
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                self.check_arm_running()
                sample = self._placement_target
                if sample is not None and sample[0] >= started_ns:
                    target = sample[1]
                    break
                time.sleep(0.05)
        finally:
            # 恢复原抓取类别也可能需要重新生成 YOLO-World 提示词。
            closed = self._switch_perception(client, False, timeout=15.0)
        if not closed:
            return None, '关闭放置参照物识别未确认'
        if target is None:
            return None, 'Home2 新画面中未取得放置参照物的有效深度定位'
        return target, ''

    def get_backend(self):
        if self.vision_backend.service_is_ready():
            future = self.vision_backend.call_async(Trigger.Request())
            deadline = time.time() + 3.0
            while not future.done() and time.time() < deadline:
                time.sleep(0.02)
            if future.done():
                try:
                    message = (future.result().message or '').lower()
                    if 'qwen' in message:
                        return 'qwen'
                    if 'yolo' in message:
                        return 'yolo'
                except Exception:
                    pass
        if (self.qwen_perception_enable.service_is_ready()
                and not self.yolo_perception_enable.service_is_ready()):
            return 'qwen'
        return 'yolo'

    def resend_external_script(self):
        if self._arm_stop_latched:
            return
        client = self.robot.create_client(
            Trigger, '/io_and_status_controller/resend_external_script')
        if client.wait_for_service(timeout_sec=2.0) and not self._arm_stop_latched:
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self.robot, future)

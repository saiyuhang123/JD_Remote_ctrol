import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
import time
from types import SimpleNamespace

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path as PathMessage
from patrol_interfaces.action import PrecisionPark
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from rclpy.time import Time
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .trajectory import (
    Pose, approach_speed, braking_distance, plan_path, pose_error, pursuit_curvature,
)


DEFAULTS = {
    'max_speed': 0.10, 'crawl_speed': 0.04, 'slowdown_distance': 0.35,
    'max_acceleration': 0.20, 'braking_deceleration': 0.25,
    'braking_delay': 0.20, 'stop_margin': 0.02, 'lookahead': 0.32,
    'min_turning_radius': 0.80, 'max_start_distance': 3.50,
    'position_tolerance': 0.10, 'yaw_tolerance_deg': 5.0,
}
CONTROL_PERIOD = 0.05
FEEDBACK_AGE = 0.6
ICP_AGE = 5.0
SETTLE_TIME = 0.6
STOPPED_LINEAR = 0.015
STOPPED_ANGULAR = 0.03
HANDOFF_TIMEOUT = 5.0


class PrecisionParking(Node):
    def __init__(self):
        super().__init__('precision_parking')
        for name, default in DEFAULTS.items():
            self.declare_parameter(name, default)
        self.config = SimpleNamespace(**{n: self.get_parameter(n).value for n in DEFAULTS})
        if any(not math.isfinite(v) or v <= 0 for v in vars(self.config).values()):
            raise ValueError('停车参数必须为正的有限值')
        if not 0.01 < self.config.crawl_speed <= self.config.max_speed <= 0.20:
            raise ValueError('速度须满足 0.01 < crawl_speed ≤ max_speed ≤ 0.20 m/s')
        if self.config.stop_margin >= self.config.position_tolerance:
            raise ValueError('stop_margin 须小于验收位置容差')

        project = Path(os.environ.get('ROBOT_PROJECT_ROOT') or Path.home() / 'Remote_ctrol')
        map_default = project / 'maps' / 'fastlio' / 'map.pcd'
        map_file = Path(self.declare_parameter('pcd_map', str(map_default)).value).expanduser().resolve()
        info = map_file.stat()
        if not map_file.is_file() or info.st_size == 0:
            raise ValueError(f'无效的定位 PCD 地图 {map_file}')
        self.map_key = [str(map_file), info.st_size, info.st_mtime_ns]
        default_goal = Path.home() / '.ros' / 'kybot_precision_parking' / 'goal.json'
        self.goal_file = Path(self.declare_parameter('goal_file', str(default_goal)).value).expanduser()

        self.state = 'IDLE'
        self.detail = '等待记点或开始停车'
        self.saved_goal = self._load_goal()
        self.goal = self.saved_goal
        self.path = None
        self.odom = self.localization = self.icp = None
        self.still_since = None
        self.stop_since = None
        self.last_other_command = -math.inf
        self.estopped = True
        self.patrol_locked = False
        self.action_reserved = False
        self.action_cancel = False
        self.action_handle = None
        self.action_done = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.command = self.create_publisher(Twist, '/cmd_vel_final', 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.preview = self.create_publisher(PathMessage, '~/path', qos)
        self.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/localization', lambda msg: setattr(self, 'localization', msg),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry, '/map_to_odom', lambda msg: setattr(self, 'icp', msg), qos_profile_sensor_data,
        )
        self.create_subscription(Bool, '/emergency_stop', self._on_estop, 10)
        self.create_subscription(Bool, '/patrol/stop_lock', self._on_patrol_lock, 10)
        self.create_subscription(Twist, '/cmd_vel_teleop', self._on_teleop, 10)
        self.create_subscription(Twist, '/cmd_vel_auto', self._on_nav, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self._on_initial_pose, 10)
        self.create_service(Trigger, '~/save_goal', self._save_goal)
        self.create_service(Trigger, '~/start', self._start)
        self.create_service(Trigger, '~/cancel', self._cancel)
        self.create_service(Trigger, '~/status', self._status)
        self.parking_server = ActionServer(
            self, PrecisionPark, '~/park',
            execute_callback=self._execute_parking,
            goal_callback=self._accept_parking,
            cancel_callback=self._cancel_parking,
        )
        self.timer = self.create_timer(CONTROL_PERIOD, self._tick)
        self.get_logger().info(f'精准停车实验就绪。记点文件 {self.goal_file}')

    def _load_goal(self):
        try:
            data = json.loads(self.goal_file.read_text())
            if data['map'] != self.map_key:
                raise ValueError('记点的地图版本与当前 PCD 不一致')
            values = tuple(float(v) for v in data['pose'])
            if len(values) != 3 or not all(math.isfinite(v) for v in values):
                raise ValueError('停车位姿格式无效')
            return Pose(*values)
        except FileNotFoundError:
            return None
        except (OSError, KeyError, TypeError, ValueError) as error:
            self.get_logger().warning(f'请重新记点。{error}')
            return None

    @property
    def busy(self):
        return self.state in ('WAITING', 'RUNNING', 'BRAKING', 'STOP_UNCONFIRMED')

    def _fresh(self, msg, max_age=FEEDBACK_AGE):
        if msg is None:
            return False
        stamp = Time.from_msg(msg.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds / 1e9
        return stamp.nanoseconds > 0 and -0.1 <= age <= max_age

    def _pose(self):
        # Fusion republishes TF with its own clock. Verify the source stamps as well.
        if not self._fresh(self.localization) or not self._fresh(self.icp, ICP_AGE):
            raise ValueError('等待 FAST-LIO＋ICP 定位，请在 RViz 设置初始位姿并确认匹配成功')
        tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        if not self._fresh(tf):
            raise ValueError('map → base_link 的 TF 已过期')
        position, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        if not all(math.isfinite(v) for v in (position.x, position.y, yaw)):
            raise ValueError('定位位姿无效')
        return Pose(position.x, position.y, yaw)

    def _on_odom(self, msg):
        continuous = self._fresh(self.odom)
        self.odom = msg
        twist = msg.twist.twist
        still = (self._fresh(msg) and abs(twist.linear.x) <= STOPPED_LINEAR
                 and abs(twist.angular.z) <= STOPPED_ANGULAR)
        if not still:
            self.still_since = None
        elif self.still_since is None or not continuous:
            self.still_since = time.monotonic()

    def _stopped(self, since=None):
        if self.still_since is None or not self._fresh(self.odom):
            return False
        start = self.still_since if since is None else max(self.still_since, since)
        return time.monotonic() - start >= SETTLE_TIME

    def _on_estop(self, msg):
        self.estopped = msg.data
        if self.estopped and self.busy:
            self._brake('FAILED', '急停已触发')

    def _on_patrol_lock(self, msg):
        self.patrol_locked = msg.data
        if self.patrol_locked and self.busy and self.state != 'WAITING':
            self._brake('FAILED', '巡航联锁已停车')

    def _on_teleop(self, _msg):
        self.last_other_command = time.monotonic()
        if self.busy:
            self._brake('CANCELED', '检测到手动接管')

    def _on_nav(self, msg):
        if abs(msg.linear.x) > 1e-6 or abs(msg.angular.z) > 1e-6:
            self.last_other_command = time.monotonic()
            if self.busy and self.state != 'WAITING':
                self._brake('FAILED', '检测到导航速度指令')

    def _on_initial_pose(self, _msg):
        self.icp = None
        if self.busy:
            self._brake('FAILED', '收到新的初始位姿')

    def _safe_pose(self):
        if self.estopped:
            raise ValueError('软件急停保持中')
        if self.patrol_locked:
            raise ValueError('巡航联锁保持中')
        if self.count_publishers(self.command.topic_name) > 1:
            raise ValueError('检测到多个精准停车速度发布者')
        if time.monotonic() - self.last_other_command < FEEDBACK_AGE:
            raise ValueError('等待释放手动或导航速度指令')
        if not self._fresh(self.odom):
            raise ValueError('底盘 /odom 反馈缺失或无效')
        twist = self.odom.twist.twist
        if not all(math.isfinite(v) for v in (twist.linear.x, twist.angular.z)):
            raise ValueError('底盘实际车速无效')
        return self._pose()

    def _set_state(self, state, detail):
        self.state, self.detail = state, detail
        self.get_logger().info(f'{state}　{detail}')
        if self.action_handle is not None:
            self.action_handle.publish_feedback(PrecisionPark.Feedback(state=state, message=detail))
        if self.action_done is not None and state in ('SUCCEEDED', 'FAILED', 'CANCELED'):
            if not self.action_done.done():
                self.action_done.set_result(PrecisionPark.Result(success=state == 'SUCCEEDED', message=detail))

    def _save_goal(self, _request, response):
        try:
            if self.busy or self.action_reserved or not self._stopped():
                raise ValueError('车停稳后再保存目标')
            pose = self._pose()
            self.goal_file.parent.mkdir(parents=True, exist_ok=True)
            with NamedTemporaryFile(mode='w', dir=self.goal_file.parent, delete=False) as temp:
                name = Path(temp.name)
                try:
                    json.dump({'map': self.map_key, 'pose': [pose.x, pose.y, pose.yaw]}, temp)
                    temp.close()
                    name.replace(self.goal_file)
                finally:
                    name.unlink(missing_ok=True)
            self.saved_goal = self.goal = pose
            self.path = None
            self._publish_path()
        except (OSError, ValueError, TransformException) as error:
            response.message = str(error)
            return response
        response.success = True
        response.message = f'已保存 x={pose.x:.3f} m, y={pose.y:.3f} m, yaw={math.degrees(pose.yaw):.1f}°'
        self._set_state('IDLE', response.message)
        return response

    def _start(self, _request, response):
        try:
            if self.busy or self.action_reserved:
                raise ValueError('已有停车或停稳确认在进行')
            if self.saved_goal is None:
                raise ValueError('先调用 save_goal 记停车点')
            self._begin_parking(self.saved_goal)
        except (ValueError, TransformException) as error:
            response.message = str(error)
            return response
        response.success, response.message = True, self.detail
        return response

    def _begin_parking(self, goal):
        if not self.command.get_subscription_count():
            raise ValueError('等待 /cmd_vel_final 接通速度仲裁')
        if not self._stopped():
            raise ValueError('等底盘停稳后再开始停车')
        pose = self._safe_pose()
        self.goal = goal
        if self._at_goal(pose):
            self._set_state('SUCCEEDED', f'车已在目标容差内并停稳。{self._error_text(pose)}')
            return
        p = self.config
        self.path = plan_path(pose, goal, p.min_turning_radius, p.max_start_distance)
        self._publish_path()
        now = time.monotonic()
        slow_length = min(p.slowdown_distance, self.path.length)
        drive_time = (self.path.length - slow_length) / p.max_speed + slow_length / p.crawl_speed
        self.run_deadline = now + max(40.0, 1.25 * drive_time + 5.0)
        self.last_tick = self.progress_at = now
        self.previous_pose = pose
        self.progress = self.progress_mark = self.commanded_speed = 0.0
        self._set_state('RUNNING', f'开始跟踪 {self.path.length:.2f} m 单向路径')

    def _accept_parking(self, request):
        if self.busy or self.action_reserved or request.pose.header.frame_id != 'map':
            return GoalResponse.REJECT
        p, q = request.pose.pose.position, request.pose.pose.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in (p.x, p.y, norm)) or abs(norm - 1.0) > 0.01:
            return GoalResponse.REJECT
        self.action_reserved = True
        self.action_cancel = False
        return GoalResponse.ACCEPT

    def _cancel_parking(self, _handle):
        self.action_cancel = True
        return CancelResponse.ACCEPT

    async def _execute_parking(self, handle):
        p, q = handle.request.pose.pose.position, handle.request.pose.pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.goal = Pose(p.x, p.y, yaw)
        self.action_handle = handle
        self.action_done = Future()
        self.handoff_deadline = time.monotonic() + HANDOFF_TIMEOUT
        self._set_state('WAITING', '等待 Nav2 交接和底盘停稳')
        try:
            result = await self.action_done
            if handle.is_cancel_requested:
                handle.canceled()
                result.success = False
            elif result.success:
                handle.succeed()
            else:
                handle.abort()
            return result
        finally:
            self.action_handle = self.action_done = None
            self.action_reserved = self.action_cancel = False

    def _cancel(self, _request, response):
        if self.busy:
            self._brake('CANCELED', '操作员取消停车')
        response.success = True
        response.message = self.detail if self.busy else '当前没有停车任务'
        return response

    def _status(self, _request, response):
        response.success = True
        response.message = f'{self.state}　{self.detail}'
        if self.goal is not None and (self.busy or self.state == 'IDLE'):
            try:
                response.message += f'。{self._error_text(self._pose())}'
            except (ValueError, TransformException):
                response.message += '。等待定位'
        return response

    def _publish_path(self):
        message = PathMessage()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        if self.path:
            for x, y in self.path.points:
                pose = PoseStamped(header=message.header)
                pose.pose.position.x, pose.pose.position.y = x, y
                pose.pose.orientation.w = 1.0
                message.poses.append(pose)
        self.preview.publish(message)

    def _at_goal(self, pose):
        x, y, angle = pose_error(pose, self.goal)
        return (math.hypot(x, y) <= self.config.position_tolerance
                and abs(angle) <= math.radians(self.config.yaw_tolerance_deg))

    def _error_text(self, pose):
        x, y, angle = pose_error(pose, self.goal)
        return f'纵向 {x*100:+.1f} cm，横向 {y*100:+.1f} cm，朝向 {math.degrees(angle):+.1f}°'

    def _brake(self, outcome, reason):
        if self.state in ('WAITING', 'RUNNING'):
            self.stop_since = time.monotonic()
            self.brake_outcome = outcome
            self._set_state('BRAKING', reason)
        elif self.state == 'BRAKING' and self.brake_outcome == 'SUCCEEDED':
            self.brake_outcome = outcome
            self._set_state('BRAKING', reason)
        self.command.publish(Twist())

    def _finish_stop(self):
        self.command.publish(Twist())
        if not self._stopped(self.stop_since):
            if self.state == 'BRAKING' and time.monotonic() - self.stop_since > 4.0:
                self.brake_outcome = 'FAILED'
                self._set_state('STOP_UNCONFIRMED', '等待底盘停稳反馈，持续发送零速')
            return
        outcome, detail = self.brake_outcome, self.detail
        if outcome == 'SUCCEEDED':
            try:
                pose = self._pose()
                outcome = 'SUCCEEDED' if self._at_goal(pose) else 'FAILED'
                detail = f'停车完成。{self._error_text(pose)}'
                if outcome == 'FAILED':
                    detail = f'停稳后超出目标容差。{self._error_text(pose)}'
            except (ValueError, TransformException) as error:
                outcome, detail = 'FAILED', f'已停稳，无法确认停车误差。{error}'
        self._set_state(outcome, detail)

    def _tick(self):
        if not self.busy:
            return
        if self.action_cancel and (self.state in ('WAITING', 'RUNNING') or (
                self.state == 'BRAKING' and self.brake_outcome == 'SUCCEEDED')):
            self._brake('CANCELED', '巡检已取消精停')
        if self.state == 'WAITING':
            self._handoff()
            return
        if self.state != 'RUNNING':
            self._finish_stop()
            return
        try:
            self._track()
        except (ValueError, TransformException) as error:
            self._brake('FAILED', str(error))

    def _handoff(self):
        now = time.monotonic()
        if not self.patrol_locked and self._stopped() and now - self.last_other_command >= FEEDBACK_AGE:
            try:
                self._begin_parking(self.goal)
            except (ValueError, TransformException) as error:
                self._set_state('FAILED', str(error))
        elif now >= self.handoff_deadline:
            reason = ('交接超时，巡航联锁仍保持停车' if self.patrol_locked
                      else '交接超时，未确认 Nav2 停车')
            self._brake('FAILED', reason)

    def _track(self):
        pose = self._safe_pose()
        now = time.monotonic()
        dt = now - self.last_tick
        if now > self.run_deadline or dt > FEEDBACK_AGE:
            raise ValueError('停车超时或控制周期中断')
        self.last_tick = now
        dx, dy, dyaw = pose_error(pose, self.previous_pose)
        if math.hypot(dx, dy) > 0.15 or abs(dyaw) > math.radians(15):
            raise ValueError('定位出现突变')
        self.previous_pose = pose
        progress, deviation = self.path.project(pose)
        self.progress = max(self.progress, progress)
        if deviation > 0.20 or self.odom.twist.twist.linear.x < -0.025:
            raise ValueError('车辆偏离规划路径或出现反向运动')
        if self.progress >= self.progress_mark + 0.01:
            self.progress_mark, self.progress_at = self.progress, now
        if now - self.progress_at > 3.0:
            raise ValueError('持续无进展，请核对底盘状态和最低稳定车速')

        remaining = self.path.length - self.progress
        p = self.config
        measured = self.odom.twist.twist.linear.x
        brake_at = p.stop_margin + braking_distance(measured, p.braking_delay, p.braking_deceleration)
        longitudinal, _, _ = pose_error(pose, self.goal)
        if remaining <= brake_at or longitudinal >= 0:
            self._brake('SUCCEEDED', '到达刹停点')
            return
        target = self.path.lookahead(self.progress + p.lookahead)
        curvature = pursuit_curvature(pose, target, p.min_turning_radius)
        desired = approach_speed(remaining, p.max_speed, p.crawl_speed, p.slowdown_distance)
        speed = min(self.commanded_speed + p.max_acceleration * dt, desired)
        self.commanded_speed = speed
        command = Twist()
        command.linear.x, command.angular.z = speed, speed * curvature
        self.command.publish(command)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = PrecisionParking()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if node.busy and rclpy.ok():
                node.command.publish(Twist())
                time.sleep(0.05)
            node.destroy_node()
        rclpy.try_shutdown()

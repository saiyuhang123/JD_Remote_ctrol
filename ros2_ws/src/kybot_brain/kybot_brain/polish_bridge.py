"""Elite 打磨应用的任务级服务桥接。

底层 elite_polish_app 目前使用 Int32 话题：
  /elite_forceapp_cmd         3=视觉+打磨, 6=悬空模拟打磨, 5=安全取消, 0=回打磨 Home
  /elite_forceapp_cmd_result  100=回打磨 Home, 104=成功, 204=失败, 205=取消, 206=停止未确认, 207=启动前拒绝

本节点把它封装成阻塞到终态的 Trigger 服务，供 mission_executor 和
kybot_brain 复用，并透传底层明确的成功、失败、取消结果。
"""

import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger

ARM_STOPPED = '机械臂软件急停保持中，打磨或回位任务已中止'
POLISH_SAFE_RESULTS = frozenset({104, 204, 205})
POLISH_REQUEST_REJECTED = 207
POLISH_TERMINAL_RESULTS = POLISH_SAFE_RESULTS | {206, POLISH_REQUEST_REJECTED}
POLISH_TOOL_MUST_BE_OFF = '请先确认打磨头已关闭，再执行打磨或回位'

class PolishBridge(Node):
    """为 Elite 打磨状态机提供串行、可等待、可取消的服务接口。"""

    def __init__(self):
        super().__init__('elite_polish_bridge')
        self.declare_parameter('run_timeout_sec', 900.0)
        self.declare_parameter('home_timeout_sec', 90.0)
        self._run_timeout = float(self.get_parameter('run_timeout_sec').value)
        self._home_timeout = float(self.get_parameter('home_timeout_sec').value)

        self._cond = threading.Condition()
        self._busy = False
        self._cancel_requested = False
        self._run_id = 0
        self._active_run_id = None
        self._result_run_id = None
        self._detail_run_id = None
        self._last_result = None
        self._last_detail = ''
        self._fault_latched = False
        self._arm_stop_latched = False
        self._state = 'IDLE'

        self._cmd_pub = self.create_publisher(
            Int32, '/elite_forceapp_cmd', 1)
        self._status_pub = self.create_publisher(
            String, '/elite_polish/status', 10)
        self.create_subscription(
            Int32, '/elite_forceapp_cmd_result', self._on_result, 10)
        self.create_subscription(
            String, '/elite_forceapp_result_detail', self._on_detail, 10)
        self.create_subscription(
            Bool, '/elite_arm/emergency_stopped', self._on_arm_stop,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # _begin 拒绝并发执行请求。让真实和模拟请求在执行期间就收到忙碌响应。
        self._run_group = ReentrantCallbackGroup()
        self._cancel_group = MutuallyExclusiveCallbackGroup()
        self._home_group = MutuallyExclusiveCallbackGroup()
        self.create_service(
            Trigger, '/elite_polish/run', self._run,
            callback_group=self._run_group)
        self.create_service(
            Trigger, '/elite_polish/simulate', self._simulate,
            callback_group=self._run_group)
        self.create_service(
            Trigger, '/elite_polish/cancel', self._cancel,
            callback_group=self._cancel_group)
        self.create_service(
            Trigger, '/elite_polish/home', self._home,
            callback_group=self._home_group)
        self.create_service(
            Trigger, '/elite_polish/get_status', self._get_status)

        self._publish_state('IDLE', '打磨桥接已就绪')
        self.get_logger().info(
            'Elite polish bridge ready: /elite_polish/run|simulate|cancel|home')

    def _publish_command(self, value):
        with self._cond:
            if not self._arm_stop_latched:
                self._cmd_pub.publish(Int32(data=int(value)))

    def _publish_state(self, state, detail=''):
        with self._cond:
            if self._arm_stop_latched:
                state, detail = 'EMERGENCY_STOP', ARM_STOPPED
            self._state = state
        msg = String()
        msg.data = state + (': ' + detail if detail else '')
        self._status_pub.publish(msg)
        self.get_logger().info(msg.data)

    def _on_arm_stop(self, message):
        if not message.data:
            return
        with self._cond:
            self._arm_stop_latched = True
            self._cond.notify_all()
        self._publish_state('EMERGENCY_STOP', ARM_STOPPED)

    def _core_online(self):
        return (self.count_subscribers('/elite_forceapp_cmd') > 0
                and self.count_publishers('/elite_forceapp_cmd_result') > 0)

    def _on_result(self, msg):
        with self._cond:
            run_id = self._active_run_id
            if run_id is None or not self._busy:
                accepted = False
            else:
                accepted = True
                self._result_run_id = run_id
                self._last_result = int(msg.data)
                self._cond.notify_all()
        if accepted:
            self.get_logger().info(
                '收到打磨任务 %d 的底层结果码: %d' % (run_id, msg.data))
        else:
            self.get_logger().warning('忽略空闲期迟到的打磨结果码: %d' % msg.data)

    def _on_detail(self, msg):
        with self._cond:
            if self._active_run_id is None or not self._busy:
                return
            self._detail_run_id = self._active_run_id
            self._last_detail = msg.data.strip()
            self._cond.notify_all()

    def _begin(self):
        with self._cond:
            if self._busy or self._fault_latched or self._arm_stop_latched:
                return None
            self._run_id += 1
            self._active_run_id = self._run_id
            self._busy = True
            self._cancel_requested = False
            self._result_run_id = None
            self._detail_run_id = None
            self._last_result = None
            self._last_detail = ''
            return self._run_id

    def _finish(self, run_id):
        with self._cond:
            if self._active_run_id != run_id:
                return
            self._busy = False
            self._active_run_id = None
            self._cancel_requested = False
            self._cond.notify_all()

    def _latch_fault(self, run_id, detail):
        with self._cond:
            if self._active_run_id != run_id:
                return
            self._fault_latched = True
            self._busy = True
            self._cond.notify_all()
        self._publish_state('FAULT_LATCHED', detail)

    def _wait_for(self, run_id, expected, timeout):
        deadline = time.monotonic() + timeout
        with self._cond:
            while (self._result_run_id != run_id
                   or self._last_result not in expected):
                remaining = deadline - time.monotonic()
                if self._arm_stop_latched or remaining <= 0.0 or self._active_run_id != run_id:
                    return None
                self._cond.wait(timeout=min(0.5, remaining))
            return None if self._arm_stop_latched else self._last_result

    def _wait_for_detail(self, run_id, timeout=0.5):
        """结果码和详细原因来自两个话题，容忍 DDS 跨话题到达乱序。"""
        deadline = time.monotonic() + timeout
        with self._cond:
            while self._detail_run_id != run_id or not self._last_detail:
                remaining = deadline - time.monotonic()
                if self._arm_stop_latched or remaining <= 0.0 or self._active_run_id != run_id:
                    break
                self._cond.wait(timeout=remaining)
            return self._last_detail if self._detail_run_id == run_id else ''

    def _request_safe_cancel(self):
        """命令5由底层负责关打磨头、退出力控、安全退刀并回打磨 Home。"""
        self._publish_command(5)

    def _run(self, _request, response):
        return self._execute_polishing(response, 3, '打磨', '已下发命令3（深度视觉+自动打磨）')

    def _simulate(self, _request, response):
        return self._execute_polishing(response, 6, '模拟打磨', '已下发模拟打磨，打磨头保持关闭')

    def _execute_polishing(self, response, command, label, start_detail):
        if self._arm_stop_latched:
            response.message = ARM_STOPPED
            return response
        if not self._core_online():
            response.success = False
            response.message = ('打磨底层未就绪: 请检查 ysURForceAppControl '
                                '和 /elite_forceapp_cmd_result')
            return response
        with self._cond:
            run_id = self._begin()
            if run_id is None:
                response.success = False
                response.message = ('打磨故障已锁存，请检查底层并重启桥接'
                                    if self._fault_latched
                                    else '已有打磨/回位任务正在执行')
                return response
            self._publish_state('RUNNING', start_detail)
            self._publish_command(command)

        confirmed = False
        try:
            result = self._wait_for(run_id, POLISH_TERMINAL_RESULTS, self._run_timeout)
            confirmed = result in POLISH_SAFE_RESULTS or result == POLISH_REQUEST_REJECTED
            detail = self._wait_for_detail(run_id) if result is not None else ''
            if self._arm_stop_latched:
                response.message = ARM_STOPPED
                return response
            if result == 104:
                response.success = True
                response.message = detail or f'{label}成功并已回打磨 Home'
                self._publish_state('COMPLETED', response.message)
            elif result == 205:
                response.success = False
                response.message = detail or f'{label}已取消并已回打磨 Home'
                self._publish_state('CANCELED', response.message)
            elif result == 204:
                response.success = False
                response.message = detail or f'{label}失败，已安全收尾并回打磨 Home'
                self._publish_state('FAILED', response.message)
            elif result == POLISH_REQUEST_REJECTED:
                response.message = detail or POLISH_TOOL_MUST_BE_OFF
                self._publish_state('FAILED', response.message)
            elif result == 206:
                response.success = False
                response.message = detail or f'{label}停止状态未确认，已锁定新任务'
            elif result is None:
                self._request_safe_cancel()
                # 超时后仍须收到本任务的收尾终态；未确认时保持 busy 并锁存故障。
                safe_result = self._wait_for(
                    run_id, POLISH_TERMINAL_RESULTS, self._home_timeout)
                confirmed = (safe_result in POLISH_SAFE_RESULTS
                             or safe_result == POLISH_REQUEST_REJECTED)
                response.success = False
                if safe_result == POLISH_REQUEST_REJECTED:
                    response.message = self._wait_for_detail(run_id) or POLISH_TOOL_MUST_BE_OFF
                else:
                    response.message = (
                        f'{label}等待超时，安全取消已完成'
                        if confirmed else
                        f'{label}等待超时，安全取消未确认，故障已锁存')
                self._publish_state('FAILED', response.message)
            else:
                response.success = False
                response.message = '打磨返回未知结果码: %s' % result
                self._publish_state('FAILED', response.message)
            return response
        finally:
            if confirmed:
                self._finish(run_id)
            else:
                self._latch_fault(run_id, response.message or '打磨任务状态未确认')

    def _cancel(self, _request, response):
        with self._cond:
            if self._arm_stop_latched:
                response.message = ARM_STOPPED
                return response
            if self._fault_latched:
                response.success = False
                response.message = '打磨停止未确认，故障已锁存；请检查底层并重启桥接'
                return response
            if not self._busy:
                response.success = False
                response.message = '当前没有打磨任务'
                return response
            self._cancel_requested = True
            self._publish_state('CANCELING', '正在停止当前打磨任务并检查回位')
            self._request_safe_cancel()
        response.success = True
        response.message = '已下发打磨安全取消请求'
        return response

    def _home(self, _request, response):
        if self._arm_stop_latched:
            response.message = ARM_STOPPED
            return response
        if not self._core_online():
            response.success = False
            response.message = '打磨底层未就绪'
            return response
        run_id = self._begin()
        if run_id is None:
            response.success = False
            response.message = ('打磨故障已锁存，请检查底层并重启桥接'
                                if self._fault_latched
                                else '已有打磨/回位任务正在执行')
            return response
        confirmed = False
        try:
            self._publish_state('HOMING', '关闭打磨头并回打磨 Home')
            self._publish_command(0)
            result = self._wait_for(run_id, {100, 204, 205, POLISH_REQUEST_REJECTED}, self._home_timeout)
            if self._arm_stop_latched:
                response.message = ARM_STOPPED
                return response
            if result == POLISH_REQUEST_REJECTED:
                confirmed = True
                response.message = self._wait_for_detail(run_id) or POLISH_TOOL_MUST_BE_OFF
                self._publish_state('FAILED', response.message)
                return response
            # 若底层原本正由手动命令执行打磨，命令0会把它安全取消并返回
            # 204/205 同样确认机械臂已经回到打磨 Home。
            confirmed = result in (100, 204, 205)
            response.success = confirmed
            response.message = (
                '机械臂已回打磨 Home' if confirmed else
                '回打磨 Home 等待超时，故障已锁存')
            self._publish_state(
                'IDLE' if confirmed else 'FAILED', response.message)
            return response
        finally:
            if confirmed:
                self._finish(run_id)
            else:
                self._latch_fault(run_id, response.message or '回位状态未确认')

    def _get_status(self, _request, response):
        with self._cond:
            response.success = not self._busy and not self._arm_stop_latched
            response.message = self._state
        return response


def main(args=None):
    rclpy.init(args=args)
    node = PolishBridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

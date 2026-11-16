from types import SimpleNamespace
import time

from .models import PatrolError


class PointActionClient:
    def __init__(self, node, callback_group=None, grasp_timeout=300.0,
                 polish_timeout=1020.0, *, trigger_type=None, script_type=None):
        if trigger_type is None:
            from std_srvs.srv import Trigger
            trigger_type = Trigger
        if script_type is None:
            from std_msgs.msg import String
            script_type = String
        self._Trigger = trigger_type
        self._String = script_type
        self.node = node
        self.grasp_timeout = float(grasp_timeout)
        self.polish_timeout = float(polish_timeout)
        self.grasp = node.create_client(
            trigger_type, '/yolo_grasp/grasp_hold', callback_group=callback_group)
        self.polish = node.create_client(
            trigger_type, '/elite_polish/run', callback_group=callback_group)
        self.polish_cancel = node.create_client(
            trigger_type, '/elite_polish/cancel', callback_group=callback_group)
        self.grasp_home = node.create_client(
            trigger_type, '/yolo_grasp/home2', callback_group=callback_group)
        self.polish_home = node.create_client(
            trigger_type, '/elite_polish/home', callback_group=callback_group)
        self.grasp_stop = node.create_publisher(
            script_type, '/script_sender/script_command', 10)
        self._active_action = ''
        self._pending_motion = None
        self._stop_unconfirmed = False
        self._stop_accepted = False

    def run(self, action, _step, flags=None):
        if action not in ('grasp', 'polish'):
            return SimpleNamespace(success=False, error_code='INVALID_DATA',
                                   message='不支持的机械臂动作：' + action)
        if self._active_action:
            raise PatrolError('ARM_NOT_STOWED', '上一次机械臂动作尚未确认收回 Home2')
        client = self.grasp if action == 'grasp' else self.polish
        timeout = self.grasp_timeout if action == 'grasp' else self.polish_timeout
        return self._call(client, timeout, action, flags)

    def depart(self, flags=None):
        if not self._active_action:
            return
        action = self._active_action
        pending = self._pending_motion
        # /elite_polish/cancel only acknowledges a request. A completed run
        # response permits its safe-home service to confirm recovery; a failed
        # future or grasp's uninterruptible workflow cannot authorize recovery.
        can_home = (action == 'polish' and self._stop_accepted and
                    pending is not None and pending.done())
        if can_home:
            try:
                can_home = pending.result() is not None
            except Exception:
                can_home = False
        if ((self._stop_unconfirmed and not can_home) or
                (pending is not None and not pending.done())):
            raise PatrolError('ARM_NOT_STOWED', '机械臂停止未确认，禁止收臂及继续导航')
        try:
            response = self._call(
                self.grasp_home if action == 'grasp' else self.polish_home,
                90.0, action, flags)
        except Exception as error:
            raise PatrolError('ARM_NOT_STOWED', f'机械臂收回 Home2 异常：{error}') from error
        if response is None or not response.success:
            raise PatrolError('ARM_NOT_STOWED', '机械臂未确认收回 Home2，禁止继续导航')
        self._active_action = ''
        self._pending_motion = None
        self._stop_unconfirmed = False
        self._stop_accepted = False

    def _stop(self, action):
        """Attempt a physical stop; request acknowledgement is not completion."""
        self._stop_unconfirmed = True
        self._stop_accepted = False
        try:
            if action == 'grasp':
                # kybot_grasp exposes no cancel/stop service. Its controller
                # uses this topic for stopj too, but its workflow can send more
                # moves afterwards. Keep the interlock latched for recovery.
                self.grasp_stop.publish(self._String(
                    data='def prog():\n    stopj(0.5)\nend'))
                return '已尝试 stopj；抓取端无停止确认服务，联锁保持'
            if self.polish_cancel.service_is_ready():
                future = self.polish_cancel.call_async(self._Trigger.Request())
                deadline = time.monotonic() + 2.0
                while not future.done() and time.monotonic() < deadline:
                    time.sleep(0.05)
                if future.done() and future.result().success:
                    self._stop_accepted = True
                    return '已下发安全取消请求；仍需等待原动作结束并确认 Home2'
        except Exception:
            pass
        return '停止未确认，联锁保持'

    def _call(self, client, timeout, action, flags):
        name = '抓取' if action == 'grasp' else '打磨'
        if flags is not None and flags.cancel_requested:
            return SimpleNamespace(success=False, error_code='CANCELED',
                                   message=name + '已取消，未下发动作')
        if not client.wait_for_service(timeout_sec=2.0):
            return SimpleNamespace(success=False, error_code='ACTION_UNAVAILABLE',
                                   message=name + '服务未就绪')
        # Register before sending: call_async itself can fail after dispatch.
        self._active_action = action
        try:
            future = client.call_async(self._Trigger.Request())
        except Exception as error:
            detail = self._stop(action)
            return SimpleNamespace(success=False, error_code='ACTION_FAILED',
                                   message=f'{error}；{detail}')
        self._pending_motion = future
        deadline = time.monotonic() + timeout
        while True:
            if flags is not None and flags.cancel_requested:
                detail = self._stop(action)
                return SimpleNamespace(success=False, error_code='CANCELED',
                                       message=name + '已取消；' + detail)
            if future.done():
                break
            if time.monotonic() >= deadline:
                # Retain the future: retiring a request does not stop motion,
                # and Home2 must not race an unfinished server workflow.
                detail = self._stop(action)
                return SimpleNamespace(success=False, error_code='ACTION_TIMEOUT',
                                       message=name + '等待超时；' + detail)
            time.sleep(0.1)
        try:
            result = future.result()
        except Exception as error:
            detail = self._stop(action)
            return SimpleNamespace(success=False, error_code='ACTION_FAILED',
                                   message=f'{error}；{detail}')
        return SimpleNamespace(success=bool(result.success), error_code='' if result.success else 'ACTION_FAILED',
                               message=result.message)

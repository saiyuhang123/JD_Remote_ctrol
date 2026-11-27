from types import SimpleNamespace
import time

from .models import ARM_POINT_ACTION_LABELS, PatrolError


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
        self.place = node.create_client(
            trigger_type, '/yolo_grasp/place', callback_group=callback_group)
        self.place_cancel = node.create_client(
            trigger_type, '/yolo_grasp/cancel_place', callback_group=callback_group)
        self.polish = node.create_client(
            trigger_type, '/elite_polish/run', callback_group=callback_group)
        self.polish_cancel = node.create_client(
            trigger_type, '/elite_polish/cancel', callback_group=callback_group)
        self.grasp_home = node.create_client(
            trigger_type, '/yolo_grasp/stow', callback_group=callback_group)
        self.polish_home = node.create_client(
            trigger_type, '/elite_polish/home', callback_group=callback_group)
        self.grasp_stop = node.create_publisher(
            script_type, '/script_sender/script_command', 10)
        self._active_action = ''
        self._pending_motion = None
        self._stop_unconfirmed = False
        self._stop_accepted = False

    def run(self, action, _step, flags=None):
        if action not in ARM_POINT_ACTION_LABELS:
            return SimpleNamespace(success=False, error_code='INVALID_DATA',
                                   message='不支持的机械臂动作：' + action)
        if self._active_action:
            raise PatrolError('ARM_NOT_STOWED', '上一次机械臂动作尚未确认到达导航收臂位')
        client = {'grasp': self.grasp, 'place': self.place, 'polish': self.polish}[action]
        timeout = self.polish_timeout if action == 'polish' else self.grasp_timeout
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
                self.polish_home if action == 'polish' else self.grasp_home,
                90.0, action, flags)
        except Exception as error:
            raise PatrolError('ARM_NOT_STOWED', f'机械臂返回导航收臂位异常：{error}') from error
        if response is None or not response.success:
            raise PatrolError('ARM_NOT_STOWED', '机械臂未确认到达导航收臂位，禁止继续导航')
        self._active_action = ''
        self._pending_motion = None
        self._stop_unconfirmed = False
        self._stop_accepted = False

    def _cancel_placement(self):
        if not self.place_cancel.service_is_ready():
            return False
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            future = self.place_cancel.call_async(self._Trigger.Request())
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            if not future.done():
                break
            if future.result().success:
                return True
            # 取消服务可能先于原动作回调被调度；等待原动作开始或结束。
            if self._pending_motion is None or self._pending_motion.done():
                break
            time.sleep(0.05)
        return False

    def _stop(self, action, client):
        """Attempt a physical stop; request acknowledgement is not completion."""
        self._stop_unconfirmed = True
        self._stop_accepted = False
        if client is self.place:
            try:
                if self._cancel_placement():
                    return '已请求停止放置，收臂联锁保持'
            except Exception:
                pass
        try:
            if action != 'polish':
                self.grasp_stop.publish(self._String(
                    data='def prog():\n    stopj(0.5)\nend'))
                return '已尝试 stopj；机械臂无停止确认服务，联锁保持'
            if self.polish_cancel.service_is_ready():
                future = self.polish_cancel.call_async(self._Trigger.Request())
                deadline = time.monotonic() + 2.0
                while not future.done() and time.monotonic() < deadline:
                    time.sleep(0.05)
                if future.done() and future.result().success:
                    self._stop_accepted = True
                    return '已下发安全取消请求，仍需等待原动作结束并确认收臂'
        except Exception:
            pass
        return '停止未确认，联锁保持'

    def _call(self, client, timeout, action, flags):
        name = ARM_POINT_ACTION_LABELS[action]
        if flags is not None and flags.cancel_requested:
            return SimpleNamespace(success=False, error_code='CANCELED',
                                   message=name + '已取消，未下发动作')
        if not client.wait_for_service(timeout_sec=2.0):
            return SimpleNamespace(success=False, error_code='ACTION_UNAVAILABLE',
                                   message=name + '服务未就绪')
        if flags is not None and flags.cancel_requested:
            return SimpleNamespace(success=False, error_code='CANCELED',
                                   message=name + '已取消，未下发动作')
        # Register before sending: call_async itself can fail after dispatch.
        self._active_action = action
        try:
            future = client.call_async(self._Trigger.Request())
        except Exception as error:
            detail = self._stop(action, client)
            return SimpleNamespace(success=False, error_code='ACTION_FAILED',
                                   message=f'{error}；{detail}')
        self._pending_motion = future
        deadline = time.monotonic() + timeout
        while True:
            if flags is not None and flags.cancel_requested:
                detail = self._stop(action, client)
                return SimpleNamespace(success=False, error_code='CANCELED',
                                       message=name + '已取消；' + detail)
            if future.done():
                break
            if time.monotonic() >= deadline:
                # Keep the future so the stow request waits for the active motion.
                detail = self._stop(action, client)
                return SimpleNamespace(success=False, error_code='ACTION_TIMEOUT',
                                       message=name + '等待超时；' + detail)
            time.sleep(0.1)
        try:
            result = future.result()
        except Exception as error:
            detail = self._stop(action, client)
            return SimpleNamespace(success=False, error_code='ACTION_FAILED',
                                   message=f'{error}；{detail}')
        return SimpleNamespace(success=bool(result.success), error_code='' if result.success else 'ACTION_FAILED',
                               message=result.message)

from types import SimpleNamespace
import time

from std_srvs.srv import Trigger

from .models import PatrolError


class PointActionClient:
    def __init__(self, node, callback_group=None, grasp_timeout=300.0,
                 polish_timeout=1020.0):
        self.node = node
        self.grasp_timeout = float(grasp_timeout)
        self.polish_timeout = float(polish_timeout)
        self.grasp = node.create_client(
            Trigger, '/yolo_grasp/grasp_hold', callback_group=callback_group)
        self.polish = node.create_client(
            Trigger, '/elite_polish/run', callback_group=callback_group)
        self.polish_cancel = node.create_client(
            Trigger, '/elite_polish/cancel', callback_group=callback_group)
        self.grasp_home = node.create_client(
            Trigger, '/yolo_grasp/home2', callback_group=callback_group)
        self.polish_home = node.create_client(
            Trigger, '/elite_polish/home', callback_group=callback_group)
        self._active_action = ''

    def run(self, action, _step, flags=None):
        if action not in ('grasp', 'polish'):
            return SimpleNamespace(success=False, error_code='INVALID_DATA',
                                   message='不支持的机械臂动作：' + action)
        client = self.grasp if action == 'grasp' else self.polish
        timeout = self.grasp_timeout if action == 'grasp' else self.polish_timeout
        response = self._call(client, timeout, action, flags)
        if response is not None and response.success:
            self._active_action = action
        return response

    def depart(self, flags=None):
        if not self._active_action:
            return
        action = self._active_action
        self._active_action = ''
        response = self._call(
            self.grasp_home if action == 'grasp' else self.polish_home,
            90.0, action, flags)
        if response is None or not response.success:
            raise PatrolError('ARM_NOT_STOWED', '机械臂未确认收回 Home2，禁止继续导航')

    def _call(self, client, timeout, action, flags):
        name = '抓取' if action == 'grasp' else '打磨'
        if not client.wait_for_service(timeout_sec=2.0):
            return SimpleNamespace(success=False, error_code='ACTION_UNAVAILABLE',
                                   message=name + '服务未就绪')
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + timeout
        cancel_sent = False
        while not future.done():
            if flags is not None and flags.cancel_requested and not cancel_sent:
                cancel_sent = True
                if action == 'polish' and self.polish_cancel.service_is_ready():
                    self.polish_cancel.call_async(Trigger.Request())
            if time.monotonic() >= deadline:
                try:
                    client.remove_pending_request(future)
                except Exception:
                    pass
                if action == 'polish' and self.polish_cancel.service_is_ready():
                    self.polish_cancel.call_async(Trigger.Request())
                return SimpleNamespace(success=False, error_code='ACTION_TIMEOUT',
                                       message=name + '等待超时')
            time.sleep(0.1)
        try:
            result = future.result()
        except Exception as error:
            return SimpleNamespace(success=False, error_code='ACTION_FAILED',
                                   message=str(error))
        return SimpleNamespace(success=bool(result.success), error_code='' if result.success else 'ACTION_FAILED',
                               message=result.message)

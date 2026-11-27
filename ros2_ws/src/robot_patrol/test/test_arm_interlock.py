"""Arm safety regressions using fake devices, without loading ROS modules."""
import ast
from concurrent.futures import Future
from pathlib import Path
import threading
from types import SimpleNamespace as NS

import pytest

import robot_patrol.engine as engine_module
from robot_patrol.engine import ControlFlags, PatrolEngine, STATE_FAILED, STATE_SUCCEEDED
from robot_patrol.models import PatrolError
from test_engine import FakeDriver, make_store, snapshot
from test_point_actions import FakeActionNode, make_action_client


@pytest.mark.parametrize('action,service,home', [
    ('grasp', '/yolo_grasp/grasp_hold', '/yolo_grasp/stow'),
    ('polish', '/elite_polish/run', '/elite_polish/home'),
])
def test_failed_dispatched_action_still_requires_home(action, service, home):
    node = FakeActionNode()
    client = make_action_client(node)
    original_call = node.clients[service].call_async

    def dispatch(request):
        assert client._active_action == action, 'interlock must precede dispatch'
        return original_call(request)

    node.clients[service].call_async = dispatch
    node.clients[service].succeed = False
    assert not client.run(action, NS()).success
    assert client._active_action == action
    with pytest.raises(PatrolError, match='导航收臂位'):
        client.run('polish' if action == 'grasp' else 'grasp', NS())
    client.depart()
    assert node.clients[home].calls == 1
    assert client._active_action == ''


@pytest.mark.parametrize('action,home', [
    ('grasp', '/yolo_grasp/stow'), ('polish', '/elite_polish/home'),
])
def test_failed_home_keeps_interlock_and_retries(action, home):
    node = FakeActionNode()
    client = make_action_client(node)
    assert client.run(action, NS()).success
    node.clients[home].succeed = False
    for _ in range(2):
        with pytest.raises(PatrolError) as error:
            client.depart()
        assert error.value.code == 'ARM_NOT_STOWED'
        assert client._active_action == action
    assert node.clients[home].calls == 2
    node.clients[home].succeed = True
    client.depart()
    client.depart()
    assert node.clients[home].calls == 3
    assert client._active_action == ''


@pytest.mark.parametrize('phase', ['dispatch', 'response'])
def test_action_exception_keeps_interlock(phase):
    node = FakeActionNode()
    client = make_action_client(node)

    def fail(_request):
        assert client._active_action == 'grasp'
        if phase == 'dispatch':
            raise RuntimeError('send failed after possible dispatch')
        future = Future()
        future.set_exception(RuntimeError('lost response'))
        return future

    node.clients['/yolo_grasp/grasp_hold'].call_async = fail
    assert client.run('grasp', NS()).error_code == 'ACTION_FAILED'
    assert client._active_action == 'grasp'
    assert len(node.scripts) == 1
    with pytest.raises(PatrolError) as error:
        client.depart()
    assert error.value.code == 'ARM_NOT_STOWED'


@pytest.mark.parametrize('action,service,home', [
    ('grasp', '/yolo_grasp/grasp_hold', '/yolo_grasp/stow'),
    ('place', '/yolo_grasp/place', '/yolo_grasp/stow'),
    ('polish', '/elite_polish/run', '/elite_polish/home'),
])
@pytest.mark.parametrize('operation', ['cancel', 'timeout'])
def test_cancel_and_timeout_attempt_real_stop_and_keep_home_required(
        action, service, home, operation):
    node = FakeActionNode()
    client = make_action_client(node, grasp_timeout=0., polish_timeout=0.)
    flags = ControlFlags()
    pending = Future()

    def dispatch(_request):
        if operation == 'cancel':
            flags.request_cancel()
        return pending

    node.clients[service].call_async = dispatch
    result = client.run(action, NS(), flags)
    assert result.error_code == ('CANCELED' if operation == 'cancel' else 'ACTION_TIMEOUT')
    if action == 'grasp':
        assert [msg.data for msg in node.scripts] == ['def prog():\n    stopj(0.5)\nend']
        assert '无停止确认服务' in result.message
    elif action == 'place':
        assert node.clients['/yolo_grasp/cancel_place'].calls == 1
        assert not node.scripts
    else:
        assert node.clients['/elite_polish/cancel'].calls == 1
    assert client._active_action == action
    assert client._stop_unconfirmed
    assert not pending.cancelled(), 'local cancellation cannot prove server stopped'
    with pytest.raises(PatrolError) as error:
        client.depart()
    assert error.value.code == 'ARM_NOT_STOWED'
    assert node.clients[home].calls == 0, 'Stow must wait for the active workflow'
    pending.set_result(NS(success=True, message='late response'))
    if action != 'polish':
        with pytest.raises(PatrolError):
            client.depart()
        assert client._active_action == action, 'late success is no stop acknowledgement'
    else:
        client.depart()
        assert client._active_action == ''


@pytest.mark.parametrize('action,home', [
    ('grasp', '/yolo_grasp/stow'), ('polish', '/elite_polish/home'),
])
def test_home_timeout_keeps_interlock_and_attempts_stop(action, home, monkeypatch):
    node = FakeActionNode()
    client = make_action_client(node)
    assert client.run(action, NS()).success
    pending = Future()
    node.clients[home].call_async = lambda _request: pending
    import robot_patrol.point_action_client as client_module
    ticks = iter(range(0, 10000, 100))
    monkeypatch.setattr(client_module.time, 'monotonic', lambda: next(ticks))
    with pytest.raises(PatrolError) as error:
        client.depart()
    assert error.value.code == 'ARM_NOT_STOWED'
    assert client._active_action == action
    if action == 'grasp':
        assert len(node.scripts) == 1
    else:
        assert node.clients['/elite_polish/cancel'].calls == 1


@pytest.mark.parametrize('reason', ['unavailable', 'canceled'])
def test_no_action_is_sent_before_service_ready_or_after_cancel(reason):
    node = FakeActionNode()
    client = make_action_client(node)
    flags = ControlFlags()
    if reason == 'canceled':
        flags.request_cancel()
    else:
        node.clients['/yolo_grasp/grasp_hold'].wait_for_service = lambda **_kwargs: False
    assert not client.run('grasp', NS(), flags).success
    assert client._active_action == ''
    assert node.clients['/yolo_grasp/grasp_hold'].calls == 0
    assert not node.scripts


@pytest.mark.parametrize('stop_failure', ['unavailable', 'rejected', 'exception', 'timeout'])
def test_unconfirmed_polish_stop_cannot_be_cleared_by_late_success(stop_failure, monkeypatch):
    node = FakeActionNode()
    client = make_action_client(node, polish_timeout=0.)
    pending = Future()
    node.clients['/elite_polish/run'].call_async = lambda _request: pending
    stop = node.clients['/elite_polish/cancel']
    if stop_failure == 'unavailable':
        stop.service_is_ready = lambda: False
    elif stop_failure == 'rejected':
        stop.succeed = False
    elif stop_failure == 'exception':
        def fail(_request):
            raise RuntimeError('stop transport failed')
        stop.call_async = fail
    else:
        stop.call_async = lambda _request: Future()
        import robot_patrol.point_action_client as client_module
        ticks = iter(range(100))
        monkeypatch.setattr(client_module.time, 'monotonic', lambda: next(ticks))
        monkeypatch.setattr(client_module.time, 'sleep', lambda _seconds: None)
    assert client.run('polish', NS()).error_code == 'ACTION_TIMEOUT'
    pending.set_result(NS(success=True, message='late'))
    with pytest.raises(PatrolError) as error:
        client.depart()
    assert error.value.code == 'ARM_NOT_STOWED'
    assert client._active_action == 'polish'
    assert node.clients['/elite_polish/home'].calls == 0


@pytest.mark.parametrize('phase', ['dispatch', 'response'])
def test_home_exception_keeps_interlock_and_reports_arm_not_stowed(phase):
    node = FakeActionNode()
    client = make_action_client(node)
    assert client.run('grasp', NS()).success

    def fail(_request):
        if phase == 'dispatch':
            raise RuntimeError('home send failed')
        future = Future()
        future.set_exception(RuntimeError('home response failed'))
        return future

    node.clients['/yolo_grasp/stow'].call_async = fail
    with pytest.raises(PatrolError) as error:
        client.depart()
    assert error.value.code == 'ARM_NOT_STOWED'
    assert client._active_action == 'grasp'


@pytest.mark.parametrize('stowed', [False, True])
def test_engine_must_confirm_final_home_before_success(tmp_path, stowed):
    store, mapping = make_store(tmp_path)
    route = snapshot(['A'])
    route.steps[0].action = 'grasp'
    store.create_run('finish', 'route', mapping.map_id, 1, mapping.revision,
                     route.as_dict(), 1, 1, 1)
    node = FakeActionNode()
    actions = make_action_client(node)
    node.clients['/yolo_grasp/stow'].succeed = stowed
    statuses, finishes, errors = [], [], []

    def depart(flags):
        try:
            actions.depart(flags)
        except PatrolError as error:
            errors.append(error)
            raise

    engine = PatrolEngine(store, route, 'finish', 1, 'owner', FakeDriver(),
                          statuses.append, min_dispatch_interval=0,
                          point_action_cb=actions.run, inspection_depart_cb=depart,
                          inspection_finish_cb=lambda success: finishes.append(success))
    try:
        result = engine.run()
        assert result.success is stowed
        assert node.clients['/yolo_grasp/stow'].calls == 1
        assert finishes == [stowed]
        if not stowed:
            assert errors[0].code == result.error_code == 'ARM_NOT_STOWED'
            assert result.final_state == STATE_FAILED
            assert not any(status['state'] == STATE_SUCCEEDED for status in statuses)
            assert actions._active_action == 'grasp'
    finally:
        store.close()


def return_methods():
    # Execute the actual node methods without importing node.py or rclpy.
    path = Path(__file__).parents[1] / 'robot_patrol' / 'node.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    node_class = next(node for node in tree.body
                      if isinstance(node, ast.ClassDef) and node.name == 'PatrolNode')
    methods = [node for node in node_class.body if isinstance(node, ast.FunctionDef)
               and node.name in ('_execute_return_home', '_depart_point')]
    namespace = dict(vars(engine_module), ReturnHome=NS(Result=NS))
    exec(compile(ast.Module(body=methods, type_ignores=[]), str(path), 'exec'), namespace)
    return namespace


@pytest.mark.parametrize('stowed', [False, True])
def test_return_home_confirms_arm_before_navigation(stowed):
    namespace = return_methods()
    events, errors = [], []
    map_entry = NS(map_id='map', revision=1)
    node = NS()
    node.roads = NS(lock=threading.RLock(), recorder=None, plan_home=lambda _home: None)
    node._run_lock = threading.RLock()
    node._shot_recording = False
    node._active_engine = node._active_driver = node._active_goal_handle = None
    node._hazard_driver = None
    node._run_reserved = False
    node._return_safety_reason = ''
    node._return_cancel_pending = lambda _goal: False
    node._wait_for_return_slot = lambda *_args: 'OK'
    node._active_map = lambda: map_entry
    node._store = NS(get_home_point=lambda _map: NS())
    node._require_execution_safety = node._publish_executor_heartbeat = lambda: None
    node._verify_map = node._verify_runtime_map = lambda _map: None
    node._publish_return_status = lambda **_kwargs: None
    node._callback_group = None
    node.get_parameter = lambda name: NS(value=False if name == 'require_guard' else 1.)

    def depart(flags=None):
        events.append('stow')
        if not stowed:
            error = PatrolError('ARM_NOT_STOWED', 'Stow not confirmed')
            errors.append(error)
            raise error

    node._point_actions = NS(depart=depart)
    node._inspection_client = NS(depart=lambda **_kwargs: events.append('ptz'))
    node._depart_point = lambda **kwargs: namespace['_depart_point'](node, **kwargs)

    class Driver:
        def __init__(self, *_args, **_kwargs):
            pass

        def navigate(self, *_args):
            events.append('navigate')
            return 'SUCCEEDED'

        def settle(self, *_args):
            return ('OK', None)

        def stop_safe(self):
            return True

    namespace['Nav2Driver'] = Driver

    def finish(_goal, result, state, success, error_code, message):
        result.success, result.final_state = success, state
        result.error_code, result.message = error_code, message
        return result

    node._finish_return_action = finish
    request = NS(request_id='home', owner_session_id='owner', map_id='map', map_revision=1)
    result = namespace['_execute_return_home'](node, NS(request=request))
    assert result.success is stowed
    if stowed:
        assert events == ['stow', 'ptz', 'navigate']
    else:
        assert errors[0].code == result.error_code == 'ARM_NOT_STOWED'
        assert result.final_state == STATE_FAILED
        assert events == ['stow'], 'return navigation must never be dispatched'

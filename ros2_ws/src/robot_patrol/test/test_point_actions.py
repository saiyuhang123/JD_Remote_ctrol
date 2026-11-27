from types import SimpleNamespace as NS

import pytest

from robot_patrol.engine import PatrolEngine, STATE_PAUSED
from robot_patrol.models import PatrolError, point_action, validate_point_action
from robot_patrol.point_action_client import PointActionClient
from robot_patrol.point_task import point_route
from test_engine import FakeDriver, make_store, snapshot


def test_legacy_and_explicit_actions_are_compatible():
    assert point_action(NS(action='', inspection_enabled=True)) == 'photo'
    assert point_action(NS(action='', inspection_enabled=False)) == 'none'
    assert validate_point_action('photo', False) == ('photo', True)
    assert validate_point_action('grasp', True) == ('grasp', False)
    assert validate_point_action('place', True) == ('place', False)
    assert validate_point_action('polish', True) == ('polish', False)
    with pytest.raises(PatrolError):
        validate_point_action('unknown', False)


@pytest.mark.parametrize('action', ['photo', 'grasp', 'place', 'polish'])
def test_point_actions_run_only_after_arrival(tmp_path, action):
    store, mapping = make_store(tmp_path)
    route = snapshot(['A'])
    route.steps[0].action = action
    route.steps[0].inspection_enabled = action == 'photo'
    store.create_run('run-' + action, 'route', mapping.map_id, 1, mapping.revision,
                     route.as_dict(), 1, 1, 1)
    calls = []

    def inspect(*args, **kwargs):
        calls.append('photo')
        return NS(success=True, text='ok', message='拍照完成', error_code='')

    def arm(name, _step, flags=None):
        calls.append(name)
        return NS(success=True, message=name + '完成', error_code='')

    engine = PatrolEngine(store, route, 'run-' + action, 1, 'owner', FakeDriver(),
                          lambda _status: None, min_dispatch_interval=0,
                          inspection_cb=inspect, point_action_cb=arm)
    assert engine.run().success
    assert calls == [action]
    store.close()


def test_failed_arm_action_stops_route(tmp_path):
    store, mapping = make_store(tmp_path)
    route = snapshot(['A', 'B'])
    route.steps[0].action = 'grasp'
    store.create_run('run-fail', 'route', mapping.map_id, 1, mapping.revision,
                     route.as_dict(), 1, 1, 1)
    driver = FakeDriver()
    engine = PatrolEngine(store, route, 'run-fail', 1, 'owner', driver,
                          lambda _status: None, min_dispatch_interval=0,
                          point_action_cb=lambda *_args, **_kwargs: NS(
                              success=False, message='抓取失败', error_code='ACTION_FAILED'))
    result = engine.run()
    assert not result.success and result.error_code == 'ACTION_FAILED'
    assert driver.calls == ['A']
    store.close()


def test_resuming_patrol_does_not_repeat_completed_placement(tmp_path):
    store, mapping = make_store(tmp_path)
    route = snapshot(['A', 'B'])
    route.steps[0].action = 'place'
    store.create_run('run-pause', 'route', mapping.map_id, 1, mapping.revision,
                     route.as_dict(), 1, 1, 1)
    calls = []

    def arm(action, _step, flags):
        calls.append(action)
        flags.request_pause()
        return NS(success=True, message='已放置', error_code='')

    def status(update):
        if update['state'] == STATE_PAUSED:
            engine.request_resume()

    driver = FakeDriver()
    engine = PatrolEngine(store, route, 'run-pause', 1, 'owner', driver,
                          status, min_dispatch_interval=0, point_action_cb=arm)
    assert engine.run().success
    assert calls == ['place']
    assert driver.calls[-1] == 'B'
    store.close()


@pytest.mark.parametrize('action', ['place', 'polish'])
def test_saved_point_action_is_used_for_one_off_task(tmp_path, action):
    store, mapping = make_store(tmp_path)
    point = store.upsert_point('', mapping.map_id, '机械臂点', .1, .1, 0., 'manual', 1,
                               inspection_enabled=True, ptz_preset=1, action=action)
    assert point.action == action and not point.inspection_enabled
    request = NS(point_id=point.point_id, point_revision=point.revision)
    route = point_route(store, request, mapping)
    assert route.steps[0].action == action
    store.close()


class FakeClient:
    def __init__(self, succeed=True):
        self.succeed = succeed
        self.calls = 0

    def service_is_ready(self):
        return True

    def wait_for_service(self, timeout_sec):
        return True

    def call_async(self, _request):
        self.calls += 1
        return NS(done=lambda: True, result=lambda: NS(
            success=self.succeed, message='ok' if self.succeed else 'failed'))


class FakeActionNode:
    def __init__(self):
        self.clients = {}
        self.scripts = []

    def create_client(self, _type, name, callback_group=None):
        self.clients[name] = FakeClient()
        return self.clients[name]

    def create_publisher(self, _type, name, _depth):
        assert name == '/script_sender/script_command'
        return NS(publish=self.scripts.append)


def make_action_client(node, **kwargs):
    return PointActionClient(node, trigger_type=NS(Request=NS), script_type=NS, **kwargs)


def test_action_client_uses_existing_services_and_stows_before_departure():
    node = FakeActionNode()
    client = make_action_client(node)
    result = client.run('grasp', NS())
    assert result.success
    client.depart()
    assert node.clients['/yolo_grasp/grasp_hold'].calls == 1
    assert node.clients['/yolo_grasp/stow'].calls == 1
    result = client.run('place', NS())
    assert result.success
    client.depart()
    assert node.clients['/yolo_grasp/place'].calls == 1
    assert node.clients['/yolo_grasp/stow'].calls == 2
    result = client.run('polish', NS())
    assert result.success
    client.depart()
    assert node.clients['/elite_polish/run'].calls == 1
    assert node.clients['/elite_polish/home'].calls == 1

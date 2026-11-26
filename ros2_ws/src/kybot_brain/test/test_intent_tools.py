"""AST抽取工具层；不导入ROS、不创建节点、不向机器人发送请求。"""
import ast
from collections import deque
from concurrent.futures import Future
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace as NS

import pytest


SOURCE = Path(__file__).resolve().parents[1] / 'kybot_brain/tools.py'
BRAIN_SOURCE = SOURCE.with_name('brain_node.py')
ROUTING_NAMES = {'select_category'}
EXPECTED_CATEGORIES = {
    'query': {'list_waypoints', 'get_battery', 'get_nearby_point',
              'get_recent_detections', 'get_mission_status'},
    'navigate': {'goto_waypoint', 'navigate_and_wait', 'run_route', 'return_home',
                 'cancel_mission', 'retreat'},
    'observe': {'capture_photo', 'recognize_text', 'look_at', 'get_ptz_pose',
                'get_recent_detections'},
    'manipulate': {'grasp', 'grasp_target', 'place', 'release_object', 'arm_open',
                   'arm_home', 'stow_arm', 'arm_ready', 'pick_and_return',
                   'polish', 'stop_polish'},
}
OLD_NAMES = {
    'list_waypoints', 'goto_waypoint', 'run_route', 'navigate_and_wait',
    'retreat', 'grasp', 'place', 'arm_home', 'arm_open',
    'arm_ready', 'polish', 'cancel_mission', 'get_mission_status', 'capture_photo',
}
NEW_NAMES = {
    'get_robot_status', 'get_battery', 'get_nearby_point',
    'get_recent_detections', 'recognize_text', 'get_ptz_pose', 'look_at',
    'return_home', 'stop_now', 'grasp_target', 'release_object', 'stow_arm',
    'stop_polish', 'pick_and_return', 'say',
}


class Message(NS):
    pass


class Twist:
    def __init__(self):
        self.linear = NS(x=0.0, y=0.0, z=0.0)
        self.angular = NS(x=0.0, y=0.0, z=0.0)


class Request(NS):
    CANCEL = 2


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)

    def get_subscription_count(self):
        return 1

    def wait_for_all_acked(self, duration):
        return True


class Client:
    def __init__(self, response=None, ready=True, pending=False):
        self.ready = ready
        self.requests = []
        self.removed = []
        self.future = Future()
        if not pending:
            self.future.set_result(response if response is not None else
                                   NS(success=True, accepted=True, message='已确认'))

    def service_is_ready(self):
        return self.ready

    def wait_for_service(self, **kwargs):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        return self.future

    def remove_pending_request(self, future):
        self.removed.append(future)


@pytest.fixture
def module():
    """沿用voice_client测试做法，只执行标准库导入及工具定义。"""
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    standard = {'json', 'math', 'os', 'threading', 'time', 'uuid', 'collections'}
    body = []
    for item in tree.body:
        if isinstance(item, ast.Import):
            if all(alias.name in standard for alias in item.names):
                body.append(item)
        elif isinstance(item, ast.ImportFrom):
            if item.module in standard:
                body.append(item)
        else:
            body.append(item)
    states = ['IDLE', 'VALIDATING', 'DISPATCHING', 'NAVIGATING', 'SETTLING',
              'DWELLING', 'PAUSING', 'PAUSED', 'CANCELING', 'CANCELED',
              'SUCCEEDED', 'FAILED', 'INTERRUPTED', 'STOPPING', 'INSPECTING']
    namespace = {'__name__': 'pure_intent_tools',
                 'PatrolStatus': NS(**{key: i for i, key in enumerate(states)}),
                 'Twist': Twist, 'String': Message, 'Bool': Message, 'Odometry': Message,
                 'OperatorHeartbeat': Message, 'InspectPoint': NS(Goal=Message),
                 'find_waypoint': lambda points, name: next(
                     (p for p in points if p.name == name), None)}
    for name in ('Trigger', 'SetBool', 'ControlRun', 'RecognizeText',
                 'GetPTZPose', 'SetPTZPose', 'CapturePicture', 'ListMaps', 'ListPoints'):
        namespace[name] = NS(Request=Request)
    exec(compile(ast.fix_missing_locations(ast.Module(body=body, type_ignores=[])),
                 str(SOURCE), 'exec'), namespace)
    return NS(**namespace)


def odometry(frame='map', x=0.0, y=0.0, stamp_ns=0, speed=0.0):
    seconds, nanos = divmod(stamp_ns, 1_000_000_000)
    twist = Twist()
    twist.linear.x = speed
    return NS(header=NS(frame_id=frame, stamp=NS(sec=seconds, nanosec=nanos)),
              pose=NS(pose=NS(position=NS(x=x, y=y, z=0.0),
                              orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))),
              twist=NS(twist=twist))


@pytest.fixture
def executor(module):
    instance = module.ToolExecutor.__new__(module.ToolExecutor)
    instance._mode = 'twofinger'
    instance._category = None
    instance._status_provider = lambda: NS(state=module.PatrolStatus.IDLE, active=False, run_id='run')
    instance._execution_lock = threading.Lock()
    instance._velocity_lock = threading.Lock()
    instance._stop_requested = threading.Event()
    instance._telemetry_lock = threading.Lock()
    instance._logger = NS(info=lambda *a: None, warn=lambda *a: None)
    instance._audit = lambda *a: None
    instance._interrupt_check = lambda: False
    instance._set_waiting = lambda _active: None
    instance._timeout = instance._arm_timeout = 0.01
    instance._nav_timeout = 0.1
    instance._owner_session_id = 'test'
    instance._operator_task_active = threading.Event()
    instance._operator_lease = threading.Event()
    instance._retreat_speed = 0.1
    instance._arm_stowed = True
    instance._arm_confirmed_at = time.monotonic()
    instance._base_odom_topic = '/odom'
    instance._base_odom = (odometry(), time.monotonic(), 0)
    instance._localization_odom = None
    instance._stationary_since = time.monotonic() - 1.0
    instance._tf_buffer = None
    instance._battery = None
    instance._detections = deque(maxlen=20)
    instance._load = lambda: [NS(name='出发点', pose={'x': 0.0, 'y': 0.0})]
    for name in ('_stop_pub', '_estop_pub', '_say_pub', '_target_pub'):
        setattr(instance, name, Publisher())
    for name in ('_cancel_cli', '_polish_cancel_cli', '_grasp_cli', '_arm_home_cli',
                 '_arm_home_state_cli', '_polish_home_cli',
                 '_arm_open_cli', '_ocr_cli', '_capture_cli',
                 '_ptz_get_cli', '_ptz_set_cli'):
        setattr(instance, name, Client())
    return instance


@pytest.fixture
def brain(module, executor):
    """执行真实 BrainNode 方法，跳过 ROS 导入、构造器及 main 入口。"""
    tree = ast.parse(BRAIN_SOURCE.read_text(encoding='utf-8'))
    body = [item for item in tree.body
            if isinstance(item, (ast.Assign, ast.ClassDef))]
    namespace = dict(vars(module), Node=object, LLMError=RuntimeError)
    exec(compile(ast.fix_missing_locations(ast.Module(body=body, type_ignores=[])),
                 str(BRAIN_SOURCE), 'exec'), namespace)
    instance = namespace['BrainNode'].__new__(namespace['BrainNode'])
    instance._tools = executor
    instance._category = None
    instance._end_effector_mode = executor._mode
    instance._lock = threading.Lock()
    instance._interrupt = threading.Event()
    instance._messages = [{'role': 'system', 'content': '测试提示词'}]
    instance._history_max = 20
    instance._build_system_prompt = lambda: '测试提示词'
    instance.replies = []
    instance._announce = instance.replies.append
    instance.get_logger = lambda: NS(info=lambda *a: None)
    return instance


def schema_names(schemas):
    return {schema['function']['name'] for schema in schemas}


def tool_call(tool_name, **arguments):
    return {'role': 'assistant', 'content': None, 'tool_calls': [{
        'id': 'call_' + tool_name, 'type': 'function',
        'function': {'name': tool_name, 'arguments': json.dumps(arguments)}}]}


def scripted_llm(brain, responses):
    """记录真实 _handle 每次传给 LLM 的工具和历史，不调用外部模型。"""
    calls = []
    replies = iter(responses)

    def chat(snapshot, schemas):
        calls.append((snapshot, schema_names(schemas)))
        return next(replies)

    brain._llm = NS(chat=chat)
    return calls


def test_all_schema_names_and_parameter_shapes(module):
    schemas = module.TOOL_SCHEMAS
    expected = OLD_NAMES | NEW_NAMES | ROUTING_NAMES
    assert len(schemas) == len(expected)
    assert schema_names(schemas) == expected
    assert json.loads(json.dumps(schemas, ensure_ascii=False)) == schemas
    for schema in schemas:
        assert schema['type'] == 'function'
        function = schema['function']
        assert function['name'] and function['description']
        params = function['parameters']
        assert params['type'] == 'object'
        assert isinstance(params['properties'], dict)
        assert set(params['required']) <= set(params['properties'])
        for prop in params['properties'].values():
            assert prop['type'] in {'string', 'number', 'integer', 'boolean', 'array'}
            if prop['type'] == 'array':
                assert prop['items']['type'] == 'string'
        if function['name'] in NEW_NAMES | ROUTING_NAMES:
            assert params['additionalProperties'] is False


def test_safety_mapping_and_no_robot_joint_pose_velocity_coordinates(module):
    assert set(module.TOOL_SAFETY) == OLD_NAMES | NEW_NAMES | ROUTING_NAMES
    assert set(module.TOOL_SAFETY.values()) <= {'read', 'motion', 'actuation', 'destructive'}
    for schema in module.TOOL_SCHEMAS:
        name = schema['function']['name']
        assert schema['x-safety'] == module.TOOL_SAFETY[name]
        properties = schema['function']['parameters']['properties']
        assert not set(properties) & {'joint', 'joints', 'joint_angles', 'pose', 'tcp',
                                     'x', 'y', 'z', 'roll', 'pitch', 'yaw',
                                     'velocity', 'speed', 'coordinates'}
        if name in NEW_NAMES and name != 'look_at':
            assert not set(properties) & {'pan', 'tilt', 'angle'}
    assert module.TOOL_SAFETY['stop_now'] == 'motion'
    assert all(module.TOOL_SAFETY[n] == 'read' for n in (
        'get_robot_status', 'get_battery', 'get_nearby_point',
        'get_recent_detections', 'recognize_text', 'get_ptz_pose', 'look_at'))
    assert all(module.TOOL_SAFETY[n] == 'actuation' for n in (
        'grasp_target', 'release_object', 'stow_arm', 'stop_polish', 'pick_and_return'))


@pytest.mark.parametrize('mode', ['twofinger', 'softtouch', 'linkerhand', 'polish'])
def test_mode_filters_cover_new_tools(module, mode):
    names = {s['function']['name'] for s in module.tool_schemas_for_mode(mode)}
    if mode == 'polish':
        assert not names & {'grasp_target', 'release_object', 'place', 'retreat',
                            'arm_ready', 'pick_and_return', 'grasp', 'arm_open'}
        assert {'polish', 'stop_polish'} <= names
    else:
        assert not names & {'polish', 'stop_polish'}
        assert {'grasp_target', 'release_object', 'pick_and_return'} <= names


@pytest.mark.parametrize('name', [
    'grasp', 'place', 'arm_home', 'arm_open', 'arm_ready', 'polish',
    'grasp_target', 'release_object', 'stow_arm', 'stop_polish',
    'pick_and_return'])
def test_busy_actuation_rejected_before_any_handler(module, executor, name):
    executor._status_provider = lambda: NS(state=module.PatrolStatus.NAVIGATING, active=True)
    setattr(executor, '_tool_' + name, lambda **kw: pytest.fail('must not dispatch'))
    assert '任务执行中，请先停止或等待完成' in executor.execute(name, {})


@pytest.mark.parametrize('status', [None, NS(state=0, active=True), NS(state=7, active=False)])
def test_unknown_or_inconsistent_state_is_not_idle(executor, status):
    executor._status_provider = lambda: status
    assert '拒绝执行' in executor.execute('stow_arm', {})


def test_stop_now_bypasses_busy_state_and_execution_lock(module, executor):
    executor._mode = 'polish'
    executor._status_provider = lambda: NS(state=module.PatrolStatus.INSPECTING, active=True, run_id='run')
    executor._execution_lock.acquire()
    executor._interrupt_check = lambda: True
    result = executor.execute('stop_now', {})
    executor._execution_lock.release()
    assert isinstance(result, str) and '请求已受理' in result
    assert executor._stop_requested.is_set()
    assert executor._stop_pub.messages[0].linear.x == 0.0
    assert executor._estop_pub.messages[0].data is True
    assert executor._cancel_cli.requests[0].run_id == 'run'
    assert executor._polish_cancel_cli.requests
    executor._publish_vel(0.1)
    assert executor._stop_pub.messages[-1].linear.x == 0.0


def test_stop_does_not_depend_on_status_or_cancel_availability(executor):
    def bad_status():
        raise RuntimeError('offline')
    executor._status_provider = bad_status
    executor._cancel_cli = Client(ready=False)
    result = executor.execute('stop_now', {})
    assert '服务不可用' in result and '实际停稳' in result
    assert executor._stop_pub.messages and executor._estop_pub.messages


@pytest.mark.parametrize('pan,tilt,expected_pan,expected_tilt', [
    (999.0, 200.0, 170.0, 90.0), (-999.0, -200.0, -170.0, -30.0),
    (170.0, 90.0, 170.0, 90.0), (0.0, 0.0, 0.0, 0.0),
])
def test_look_at_clamps_and_translates_sdk_angles(executor, pan, tilt, expected_pan, expected_tilt):
    calls = []
    def call(client, request, service, **kw):
        calls.append((service, request))
        if service == '/ptz/set_pose':
            return NS(success=True, message='target accepted')
        return NS(success=True, pan=expected_pan % 360, tilt=expected_tilt % 360, zoom=2.0)
    executor._call = call
    result = executor.execute('look_at', {'pan': pan, 'tilt': tilt})
    request = next(req for srv, req in calls if srv == '/ptz/set_pose')
    assert request.pan == expected_pan % 360
    assert request.tilt == expected_tilt % 360
    assert request.zoom == 2.0
    assert '回读确认到位' in result
    assert ('钳制' in result) == ((pan, tilt) != (expected_pan, expected_tilt))


@pytest.mark.parametrize('angle', [float('nan'), float('inf'), -float('inf')])
def test_look_at_rejects_non_finite_values(executor, angle):
    executor._call = lambda *a, **k: pytest.fail('invalid input reached service')
    assert '有限数字' in executor.execute('look_at', {'pan': angle, 'tilt': 0})


def test_look_at_does_not_capture_without_arrival(executor):
    executor._call = lambda *a, **k: NS(success=True, pan=0.0, tilt=0.0, zoom=1.0)
    executor._tool_capture_photo = lambda: pytest.fail('camera must not capture')
    result = executor.execute('look_at', {'pan': 90.0, 'tilt': 30.0, 'capture': True})
    assert '未确认到位，未拍照' in result


@pytest.mark.parametrize('length,truncated', [(1, False), (200, False), (201, True), (500, True)])
def test_say_limits_unicode_length(executor, length, truncated):
    result = executor.execute('say', {'text': '巡' * length})
    assert executor._say_pub.messages[-1].data == '巡' * min(length, 200)
    assert ('截断' in result) == truncated
    assert '尚无播放完成回执' in result


@pytest.mark.parametrize('response', [None, NS(success=False, message='未到位'), NS(success=True, message='到位')])
def test_stow_requires_actual_success(executor, response):
    executor._call = lambda *a, **k: response
    result = executor.execute('stow_arm', {})
    if response is not None and response.success:
        assert '收臂成功' in result and executor._arm_stowed is True
    else:
        assert '收臂失败' in result and executor._arm_stowed is False


@pytest.mark.parametrize('ready,pending', [(False, False), (True, True)])
def test_stow_service_offline_and_timeout_fail(executor, ready, pending):
    executor._arm_home_cli = Client(ready=ready, pending=pending)
    assert '收臂失败' in executor.execute('stow_arm', {})
    if pending:
        assert executor._arm_home_cli.removed


def test_localization_alone_cannot_authorize_actuation(executor):
    executor._base_odom = (odometry(), time.monotonic() - 1, 0)
    executor._on_localization_odom(odometry())
    assert '缺少新鲜有效的底盘里程计' in executor.execute('stow_arm', {})
    assert not executor._arm_home_cli.requests
    assert executor._get_base_odom() is None


def test_wheel_feedback_confirms_stop_and_rejects_stale_samples(executor, monkeypatch):
    now = 100.0
    node_clock = NS(now=lambda: NS(nanoseconds=round(now * 1e9)))
    executor._node = NS(get_clock=lambda: node_clock)
    monkeypatch.setitem(executor._on_base_odom.__globals__, 'time', NS(monotonic=lambda: now))
    executor._base_odom = None
    executor._stationary_since = None
    for now in (100.0, 100.2, 100.4, 100.6):
        executor._on_base_odom(odometry(stamp_ns=round(now * 1e9)))
    assert '底盘停稳: 已确认' in executor.execute('get_robot_status', {})
    assert executor._get_base_odom() is not None
    now = 100.7
    executor._on_base_odom(odometry(stamp_ns=round(now * 1e9), speed=0.12))
    executor._on_localization_odom(odometry())
    assert '底盘仍在移动' in executor.execute('stow_arm', {})
    now = 101.1
    executor._on_base_odom(odometry(stamp_ns=100_600_000_000))
    assert '缺少新鲜有效的底盘里程计' in executor.execute('stow_arm', {})


def test_arm_status_and_preflight_use_live_feedback(executor):
    message = '实时关节反馈显示机械臂未在导航 Home'
    executor._arm_home_state_cli = Client(NS(success=False, message=message))
    assert message in executor.execute('get_robot_status', {})
    assert '实时收臂确认' in executor.execute('grasp_target', {})
    assert not executor._grasp_cli.requests
    executor._arm_stowed = None
    executor._arm_home_state_cli = Client(NS(success=True, message='实时反馈已在 Home'))
    assert '实时反馈已在 Home' in executor.execute('get_robot_status', {})
    assert '抓取成功' in executor.execute('grasp_target', {})


@pytest.mark.parametrize('tool', ['grasp', 'grasp_target'])
@pytest.mark.parametrize('success', [True, False])
def test_grasp_dispatches_only_arm_action(executor, tool, success):
    executor._grasp_cli = Client(NS(success=success, message='抓取服务回执'))
    result = executor.execute(tool, {})
    assert ('抓取成功' if success else '抓取失败') in result
    assert len(executor._grasp_cli.requests) == 1
    assert not executor._stop_pub.messages
    assert executor.execute('approach', {}) == '未知工具: approach'


def test_unconfirmed_holding_is_not_reported_as_grasp_success(executor):
    executor._grasp_cli = Client(NS(success=True, message='闭合、退回和归位已完成（夹持结果未知）'))
    result = executor.execute('grasp', {})
    assert '抓取动作已完成' in result
    assert '夹持结果未知' in result
    assert '抓取成功' not in result


def test_target_class_is_published_before_grasp(executor, monkeypatch):
    monkeypatch.setitem(sys.modules, 'rclpy.duration', NS(Duration=lambda **kw: NS(**kw)))
    def call(client, request, service, **kw):
        if service == '/yolo_grasp/at_home':
            return NS(success=True, message='已在 Home')
        assert executor._target_pub.messages[-1].data == 'apple'
        assert service == '/yolo_grasp/grasp_hold'
        return NS(success=True, message='已抓到')
    executor._call = call
    assert '抓取成功' in executor.execute('grasp_target', {'target_class': 'apple'})


def test_missing_target_subscriber_aborts_grasp(executor):
    executor._target_pub.get_subscription_count = lambda: 0
    assert '未设置类别，未抓取' in executor.execute('grasp_target', {'target_class': 'apple'})
    assert not executor._grasp_cli.requests


@pytest.mark.parametrize('failed_step', ['抓取', '收臂确认', '返回出发点', None])
def test_pick_and_return_stops_at_first_real_failure(executor, failed_step):
    calls = []
    def call(client, request, service, **kw):
        if service == '/yolo_grasp/at_home':
            return NS(success=True, message='已在 Home')
        step = '抓取' if service.endswith('grasp_hold') else '收臂确认'
        calls.append(step)
        return NS(success=step != failed_step, message='服务实际回执')
    def navigate(*a, **kw):
        assert kw == {'wait': True, 'pure_nav': True}
        calls.append('返回出发点')
        return NS(success=failed_step != '返回出发点', message='导航实际回执')
    executor._call = call
    executor._start_point = navigate
    result = executor.execute('pick_and_return', {})
    steps = ['抓取', '收臂确认', '返回出发点']
    expected = steps if failed_step is None else steps[:steps.index(failed_step) + 1]
    assert calls == expected
    assert ('组合动作已完成' in result) if failed_step is None else ('中止于' + failed_step in result)


@pytest.mark.parametrize('name', ['return_home', 'pick_and_return'])
def test_missing_exact_home_point_is_not_guessed(executor, name):
    executor._load = lambda: [NS(name='起点'), NS(name='出发点附近')]
    executor._call = lambda *a, **kw: pytest.fail('must not actuate')
    assert '不存在“出发点”' in executor.execute(name, {})


def test_nearby_point_returns_name_and_distance_only(executor):
    executor._load = lambda: [NS(name='近点', pose={'x': 0, 'y': 0}),
                             NS(name='远点', pose={'x': 30, 'y': 40})]
    executor._on_localization_odom(odometry(x=3, y=4))
    result = executor.execute('get_nearby_point', {})
    assert '近点' in result and '5.00米' in result
    assert '3' not in result and '4' not in result


def test_nearby_point_refuses_incomparable_frames(executor):
    executor._on_localization_odom(odometry(frame='odom'))
    assert '无法把定位变换' in executor.execute('get_nearby_point', {})


def test_event_cache_is_bounded_and_does_not_return_coordinates(executor):
    for i in range(30):
        executor._on_detection(Message(data=json.dumps({'label': '目标%d' % i,
            'x': 123.456, 'metadata': {'pose': [1, 2, 3]}})))
    assert len(executor._detections) == 20
    assert '最近5条' in executor.execute('get_recent_detections', {})
    result = executor.execute('get_recent_detections', {'limit': 200})
    assert '最近20条' in result and '123.456' not in result and 'pose' not in result


@pytest.mark.parametrize('name', sorted(NEW_NAMES))
def test_all_new_tools_return_readable_strings(executor, name):
    arguments = {'look_at': {'pan': 0, 'tilt': 0}, 'say': {'text': '测试'}}
    executor._call = lambda *a, **kw: None
    executor._start_point = lambda *a, **kw: '导航不可用'
    result = executor.execute(name, arguments.get(name, {}))
    assert isinstance(result, str) and result and not result.startswith('{')


def test_stop_interrupts_a_real_pending_service_wait(module, executor):
    executor._arm_home_cli = Client(pending=True)
    executor._arm_timeout = 5
    outcome = []
    def stow():
        try:
            outcome.append(executor.execute('stow_arm', {}))
        except module.WaitInterrupted:
            outcome.append('interrupted')
    worker = threading.Thread(target=stow)
    worker.start()
    deadline = time.monotonic() + 1
    while not executor._arm_home_cli.requests and time.monotonic() < deadline:
        time.sleep(0.001)
    result = executor.execute('stop_now', {})
    worker.join(timeout=1)
    assert not worker.is_alive() and outcome == ['interrupted']
    assert '底盘零速已发布' in result
    assert executor._arm_home_cli.removed


def test_constructor_wires_requested_topics_and_services(module, monkeypatch):
    namespace = module.ToolExecutor.__init__.__globals__
    monkeypatch.setitem(namespace, 'InspectPoint', NS())
    monkeypatch.setitem(namespace, 'ActionClient', lambda *a: NS())
    monkeypatch.setitem(namespace, 'qos_profile_sensor_data', object())
    monkeypatch.setattr(module.os, 'makedirs', lambda *a, **kw: None)
    monkeypatch.setitem(sys.modules, 'yunle_msgs.msg', NS(Battery=Message))
    monkeypatch.setitem(sys.modules, 'tf2_ros', NS(Buffer=lambda: NS(),
                                               TransformListener=lambda *a: NS()))
    topics, services = set(), set()
    class Node:
        def get_logger(self):
            return NS(warn=lambda *a: None)

        def get_clock(self):
            return NS(now=lambda: NS(to_msg=lambda: None))

        def create_timer(self, period, callback):
            return NS(period=period, callback=callback)

        def create_client(self, kind, name):
            services.add(name)
            return Client()

        def create_publisher(self, kind, topic, qos):
            topics.add(topic)
            return Publisher()

        def create_subscription(self, kind, topic, callback, qos):
            topics.add(topic)
            return NS()
    instance = module.ToolExecutor(Node(), 'whitelist.yaml', lambda: None,
                                   audit_file='unused/audit.jsonl')
    assert instance._category is None
    assert {'/battery_status',
            '/odom', '/odometry/filtered', '/Odometry', '/detection_events', '/tts_say', '/cmd_vel',
            '/emergency_stop', '/yolo/target_class', '/patrol/operator_heartbeat'} <= topics
    assert {'/ocr/recognize', '/ptz/get_pose', '/ptz/set_pose',
            '/yolo_grasp/stow', '/yolo_grasp/at_home'} <= services
    assert len(instance._subscriptions) == 6


@pytest.mark.parametrize('charge,description', [(0, '未充电'), (1, '正在充电'), (255, '未知')])
def test_battery_percentage_and_real_driver_charging_enum(executor, charge, description):
    executor._on_battery(NS(capacity=72.5, charge_status=charge))
    result = executor.execute('get_battery', {})
    assert '72.5%' in result and description in result


@pytest.mark.parametrize('service', ['/yolo_grasp/open', '/elite_polish/cancel'])
def test_release_and_polish_cancel_do_not_claim_success_on_false(executor, service):
    executor._mode = 'polish' if 'polish' in service else 'twofinger'
    executor._call = lambda _client, _request, name, **kw: NS(
        success=name == '/yolo_grasp/at_home', message='服务回执')
    name = 'stop_polish' if 'polish' in service else 'release_object'
    result = executor.execute(name, {})
    assert '失败' in result and '成功' not in result


def test_safety_metadata_cannot_be_overridden_by_arguments(module, executor):
    executor._status_provider = lambda: NS(state=module.PatrolStatus.NAVIGATING, active=True)
    assert '任务执行中' in executor.execute('stow_arm', {'x-safety': 'read'})
    assert '未知工具' in executor.execute('move_joint', {'joint_angles': [0] * 6})


def test_read_tools_remain_available_while_busy(module, executor):
    executor._status_provider = lambda: NS(state=module.PatrolStatus.NAVIGATING, active=True)
    executor._execution_lock.acquire()
    try:
        assert '任务状态: 导航中' in executor.execute('get_robot_status', {})
    finally:
        executor._execution_lock.release()



def test_say_stays_available_while_a_mission_runs(module, executor):
    """播报不动车：任务执行中也要能提示用户，不能被空闲门禁挡住。"""
    executor._status_provider = lambda: NS(state=module.PatrolStatus.NAVIGATING, active=True)
    result = executor.execute('say', {'text': '任务执行中'})
    assert '已提交播报' in result
    assert executor._say_pub.messages[-1].data == '任务执行中'


def test_category_inventory_covers_every_existing_tool_exactly_once(module):
    always = {'select_category', 'stop_now', 'say', 'get_robot_status'}
    assert module.ALWAYS_ON_TOOLS == ['select_category', 'stop_now', 'say', 'get_robot_status']
    assert set(module.CATEGORY_INFO) == set(EXPECTED_CATEGORIES)
    assert {name: info['title'] for name, info in module.CATEGORY_INFO.items()} == {
        'query': '查询', 'navigate': '导航', 'observe': '观察', 'manipulate': '作业'}
    assert all(info['description'] for info in module.CATEGORY_INFO.values())
    existing = OLD_NAMES | NEW_NAMES
    assert not set(module.TOOL_CATEGORIES) & always
    assert set(module.TOOL_CATEGORIES) == existing - always
    # 同时检查实际 schema，新增工具忘记分配也必须使测试失败。
    assert schema_names(module.TOOL_SCHEMAS) == set(module.TOOL_CATEGORIES) | always
    duplicates = {}
    for name, categories in module.TOOL_CATEGORIES.items():
        assert isinstance(categories, tuple) and categories
        assert len(categories) == len(set(categories))
        assert set(categories) <= set(EXPECTED_CATEGORIES)
        if len(categories) > 1:
            duplicates[name] = set(categories)
    assert duplicates == {'get_recent_detections': {'query', 'observe'}}
    assert {category: module.tools_in_category(category)
            for category in EXPECTED_CATEGORIES} == EXPECTED_CATEGORIES


def test_select_category_schema_is_required_enum_and_read_only(module):
    schema = next(s for s in module.TOOL_SCHEMAS
                  if s['function']['name'] == 'select_category')
    assert schema['x-safety'] == module.TOOL_SAFETY['select_category'] == 'read'
    params = schema['function']['parameters']
    assert params['required'] == ['category']
    assert set(params['properties']) == {'category'}
    prop = params['properties']['category']
    assert prop['enum'] == list(EXPECTED_CATEGORIES)
    assert all(name in prop['description'] for name in EXPECTED_CATEGORIES)


@pytest.mark.parametrize('mode', ['twofinger', 'softtouch', 'linkerhand', 'polish'])
def test_unselected_turn_exposes_only_always_on(module, brain, mode):
    brain._end_effector_mode = mode
    schemas = brain._schemas_for_turn()
    assert len(schemas) == 4
    assert schema_names(schemas) == set(module.ALWAYS_ON_TOOLS)


@pytest.mark.parametrize('mode', ['twofinger', 'softtouch', 'linkerhand', 'polish'])
@pytest.mark.parametrize('category', EXPECTED_CATEGORIES)
def test_selected_turn_exposes_exact_category_and_lists_available_tools(
        module, executor, brain, mode, category):
    executor._mode = brain._end_effector_mode = mode
    calls = scripted_llm(brain, [tool_call('select_category', category=category),
                                 {'role': 'assistant', 'content': '已切换'}])
    brain._handle('切换工具类别')
    expected = EXPECTED_CATEGORIES[category] | set(module.ALWAYS_ON_TOOLS)
    hidden = module.GRIPPER_ONLY_TOOLS if mode == 'polish' else module.POLISH_ONLY_TOOLS
    expected -= hidden
    schemas = brain._schemas_for_turn()
    assert executor._category == brain._category == category
    assert len(schemas) == len(expected)
    assert calls[0][1] == set(module.ALWAYS_ON_TOOLS)
    assert calls[1][1] == schema_names(schemas) == expected
    result = next(msg['content'] for msg in calls[1][0] if msg['role'] == 'tool')
    assert isinstance(result, str) and '现在可用的工具名:' in result
    assert set(result.split('现在可用的工具名: ')[1].split('、')) == expected
    assert module.tool_schemas_for_category(category, mode) == schemas


@pytest.mark.parametrize('category', ['unknown', '', None, 5, [], {}])
def test_invalid_category_is_rejected_without_changing_selection(module, executor, category):
    executor.execute('select_category', {'category': 'manipulate'})
    result = executor.execute('select_category', {'category': category})
    assert isinstance(result, str) and '类别选择失败' in result
    assert all(name in result for name in EXPECTED_CATEGORIES)
    assert executor._category == 'manipulate'


def test_invalid_category_cannot_silently_fall_back_in_helpers(module):
    with pytest.raises(ValueError, match='可选类别'):
        module.tools_in_category('invalid')
    with pytest.raises(ValueError, match='可选类别'):
        module.tool_schemas_for_category('invalid', 'polish')
    # 缺省末端沿用既有非打磨过滤；未选择类别则只暴露常驻工具。
    assert module.tool_schemas_for_category('manipulate') == (
        module.tool_schemas_for_category('manipulate', 'twofinger'))
    assert schema_names(module.tool_schemas_for_category(None)) == set(module.ALWAYS_ON_TOOLS)


def test_category_selection_bypasses_idle_gate_and_execution_lock(executor):
    executor._idle_error = lambda: pytest.fail('read tool must not check idle')
    executor._execution_lock.acquire()
    try:
        assert '已选择query' in executor.execute('select_category', {'category': 'query'})
    finally:
        executor._execution_lock.release()


def test_switch_category_changes_next_llm_call_within_same_handle(module, brain):
    calls = scripted_llm(brain, [tool_call('select_category', category='query'),
                                 tool_call('select_category', category='observe'),
                                 tool_call('get_recent_detections'),
                                 {'role': 'assistant', 'content': '没有视觉事件'}])
    brain._handle('查询后观察')
    always = set(module.ALWAYS_ON_TOOLS)
    assert [names for _, names in calls] == [always,
        always | EXPECTED_CATEGORIES['query'], always | EXPECTED_CATEGORIES['observe'],
        always | EXPECTED_CATEGORIES['observe']]
    assert brain._category == 'observe'
    assert brain.replies == ['没有视觉事件']


def test_category_persists_across_user_instructions_and_invalid_switch(module, brain):
    calls = scripted_llm(brain, [tool_call('select_category', category='manipulate'),
                                 {'role': 'assistant', 'content': '已选作业'},
                                 tool_call('select_category', category='invalid'),
                                 {'role': 'assistant', 'content': '保持作业类别'}])
    brain._handle('准备作业')
    brain._handle('下一条新指令')
    expected = (EXPECTED_CATEGORIES['manipulate'] | set(module.ALWAYS_ON_TOOLS)) - {
        'polish', 'stop_polish'}
    assert calls[1][1] == calls[2][1] == calls[3][1] == expected
    assert brain._category == brain._tools._category == 'manipulate'
    assert [m['content'] for m in brain._messages if m['role'] == 'user'] == [
        '准备作业', '下一条新指令']


def test_polish_manipulate_never_exposes_gripper_tools(module, brain):
    brain._tools._mode = brain._end_effector_mode = 'polish'
    calls = scripted_llm(brain, [tool_call('select_category', category='manipulate'),
                                 {'role': 'assistant', 'content': '准备打磨'}])
    brain._handle('准备打磨')
    assert not calls[-1][1] & module.GRIPPER_ONLY_TOOLS
    assert calls[-1][1] == set(module.ALWAYS_ON_TOOLS) | {
        'arm_home', 'stow_arm', 'polish', 'stop_polish'}


class FakePointAction:
    def __init__(self, accepted=True):
        self.result_future = Future()
        self.goal_future = Future()
        self.handle = NS(accepted=accepted, get_result_async=lambda: self.result_future,
                         cancel_goal_async=lambda: None)
        self.goal_future.set_result(self.handle)

    def wait_for_server(self, timeout_sec):
        return True

    def send_goal_async(self, goal):
        self.goal = goal
        return self.goal_future


def operator_fixture(executor, accepted=True):
    executor._operator_pub = Publisher()
    executor._node = NS(get_clock=lambda: NS(now=lambda: NS(to_msg=lambda: None)))
    executor._point_action = FakePointAction(accepted)
    executor._active_map = lambda: NS(map_id='map', revision=1)
    waypoint = NS(name='当前点', action='', capture=False, ptz_preset=0,
                  recognition_prompt='', point_id='point', revision=1,
                  pose={'x': 1.0, 'y': 2.0, 'yaw': 0.0})
    return waypoint


def test_voice_point_action_keeps_matching_heartbeat_until_real_result(executor):
    waypoint = operator_fixture(executor)
    result = executor._start_point(waypoint, wait=False, pure_nav=True)
    assert '任务已启动' in result
    assert executor._operator_task_active.is_set()
    assert executor._point_action.goal.owner_session_id == 'test'
    message = executor._operator_pub.messages[-1]
    assert message.session_id == 'test' and message.client_id == 'kybot_brain'
    assert message.enabled
    executor._point_action.result_future.set_result(NS(result=NS()))
    assert not executor._operator_task_active.is_set()
    assert not executor._operator_pub.messages[-1].enabled


def test_voice_point_action_rejection_clears_heartbeat(executor):
    waypoint = operator_fixture(executor, accepted=False)
    assert executor._start_point(waypoint, wait=False, pure_nav=True) == '导航目标被拒绝'
    assert not executor._operator_task_active.is_set()
    assert not executor._operator_pub.messages[-1].enabled


def test_voice_point_action_exception_clears_heartbeat(executor):
    waypoint = operator_fixture(executor)
    executor._point_action.send_goal_async = lambda _goal: (_ for _ in ()).throw(
        RuntimeError('send failed'))
    with pytest.raises(RuntimeError, match='send failed'):
        executor._start_point(waypoint, wait=False, pure_nav=True)
    assert not executor._operator_task_active.is_set()
    assert not executor._operator_pub.messages[-1].enabled


@pytest.mark.parametrize('action', ['none', 'grasp'])
def test_saved_ui_point_uses_patrol_goal(executor, action):
    waypoint = operator_fixture(executor)
    waypoint.action = action
    executor._load = lambda: [waypoint]
    assert '任务已启动' in executor.execute('goto_waypoint', {'name': waypoint.name})
    goal = executor._point_action.goal
    assert (goal.point_id, goal.point_revision, goal.action) == ('point', 1, action)
    assert '语音导航任务尚未结束' in executor.execute('grasp', {})
    assert not executor._grasp_cli.requests
    assert not executor._stop_pub.messages


def test_navigation_wait_succeeds_without_repeating_saved_action(executor):
    waypoint = operator_fixture(executor)
    waypoint.action = 'grasp'
    executor._load = lambda: [waypoint]
    executor._point_action.result_future.set_result(NS(result=NS(success=True, message='')))
    result = executor.execute('navigate_and_wait', {'name': waypoint.name})
    assert '已到达“当前点”并确认停稳' in result
    goal = executor._point_action.goal
    assert not goal.point_id and not goal.action
    assert not executor._operator_task_active.is_set()


def test_route_stops_on_dispatch_failure(executor):
    waypoint = operator_fixture(executor)
    executor._load = lambda: [waypoint]
    executor._point_action.wait_for_server = lambda **_: False
    result = executor.execute('run_route', {'names': [waypoint.name, waypoint.name]})
    assert '任务在“当前点”中止。导航服务未就绪' == result


def test_failed_navigation_stops_following_grasp_in_same_turn(brain, executor):
    waypoint = operator_fixture(executor)
    executor._load = lambda: [waypoint]
    executor._point_action.result_future.set_result(
        NS(result=NS(success=False, message='Nav2 未确认停稳')))
    requested = tool_call('navigate_and_wait', name=waypoint.name)
    requested['tool_calls'].extend(tool_call('grasp_target')['tool_calls'])
    calls = scripted_llm(brain, [requested])
    brain._handle('去当前点抓苹果')
    assert len(calls) == 1
    assert '前往“当前点”失败' in brain.replies[0]
    assert not executor._grasp_cli.requests
    assert brain._messages[-1]['content'] == '导航未完成，后续操作已中止。'


def test_voice_cancels_late_goal_acceptance(executor):
    waypoint = operator_fixture(executor)
    action = executor._point_action
    action.goal_future = Future()
    canceled = []
    action.handle.cancel_goal_async = lambda: canceled.append(True)
    executor._wait_future = lambda future, _timeout: future.done()
    result = executor._start_point(waypoint)
    assert '受理超时' in result
    assert executor._operator_task_active.is_set()
    assert not executor._operator_pub.messages[-1].enabled
    action.goal_future.set_result(action.handle)
    assert canceled == [True]
    assert executor._operator_task_active.is_set()
    action.result_future.set_result(NS(result=NS(success=False)))
    assert not executor._operator_task_active.is_set()


def test_prompt_fetches_waypoints_without_holding_conversation_lock(brain):
    def refresh():
        assert not brain._lock.locked()
        return '当前点位白名单'

    brain._build_system_prompt = refresh
    calls = scripted_llm(brain, [{'role': 'assistant', 'content': '已收到'}])
    brain._handle('检查点位')
    assert calls[0][0][0]['content'] == '当前点位白名单'

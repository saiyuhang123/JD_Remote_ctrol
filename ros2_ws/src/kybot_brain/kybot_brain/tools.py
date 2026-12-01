"""LLM 工具层: schema 定义 + 分发执行.

每个工具都是现有 ROS2 服务的纯客户端调用, 不新增任何服务端.
安全约束: 导航只接受 location.yaml 白名单内的点位名, LLM 不接触原始坐标.
"""

import json
import math
import os
import threading
import time
import uuid
from collections import deque

from geometry_msgs.msg import Twist
from hk_camera.srv import CapturePicture, GetPTZPose, SetPTZPose
from nav_msgs.msg import Odometry
from patrol_interfaces.action import InspectPoint
from patrol_interfaces.msg import OperatorHeartbeat, PatrolStatus
from patrol_interfaces.srv import ControlRun, ListMaps, ListPoints
from rclpy.action import ActionClient
from ocr_interfaces.srv import RecognizeText
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from rclpy.qos import qos_profile_sensor_data

from .waypoints import find_waypoint, load_waypoints

ODOM_TIMEOUT_SEC = 0.3
ARM_HOME_STATE_SERVICE = '/yolo_grasp/at_home'

# 任务"空闲/终态"集合, 其余视为执行中
FREE_STATES = {
    PatrolStatus.IDLE, PatrolStatus.CANCELED, PatrolStatus.SUCCEEDED,
    PatrolStatus.FAILED, PatrolStatus.INTERRUPTED,
}
STATE_NAMES = {
    PatrolStatus.IDLE: '空闲', PatrolStatus.VALIDATING: '校验中',
    PatrolStatus.DISPATCHING: '派发中', PatrolStatus.NAVIGATING: '导航中',
    PatrolStatus.SETTLING: '停稳确认中', PatrolStatus.DWELLING: '停留中',
    PatrolStatus.PAUSED: '已暂停', PatrolStatus.CANCELED: '已取消',
    PatrolStatus.SUCCEEDED: '已完成', PatrolStatus.FAILED: '失败',
    PatrolStatus.INTERRUPTED: '已中断', PatrolStatus.INSPECTING: '到点动作执行中',
}
TERMINAL_STATES = {
    PatrolStatus.SUCCEEDED: '已完成', PatrolStatus.FAILED: '失败',
    PatrolStatus.CANCELED: '已取消', PatrolStatus.INTERRUPTED: '已中断',
}


class WaitInterrupted(Exception):
    """等待任务完成期间收到新的用户指令, 中断等待, 交回对话循环."""


class NavigationFailed(str):
    """可播报的导航失败，后续工具不能继续执行。"""


ALWAYS_ON_TOOLS = ['select_category', 'stop_now', 'say', 'get_robot_status']
CATEGORY_INFO = {
    'query': {'title': '查询', 'description': '查询点位、电量、视觉记录及任务状态。'},
    'navigate': {'title': '导航', 'description': '前往点位、执行路线、返回、取消任务及手动后退。'},
    'observe': {'title': '观察', 'description': '拍照、识别文字、控制或查询云台及回顾视觉记录。'},
    'manipulate': {'title': '作业', 'description': '抓放物体、调整机械臂及打磨。'},
}
TOOL_CATEGORIES: dict[str, tuple[str, ...]] = {
    'list_waypoints': ('query',),
    'get_battery': ('query',),
    'get_nearby_point': ('query',),
    # 视觉事件既用于状态查询，也用于观察回顾；这是唯一允许跨类别的工具。
    'get_recent_detections': ('query', 'observe'),
    'get_mission_status': ('query',),
    'goto_waypoint': ('navigate',),
    'navigate_and_wait': ('navigate',),
    'run_route': ('navigate',),
    'return_home': ('navigate',),
    'cancel_mission': ('navigate',),
    'retreat': ('navigate',),
    'capture_photo': ('observe',),
    'recognize_text': ('observe',),
    'look_at': ('observe',),
    'get_ptz_pose': ('observe',),
    'grasp': ('manipulate',),
    'grasp_target': ('manipulate',),
    'place': ('manipulate',),
    'release_object': ('manipulate',),
    'arm_open': ('manipulate',),
    'arm_home': ('manipulate',),
    'stow_arm': ('manipulate',),
    'arm_ready': ('manipulate',),
    'pick_and_return': ('manipulate',),
    'polish': ('manipulate',),
    'stop_polish': ('manipulate',),
}


def tools_in_category(category):
    """返回类别工具名；非法类别显式报错，None 表示尚未选择。"""
    if category is None:
        return set()
    if not isinstance(category, str) or category not in CATEGORY_INFO:
        raise ValueError('非法工具类别，可选类别: %s' % '、'.join(CATEGORY_INFO))
    return {name for name, categories in TOOL_CATEGORIES.items()
            if category in categories}


# OpenAI function calling 工具描述
TOOL_SCHEMAS = [
    {
        'type': 'function',
        'function': {
            'name': 'list_waypoints',
            'description': '列出所有可导航的点位名称及其到达后的动作(拍照/抓取等)',
            'parameters': {'type': 'object', 'properties': {}, 'required': []},
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'goto_waypoint',
            'description': '按点位预配置执行任务。适用于用户明确要求执行该点配置的拍照、抓取或打磨。只返回启动回执，进度用 get_mission_status 查询。',
            'parameters': {
                'type': 'object',
                'properties': {
                    'name': {'type': 'string', 'description': '点位名称, 必须是白名单里的名字'},
                },
                'required': ['name'],
            },
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'run_route',
            'description': '按顺序导航到多个白名单点位并执行各点位预配置的动作。用于用户要求执行已配置的多点路线。',
            'parameters': {
                'type': 'object',
                'properties': {
                    'names': {
                        'type': 'array',
                        'items': {'type': 'string'},
                        'description': '点位名称列表, 按执行顺序排列, 必须都在白名单内',
                    },
                },
                'required': ['names'],
            },
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'navigate_and_wait',
            'description': '纯导航到白名单点位，等待导航到达并确认停稳。到点成功后可以按用户要求调用 grasp_target 等作业工具。',
            'parameters': {
                'type': 'object',
                'properties': {
                    'name': {'type': 'string', 'description': '点位名称, 必须是白名单里的名字'},
                },
                'required': ['name'],
            },
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'retreat',
            'description': '用户明确要求底盘直线后退时使用。用户要求返回出发点或指定点位时使用导航工具。',
            'parameters': {
                'type': 'object',
                'properties': {
                    'distance': {'type': 'number', 'default': 0.5,
                                 'description': '后退距离，单位米，最大 2 米'},
                },
                'required': [],
            },
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'grasp',
            'description': '底盘空闲停稳后，机械臂在当前位置视觉识别、抓取并保持夹持。指定目标类别时使用 grasp_target。',
            'parameters': {'type': 'object', 'properties': {}, 'required': []},
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'place',
            'description': '在 Home2 识别已配置的放置参照物，把夹持物带到画面中参照物左侧 10 cm 后松手。',
            'parameters': {'type': 'object', 'properties': {}, 'required': []},
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'arm_home',
            'description': '机械臂回当前末端的导航收臂位，等待实际到位确认。',
            'parameters': {'type': 'object', 'properties': {}, 'required': []},
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'arm_open',
            'description': '张开机械手，原地松开夹持物。用于“放到这里”或“松手”。',
            'parameters': {'type': 'object', 'properties': {}, 'required': []},
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'arm_ready',
            'description': '机械臂运动到预备位姿。一般不需要调用(抓取服务内部会自行处理姿态), 仅用户明确要求时使用。',
            'parameters': {'type': 'object', 'properties': {}, 'required': []},
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'polish',
            'description': '在导航到打磨点后执行完整命令3：机械臂到拍摄位、深度识别、接触、打磨，最后回 Home2。会等待真实成功/失败结果，最长约15分钟。',
            'parameters': {'type': 'object', 'properties': {}, 'required': []},
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'cancel_mission',
            'description': '取消当前正在执行的巡检/导航/打磨任务；打磨会先关磨头、退出力控、安全退刀并回 Home2',
            'parameters': {'type': 'object', 'properties': {}, 'required': []},
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'get_mission_status',
            'description': '查询当前任务执行状态(空闲/导航中/已完成等)',
            'parameters': {'type': 'object', 'properties': {}, 'required': []},
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'capture_photo',
            'description': '控制相机在当前位置立即拍一张照片',
            'parameters': {
                'type': 'object',
                'properties': {
                    'quality': {'type': 'integer', 'description': '图片质量 0-2, 0 最好',
                                'default': 1},
                },
                'required': [],
            },
        },
    },
]

# 只读元数据，不接受 LLM 参数覆盖；执行器始终使用此映射判定权限。
TOOL_SAFETY = {
    'list_waypoints': 'read', 'goto_waypoint': 'motion',
    'run_route': 'motion', 'navigate_and_wait': 'motion',
    'retreat': 'motion',
    'grasp': 'actuation', 'place': 'actuation', 'arm_home': 'actuation',
    'arm_open': 'actuation', 'arm_ready': 'actuation', 'polish': 'actuation',
    'cancel_mission': 'motion', 'get_mission_status': 'read',
    'capture_photo': 'read',
    'get_robot_status': 'read', 'get_battery': 'read',
    'get_nearby_point': 'read',
    'get_recent_detections': 'read', 'recognize_text': 'read',
    'get_ptz_pose': 'read', 'look_at': 'read',
    'return_home': 'motion', 'stop_now': 'motion',
    'grasp_target': 'actuation', 'release_object': 'actuation',
    'stow_arm': 'actuation', 'stop_polish': 'actuation',
    # 播报不动车：标为 read，任务执行中也能用，且不抢执行锁。
    'pick_and_return': 'actuation', 'say': 'read',
}
# 只新增路由工具的只读权限，既有工具分级和执行门禁保持原样。
TOOL_SAFETY['select_category'] = 'read'


def _intent_schema(name, description, properties=None, required=None):
    return {'type': 'function', 'function': {
        'name': name, 'description': description,
        'parameters': {'type': 'object', 'properties': properties or {},
                       'required': required or [], 'additionalProperties': False}}}


TOOL_SCHEMAS.extend([
    _intent_schema('select_category',
                   '选择下一步工具类别；类别跨用户回合保持，需要其他类别时再次调用。返回当前可用工具名。',
                   {'category': {'type': 'string', 'enum': list(CATEGORY_INFO),
                                 'description': '；'.join(
                                     '%s（%s）：%s' % (name, info['title'], info['description'])
                                     for name, info in CATEGORY_INFO.items())}}, ['category']),
    _intent_schema('get_robot_status',
                   '动作前查询任务、是否空闲、末端、机械臂收臂反馈和底盘停稳情况。'),
    _intent_schema('get_battery', '询问电量或充电状态时使用；无数据不能推测电量。'),
    _intent_schema('get_nearby_point',
                   '询问当前靠近哪个白名单点位时使用，只返回点名和估算距离；定位或坐标系不明时不能猜。'),
    _intent_schema('get_recent_detections',
                   '回顾最近视觉事件摘要时使用，不用于实时目标定位或执行动作。',
                   {'limit': {'type': 'integer', 'default': 5, 'minimum': 1,
                              'maximum': 20, 'description': '条数，默认5，最多20'}}),
    _intent_schema('recognize_text', '需要读当前相机文字时使用；无画面或识别失败时不能编造文字。'),
    _intent_schema('get_ptz_pose', '需要查询相机云台角度时使用；仅查询云台，不是机械臂姿态接口。'),
    _intent_schema('look_at',
                   '需要转动相机观察时使用，仅控制云台；水平±170度、垂直-30至90度，越界钳制并说明。不能控制机械臂。可选到位确认后拍照。',
                   {'pan': {'type': 'number', 'description': '云台水平角（度），限幅±170'},
                    'tilt': {'type': 'number', 'description': '云台垂直角（度），限幅-30至90'},
                    'capture': {'type': 'boolean', 'default': False,
                                'description': '是否在云台回读确认到位后拍照'}}, ['pan', 'tilt']),
    _intent_schema('return_home',
                   '用户要求回出发点时使用，纯导航并等待真实结果；白名单必须精确存在“出发点”，不存在不能猜替代点。'),
    _intent_schema('stop_now',
                   '用户明确要求立即停车或停止时最高优先级调用，任务运行中也可用：置零底盘、触发既有急停/guard并取消任务。急停须人工按既有流程复位，不能用于闲聊。'),
    _intent_schema('grasp_target',
                   '任务空闲且底盘停稳后，在当前位置视觉识别并抓取。指定类别时先设置并确认目标类别。',
                   {'target_class': {'type': 'string', 'description': '可选目标类别，如apple；不可传坐标'}}),
    _intent_schema('release_object',
                   '用户要求原地松开或放气时使用，等待真实服务结果；必须先查状态且车已停稳，任务执行中不能用。'),
    _intent_schema('stow_arm',
                   '空闲停稳时，将机械臂收回当前末端的导航收臂位并等待确认。'),
    _intent_schema('stop_polish',
                   '空闲态下取消独立打磨时使用，仅表示取消请求回执；巡检任务执行中必须用stop_now，不能把受理当成已安全退刀。'),
    _intent_schema('pick_and_return',
                   '用户明确要求抓取后回出发点时使用：抓取、收臂确认、纯导航返回，逐步确认，任一步失败中止。必须空闲停稳，白名单须有“出发点”。',
                   {'target_class': {'type': 'string', 'description': '可选目标类别，先设置再抓取'}}),
    _intent_schema('say',
                   '空闲时按用户要求直接播报文本，最多200字，超长截断并说明；仅确认已提交播报，不保证扬声器已播放。',
                   {'text': {'type': 'string', 'description': '播报内容，最多200字'}}, ['text']),
])
for _schema in TOOL_SCHEMAS:
    _level = TOOL_SAFETY[_schema['function']['name']]
    _schema['x-safety'] = _level
    if _level in ('actuation', 'destructive'):
        _schema['function']['description'] += '任务执行中不能使用，须先停止或等待完成。'

GRIPPER_ONLY_TOOLS = {'retreat', 'grasp', 'place',
                      'arm_open', 'arm_ready', 'grasp_target',
                      'release_object', 'pick_and_return'}
POLISH_ONLY_TOOLS = {'polish', 'stop_polish'}
MODE_ROUTE_ACTIONS = {
    'twofinger': {'', 'none', 'photo', 'grasp'},
    'softtouch': {'', 'none', 'photo', 'grasp'},
    'linkerhand': {'', 'none', 'photo', 'grasp'},
    'polish': {'', 'none', 'photo', 'polish'},
}


def tool_schemas_for_mode(mode):
    """只把当前物理末端能执行的工具暴露给大模型。"""
    hidden = POLISH_ONLY_TOOLS if mode != 'polish' else GRIPPER_ONLY_TOOLS
    return [schema for schema in TOOL_SCHEMAS
            if schema['function']['name'] not in hidden]


def tool_schemas_for_category(category, mode=None):
    """先做末端互斥过滤，再保留常驻及所选类别；None 沿用非打磨模式。"""
    schemas = tool_schemas_for_mode(mode)
    available = set(ALWAYS_ON_TOOLS) | tools_in_category(category)
    return [schema for schema in schemas
            if schema['function']['name'] in available]


class ToolExecutor:
    """工具分发执行 + 审计日志. 在 brain_node 的工作线程里运行."""

    def __init__(self, node, waypoints_file, status_provider,
                 service_timeout_sec=10.0, nav_timeout_sec=300.0,
                 arm_timeout_sec=130.0, polish_timeout_sec=1020.0,
                 end_effector_mode='twofinger',
                 interrupt_check=None, set_waiting=None,
                 retreat_speed=0.1,
                 audit_file='~/.kybot_brain/audit.jsonl',
                 base_odom_topic='/odom'):
        self._node = node
        self._logger = node.get_logger()
        self._waypoints_file = waypoints_file
        self._status_provider = status_provider  # callable -> PatrolStatus | None
        self._timeout = service_timeout_sec
        self._nav_timeout = nav_timeout_sec      # navigate_and_wait 等终态上限
        self._arm_timeout = arm_timeout_sec      # 机械臂 Trigger 调用上限
        self._polish_timeout = polish_timeout_sec
        self._mode = end_effector_mode
        self._category = None
        self._interrupt_check = interrupt_check or (lambda: False)
        self._set_waiting = set_waiting or (lambda active: None)
        self._base_odom_topic = base_odom_topic
        if not math.isfinite(retreat_speed) or retreat_speed <= 0:
            raise ValueError('retreat_speed 必须是有效的正数')
        self._retreat_speed = retreat_speed
        self._audit_file = os.path.expanduser(audit_file)
        os.makedirs(os.path.dirname(self._audit_file), exist_ok=True)
        self._audit_lock = threading.Lock()

        self._point_action = ActionClient(node, InspectPoint, '/patrol/inspect_point')
        self._cancel_cli = node.create_client(ControlRun, '/patrol/control')
        self._maps_cli = node.create_client(ListMaps, '/patrol/list_maps')
        self._points_cli = node.create_client(ListPoints, '/patrol/list_points')
        self._owner_session_id = 'kybot_brain'
        self._operator_task_active = threading.Event()
        self._operator_lease = threading.Event()
        self._operator_pub = node.create_publisher(
            OperatorHeartbeat, '/patrol/operator_heartbeat', 10)
        self._operator_timer = node.create_timer(0.2, self._publish_operator_heartbeat)
        self._publish_operator_heartbeat()
        self._capture_cli = node.create_client(CapturePicture, '/hk_camera/capture')
        # 机械臂服务 (elite 侧 yolo_grasp.py, 跨机 DDS)
        self._grasp_cli = node.create_client(Trigger, '/yolo_grasp/grasp_hold')
        self._place_cli = node.create_client(Trigger, '/yolo_grasp/place')
        self._arm_home_cli = node.create_client(Trigger, '/yolo_grasp/stow')
        self._arm_home_state_cli = node.create_client(Trigger, ARM_HOME_STATE_SERVICE)
        self._arm_ready_cli = node.create_client(Trigger, '/yolo_grasp/ready')
        self._arm_open_cli = node.create_client(Trigger, '/yolo_grasp/open')
        self._polish_cli = node.create_client(Trigger, '/elite_polish/run')
        self._polish_cancel_cli = node.create_client(
            Trigger, '/elite_polish/cancel')
        self._polish_home_cli = node.create_client(Trigger, '/elite_polish/home')
        # OCR 识别 (拍照后顺手识别), 结果发 /ocr_feedback 供 UI 显示
        self._ocr_cli = node.create_client(RecognizeText, '/ocr/recognize')
        self._ocr_pub = node.create_publisher(String, '/ocr_feedback', 10)
        self._execution_lock = threading.Lock()
        self._velocity_lock = threading.Lock()
        self._stop_requested = threading.Event()
        self._telemetry_lock = threading.Lock()
        self._battery = self._base_odom = self._localization_odom = None
        self._detections = deque(maxlen=20)
        self._arm_stowed = None  # 仅保存本工具层收到的真实回执，不能推测启动姿态
        self._arm_confirmed_at = None
        self._stationary_since = None
        self._stop_pub = node.create_publisher(Twist, '/cmd_vel', 10)
        self._estop_pub = node.create_publisher(Bool, '/emergency_stop', 10)
        self._say_pub = node.create_publisher(String, '/tts_say', 10)
        self._target_pub = node.create_publisher(String, '/yolo/target_class', 10)
        self._ptz_get_cli = node.create_client(GetPTZPose, '/ptz/get_pose')
        self._ptz_set_cli = node.create_client(SetPTZPose, '/ptz/set_pose')
        self._subscriptions = [
            node.create_subscription(String, '/detection_events',
                                     self._on_detection, 20),
            node.create_subscription(Odometry, self._base_odom_topic,
                                     self._on_base_odom, qos_profile_sensor_data),
            node.create_subscription(Odometry, '/odometry/filtered',
                                     self._on_localization_odom, qos_profile_sensor_data),
            node.create_subscription(Odometry, '/Odometry',
                                     self._on_localization_odom, qos_profile_sensor_data),
            node.create_subscription(Bool, '/emergency_stop',
                                     self._on_estop, 10),
        ]
        # yunle_msgs 是车上实际电池消息；缺少可选接口时不影响原有工具启动。
        try:
            from yunle_msgs.msg import Battery
            self._subscriptions.append(node.create_subscription(
                Battery, '/battery_status', self._on_battery, qos_profile_sensor_data))
        except ImportError:
            self._logger.warn('yunle_msgs 不可用，电池查询将报告无数据')
        self._tf_buffer = None
        self._tf_subscriptions = []
        self._nav_tf_frames = {
            'map', 'odom', 'lio_odom', 'camera_init',
            'base_link', 'base_footprint', 'imu_link',
        }
        try:
            from tf2_ros import Buffer
            self._tf_buffer = Buffer()
            if hasattr(self._tf_buffer, 'set_transform'):
                from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
                from tf2_msgs.msg import TFMessage
                tf_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
                tf_static_qos = QoSProfile(
                    depth=20, reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self._tf_subscriptions = [
                    node.create_subscription(TFMessage, '/tf', self._on_tf, tf_qos),
                    node.create_subscription(
                        TFMessage, '/tf_static', self._on_tf_static, tf_static_qos),
                ]
            else:
                from tf2_ros import TransformListener
                self._tf_listener = TransformListener(self._tf_buffer, node)
        except ImportError:
            self._logger.warn('tf2_ros 不可用，跨坐标系最近点查询将拒绝估算')

    # ---------- 分发 ----------

    def execute(self, name, args):
        """执行一个工具, 返回给 LLM 的字符串结果. 绝不抛异常."""
        args = args or {}
        self._logger.info('执行工具 %s, 参数 %s'
                          % (name, json.dumps(args, ensure_ascii=False)))
        failure = (NavigationFailed if name in (
            'goto_waypoint', 'navigate_and_wait', 'run_route', 'return_home') else str)
        locked = False
        try:
            level = TOOL_SAFETY.get(name)
            idle_error = (self._idle_error() if name != 'stop_now'
                          and level in ('actuation', 'destructive') else '')
            if level is None:
                result = '未知工具: %s' % name
            elif name == 'stop_now':
                result = self._tool_stop_now(**args)
            elif idle_error:
                result = idle_error
            elif name in GRIPPER_ONLY_TOOLS and self._mode == 'polish':
                result = '拒绝执行: 当前安装打磨头，不能执行夹爪/灵巧手动作'
            elif name in POLISH_ONLY_TOOLS and self._mode != 'polish':
                result = '拒绝执行: 当前安装%s，不能执行打磨动作' % self._mode
            else:
                handler = getattr(self, '_tool_' + name, None)
                if handler is None:
                    result = '未知工具: %s' % name
                else:
                    # 读工具不抢占作业；停车不取此锁，保证能抢占长任务。
                    if level != 'read' and name != 'cancel_mission':
                        locked = self._execution_lock.acquire(blocking=False)
                        if not locked:
                            result = failure('拒绝执行: 任务执行中，请先停止或等待完成')
                    if level == 'read' or name == 'cancel_mission' or locked:
                        result = handler(**args)
        except WaitInterrupted:
            raise  # 中断等待要传到对话循环, 不能吞
        except TypeError as exc:  # LLM 给了错误参数名
            result = failure('工具参数错误: %s' % exc)
        except Exception as exc:  # noqa: BLE001 - 工具失败不能拖垮对话
            result = failure('工具执行异常: %s' % exc)
        finally:
            if locked:
                self._execution_lock.release()
        if not isinstance(result, str):
            result = failure('工具失败: 未返回可读的执行结果，不能确认成功')
        self._logger.info('工具 %s 结果: %s' % (name, result))
        self._audit(name, args, result)
        return result

    def _idle_error(self):
        if self._operator_task_active.is_set():
            return '拒绝执行，语音导航任务尚未结束，请等待任务结果'
        status = self._status_provider()
        if status is None:
            return '拒绝执行: 任务状态未知，不能确认空闲，请先查询状态'
        if status.state not in FREE_STATES or status.active:
            return '拒绝执行: 任务执行中，请先停止或等待完成'
        return ''

    def _tool_select_category(self, category):
        if not isinstance(category, str) or category not in CATEGORY_INFO:
            return '类别选择失败: 非法类别；可选类别: %s' % '、'.join(CATEGORY_INFO)
        self._category = category
        names = [schema['function']['name']
                 for schema in tool_schemas_for_category(category, self._mode)]
        return '已选择%s（%s）；现在可用的工具名: %s' % (
            category, CATEGORY_INFO[category]['title'], '、'.join(names))

    # ---------- 查询缓存（ROS 回调不阻塞） ----------

    def _cache_json(self, message, attribute):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict):
                return
        except (TypeError, ValueError):
            return
        with self._telemetry_lock:
            setattr(self, attribute, (value, time.monotonic()))

    def _on_detection(self, message):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict):
                return
        except (TypeError, ValueError):
            return
        # 仅保留摘要字段，不把视觉事件内可能存在的坐标交给模型。
        fields = ('event_type', 'event', 'label', 'class_name', 'confidence', 'score')
        summary = '，'.join('%s: %s' % (key, str(value[key])[:120])
                           for key in fields if key in value)
        with self._telemetry_lock:
            self._detections.append((summary or '未提供类别的视觉事件', time.monotonic()))

    def _on_battery(self, message):
        with self._telemetry_lock:
            self._battery = (message, time.monotonic())

    def _on_tf(self, message):
        frames = self._nav_tf_frames
        for transform in message.transforms:
            parent = transform.header.frame_id.lstrip('/')
            child = transform.child_frame_id.lstrip('/')
            if parent in frames and child in frames:
                self._tf_buffer.set_transform(transform, 'tf')

    def _on_tf_static(self, message):
        frames = self._nav_tf_frames
        for transform in message.transforms:
            parent = transform.header.frame_id.lstrip('/')
            child = transform.child_frame_id.lstrip('/')
            if parent in frames and child in frames:
                self._tf_buffer.set_transform_static(transform, 'tf_static')

    def _on_localization_odom(self, message):
        # FAST-LIO 的 /Odometry 含位姿，未填充 twist，不能证明底盘停稳。
        with self._telemetry_lock:
            self._localization_odom = (message, time.monotonic())

    def _on_base_odom(self, message):
        now = time.monotonic()
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        source_age = (self._node.get_clock().now().nanoseconds - stamp_ns) / 1e9
        twist = message.twist.twist
        values = (twist.linear.x, twist.linear.y, twist.linear.z,
                  twist.angular.x, twist.angular.y, twist.angular.z)
        with self._telemetry_lock:
            if (stamp_ns <= 0 or not -0.05 <= source_age <= ODOM_TIMEOUT_SEC
                    or not all(map(math.isfinite, values))):
                self._base_odom = None
                self._stationary_since = None
                return
            previous = self._base_odom
            continuous = previous is not None and now - previous[1] <= ODOM_TIMEOUT_SEC
            if continuous and stamp_ns <= previous[2]:
                return
            self._base_odom = (message, now - max(0.0, source_age), stamp_ns)
            stopped = (math.hypot(*values[:3]) <= 0.03
                       and math.hypot(*values[3:]) <= 0.05)
            if not stopped:
                self._stationary_since = None
            elif self._stationary_since is None or not continuous:
                self._stationary_since = now

    def _get_base_odom(self):
        with self._telemetry_lock:
            odom = self._base_odom
        if odom is None or time.monotonic() - odom[1] > ODOM_TIMEOUT_SEC:
            return None
        pose = odom[0].pose.pose
        q = pose.orientation
        quaternion = (q.x, q.y, q.z, q.w)
        if (not all(map(math.isfinite, (pose.position.x, pose.position.y, *quaternion)))
                or math.hypot(*quaternion) < 1e-9):
            return None
        return odom[0]

    def _base_stop_issue(self):
        with self._telemetry_lock:
            odom, since = self._base_odom, self._stationary_since
        now = time.monotonic()
        if odom is None or now - odom[1] > ODOM_TIMEOUT_SEC:
            return f'缺少新鲜有效的底盘里程计反馈（{self._base_odom_topic}）'
        if since is None:
            return '底盘仍在移动'
        if now - since < 0.5:
            return '底盘尚未连续停稳 0.5 秒'
        return ''

    def _on_estop(self, message):
        if message.data:
            self._stop_requested.set()
        else:
            # 只接受既有人工急停复位链路，不提供 LLM 复位工具。
            self._stop_requested.clear()

    def _query_arm_home(self, interruptible=False):
        if not self._arm_home_state_cli.service_is_ready():
            return False, '实时关节反馈服务未就绪（%s）' % ARM_HOME_STATE_SERVICE
        response = self._call(self._arm_home_state_cli, Trigger.Request(),
                              ARM_HOME_STATE_SERVICE, timeout=1.5,
                              interruptible=interruptible)
        if response is None:
            return False, '查询实时关节反馈超时'
        return response.success is True, response.message

    def _tool_get_robot_status(self):
        status = self._status_provider()
        idle = (status is not None and status.state in FREE_STATES
                and not status.active and not self._execution_lock.locked()
                and not self._operator_task_active.is_set())
        state = STATE_NAMES.get(status.state, '未知') if status is not None else '未知'
        arm = '未知（尚无收臂确认）'
        if self._mode != 'polish':
            _, arm = self._query_arm_home()
        elif self._arm_stowed is True:
            arm = '最近一次收臂已确认（%.1f秒前；当前姿态仍需现场核验）' % (
                time.monotonic() - self._arm_confirmed_at)
        elif self._arm_stowed is False:
            arm = '未确认收回'
        return '任务状态: %s；是否空闲: %s；末端: %s；机械臂: %s；底盘停稳: %s；急停: %s' % (
            state, ('是' if idle else '未知' if status is None else '否'),
            self._mode, arm, self._base_stop_issue() or '已确认',
            '保持' if self._stop_requested.is_set() else '未保持')

    def _tool_get_battery(self):
        with self._telemetry_lock:
            cached = self._battery
        if cached is None:
            return '尚未收到 /battery_status 电池数据，电量和充电状态未知'
        message, stamp = cached
        capacity = float(message.capacity)
        if not math.isfinite(capacity) or not 0 <= capacity <= 100:
            return '电池数据无效，不能确认电量'
        # chassis_driver/include/Msg.h: 0未充电，1正在充电。
        charging = {0: '未充电', 1: '正在充电'}.get(message.charge_status, '未知')
        return '电量: %.1f%%；充电状态: %s（状态码%s）；接收于%.1f秒前' % (
            capacity, charging, message.charge_status, time.monotonic() - stamp)

    def _tool_get_recent_detections(self, limit=5):
        limit = max(1, min(20, int(limit)))
        with self._telemetry_lock:
            events = list(self._detections)[-limit:]
        if not events:
            return '尚未收到视觉事件'
        return '最近%d条视觉事件（从旧到新）:\n%s' % (len(events), '\n'.join(
            '%s（%.1f秒前）' % (summary, time.monotonic() - stamp)
            for summary, stamp in events))

    def _tool_get_nearby_point(self):
        with self._telemetry_lock:
            cached = self._localization_odom
        if cached is None or time.monotonic() - cached[1] > ODOM_TIMEOUT_SEC:
            return '最近点查询失败: /Odometry 和 /odometry/filtered 均无新鲜定位数据'
        message = cached[0]
        position = message.pose.pose.position
        x, y = position.x, position.y
        frame = message.header.frame_id.lstrip('/')
        if not frame:
            return '最近点查询失败: 定位坐标系未知'
        if frame != 'map':
            if self._tf_buffer is None:
                return '最近点查询失败: 无法把定位变换到点位map坐标系'
            try:
                from rclpy.time import Time
                transform = self._tf_buffer.lookup_transform(
                    'map', frame, Time.from_msg(message.header.stamp)).transform
                q, p = transform.rotation, transform.translation
                # 完整四元数旋转后再平移，不能直接比较odom与map坐标。
                z = position.z
                x, y = ((1 - 2 * (q.y*q.y + q.z*q.z))*x
                        + 2*(q.x*q.y - q.z*q.w)*y + 2*(q.x*q.z + q.y*q.w)*z + p.x,
                        2*(q.x*q.y + q.z*q.w)*x
                        + (1 - 2*(q.x*q.x + q.z*q.z))*y + 2*(q.y*q.z - q.x*q.w)*z + p.y)
            except Exception:
                return '最近点查询失败: 缺少该定位时刻到map的有效变换'
        candidates = []
        for point in self._load():
            try:
                distance = math.hypot(x - float(point.pose['x']), y - float(point.pose['y']))
                if math.isfinite(distance):
                    candidates.append((distance, point.name))
            except (KeyError, TypeError, ValueError):
                continue
        if not candidates:
            return '最近点查询失败: 白名单无有效点位'
        distance, name = min(candidates)
        return '最近的白名单点位是“%s”，估算平面直线距离%.2f米（不是可通行路径距离）' % (name, distance)

    # ---------- 有真实回执的意图工具 ----------

    def _tool_recognize_text(self):
        request = RecognizeText.Request()
        request.conf_threshold = 0.0
        response = self._call(self._ocr_cli, request, '/ocr/recognize', timeout=40.0)
        if response is None:
            return '文字识别失败: 服务不可用或超时'
        if not response.success:
            return '文字识别失败: %s' % response.message
        texts = [d.text for d in response.detections if d.text]
        return '识别文字: ' + '；'.join(texts) if texts else '当前画面未识别到文字'

    @staticmethod
    def _signed_angle(angle):
        value = float(angle)
        if not math.isfinite(value):
            raise ValueError('云台反馈角度无效')
        return (value + 180.0) % 360.0 - 180.0

    def _tool_get_ptz_pose(self):
        response = self._call(self._ptz_get_cli, GetPTZPose.Request(), '/ptz/get_pose')
        if response is None or not response.success:
            return '云台查询失败: %s' % (response.message if response else '服务不可用或超时')
        return '云台水平角%.1f度，垂直角%.1f度' % (
            self._signed_angle(response.pan), self._signed_angle(response.tilt))

    def _tool_look_at(self, pan, tilt, capture=False):
        pan, tilt = float(pan), float(tilt)
        if not math.isfinite(pan) or not math.isfinite(tilt):
            return '云台转动失败: 角度必须是有限数字'
        if not isinstance(capture, bool):
            return '参数错误: capture 必须是布尔值'
        bounded_pan, bounded_tilt = max(-170.0, min(170.0, pan)), max(-30.0, min(90.0, tilt))
        note = ('角度越界，已钳制为水平%.1f度、垂直%.1f度；' % (bounded_pan, bounded_tilt)
                if (bounded_pan, bounded_tilt) != (pan, tilt) else '')
        current = self._call(self._ptz_get_cli, GetPTZPose.Request(), '/ptz/get_pose')
        if current is None or not current.success:
            return note + '云台转动失败: 无法读取当前云台，不能保留变倍或确认到位'
        request = SetPTZPose.Request()
        # hk_camera 的服务类型使用SDK 0..360度；LLM只使用受限的有符号云台角。
        request.pan, request.tilt = bounded_pan % 360.0, bounded_tilt % 360.0
        request.zoom = current.zoom
        response = self._call(self._ptz_set_cli, request, '/ptz/set_pose')
        if response is None or not response.success:
            return note + '云台转动失败: %s' % (response.message if response else '服务不可用或超时')
        deadline = time.monotonic() + self._timeout
        while time.monotonic() < deadline:
            self._check_interrupt()
            pose = self._call(self._ptz_get_cli, GetPTZPose.Request(), '/ptz/get_pose')
            if pose is not None and pose.success and (
                    abs(self._signed_angle(pose.pan) - bounded_pan) <= 1.0
                    and abs(self._signed_angle(pose.tilt) - bounded_tilt) <= 1.0):
                result = note + '云台已回读确认到位: 水平%.1f度，垂直%.1f度' % (bounded_pan, bounded_tilt)
                if capture:
                    result += '；' + self._tool_capture_photo()
                return result
            time.sleep(0.1)
        return note + '云台转动失败: 指令已受理但未确认到位，未拍照'

    def _preflight(self, require_stowed=False):
        error = self._idle_error()
        if error:
            return error
        if self._stop_requested.is_set():
            return '前置检查失败: 急停未复位，请按既有人工流程确认安全并复位'
        base_issue = self._base_stop_issue()
        if require_stowed and not base_issue:
            at_home, detail = self._query_arm_home(interruptible=True)
            if not at_home:
                return '前置检查失败: 未通过实时收臂确认，' + detail
            self._check_interrupt()
            base_issue = self._base_stop_issue()
        if base_issue:
            return '前置检查失败: ' + base_issue
        return ''

    def _arm_result(self, client, service, action, home=False):
        self._arm_stowed = False
        self._arm_confirmed_at = None
        response = self._call(client, Trigger.Request(), service,
                              timeout=self._arm_timeout, interruptible=True)
        if response is None or response.success is not True:
            return False, '%s失败: %s' % (action, response.message if response else '服务不可用或超时，动作未确认')
        if home:
            self._arm_stowed = True
            self._arm_confirmed_at = time.monotonic()
        if action == '抓取' and '夹持结果未知' in response.message:
            return True, '抓取动作已完成，' + response.message
        return True, '%s成功: %s' % (action, response.message)

    def _grasp_target_result(self, target_class=None):
        error = self._preflight(require_stowed=True)
        if error:
            return False, error
        if target_class is not None:
            if not isinstance(target_class, str) or not target_class.strip():
                return False, '抓取失败: target_class 必须是非空目标类别'
            if not self._target_pub.get_subscription_count():
                return False, '抓取失败: 目标类别订阅端不可用，未设置类别，未抓取'
            self._target_pub.publish(String(data=target_class.strip()))
            from rclpy.duration import Duration
            if not self._target_pub.wait_for_all_acked(Duration(seconds=1.0)):
                return False, '抓取失败: 目标类别消息未获DDS确认，未抓取'
        return self._arm_result(self._grasp_cli, '/yolo_grasp/grasp_hold', '抓取')

    def _tool_grasp_target(self, target_class=None):
        return self._grasp_target_result(target_class)[1]

    def _tool_release_object(self):
        error = self._preflight(require_stowed=True)
        if error:
            return error
        return self._arm_result(self._arm_open_cli, '/yolo_grasp/open', '松开/放气')[1]

    def _tool_stow_arm(self):
        error = self._preflight()
        if error:
            return error
        if self._mode == 'polish':
            return self._arm_result(self._polish_home_cli, '/elite_polish/home',
                                    '回 Home2', home=True)[1]
        return self._arm_result(self._arm_home_cli, '/yolo_grasp/stow', '收臂', home=True)[1]

    def _tool_stop_polish(self):
        response = self._call(self._polish_cancel_cli, Trigger.Request(), '/elite_polish/cancel')
        if response is None or response.success is not True:
            return '取消打磨失败: %s' % (response.message if response else '服务不可用或超时')
        return '安全取消打磨请求已受理；仍需查询任务状态确认退刀/收臂完成: ' + response.message

    def _home_waypoint(self):
        return next((wp for wp in self._load() if wp.name == '出发点'), None)

    def _return_home_result(self, waypoint):
        error = self._preflight(require_stowed=True)
        if error:
            return False, error
        result = self._start_point(waypoint, wait=True, pure_nav=True)
        if isinstance(result, str):
            return False, '返回出发点失败: ' + result
        if result.success is not True:
            return False, '返回出发点失败: %s' % result.message
        return True, '已确认返回出发点: %s' % result.message

    def _tool_return_home(self):
        waypoint = self._home_waypoint()
        if waypoint is None:
            return NavigationFailed('返回失败，点位白名单中不存在“出发点”。')
        ok, message = self._return_home_result(waypoint)
        return message if ok else NavigationFailed(message)

    def _tool_pick_and_return(self, target_class=None):
        waypoint = self._home_waypoint()
        if waypoint is None:
            return '组合动作中止于前置检查: 白名单中不存在“出发点”，未抓取'
        step = '抓取'
        try:
            ok, grasp_message = self._grasp_target_result(target_class)
            if not ok:
                return '组合动作中止于抓取: ' + grasp_message
            step = '收臂确认'
            error = self._preflight()
            if error:
                return '组合动作中止于收臂确认: ' + error
            ok, message = self._arm_result(self._arm_home_cli, '/yolo_grasp/stow', '收臂', home=True)
            if not ok:
                return '组合动作中止于收臂确认: ' + message
            step = '返回出发点'
            ok, message = self._return_home_result(waypoint)
            if not ok:
                return '组合动作中止于返回出发点: ' + message
            return f'组合动作已完成。{grasp_message}。已确认收臂并返回出发点。'
        except WaitInterrupted:
            raise
        except Exception as exc:
            return '组合动作中止于%s: %s' % (step, exc)

    def _tool_say(self, text):
        if not isinstance(text, str) or not text.strip():
            return '播报失败: text 必须是非空文本'
        truncated = len(text) > 200
        self._say_pub.publish(String(data=text[:200]))
        return ('已提交播报，超出200字的部分已截断（尚无播放完成回执）' if truncated
                else '已提交播报（尚无播放完成回执）')

    def _tool_stop_now(self):
        # 不取作业锁、不检查空闲、不检查用户中断；先停车，再等待取消回执。
        self._stop_requested.set()
        self._arm_stowed = None
        details = []
        for publisher, message, label in (
                (self._stop_pub, Twist(), '底盘零速'),
                (self._estop_pub, Bool(data=True), '急停/guard联锁')):
            try:
                # 与底盘后退指令互斥，保证最后一条是零速。
                with self._velocity_lock:
                    publisher.publish(message)
                details.append(label + '已发布')
            except Exception as exc:
                details.append(label + '发布失败: ' + str(exc))
        request = ControlRun.Request()
        try:
            status = self._status_provider()
            request.run_id = status.run_id if status is not None else ''
        except Exception:
            request.run_id = ''
        request.command = ControlRun.Request.CANCEL
        request.owner_session_id = self._owner_session_id
        request.command_id = 'voice_stop_' + uuid.uuid4().hex
        pending = []
        calls = [(self._cancel_cli, request, '任务取消', 'accepted')]
        if self._mode == 'polish':
            calls.append((self._polish_cancel_cli, Trigger.Request(), '打磨安全取消', 'success'))
        for client, req, label, field in calls:
            try:
                if client.service_is_ready():
                    pending.append((client, client.call_async(req), label, field))
                else:
                    details.append(label + '失败: 服务不可用')
            except Exception as exc:
                details.append(label + '失败: ' + str(exc))
        deadline = time.monotonic() + min(self._timeout, 2.0)
        while pending and time.monotonic() < deadline:
            remaining = []
            for client, future, label, field in pending:
                if not future.done():
                    remaining.append((client, future, label, field))
                    continue
                try:
                    response = future.result()
                    details.append(label + ('请求已受理' if response is not None
                        and getattr(response, field, False) is True else '未确认受理'))
                except Exception as exc:
                    details.append(label + '失败: ' + str(exc))
            pending = remaining
            if pending:
                time.sleep(0.02)
        for client, future, label, _field in pending:
            client.remove_pending_request(future)
            details.append(label + '超时，结果未确认')
        return '；'.join(details) + '；实际停稳及机械臂停止仍须核验，急停按既有人工流程复位'

    # ---------- 工具实现 ----------

    def _tool_list_waypoints(self):
        wps = self._load()
        if not wps:
            return '点位文件为空或读取失败, 请先用 RViz 面板录制点位'
        lines = ['%d. %s' % (i + 1, wp.brief()) for i, wp in enumerate(wps)]
        return '可导航点位:\n' + '\n'.join(lines)

    def _tool_goto_waypoint(self, name=''):
        name = str(name).strip()
        wps = self._load()
        wp = find_waypoint(wps, name)
        if wp is None:
            return NavigationFailed('点位“%s”不在白名单中。可用点位有 %s。'
                                    % (name, '、'.join(w.name for w in wps) or '无'))
        return self._start_mission([wp], '正在前往"%s"' % wp.name)

    def _tool_run_route(self, names=None):
        wps = self._load()
        names = [str(n).strip() for n in (names or []) if str(n).strip()]
        if not names:
            return NavigationFailed('路线至少需要一个白名单点位。')
        selected = [find_waypoint(wps, n) for n in names]
        bad = [n for n, wp in zip(names, selected) if wp is None]
        if bad:
            return NavigationFailed('点位“%s”不在白名单中。可用点位有 %s。'
                                    % ('、'.join(bad), '、'.join(w.name for w in wps) or '无'))
        return self._start_mission(
            selected, '依次前往 %s' % ' → '.join(wp.name for wp in selected))

    def _start_mission(self, selected, desc):
        incompatible = [wp.name for wp in selected
                        if wp.action not in MODE_ROUTE_ACTIONS.get(self._mode, {''})]
        if incompatible:
            return NavigationFailed('点位 %s 的预配置动作与当前末端 %s 不兼容。'
                                    % ('、'.join(incompatible), self._mode))
        status = self._status_provider()
        if status is not None and status.active:
            return NavigationFailed('当前有巡航任务进行中，请等待完成。')
        if len(selected) == 1:
            return self._start_point(selected[0], wait=False)
        for waypoint in selected:
            result = self._start_point(waypoint, wait=True)
            if isinstance(result, str) or not result.success:
                detail = result if isinstance(result, str) else result.message
                return NavigationFailed(f'任务在“{waypoint.name}”中止。{detail}')
        return '任务已完成: ' + desc

    def _active_map(self):
        response = self._call(self._maps_cli, ListMaps.Request(), '/patrol/list_maps')
        if response is None or not response.success or not response.active_map.map_id:
            raise RuntimeError('未确认活跃地图')
        return response.active_map

    def _publish_operator_heartbeat(self):
        message = OperatorHeartbeat()
        message.session_id = self._owner_session_id
        message.client_id = 'kybot_brain'
        message.enabled = self._operator_lease.is_set()
        message.stamp = self._node.get_clock().now().to_msg()
        self._operator_pub.publish(message)

    def _operator_task_begin(self):
        self._operator_task_active.set()
        self._operator_lease.set()
        self._publish_operator_heartbeat()

    def _operator_task_end(self, _future=None):
        self._operator_lease.clear()
        self._operator_task_active.clear()
        self._publish_operator_heartbeat()

    def _start_point(self, waypoint, wait=True, pure_nav=False):
        if self._operator_task_active.is_set():
            return NavigationFailed('语音导航任务尚未结束，请等待任务结果。')
        mapping = self._active_map()
        goal = InspectPoint.Goal()
        goal.request_id = 'voice_' + uuid.uuid4().hex
        goal.owner_session_id = self._owner_session_id
        goal.map_id = mapping.map_id
        goal.map_revision = mapping.revision
        goal.point_id = '' if pure_nav else str(getattr(waypoint, 'point_id', '') or '')
        goal.point_revision = 0 if pure_nav else int(getattr(waypoint, 'revision', 0) or 0)
        pose = waypoint.pose
        goal.x = float(pose.get('x', 0.0))
        goal.y = float(pose.get('y', 0.0))
        if 'yaw' in pose or 'theta' in pose:
            goal.yaw = float(pose.get('yaw', pose.get('theta', 0.0)))
        else:
            qx, qy = float(pose.get('qx', 0.0)), float(pose.get('qy', 0.0))
            qz, qw = float(pose.get('qz', 0.0)), float(pose.get('qw', 1.0))
            goal.yaw = math.atan2(2.0 * (qw * qz + qx * qy),
                                  1.0 - 2.0 * (qy * qy + qz * qz))
        action = '' if pure_nav else waypoint.action
        goal.action = action
        if action in ('grasp', 'place', 'polish'):
            self._arm_stowed = None
            self._arm_confirmed_at = None
        goal.inspection_enabled = bool(waypoint.capture and not pure_nav
                                       and action in ('', 'photo'))
        goal.ptz_preset = waypoint.ptz_preset
        goal.recognition_prompt = str(getattr(waypoint, 'recognition_prompt', '') or '')
        if not self._point_action.wait_for_server(timeout_sec=2.0):
            return NavigationFailed('导航服务未就绪')
        if not wait:
            return self._submit_point_goal(goal, waypoint.name, wait=False)
        self._set_waiting(True)
        try:
            return self._submit_point_goal(goal, waypoint.name, wait=True)
        finally:
            self._set_waiting(False)

    def _submit_point_goal(self, goal, name, wait):
        try:
            self._operator_task_begin()
            future = self._point_action.send_goal_async(goal)
            try:
                accepted_in_time = self._wait_future(future, 10.0)
            except WaitInterrupted:
                self._abandon_pending_point_goal(future)
                raise
            if not accepted_in_time:
                self._abandon_pending_point_goal(future)
                return NavigationFailed('导航目标受理超时，正在等待取消确认。')
            handle = future.result()
            if not handle.accepted:
                self._operator_task_end()
                return NavigationFailed('导航目标被拒绝')
            result_future = handle.get_result_async()
        except WaitInterrupted:
            raise
        except Exception:
            self._operator_task_end()
            raise
        if not wait:
            result_future.add_done_callback(self._operator_task_end)
            return '任务已启动，正在前往%s。用 get_mission_status 可查进度。' % name
        try:
            if not self._wait_future(result_future, self._nav_timeout):
                return NavigationFailed('任务等待超时，请查询任务状态。')
            return result_future.result().result
        finally:
            if result_future.done():
                self._operator_task_end()
            else:
                result_future.add_done_callback(self._operator_task_end)

    def _abandon_pending_point_goal(self, future):
        # 停发允许执行的心跳，收到最终结果前仍占用语音派发。
        self._operator_lease.clear()
        self._publish_operator_heartbeat()
        future.add_done_callback(self._cancel_late_point_goal)

    def _cancel_late_point_goal(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self._operator_task_end()
                return
            result_future = handle.get_result_async()
        except Exception as error:
            self._logger.warn(f'迟到的导航受理回执处理异常：{error}')
            self._operator_task_end()
            return
        result_future.add_done_callback(self._operator_task_end)
        try:
            handle.cancel_goal_async()
        except Exception as error:
            self._logger.warn(f'迟到的导航目标取消失败：{error}')

    def _wait_future(self, future, timeout):
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            self._check_interrupt()
            time.sleep(0.05)
        return future.done()

    def _tool_cancel_mission(self):
        results = []
        request = ControlRun.Request()
        status = self._status_provider()
        request.run_id = status.run_id if status is not None else ''
        request.command = ControlRun.Request.CANCEL
        request.owner_session_id = self._owner_session_id
        request.command_id = 'voice_cancel_' + uuid.uuid4().hex
        res = self._call(self._cancel_cli, request, '/patrol/control')
        if res is not None:
            results.append(('任务', res.accepted, res.message))
        if self._mode == 'polish':
            polish_res = self._call(
                self._polish_cancel_cli, Trigger.Request(),
                '/elite_polish/cancel')
            if polish_res is not None:
                results.append(('打磨', polish_res.success, polish_res.message))
        if any(ok for _name, ok, _msg in results):
            details = '；'.join('%s:%s' % (name, msg)
                               for name, _ok, msg in results)
            return '已请求安全取消；' + details
        if results:
            return '取消失败: ' + '；'.join(
                '%s:%s' % (name, msg) for name, _ok, msg in results)
        return '取消失败: 任务和打磨取消服务均无应答'

    def _tool_get_mission_status(self):
        status = self._status_provider()
        if status is None:
            return '尚未收到任务状态(mission_executor 未运行?)'
        return ('状态: %s; 进度: %d/%d; 说明: %s'
                % (STATE_NAMES.get(status.state, str(status.state)),
                   status.step_index, status.step_count, status.message))

    def _tool_capture_photo(self, quality=1):
        req = CapturePicture.Request()
        req.quality = max(0, min(2, int(quality)))
        req.save_path = ''  # 空 = 仅拍照发布, 走巡检流程的拍照才落盘
        res = self._call(self._capture_cli, req, '/hk_camera/capture')
        if res is None:
            return '调用 /hk_camera/capture 失败: 服务无应答(hk_camera 在运行吗?)'
        if not res.success:
            return '拍照失败: %s' % res.message
        return '拍照成功: %s%s' % (res.message, self._ocr_feedback())

    def _ocr_feedback(self):
        """拍照后调一次 OCR 识别当前画面, 结果发 /ocr_feedback 并返回描述."""
        req = RecognizeText.Request()
        req.conf_threshold = 0.0  # 用节点默认阈值
        # 40s: 容忍 OCR 首次推理的 GPU 冷启动(模型加载)和并发排队
        res = self._call(self._ocr_cli, req, '/ocr/recognize', timeout=40.0)
        if res is None:
            return ('；OCR这次没识别成功(服务未启动或响应超时, '
                    '照片已保存, 可稍后重试)')
        if not res.success:
            return '；OCR失败: %s' % res.message
        if not res.detections:
            text = '未识别到文字'
            detail = text
        else:
            items = ['%s(%.2f)' % (d.text, d.confidence)
                     for d in res.detections[:5]]
            text = '识别到 %d 处文字: %s' % (len(res.detections),
                                           '、'.join(items))
            detail = text
        msg = String()
        msg.data = '[语音拍照] %s' % detail
        self._ocr_pub.publish(msg)
        return '；OCR: %s' % text

    # ---------- 分步同步工具 (返回真实执行结果) ----------

    def _tool_navigate_and_wait(self, name=''):
        """纯导航 + 等待终态. 不触发点位 yaml 里配置的拍照/action."""
        name = str(name).strip()
        wps = self._load()
        wp = find_waypoint(wps, name)
        if wp is None:
            return NavigationFailed('点位“%s”不在白名单中。可用点位有 %s。'
                                    % (name, '、'.join(w.name for w in wps) or '无'))
        status = self._status_provider()
        if status is not None and status.active:
            return NavigationFailed('当前有巡航任务进行中，请等待完成。')
        result = self._start_point(wp, wait=True, pure_nav=True)
        if isinstance(result, str):
            return NavigationFailed(result)
        if not result.success:
            detail = result.message or '导航未成功结束'
            return NavigationFailed(f'前往“{wp.name}”失败。{detail}')
        return f'已到达“{wp.name}”并确认停稳。'

    def _tool_grasp(self):
        return self._tool_grasp_target()

    def _tool_retreat(self, distance=0.5):
        """执行用户明确指定的底盘后退。"""
        try:
            target = float(distance)
        except (TypeError, ValueError):
            return '后退距离必须是有效的正数，单位米。'
        if not math.isfinite(target) or target <= 0:
            return '后退距离必须是有效的正数，单位米。'
        error = self._preflight(require_stowed=True)
        if error:
            return error
        ok, info = self._retreat(min(2.0, target))
        if ok:
            return '已后退 %.2f m' % info
        return '后退失败: %s' % info

    def _tool_place(self):
        return self._call_arm(self._place_cli, '/yolo_grasp/place', '放置')

    def _tool_arm_home(self):
        return self._tool_stow_arm()

    def _tool_arm_open(self):
        return self._call_arm(self._arm_open_cli, '/yolo_grasp/open', '张手')

    def _tool_arm_ready(self):
        return self._call_arm(self._arm_ready_cli, '/yolo_grasp/ready', '预备')

    def _tool_polish(self):
        """命令3完整流程，支持语音新指令触发安全取消。"""
        self._arm_stowed = None
        self._arm_confirmed_at = None
        res = self._call_interruptible(
            self._polish_cli, Trigger.Request(), '/elite_polish/run',
            timeout=self._polish_timeout,
            cancel_client=self._polish_cancel_cli)
        if res is None:
            return ('打磨失败: /elite_polish/run 无应答或超时；'
                    '底层已请求安全取消，请检查是否回到 Home2')
        return ('打磨成功: %s' % res.message if res.success
                else '打磨失败: %s' % res.message)

    def _publish_vel(self, vx):
        with self._velocity_lock:
            twist = Twist()
            twist.linear.x = 0.0 if self._stop_requested.is_set() else vx
            self._stop_pub.publish(twist)

    def _wait_base_odom(self):
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self._check_interrupt()
            odom = self._get_base_odom()
            if odom is not None:
                return odom
            time.sleep(0.05)
        return None

    def _retreat(self, distance):
        """按轮速里程计测量直线后退距离。"""
        odom = self._wait_base_odom()
        if odom is None:
            return False, f'缺少新鲜有效的里程计（{self._base_odom_topic}）'
        start = odom.pose.pose
        sx, sy = start.position.x, start.position.y
        q = start.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        max_time = distance / self._retreat_speed + 5.0
        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < max_time:
                self._check_interrupt()
                odom = self._get_base_odom()
                if odom is None:
                    self._stop_base()
                    return False, f'里程计无效或超时（{self._base_odom_topic}）'
                pos = odom.pose.pose.position
                # 后退方向投影取负
                traveled = max(0.0, -((pos.x - sx) * cos_yaw
                                      + (pos.y - sy) * sin_yaw))
                if traveled >= distance:
                    self._stop_base()
                    return True, traveled
                self._publish_vel(-self._retreat_speed)
                time.sleep(0.05)
            self._stop_base()
            return False, '超时'
        except WaitInterrupted:
            self._stop_base()
            raise

    def _stop_base(self):
        for _ in range(3):
            self._publish_vel(0.0)
            time.sleep(0.02)

    def _call_arm(self, client, srv_name, action):
        """机械臂 Trigger 调用, 阻塞等真实结果 (elite 侧最长约 120s)."""
        self._arm_stowed = None
        self._arm_confirmed_at = None
        res = self._call(client, Trigger.Request(), srv_name,
                         timeout=self._arm_timeout, interruptible=True)
        if res is None:
            return ('%s失败: %s 无应答(机械臂侧 yolo_grasp.py 在运行吗?)'
                    % (action, srv_name))
        if res.success and srv_name in ('/yolo_grasp/stow', '/elite_polish/home'):
            self._arm_stowed = True
            self._arm_confirmed_at = time.monotonic()
        return ('%s成功: %s' % (action, res.message) if res.success
                else '%s失败: %s' % (action, res.message))

    def _check_interrupt(self):
        if self._interrupt_check() or self._stop_requested.is_set():
            raise WaitInterrupted()

    # ---------- 内部工具 ----------

    def _load(self):
        try:
            configured = load_waypoints(self._waypoints_file)
        except (OSError, ValueError):
            configured = []
        if configured:
            return configured
        from .waypoints import Waypoint
        mapping = self._active_map()
        request = ListPoints.Request(map_id=mapping.map_id)
        response = self._call(self._points_cli, request, '/patrol/list_points')
        if response is None or not response.success:
            return []
        result = []
        for point in response.points:
            waypoint = Waypoint(
                name=point.name,
                pose={'x': point.x, 'y': point.y, 'yaw': point.yaw},
                ptz_preset=point.ptz_preset,
                capture=point.inspection_enabled, action=point.action)
            waypoint.point_id = point.point_id
            waypoint.revision = point.revision
            waypoint.recognition_prompt = point.recognition_prompt
            result.append(waypoint)
        return result

    def _call(self, client, req, srv_name, timeout=None, interruptible=False):
        """同步调用服务(在工作线程里, 主线程 rclpy.spin 不受影响).
        Humble 的 Client.call 不支持 timeout_sec, 用 call_async + Event 实现."""
        if not client.wait_for_service(timeout_sec=2.0):
            self._logger.warn('服务 %s 不在线' % srv_name)
            return None
        done = threading.Event()
        future = client.call_async(req)
        future.add_done_callback(lambda _f: done.set())
        deadline = time.monotonic() + (timeout or self._timeout)
        try:
            while not done.wait(0.05):
                if self._interrupt_check() or (interruptible and self._stop_requested.is_set()):
                    raise WaitInterrupted()
                if time.monotonic() >= deadline:
                    client.remove_pending_request(future)
                    self._logger.warn('服务 %s 调用超时' % srv_name)
                    return None
        except WaitInterrupted:
            client.remove_pending_request(future)
            raise
        try:
            return future.result()
        except Exception as exc:  # noqa: BLE001
            self._logger.warn('服务 %s 调用异常: %s' % (srv_name, exc))
            return None

    def _call_interruptible(self, client, req, srv_name, timeout,
                            cancel_client=None):
        """等待长任务时响应用户中断，并先向底层发送安全取消。"""
        if not client.wait_for_service(timeout_sec=2.0):
            self._logger.warn('服务 %s 不在线' % srv_name)
            return None
        future = client.call_async(req)
        deadline = time.monotonic() + timeout
        while not future.done():
            if self._interrupt_check() or self._stop_requested.is_set():
                if (cancel_client is not None
                        and cancel_client.wait_for_service(timeout_sec=1.0)):
                    cancel_client.call_async(Trigger.Request())
                    self._logger.warn('%s 等待被中断，已请求安全取消' % srv_name)
                raise WaitInterrupted()
            if time.monotonic() >= deadline:
                if (cancel_client is not None
                        and cancel_client.wait_for_service(timeout_sec=1.0)):
                    cancel_client.call_async(Trigger.Request())
                client.remove_pending_request(future)
                self._logger.warn('服务 %s 调用超时，已请求安全取消' % srv_name)
                return None
            time.sleep(0.2)
        try:
            return future.result()
        except Exception as exc:  # noqa: BLE001
            self._logger.warn('服务 %s 调用异常: %s' % (srv_name, exc))
            return None

    def _audit(self, tool, args, result):
        line = json.dumps({
            'ts': time.strftime('%Y-%m-%d %H:%M:%S'),
            'tool': tool, 'args': args, 'result': result[:500],
        }, ensure_ascii=False)
        with self._audit_lock:
            try:
                with open(self._audit_file, 'a', encoding='utf-8') as f:
                    f.write(line + '\n')
            except OSError as exc:
                self._logger.warn('审计日志写入失败: %s' % exc)


from dataclasses import dataclass
from enum import Enum

import numpy as np


class GraspPhase(Enum):
    IDLE = 'idle'
    OBSERVING = 'observing'
    LOCALIZING = 'localizing'
    REFINING = 'refining'
    APPROACHING = 'approaching'
    CONTACTING = 'contacting'
    CLOSING = 'closing'
    RETRACTING = 'retracting'
    HOLDING = 'holding'
    PLACING = 'placing'
    COMPLETED = 'completed'
    FAILED = 'failed'


class GraspRunState:
    def __init__(self):
        self.phase = GraspPhase.IDLE
        self.message = ''

    def start(self):
        self.phase = GraspPhase.OBSERVING
        self.message = ''

    def advance(self, phase):
        self.phase = phase

    def finish(self, success, message):
        self.phase = GraspPhase.COMPLETED if success else GraspPhase.FAILED
        self.message = message


@dataclass(frozen=True)
class WorkflowPolicy:
    name: str
    observation_poses: tuple
    alternate_observation_poses: tuple
    home_joints: tuple
    home2_joints: tuple
    joint_space_motion: bool
    force_dive_total: float
    lift_before_close: float
    top_down_reshoot: bool = False
    pressure_confirmation: bool = False
    force_relief: bool = True
    observation_label: str = '地面拍照观察位姿'
    require_grasp_confirmation: bool = True
    side_approach: bool = False
    upward_contact_threshold: float | None = None


# 三种夹爪的默认导航收臂姿态，按 CS66 的 J1 至 J6 顺序记录，单位弧度。
HOME_JOINTS = (
    -0.0081902460, -0.6691615794, -2.6623237289,
    -1.2190033996, 1.6264960321, 1.5039122394,
)
HOME2_JOINTS = (
    0.03748942, -0.87674848, -2.49130630, -0.28187875, 1.62649603, 1.50390551,
)
SOFT_TOUCH_HOME2_JOINTS = (
    0.0374849123, -0.8767484803, -2.4913063030,
    -0.6515491865, 1.6264960321, 1.5039055058,
)

WORKFLOWS = {
    'linkerhand': WorkflowPolicy(
        name='linkerhand', observation_poses=(HOME2_JOINTS,),
        alternate_observation_poses=(),
        home_joints=HOME_JOINTS, home2_joints=HOME2_JOINTS,
        joint_space_motion=False, force_dive_total=0.15,
        lift_before_close=0.003, force_relief=False,
        observation_label='Home2 观察位姿', require_grasp_confirmation=False),
    'two_finger': WorkflowPolicy(
        name='two_finger', observation_poses=(HOME2_JOINTS,),
        alternate_observation_poses=(), home_joints=HOME_JOINTS,
        home2_joints=HOME2_JOINTS, joint_space_motion=True,
        force_dive_total=0.15, lift_before_close=0.006,
        observation_label='Home2 观察位姿', side_approach=True),
    'soft_touch': WorkflowPolicy(
        name='soft_touch', observation_poses=(SOFT_TOUCH_HOME2_JOINTS,),
        alternate_observation_poses=(), home_joints=HOME_JOINTS,
        home2_joints=SOFT_TOUCH_HOME2_JOINTS, joint_space_motion=True,
        force_dive_total=0.40, lift_before_close=0.006,
        top_down_reshoot=True, pressure_confirmation=True,
        upward_contact_threshold=5.0,
        observation_label='柔触 Home2 观察位姿'),
}


def workflow_for(name):
    try:
        return WORKFLOWS[name]
    except KeyError as error:
        raise ValueError(f'未知抓取流程：{name}') from error


def world_offset(offset, world_x, world_y, world_up):
    return (offset[0] * np.asarray(world_x) + offset[1] * np.asarray(world_y)
            + offset[2] * np.asarray(world_up))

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
    hold_at_place: bool = False

    @property
    def observation_label(self):
        return '抓取预备位姿' if self.alternate_observation_poses else '地面拍照观察位姿'


HOME_JOINTS = (0.0, -1.57, 0.0, -1.57, 0.0, 0.0)
HOME2_JOINTS = (-0.0384, 0.3438, -2.7018, -1.5062, 1.6424, 1.4696)
SOFT_HOME_JOINTS = (-0.038, 0.344, -2.702, -1.083, 1.642, 1.470)
READY_JOINTS = (-0.0384, 0.4503, -2.702, -0.525, 1.6424, 1.634)
LINKERHAND_OBSERVE_POSES = (
    (-0.038397, 0.308923, -1.619919, -1.680604, 1.712094, 1.504874),
)
TWO_FINGER_OBSERVE_POSES = (
    (-0.041888, -1.021018, -1.664225, -1.188569, 1.586504, 0.022689),
)
SOFT_TOUCH_OBSERVE_POSES = (
    (-0.039706240, -0.408145246, -1.967893638, -1.284195810, 1.633383834, 1.624430295),
)

WORKFLOWS = {
    'linkerhand': WorkflowPolicy(
        name='linkerhand', observation_poses=(READY_JOINTS,),
        alternate_observation_poses=LINKERHAND_OBSERVE_POSES,
        home_joints=HOME_JOINTS, home2_joints=HOME2_JOINTS,
        joint_space_motion=False, force_dive_total=0.15,
        lift_before_close=0.003, force_relief=False),
    'two_finger': WorkflowPolicy(
        name='two_finger', observation_poses=TWO_FINGER_OBSERVE_POSES,
        alternate_observation_poses=(), home_joints=HOME_JOINTS,
        home2_joints=HOME2_JOINTS, joint_space_motion=True,
        force_dive_total=0.15, lift_before_close=0.006,
        hold_at_place=True),
    'soft_touch': WorkflowPolicy(
        name='soft_touch', observation_poses=SOFT_TOUCH_OBSERVE_POSES,
        alternate_observation_poses=(), home_joints=SOFT_HOME_JOINTS,
        home2_joints=SOFT_HOME_JOINTS, joint_space_motion=True,
        force_dive_total=0.20, lift_before_close=0.006,
        top_down_reshoot=True, pressure_confirmation=True),
}


def workflow_for(name):
    try:
        return WORKFLOWS[name]
    except KeyError as error:
        raise ValueError(f'未知抓取流程：{name}') from error


def world_offset(offset, world_x, world_y, world_up):
    return (offset[0] * np.asarray(world_x) + offset[1] * np.asarray(world_y)
            + offset[2] * np.asarray(world_up))

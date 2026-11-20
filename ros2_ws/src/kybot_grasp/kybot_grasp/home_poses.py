"""Per-gripper Home and Home2 overrides recorded from CS66 joint feedback."""

import fcntl
import json
import os
from dataclasses import replace
from pathlib import Path
from tempfile import NamedTemporaryFile

from kybot_grasp.grasp_workflow import workflow_for
from kybot_grasp.motion_confirmation import JOINT_NAMES, finite_vector


def _joint_angles(values, pose):
    if isinstance(values, (tuple, list)):
        joints = finite_vector(values, len(JOINT_NAMES))
        if joints is not None:
            return joints
    raise ValueError(f'{pose} 必须包含六个有效关节角')


def _with_saved_poses(workflow, poses):
    home = _joint_angles(poses.get('home', workflow.home_joints), 'Home')
    home2 = _joint_angles(poses.get('home2', workflow.home2_joints), 'Home2')
    return replace(workflow, home_joints=home, home2_joints=home2,
                   observation_poses=(home2, *workflow.observation_poses[1:]))


class HomePoseStore:
    def __init__(self, path):
        self.path = Path(path)

    def _read(self):
        try:
            data = json.loads(self.path.read_text(encoding='utf-8'))
        except FileNotFoundError:
            return {}
        if not isinstance(data, dict):
            raise ValueError('夹爪位姿配置必须是 JSON 对象')
        return data

    @staticmethod
    def _poses_for(data, tool):
        poses = data.get(tool, {})
        if not isinstance(poses, dict):
            raise ValueError(f'{tool} 的位姿配置必须是 JSON 对象')
        return poses

    def load(self, tool):
        return _with_saved_poses(workflow_for(tool), self._poses_for(self._read(), tool))

    def save(self, tool, pose, joints):
        workflow = workflow_for(tool)
        if pose not in ('home', 'home2'):
            raise ValueError(f'未知位姿 {pose}')
        joints = _joint_angles(joints, pose)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.path.with_name(self.path.name + '.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            data = self._read()
            poses = self._poses_for(data, tool)
            poses[pose] = joints
            data[tool] = poses
            updated = _with_saved_poses(workflow, poses)
            self._write(data)
        return updated

    def _write(self, data):
        temporary = None
        try:
            with NamedTemporaryFile(mode='w', dir=self.path.parent, prefix=self.path.name + '.',
                                    encoding='utf-8', delete=False) as stream:
                temporary = Path(stream.name)
                json.dump(data, stream, indent=2, allow_nan=False)
                stream.write('\n')
                stream.flush()
                os.fsync(stream.fileno())
            temporary.replace(self.path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)

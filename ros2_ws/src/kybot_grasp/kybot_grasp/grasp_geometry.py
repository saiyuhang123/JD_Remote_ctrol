import math

import numpy as np
from scipy.spatial.transform import Rotation as Rot


def nearest_vertical_down_rotation(current_rotation, world_up):
    current_rotation = np.asarray(current_rotation, dtype=float)
    down = -np.asarray(world_up, dtype=float)
    down /= np.linalg.norm(down)
    z = down
    x = current_rotation[:, 0] - float(current_rotation[:, 0] @ z) * z
    x_norm = np.linalg.norm(x)
    if x_norm < 1e-6:
        y = current_rotation[:, 1] - float(current_rotation[:, 1] @ z) * z
        y /= np.linalg.norm(y)
        x = np.cross(y, z)
    else:
        x /= x_norm
    y = np.cross(z, x)
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    return np.column_stack([x, y, z])


def bottle_aligned_rotation(target_quaternion, current_rotation, world_up,
                            world_x, world_y, pinch_axis='y'):
    if target_quaternion is None:
        return None
    norm = math.sqrt(sum(value * value for value in target_quaternion))
    if norm < 1e-6:
        return None
    quaternion = [value / norm for value in target_quaternion]
    if abs(quaternion[3]) > 1.0 - 1e-3:
        return None
    bottle_x = Rot.from_quat(quaternion).as_matrix()[:, 0]
    z = -np.asarray(world_up, dtype=float)
    z /= np.linalg.norm(z)
    pinch = np.cross(z, bottle_x)
    pinch_norm = np.linalg.norm(pinch)
    if pinch_norm < 1e-6:
        return None
    pinch /= pinch_norm
    if current_rotation is not None:
        reference = current_rotation[:, 1 if pinch_axis == 'y' else 0]
        if float(pinch @ reference) < 0:
            pinch = -pinch
    if pinch_axis == 'y':
        y = pinch
        x = np.cross(y, z)
    else:
        x = pinch
        y = np.cross(z, x)
    return np.column_stack([x, y, z])


def select_grasp_rotation(workflow_name, default_rotation, current_rotation,
                          target_quaternion, world_up, world_x, world_y):
    if workflow_name == 'two_finger':
        rotation = bottle_aligned_rotation(
            target_quaternion, current_rotation, world_up, world_x, world_y)
        if rotation is not None:
            return rotation
        if current_rotation is not None:
            down = -np.asarray(world_up) / np.linalg.norm(world_up)
            angle = math.degrees(math.acos(np.clip(
                current_rotation[:, 2] @ down, -1.0, 1.0)))
            if angle < 20.0:
                return np.asarray(current_rotation).copy()
        return default_rotation
    if workflow_name == 'soft_touch':
        if current_rotation is None:
            raise ValueError('无法读取当前关节角，不能安全生成柔触向下姿态')
        return nearest_vertical_down_rotation(current_rotation, world_up)
    return default_rotation

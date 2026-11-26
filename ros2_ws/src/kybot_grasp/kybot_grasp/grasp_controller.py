#!/usr/bin/env python3
"""三种夹爪共用的抓取业务控制器。

工作流策略和几何计算位于 grasp_workflow.py、grasp_geometry.py；
ROS 话题、服务和参数转换位于 grasp_ros_interface.py。
"""

import argparse
import math
import os
import sys
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation as Rot

import rclpy
from rclpy.executors import MultiThreadedExecutor
from kybot_grasp.grasp_workflow import GraspPhase, world_offset
from kybot_grasp.home_poses import HomePoseStore
from kybot_grasp.motion_confirmation import MotionCheck, MotionFeedback

from elite_robot_example.robot_cartesian_control import (
    RobotCartesianControl,
    cs66_inverse_kinematics,
    cs66_inverse_kinematics_5dof,
    cs66_forward_kinematics,
)
from ament_index_python.packages import get_package_share_directory

from kybot_grasp.grippers import create_gripper

# ---------------- 通用配置 ----------------
SCRIPT_TOPIC = "/script_sender/script_command"
TARGET_TOPIC = "/target_object_pose"
PERCEPTION_ENABLE_SERVICE = "/vision_perception/set_enabled"
YOLO_PERCEPTION_ENABLE_SERVICE = "/yolo_perception/set_enabled"

# 大模型识别兜底：Qwen API 单次可能要几十秒，必须等它返回结果后再判定超时/回位。
# YOLO 保持原来的短等待，不需要走这个逻辑。
LLM_RESULT_TIMEOUT = 90.0
LLM_OBSERVE_TIMEOUT = 90.0

# KYBOT 机械臂底座正装：基座 Z 轴即世界竖直向上。
V_UP_IN_BASE = np.array([0.0, 0.0, 1.0])


def _build_world_axes(v_up):
    up = np.asarray(v_up, dtype=float)
    up /= np.linalg.norm(up)
    y = np.array([0.0, 1.0, 0.0])
    y = y - (y @ up) * up
    y /= np.linalg.norm(y)
    return np.cross(y, up), y, up


WORLD_X_IN_BASE, WORLD_Y_IN_BASE, _ = _build_world_axes(V_UP_IN_BASE)


# 预抓取点偏移（世界系，米）：目标点 + 偏移 = 预抓取点
PRE_GRASP_OFFSET_WORLD = np.array([0.0, 0.0, 0.10])

# 抓取点整体下探偏移（世界系，米）：在目标点基础上再往下 0.5cm，
# 桌面模式与悬挂模式都生效（沿世界"下"方向 -V_UP_IN_BASE 平移）
GRASP_DOWN_OFFSET = 0.000

# 目标新鲜度门限（调度集成：防止抓旧目标或移动中的目标）
TARGET_MAX_AGE = 5.0        # 目标点最大龄期（秒），超龄视为无目标

MOVEJ_A, MOVEJ_V = 1.0, 0.2
MOVEL_A, MOVEL_V = 0.3, 0.05

# 力控下探（guarded move）：最后几厘米慢速分段下降，触力即停，
# 不再依赖精确的目标高度，防止压坏物体触发力报警
FT_TOPIC = '/force_torque_sensor_broadcaster/wrench'
FORCE_THRESHOLD = 5.0       # 硬保护阈值（N，力变化模长），任何方向大力即停
FORCE_PROJ_THRESHOLD = 5.0   # 软接触阈值（N，下压方向投影）
FORCE_PROJ_HITS = 3          # 投影连续超阈值次数，滤毛刺
FORCE_APPROACH_H = 0.03      # 快速接近段终点 = 抓取点上方 3cm
FORCE_DIVE_OVERSHOOT = 0.12   # 下探过冲：力反馈是必须条件，给足竖直搜索深度
                                  # 下探总行程 = FORCE_APPROACH_H + 本值 = 0.15m (15cm)
SOFT_TOUCH_FORCE_DIVE_TOTAL = 0.20  # 柔触专用下探总行程 20cm
FORCE_DIVE_STEP = 0.008      # 分段下探步长 8mm（stopl 失效时过冲也不超一步）
FORCE_DIVE_V = 0.03          # 下探速度 m/s（越慢触力后过冲越小）
FORCE_APPROACH_THRESHOLD = 20.0   # 快速接近段力保护阈值（N）：movej 加减速惯性
                                  # 实测可达 12~13N，10N 会误报；真碰撞通常几十牛
FORCE_APPROACH_HITS = 3           # 连续几帧超阈值才算触发（滤掉瞬时惯性尖峰）
FORCE_APPROACH_RETRIES = 2        # 快速接近触力后最多收回重拍重试次数
LIFT_BEFORE_CLOSE = 0.0060    # 触力后先上抬再闭合（米），避免收拢挤压物体触发力报警
# 闭合卸力：闭合过程中挤压力超阈值就自动上抬一点（防收拢时力控报警）
FORCE_RELIEF_THRESHOLD = 2.0  # 闭合挤压力阈值（N，力变化模长）
FORCE_RELIEF_STEP = 0.004     # 每次卸力上抬 4mm
FORCE_RELIEF_MAX = 0.02       # 卸力累计上抬上限 2cm

# 补拍精定位：首次估计后移动相机到更陡的视角再拍一次，用第二次结果抓取。
# 相机在臂展允许内尽量抬高（俯角大则检测点高度误差小），光轴对准首次估计点。
# 通用补拍仍关闭，不改变二指和灵巧手的现有流程。
RESHOOT_ENABLED = False
# 柔触专用：第一次只粗定位，相机到目标世界正上方后严格 90° 俯视补拍。
# 俯视位不可达/没有新检测时，安全沿用第一次坐标。
SOFT_TOUCH_TOPDOWN_RESHOOT_ENABLED = True
SOFT_TOUCH_RESHOOT_ELEVATIONS = [90]
RESHOOT_DIST = 0.40           # 相机到目标的拍照距离（米）
RESHOOT_ELEVATIONS = [90, 70, 55]  # 俯角候选（度），逐个尝试直到 IK 可达
RESHOOT_SETTLE = 0.8          # 到位后停稳时间（秒）
RESHOOT_TARGET_TIMEOUT = 8.0  # 补拍等待新检测（低帧率相机留足余量）
# 手眼标定文件（与感知节点同一份），用于把相机位姿换算成法兰位姿
GRASP_SHARE = get_package_share_directory('kybot_grasp')
HAND_EYE_JSON = os.path.join(GRASP_SHARE, 'config', 'hand_eye_result.json')

# 通用抓取模式。桌面模式力控下探，悬挂模式沿基座 +X 侧抓。
GRASP_MODE = 'table'
SIDE_GRASP_PRE_DIST = 0.12  # 预抓取点在抓取点的 X- 一侧，单位米
SIDE_GRASP_STEPS = 4       # 关节空间侧抓在水平线上分段插入目标位姿
HANG_PALM_SIDE = 0.035      # 掌心在目标点右侧偏移（米，世界 Y-，手心朝左
                           # 从右侧包住果实；贴太紧调大、包不住调小）
HANG_PALM_BELOW = 0.0      # 掌心在目标点下方偏移（米，侧抓时一般取 0）
HANG_RESHOOT_DIST = 0.30   # 悬挂模式补拍距离（米，沿光轴近拍，当前未启用）

# 二指夹爪手指开合方向在法兰系下的轴（'x' 或 'y'）。
# 抓躺倒瓶子时，该轴会被转到"垂直于瓶子长轴"的水平方向，
# 让两指从瓶身两侧合拢。若实测发现夹爪顺着瓶子长轴合拢（夹不住/打滑），
# 把这里改成另一个轴即可。
TWO_FINGER_PINCH_AXIS = 'y'
OBSERVE_WAIT = 5.0         # 观察位姿等待检测的时间（秒）

SHOULDER_Z = 0.1625
ARM_REACH = 0.92

# 放置位姿保存在本车可写数据目录，安装目录只保留初始模板。
GRASP_DATA_DIR = os.path.join(os.environ.get('ROBOT_PROJECT_ROOT', os.path.expanduser('~/Remote_ctrol')),
                              'data', 'kybot_grasp')
os.makedirs(GRASP_DATA_DIR, exist_ok=True)
PLACE_POSE_FILE = os.path.join(GRASP_DATA_DIR, 'place_pose.json')
HOME_POSES_FILE = os.path.join(GRASP_DATA_DIR, 'home_poses.json')
if not os.path.exists(PLACE_POSE_FILE):
    import shutil
    shutil.copy2(os.path.join(GRASP_SHARE, 'config', 'place_pose.json'), PLACE_POSE_FILE)


def quat_to_rotvec(x, y, z, w):
    """四元数 -> 旋转向量（movel 指令的姿态格式）。"""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    angle = 2.0 * math.acos(max(-1.0, min(1.0, w)))
    s = math.sqrt(max(0.0, 1.0 - w * w))
    if s < 1e-9:
        return 0.0, 0.0, 0.0
    if angle > math.pi:
        angle -= 2.0 * math.pi
    return x / s * angle, y / s * angle, z / s * angle


class YoloGrasp:
    def __init__(self, gripper_name: str = "linkerhand", robot=None,
                 gripper=None, configure_ros=True):
        from kybot_grasp.grasp_ros_interface import GraspRosInterface
        from kybot_grasp.grasp_workflow import GraspRunState, workflow_for
        from kybot_grasp.target_state import TargetState

        self.robot = robot if robot is not None else RobotCartesianControl()
        self.gripper = gripper if gripper is not None else create_gripper(
            gripper_name, self.robot)
        self.home_poses = HomePoseStore(HOME_POSES_FILE)
        try:
            self.workflow = self.home_poses.load(self.gripper.name)
        except (OSError, ValueError) as error:
            print(f'读取 {HOME_POSES_FILE} 失败，使用默认位姿：{error}')
            self.workflow = workflow_for(self.gripper.name)
        self.command_lock = threading.Lock()
        self.run_state = GraspRunState()
        self.targets = TargetState()
        self._locked_target = None
        self._target_locked = False
        self.latest_qwen_done = None
        self.latest_qwen_done_time = 0.0
        self._llm_clear_time = 0.0
        self.latest_force = None
        self.latest_force_time = 0.0
        self.motion_feedback = MotionFeedback()
        self._motion_target = {}
        self.last_motion_status = 'idle'
        self.last_motion_error = ''
        self.ros = GraspRosInterface(self) if configure_ros else None

        # ---- 手眼标定（补拍位姿规划用：相机系→法兰系）----
        self.T_cam_to_tool = None
        if os.path.exists(HAND_EYE_JSON):
            try:
                import json as _json
                with open(HAND_EYE_JSON) as f:
                    calib = _json.load(f)
                self.T_cam_to_tool = np.eye(4)
                self.T_cam_to_tool[:3, :3] = np.array(calib['R_cam2tool'])
                self.T_cam_to_tool[:3, 3] = np.array(
                    calib['t_cam2tool']).flatten()
            except Exception as e:
                print(f"读取手眼标定 {HAND_EYE_JSON} 失败: {e}（补拍将禁用）")

        # ---- 放置位姿（关节角，按 j 示教）----
        self.place_joints = None
        if os.path.exists(PLACE_POSE_FILE):
            try:
                import json as _json
                with open(PLACE_POSE_FILE) as f:
                    self.place_joints = list(_json.load(f))
                print(f"已从 {PLACE_POSE_FILE} 加载放置位姿")
            except Exception as e:
                print(f"读取 {PLACE_POSE_FILE} 失败: {e}（按 j 重新示教）")

    # ---------------- 放置位姿示教 ----------------
    def teach_place_pose(self):
        """把机械臂（手动/GUI）摆到放置位姿后调用，记录当前关节角。"""
        self.spin(10)
        q = self.robot.get_joint_positions()
        if q is None:
            print("  无法获取关节角，示教失败")
            return
        self.place_joints = [float(v) for v in q]
        import json as _json
        with open(PLACE_POSE_FILE, 'w') as f:
            _json.dump(self.place_joints, f)
        print(f"  放置位姿已记录到 {PLACE_POSE_FILE}")
        print(f"  关节角 = {np.round(self.place_joints, 4)}")

    def save_home_pose(self, pose):
        check = MotionCheck(self.motion_feedback)
        deadline = time.monotonic() + 2.0
        last_status = 'feedback_stale'
        while time.monotonic() < deadline:
            status = check.poll()
            if status == 'stable_only':
                joints = check.last[0]
                break
            if status != 'waiting_feedback':
                last_status = status
            time.sleep(0.05)
        else:
            if last_status == 'feedback_stale':
                return False, '关节反馈缺失或过期，无法保存位姿'
            return False, '机械臂未停稳，无法保存位姿'

        try:
            self.workflow = self.home_poses.save(self.gripper.name, pose, joints)
        except (OSError, ValueError) as error:
            return False, f'保存位姿失败：{error}'
        label = '导航 Home' if pose == 'home' else '观察 Home2'
        angles = '，'.join(f'J{i} {math.degrees(angle):.2f}°' for i, angle in enumerate(joints, 1))
        return True, f'已保存{label}。{angles}'


    @property
    def latest_target(self):
        return self.targets.position

    @latest_target.setter
    def latest_target(self, value):
        if value is None:
            self.targets.clear()
        else:
            self.targets.position = value

    @property
    def latest_target_time(self):
        return self.targets.received_at

    @latest_target_time.setter
    def latest_target_time(self, value):
        self.targets.received_at = value

    @property
    def latest_target_quat(self):
        return self.targets.quaternion

    @latest_target_quat.setter
    def latest_target_quat(self, value):
        self.targets.quaternion = value

    def update_target(self, position, quaternion):
        self.targets.update(position, quaternion)

    def update_qwen_done(self, message):
        self.latest_qwen_done = message
        self.latest_qwen_done_time = time.time()

    def update_force(self, force):
        self.latest_force = np.asarray(force, dtype=float)
        self.latest_force_time = time.time()

    def set_target_class(self, class_name: str):
        self.ros.set_target_class(class_name)
        print(f"  已发送目标类别切换: '{class_name}'")

    def _force_baseline(self, duration=0.5):
        """静止时采力均值作零点（补偿残余零漂）。无数据返回 None。"""
        if self.latest_force is None or time.time() - self.latest_force_time > 1.0:
            return None
        samples = []
        start = time.time()
        while time.time() - start < duration:
            if self.latest_force is not None:
                samples.append(self.latest_force.copy())
            time.sleep(0.02)
        return np.mean(samples, axis=0) if samples else None

    def send_stopl(self, a=0.5):
        """急停当前直线运动。"""
        self._send(f"def prog():\n    stopl({a})\nend")

    def force_guided_descend(self, down_dir, max_dist, step=FORCE_DIVE_STEP,
                             v=FORCE_DIVE_V, threshold=FORCE_THRESHOLD,
                             contact_dir_flange=None,
                             proj_threshold=FORCE_PROJ_THRESHOLD,
                             joint_space=False):
        """慢速分段下探：每走一小步检查力变化，触力即停。
        停止判据（任一满足）：
          - 力变化模长 > threshold（硬保护，任意方向大力）
          - 力变化在接触方向上的投影 > proj_threshold 连续 FORCE_PROJ_HITS 次
            （软接触判据；contact_dir_flange 为接触力方向在法兰系
            下的单位向量，None 则关闭投影判据）
        joint_space=True（two_finger/soft_touch 地面抓取）：每步用 IK+movej，
        不经过控制器 movel 的笛卡尔插补。
        返回 True=触力停止，False=走满行程未触力，None=出错。"""
        base = self._force_baseline()
        if base is None:
            print(f"   !! 力传感器无数据（{FT_TOPIC}）")
            return None
        print(f"   [力控] 零点 {np.round(base, 2)}，模长阈值 {threshold}N，"
              f"投影阈值 {proj_threshold}N，"
              f"步长 {step*1000:.0f}mm，行程 {max_dist*1000:.0f}mm")
        traveled = 0.0
        max_df = 0.0
        proj_min, proj_max = 0.0, 0.0
        proj_hits = 0
        while traveled < max_dist - 1e-6:
            d = min(step, max_dist - traveled)
            tcp = self.robot.get_tcp_pose()
            if tcp is None:
                return None
            nxt = np.array(tcp[0]) + d * down_dir
            if not self.move_keep_orientation(
                    nxt, a=0.3, v=(0.05 if joint_space else v),
                    joint_space=joint_space):
                return None
            # 等本步走完，中途触力立即停
            start = time.time()
            motion_check = MotionCheck(self.motion_feedback, **self._motion_target)
            while time.time() - start < 10.0:
                if self.latest_force is not None:
                    dvec = self.latest_force - base
                    df = float(np.linalg.norm(dvec))
                    max_df = max(max_df, df)
                    if df > threshold:
                        print(f"   [力控] 硬触发 {df:.1f}N > {threshold}N，停止下探"
                              f"（已下探 {traveled*1000:.0f}mm）")
                        if joint_space:
                            self.send_stopj()
                        else:
                            self.send_stopl()
                        time.sleep(0.3)
                        return True
                    if contact_dir_flange is not None:
                        proj = float(dvec @ contact_dir_flange)
                        proj_min = min(proj_min, proj)
                        proj_max = max(proj_max, proj)
                        # abs：传感器力方向约定不明，接触/拉扯都触发
                        proj_hits = proj_hits + 1 \
                            if abs(proj) > proj_threshold else 0
                        if proj_hits >= FORCE_PROJ_HITS:
                            print(f"   [力控] 软接触触发（投影 {proj:.1f}N "
                                  f"连续 {proj_hits} 次），停止下探"
                                  f"（已下探 {traveled*1000:.0f}mm）")
                            if joint_space:
                                self.send_stopj()
                            else:
                                self.send_stopl()
                            time.sleep(0.3)
                            return True
                if motion_check.poll() == 'done':
                    break
                time.sleep(0.01)
            else:
                print("   !! 下探单步超时")
                return None
            traveled += d
        print(f"   [力控] 走满行程未触力，最大力变化 {max_df:.1f}N，"
              f"投影范围 [{proj_min:.1f}, {proj_max:.1f}]N")
        return False

    def close_with_force_relief(self, up_dir_base,
                                threshold=FORCE_RELIEF_THRESHOLD,
                                step=FORCE_RELIEF_STEP,
                                max_lift=FORCE_RELIEF_MAX,
                                joint_space=False):
        """闭合夹爪（攥紧段），闭合过程中监测挤压力（模长），超阈值就上抬
        一小段卸力。防止收拢时挤压物体导致力控报警。返回累计上抬量（米）；
        闭合或压力未确认、卸力运动失败时返回 None。"""
        base = self._force_baseline(0.3)
        if self.gripper.close() is not True:
            print("   !! 夹爪闭合未确认，保持当前位姿")
            return None
        lifted = 0.0
        if self.gripper.name == 'soft_touch':
            lower = (self.gripper.pressure_limit
                     - self.gripper.pressure_tolerance)
            upper = (self.gripper.pressure_limit
                     + self.gripper.pressure_tolerance)
            print(f"   [柔触] 实际正压已确认进入 "
                  f"{lower:.0f}~{upper:.0f} kPa...")
            # close() 已等待新的实际正压达标。
            # 实际正压达标后，才允许原有卸力逻辑产生上抬。
            t_end = time.time() + 0.5
        else:
            # 二指/灵巧手保持原有 close_delay 逻辑不变。
            t_end = time.time() + self.gripper.close_delay
        while time.time() < t_end:
            if self.gripper.name != 'linkerhand' \
                    and base is not None and self.latest_force is not None \
                    and lifted < max_lift:
                df = float(np.linalg.norm(self.latest_force - base))
                if df > threshold:
                    tcp = self.robot.get_tcp_pose()
                    if tcp is not None:
                        target = np.array(tcp[0]) + step * up_dir_base
                        print(f"   [卸力] 闭合挤压力 {df:.1f}N > {threshold}N，"
                              f"上抬 {step*1000:.0f}mm")
                        move_ok = self.move_keep_orientation(
                            target, a=0.3, v=0.02,
                            joint_space=joint_space)
                        if not move_ok or not self.wait_motion_done(
                                timeout=5.0, **self._motion_target):
                            return None
                        lifted += step
                        t_end = time.time() + 0.5  # 抬完留点时间让夹爪走完
            time.sleep(0.02)
        if lifted > 0:
            print(f"   [卸力] 累计上抬 {lifted*1000:.0f}mm")
        return lifted

    def spin(self, n=10, dt=0.05):
        # 后台 MultiThreadedExecutor 已在全程处理订阅/服务回调，
        # 这里不能再 rclpy.spin_once 同一节点（一个节点挂两个执行器会
        # 互踩 wait set，导致服务回调卡死），只需等待数据更新。
        self._check_arm_stop()
        time.sleep(n * dt)
        self._check_arm_stop()

    # ---------------- 运动原语 ----------------
    def send_movej(self, joints_rad, a=MOVEJ_A, v=MOVEJ_V):
        self._motion_target = {'target_joints': list(joints_rad)}
        j = ", ".join(f"{x:.6f}" for x in joints_rad)
        self._send(f"def prog():\n    movej([{j}], a={a:.3f}, v={v:.3f}, r=0)\nend")

    def send_movej_to_pose(self, pos, rot, a, v, label=""):
        """IK 解算并 movej 到目标法兰位姿（关节空间）。

        二指/柔触地面抓取使用：不用控制器的 movel 笛卡尔插补，而是每一小步
        都本地 IK 成关节角再 movej，从根本上避开 movel 在该低位姿上的
        笛卡尔 IK 翻转/扭动问题（旧版 visual_grasp_test.py 全程 movej
        是正常的）。
        """
        self._motion_target = {}
        q_guess = self.robot.get_joint_positions()
        if q_guess is None:
            print("   !! 无法读取当前关节角")
            return False
        joint_target = cs66_inverse_kinematics(
            np.asarray(pos, dtype=float), np.asarray(rot, dtype=float),
            q_guess)
        if joint_target is None:
            print(f"   !! IK 失败：{label} [目标 {np.round(pos, 4)}]")
            return False
        self.send_movej(joint_target, a=a, v=v)
        return True

    def send_stopj(self, a=0.5):
        """急停当前关节运动。"""
        self._send(f"def prog():\n    stopj({a})\nend")

    def send_movel_keep_orientation(self, pos, a=MOVEL_A, v=MOVEL_V):
        self._motion_target = {}
        self.spin(5)
        tcp = self.robot.get_tcp_pose()
        if tcp is None:
            return False
        q = tcp[1]
        rx, ry, rz = quat_to_rotvec(*q)
        print(f"  [movel ROTVEC] rx={rx:.6f} ry={ry:.6f} rz={rz:.6f}")
        p = ", ".join(f"{x:.6f}" for x in (*pos, rx, ry, rz))
        self._motion_target = {'target_tcp': (list(pos), list(q))}
        self._send(f"def prog():\n    movel([{p}], a={a:.3f}, v={v:.3f})\nend")
        return True

    def move_keep_orientation(self, pos, a=MOVEL_A, v=MOVEL_V,
                              joint_space=False, rot=None):
        """保持当前物理法兰姿态平移到位。

        joint_space=True（two_finger/soft_touch 地面抓取）时走 IK+movej 小步，
        rot 可显式传入目标旋转矩阵（默认为当前关节角的 FK）。
        其他夹爪保持原 movel 行为不变。
        """
        self._motion_target = {}
        if not joint_space:
            return self.send_movel_keep_orientation(pos, a=a, v=v)
        if rot is None:
            q = self.robot.get_joint_positions()
            if q is None:
                return False
            _, rot = cs66_forward_kinematics(q)
        return self.send_movej_to_pose(pos, rot, a=a, v=v,
                                       label="move_keep_orientation")

    def _send(self, script):
        self.ros.publish_script(script)
        print(f"  >> 已发送:\n{script}")

    def _check_arm_stop(self):
        if self.ros is not None:
            self.ros.check_arm_running()

    def wait_motion_done(self, timeout=30.0, settle_eps=0.0008,
                         target_joints=None, target_tcp=None,
                         joint_tolerance=0.01, position_tolerance=0.003,
                         orientation_tolerance=0.02, feedback_max_age=0.5,
                         velocity_tolerance=0.01):
        """True 仅表示新鲜反馈到达目标且各关节已停止。

        target_tcp=(position[3], quaternion_xyzw[4])；角度单位 rad，位置单位 m。
        无目标只做稳定性检查，返回 False，last_motion_status='stable_only'
        表示弱确认，不能作为到位成功。反馈须为等待开始后收到的不同源帧。
        """
        check = MotionCheck(
            self.motion_feedback, target_joints, target_tcp, settle_eps,
            joint_tolerance, position_tolerance, orientation_tolerance,
            feedback_max_age, velocity_tolerance)
        deadline = time.monotonic() + timeout
        self.last_motion_error = ''
        self.last_motion_status = 'feedback_stale'
        while time.monotonic() < deadline:
            self._check_arm_stop()
            status = check.poll()
            if status != 'waiting_feedback':
                self.last_motion_status = status
            if status == 'done':
                return True
            if status in ('stable_only', 'invalid_target'):
                break
            time.sleep(0.05)
        self.last_motion_error = {
            'stable_only': '未提供目标，仅确认稳定（弱确认）',
            'invalid_target': '目标位姿无效',
            'feedback_stale': '关节/TCP反馈缺失、过期或未更新',
            'target_error': '目标误差超限，可能未启动、被拒绝或中途停止',
            'moving': '关节速度未降至停止阈值',
            'settling': '目标处未持续停稳',
        }.get(self.last_motion_status, '运动完成确认超时')
        print('   !! ' + self.last_motion_error)
        return False

    def wait_motion_done_force_guarded(self, base, threshold,
                                       hits=FORCE_APPROACH_HITS,
                                       timeout=15.0, settle_eps=0.0008,
                                       target_joints=None, target_tcp=None):
        """用相同的目标/新鲜反馈/停止判据等运动到位，并同时监控力。

        返回：
          'done'      目标已确认到位且关节停止
          'triggered' 力变化超过 threshold，已发 stopj
          'timeout'   超时未稳定
          'stable_only' 无目标，仅稳定（弱确认）
          'invalid_target' 目标格式或数值无效
        必须等位置真正稳定，否则后续用 get_tcp_pose() 算下一点会拿到
        旧位姿，导致关节大幅摆回（跑偏）。
        """
        start = time.monotonic()
        check = MotionCheck(self.motion_feedback, target_joints, target_tcp, settle_eps)
        force_hits = 0
        while time.monotonic() - start < timeout:
            self.spin(5, 0.02)
            if self.latest_force is not None:
                dvec = self.latest_force - base
                df = float(np.linalg.norm(dvec))
                if df > threshold:
                    force_hits += 1
                    if force_hits >= hits:
                        print(f"   [力控] 运动中途触发 {df:.1f}N > "
                              f"{threshold:.0f}N（连续 {hits} 帧）")
                        self.send_stopj()
                        time.sleep(0.3)
                        return 'triggered'
                else:
                    force_hits = 0
            status = check.poll()
            if status == 'done':
                return 'done'
            if status in ('stable_only', 'invalid_target'):
                return status
            time.sleep(0.05)
        return 'timeout'

    # ---------------- 抓取流程 ----------------
    def _check_fresh_target(self):
        """取最后一帧感知结果：有新鲜目标（龄期 < TARGET_MAX_AGE）就返回
        最新一帧的 3D 目标点副本，否则返回 None。
        不做跨帧平均：多目标时感知每帧发布当帧"深度最近"的目标，帧间切换
        目标时平均会把不同苹果的位置混在一起导致抓取点跑偏。"""
        return self.targets.fresh_position(TARGET_MAX_AGE)

    # ---------------- 补拍精定位 ----------------
    def _plan_reshoot_pose(self, obj, elevations=None):
        """规划补拍关节角，按抓取模式生成候选相机位姿，逐个试 IK：
        table   - 相机在目标上方尽量陡（俯角候选自动降级），修正视角滑动；
        hanging - 相机在目标世界 X- 侧，光轴沿 X+ 平视近拍（挂果高，
                  俯视臂展不够，平视近拍同样能精化水平/高度）。
        返回关节角或 None。"""
        if self.T_cam_to_tool is None:
            return None
        tcp = self.robot.get_tcp_pose()
        if tcp is None:
            return None
        q_guess = self.robot.get_joint_positions()
        if q_guess is None:
            return None

        # 候选列表：(标签, 相机位姿 T_cam)。两种模式锚定轴不同：
        # 俯视时 z≈-V_UP 不能用 V_UP 投影（退化），平视时 z=WORLD_X
        # 不能用 WORLD_X 投影（退化），所以各造各的。
        candidates = []
        if GRASP_MODE == 'hanging':
            # 不旋转相机：保持当前相机姿态（本来就水平对着目标），
            # 只沿当前光轴平移到拍照距离，法兰几乎不用转
            R_fl = Rot.from_quat(tcp[1]).as_matrix()
            R_cam = R_fl @ self.T_cam_to_tool[:3, :3]
            z = R_cam[:, 2] / np.linalg.norm(R_cam[:, 2])   # 当前光轴
            T_cam = np.eye(4)
            T_cam[:3, :3] = R_cam
            T_cam[:3, 3] = obj - HANG_RESHOOT_DIST * z
            candidates.append(('原位姿态近拍', T_cam))
        else:
            elevations = (RESHOOT_ELEVATIONS if elevations is None
                          else elevations)
            # 水平方向取"目标指向当前相机一侧"：移动量小、臂展压力小
            h = np.array(tcp[0]) - obj
            h = h - (h @ V_UP_IN_BASE) * V_UP_IN_BASE
            if np.linalg.norm(h) < 1e-3:
                h = WORLD_X_IN_BASE.copy()
            h = h / np.linalg.norm(h)
            for el in elevations:
                elr = math.radians(el)
                cam_pos = obj + RESHOOT_DIST * (
                    math.sin(elr) * V_UP_IN_BASE + math.cos(elr) * h)
                z = obj - cam_pos
                z /= np.linalg.norm(z)      # 光轴对准目标
                x = WORLD_X_IN_BASE - (WORLD_X_IN_BASE @ z) * z
                if np.linalg.norm(x) < 1e-3:
                    continue
                x /= np.linalg.norm(x)
                y = np.cross(z, x)
                T_cam = np.eye(4)
                T_cam[:3, :3] = np.column_stack([x, y, z])
                T_cam[:3, 3] = cam_pos
                candidates.append((f'俯角{el}°', T_cam))

        T_tool_cam = np.linalg.inv(self.T_cam_to_tool)
        for label, T_cam in candidates:
            T_fl = T_cam @ T_tool_cam       # 相机位姿 → 法兰位姿
            joints = cs66_inverse_kinematics(T_fl[:3, 3], T_fl[:3, :3], q_guess)
            if joints is None:
                continue
            fk_pos, fk_rot = cs66_forward_kinematics(joints)
            pos_err = float(np.linalg.norm(fk_pos - T_fl[:3, 3]))
            rot_err = math.degrees(float(
                Rot.from_matrix(fk_rot.T @ T_fl[:3, :3]).magnitude()))
            if pos_err > 0.02 or rot_err > 5.0:
                continue
            if np.linalg.norm(T_fl[:3, 3]
                              - np.array([0, 0, SHOULDER_Z])) > ARM_REACH:
                continue
            print(f"   [补拍] {label} 可达，IK误差 "
                  f"{pos_err*1000:.1f}mm/{rot_err:.1f}°")
            return joints
        return None

    def _reshoot_refine(self, obj, elevations=None):
        """移动到补拍位姿重新检测目标。成功返回新目标点，失败返回 None
        （调用方退回用首次估计，流程不死）。移动过机械臂时置
        self._reshoot_moved，调用方负责抓前回预备位姿。"""
        self._reshoot_moved = False
        joints = self._plan_reshoot_pose(obj, elevations=elevations)
        if joints is None:
            print("   [补拍] 所有俯角候选不可达，沿用首次估计")
            return None
        # 移动过程暂停感知；到位后重新开启时，感知节点会记录
        # 当前深度帧时间戳，从而只接受补拍位停稳后新到的帧。
        # 否则低帧率相机的运动中帧可能在清空目标后才完成推理，
        # 被误当成第二次精定位。
        if not self._set_perception(False):
            print("   [补拍] 无法暂停感知，为避免使用运动中旧帧，沿用首次估计")
            return None
        print("   [补拍] 移动到补拍位姿...")
        self._reshoot_moved = True
        self.send_movej(joints)
        if not self.wait_motion_done(**self._motion_target):
            print("   [补拍] 移动超时，沿用首次估计")
            self._set_perception(True)
            return None
        time.sleep(RESHOOT_SETTLE)
        # 等补拍位姿下的新检测帧。先清空本地缓存，再重新开启
        # 感知，避免任何首拍/运动中结果混入。
        self.latest_target = None
        self.latest_target_quat = None
        self.latest_target_time = 0.0
        if not self._set_perception(True):
            print("   [补拍] 到位后无法重新开启感知，沿用首次估计")
            return None
        start = time.time()
        while (self.latest_target is None
               and time.time() - start < RESHOOT_TARGET_TIMEOUT):
            time.sleep(0.05)
        if self.latest_target is None:
            print("   [补拍] 补拍位姿下未检测到目标，沿用首次估计")
            return None
        new_obj = self._check_fresh_target()
        if new_obj is None:
            print("   [补拍] 补拍位姿未检测到目标，沿用首次估计")
            return None
        diff = float(np.linalg.norm(new_obj - obj))
        print(f"   [补拍] 精定位 [{np.round(new_obj, 4)}]，"
              f"与首次估计差 {diff*1000:.1f}mm")
        return new_obj

    def _set_perception(self, enabled: bool) -> bool:
        return self.ros.set_perception(enabled)

    def _wait_target(self, timeout):
        """清空旧目标，等待新检测结果。返回是否在超时内检测到。"""
        self.latest_target = None
        self.latest_target_quat = None
        self.latest_target_time = 0.0
        start = time.time()
        while self.latest_target is None and time.time() - start < timeout:
            self._check_arm_stop()
            time.sleep(0.05)
        return self.latest_target is not None

    def _wait_llm_result(self, timeout, reset=True):
        """大模型专用等待：等到目标发布或 /qwen/perception_done 返回。

        关键点：Qwen API 可能几十秒才返回，不能像 YOLO 一样 8 秒没目标就
        移动/回位。这里会一直等到模型“已经返回结果”（无论有没有目标），
        只有超过兜底超时才判定失败。
        """
        if reset:
            self.latest_target = None
            self.latest_target_quat = None
            self.latest_target_time = 0.0
            self.latest_qwen_done = None
            self.latest_qwen_done_time = 0.0
            self._llm_clear_time = time.time()
        start = time.time()
        while time.time() - start < timeout:
            self._check_arm_stop()
            if self.latest_target is not None:
                return True
            if self.latest_qwen_done_time >= self._llm_clear_time:
                print(f"   [大模型] 已返回结果（{self.latest_qwen_done}），"
                      "未检测到目标")
                return False
            time.sleep(0.05)
        print(f"   [大模型] {timeout:.0f}s 内未等到识别结果，判定超时")
        return False

    def _get_backend(self):
        return self.ros.get_backend()

    def _observe_pose(self):
        return list(self.workflow.observation_poses[0])

    def _search_observe_poses(self, backend='yolo'):
        """初始观察位姿检测不到目标时，依次尝试配置的备用观察位姿。"""
        if not self.workflow.alternate_observation_poses:
            print("   [观察] 当前流程仅使用初始观察位姿，无其他备用观察位姿")
            return
        poses = list(self.workflow.alternate_observation_poses)
        for i, pose in enumerate(poses):
            print(f"   [观察] 预备位姿无目标，转观察位姿 "
                  f"{i+1}/{len(poses)}...")
            self.send_movej(pose)
            if not self.wait_motion_done(**self._motion_target):
                print("   [观察] 移动超时，试下一个")
                continue
            time.sleep(0.5)  # 停稳
            if backend == 'qwen':
                found = self._wait_llm_result(LLM_OBSERVE_TIMEOUT)
            else:
                found = self._wait_target(OBSERVE_WAIT)
            if found:
                print(f"   [观察] 位姿 {i+1} 检测到目标")
                return
        print("   [观察] 所有观察位姿均未检测到目标")

    def grasp(self, release_after=True):
        self.run_state.start()
        try:
            ok, message = self._run_grasp(release_after)
        except Exception:
            self.run_state.finish(False, '抓取流程异常')
            raise
        if ok and not release_after:
            self.run_state.advance(GraspPhase.HOLDING)
            self.run_state.message = message
        else:
            self.run_state.finish(ok, message)
        return ok, message

    def _run_grasp(self, release_after=True):
        """在观察位识别目标，抓取后归位到 Home2。

        release_after=True 时归位后松开夹爪。grasp_hold 保持夹持，等待 /place。
        返回 (成功与否, 结果描述)。"""
        backend = self._get_backend()
        self._suppress_auto_home = False
        print(f"   当前识别后端: {backend}")

        # 0. 先到当前夹爪的观察位姿
        observe_pose = self._observe_pose()
        print(f"0. movej 到 {self.workflow.observation_label}...")
        self.send_movej(observe_pose)
        if not self.wait_motion_done(**self._motion_target):
            print("   !! 到观察位姿超时，放弃")
            return False, "到观察位姿超时"
        self.spin(10)  # 等机械臂完全停稳

        # 1. 清空旧目标，开启按需识别：只用开启后拍的新帧，
        #    避免混入导航/摆臂过程中的旧检测结果导致抓取点跑偏
        self.latest_target = None
        self.latest_target_quat = None
        self.latest_target_time = 0.0
        self.latest_qwen_done = None
        self.latest_qwen_done_time = 0.0
        self._llm_clear_time = time.time()
        try:
            if not self._set_perception(True):
                return False, "未收到感知开启确认，抓取已中止"
            # 2. 在当前观察位姿等待检测，在配置了备用位姿时继续搜索。
            #    哪个位姿检测到就在哪个位姿继续抓取。
            #    大模型模式必须等模型返回结果后再移动/超时/回位，
            #    YOLO 保持原来的短等待。
            if backend == 'qwen':
                found = self._wait_llm_result(LLM_RESULT_TIMEOUT, reset=False)
            else:
                found = self._wait_target(8.0)
            if not found:
                self._search_observe_poses(backend)
            if self.latest_target is None:
                ok, msg = False, "所有位姿均未检测到目标"
            else:
                ok, msg = self._grasp_impl()
        finally:
            # 启动确认超时后也发关闭，覆盖迟到执行的开启请求。
            self._set_perception(False)

        # 需要保持当前位姿时，直接返回动作结果。
        if self._suppress_auto_home:
            print("   !! 安全保持：机械臂留在当前位置")
            return ok, msg

        if self.home2() is not True:
            return False, "回 Home2 失败：" + self.last_motion_error

        # 抓取成功且已归位后，按调用方式决定是否松开机械手
        if ok and release_after:
            print("   [归位] 已归位，松开机械手...")
            open_result = self.gripper.open()
            if open_result is not True:
                print("   !! 归位后松开机械手失败，物体可能仍被夹持")
                return False, "归位后松开机械手失败"
        elif ok:
            self.run_state.advance(GraspPhase.HOLDING)
            print("   [归位] 已归位，保持闭合（等待 place 放下）")

        if ok and not self.workflow.require_grasp_confirmation:
            msg = "闭合、退回和归位已完成（夹持结果未知）"
        return ok, msg

    def _grasp_impl(self):
        """抓取流程本体（在预备位姿下调用）。返回 (成功与否, 结果描述)。"""
        gripper = self.gripper
        self.run_state.advance(GraspPhase.LOCALIZING)
        print(f"\n======= 开始抓取流程 [{gripper.name}] =======")

        # 0. 拍照位姿下锁存目标位置（眼在手上：后续运动不依赖感知持续跟踪）
        self._target_locked = False
        self._locked_target = None

        # 只使用最后一帧感知结果（不做跨帧平均）：
        # 多目标时感知每帧发布当帧"深度最近"的目标，若帧间切换目标，
        # 平均会把不同苹果的位置混在一起导致抓取点跑偏
        obj = self._check_fresh_target()
        if obj is None:
            print("没有目标（感知未检测到或目标超龄）")
            return False, "无目标"
        print(f"1. 目标点(基座系): [{obj[0]:.4f}, {obj[1]:.4f}, {obj[2]:.4f}]")

        # 1.5 补拍精定位（仅桌面模式）。柔触始终只尝试 90°
        # 世界正上方俯视补拍，修正倾斜观察时圆形物体表面点的水平偏差；
        # 通用补拍开关仍默认关闭，因此二指/灵巧手流程不变。
        reshoot_elevations = None
        self.run_state.advance(GraspPhase.REFINING)
        if (self.workflow.top_down_reshoot
                and SOFT_TOUCH_TOPDOWN_RESHOOT_ENABLED):
            reshoot_elevations = SOFT_TOUCH_RESHOOT_ELEVATIONS
        elif RESHOOT_ENABLED:
            reshoot_elevations = RESHOOT_ELEVATIONS
        if reshoot_elevations is not None and GRASP_MODE != 'hanging':
            new_obj = self._reshoot_refine(
                obj, elevations=reshoot_elevations)
            if new_obj is not None:
                obj = new_obj
                print(f"1'. 精定位目标点(基座系): [{obj[0]:.4f}, "
                      f"{obj[1]:.4f}, {obj[2]:.4f}]")
            if getattr(self, '_reshoot_moved', False):
                # 从拍照位姿直接 IK 预抓取点容易出翻转/奇异解，
                # 先回预备位姿再走正常抓取流程
                print("   [补拍] 回预备位姿...")
                if self.go_ready() is not True:
                    return False, "补拍后返回观察位姿失败：" + self.last_motion_error

        if self.workflow.side_approach:
            offset = world_offset(gripper.grasp_offset_world,
                                  WORLD_X_IN_BASE, WORLD_Y_IN_BASE, V_UP_IN_BASE)
            grasp_tip = obj + offset - GRASP_DOWN_OFFSET * V_UP_IN_BASE
            return self._grasp_side(grasp_tip, joint_space=self.workflow.joint_space_motion)

        if GRASP_MODE == 'hanging':
            grasp_tip = (obj - HANG_PALM_SIDE * WORLD_Y_IN_BASE
                         - (HANG_PALM_BELOW + GRASP_DOWN_OFFSET) * V_UP_IN_BASE)
            return self._grasp_side(grasp_tip)

        # 二指/柔触：快速接近段带 10N 力保护——从拍照结束下探开始监控，
        # 超过阈值说明位置不对，立即停止→收回预抓取点→重拍→重试（最多2次）。
        # 灵巧手保持原逻辑；慢速力控下探段不变。
        approach_retries = FORCE_APPROACH_RETRIES
        self.run_state.advance(GraspPhase.APPROACHING)
        while True:
            # 1. 抓取点 = 目标点 + 夹爪定义的偏移
            g_off = gripper.grasp_offset_world
            offset_base = (g_off[0] * WORLD_X_IN_BASE +
                           g_off[1] * WORLD_Y_IN_BASE +
                           g_off[2] * V_UP_IN_BASE)
            grasp_tip = obj + offset_base - GRASP_DOWN_OFFSET * V_UP_IN_BASE
            print(f"2. 抓取点(TCP): [{grasp_tip[0]:.4f}, {grasp_tip[1]:.4f}, "
                  f"{grasp_tip[2]:.4f}]（偏移 {g_off}）")

            # 2. 预抓取点
            pre_offset = (PRE_GRASP_OFFSET_WORLD[0] * WORLD_X_IN_BASE +
                          PRE_GRASP_OFFSET_WORLD[1] * WORLD_Y_IN_BASE +
                          PRE_GRASP_OFFSET_WORLD[2] * V_UP_IN_BASE)
            pre_tip = obj + pre_offset

            # 抓取姿态由夹爪定义：直装夹爪法兰 Z 朝下竖直抓；
            # 灵巧手法兰面朝世界 X+、手水平伸出、手心朝下
            grasp_rot = gripper.grasp_rotation(WORLD_X_IN_BASE, V_UP_IN_BASE)
            from kybot_grasp.grasp_geometry import select_grasp_rotation
            R_now = None
            if self.workflow.name != 'linkerhand':
                q_now = self.robot.get_joint_positions()
                if q_now is not None:
                    _, R_now = cs66_forward_kinematics(q_now)
            try:
                grasp_rot = select_grasp_rotation(
                    self.workflow.name, grasp_rot, R_now,
                    self.latest_target_quat, V_UP_IN_BASE,
                    WORLD_X_IN_BASE, WORLD_Y_IN_BASE)
            except ValueError as error:
                return False, str(error)
            tool_dir = grasp_rot[:, 2]   # 法兰 Z 轴 = 工具伸出方向
            L = gripper.tool_length
            print(f"   [诊断] 法兰Z轴: {np.round(tool_dir, 3)}  "
                  f"法兰Y轴: {np.round(grasp_rot[:, 1], 3)}  "
                  f"长度: {L:.3f}m")

            pre_flange = pre_tip - L * tool_dir
            print(f"3. 预抓取点(法兰): [{pre_flange[0]:.4f}, {pre_flange[1]:.4f}, "
                  f"{pre_flange[2]:.4f}]")

            dist = float(np.linalg.norm(
                pre_flange - np.array([0, 0, SHOULDER_Z])))
            if dist > ARM_REACH:
                print(f"   !! 距肩关节 {dist:.2f}m 超臂展，放弃")
                return False, f"目标不可达（距肩关节 {dist:.2f}m）"

            self.spin(10)
            q_guess = self.robot.get_joint_positions()
            if q_guess is None:
                print("   !! 无法获取当前关节角，放弃")
                return False, "无法获取当前关节角"

            # 根据夹爪类型选择 IK
            ik_func = (cs66_inverse_kinematics_5dof
                       if gripper.ik_mode == "5dof"
                       else cs66_inverse_kinematics)
            if gripper.ik_mode == "5dof":
                joint_target = ik_func(pre_flange, tool_dir, q_guess)
            else:
                joint_target = ik_func(pre_flange, grasp_rot, q_guess)

            if joint_target is None:
                print("   !! IK 解算失败，放弃")
                return False, "IK 解算失败"
            fk_pos, fk_rot = cs66_forward_kinematics(joint_target)
            pos_err = float(np.linalg.norm(fk_pos - pre_flange))
            if gripper.ik_mode == "6dof":
                rot_err = math.degrees(float(
                    Rot.from_matrix(fk_rot.T @ grasp_rot).magnitude()))
            else:
                rot_err = math.degrees(math.acos(float(
                    np.clip(fk_rot[:, 2] @ tool_dir, -1.0, 1.0))))
            print(f"   IK({gripper.ik_mode}): 位置误差 {pos_err*1000:.1f}mm,  "
                  f"方向误差 {rot_err:.2f}°")
            if pos_err > 0.02 or rot_err > 5.0:
                print("   !! IK 误差过大，放弃")
                return False, (f"IK 误差过大（位置 {pos_err*1000:.1f}mm，"
                               f"方向 {rot_err:.2f}°）")

            # 3. 张开，movej 到预抓取点
            print(f"4. 张开 [{gripper.name}]，movej 到预抓取点...")
            if gripper.open() is not True:
                print("   !! 夹爪张开失败，放弃")
                return False, "夹爪张开失败"
            time.sleep(0.5)
            self.send_movej(joint_target)
            if not self.wait_motion_done(**self._motion_target):
                print("   !! 运动超时，放弃")
                return False, "movej 运动超时"
            # 二指/柔触地面抓取：控制器 movel 在这个低位姿会出现笛卡尔 IK 翻转，
            # 下降/上抬/退回全部改走 IK+movej 关节空间小步（旧版全程 movej 正常）。
            joint_space = self.workflow.joint_space_motion

            self.spin(5)
            actual_tcp = self.robot.get_tcp_pose()
            if actual_tcp is not None:
                tcp_err = np.linalg.norm(np.array(actual_tcp[0]) - pre_flange)
                print(f"   [诊断] movej 后偏差: {tcp_err*1000:.1f}mm")

            # 4. 下降：先快速接近到抓取点上方，再慢速力控下探（触力即停）。
            #    two_finger/soft_touch 走 IK+movej；其余夹爪保持原 movel。
            reach_flange = grasp_tip - L * tool_dir
            approach_tip = grasp_tip + FORCE_APPROACH_H * V_UP_IN_BASE
            approach_flange = approach_tip - L * tool_dir
            print(f"   抓取TCP: [{grasp_tip[0]:.4f}, {grasp_tip[1]:.4f}, "
                  f"{grasp_tip[2]:.4f}]")
            move_kind = "movej" if joint_space else "movel"
            print(f"5. {move_kind} 快速接近（抓取点上方 "
                  f"{FORCE_APPROACH_H*100:.0f}cm）...")

            if joint_space:
                # 二指/柔触：快速接近带力监控（10N），期间触力即停
                base = self._force_baseline()
                if base is None:
                    return False, "力传感器无数据"
                ok = self.send_movej_to_pose(approach_flange, grasp_rot,
                                             a=0.5, v=0.12,
                                             label="快速接近")
                if not ok:
                    return False, "无法读取当前位姿"
                status = self.wait_motion_done_force_guarded(
                    base, FORCE_APPROACH_THRESHOLD, **self._motion_target)
                if status not in ('done', 'triggered'):
                    print("   !! 快速接近超时，放弃")
                    return False, "快速接近超时"
                if status == 'triggered':
                    if approach_retries <= 0:
                        print("   !! 快速接近反复触发力保护，放弃")
                        return False, "快速接近反复触力"
                    approach_retries -= 1
                    print(f"   [快速接近] 收回预抓取点并重拍"
                          f"（剩余重试 {approach_retries} 次）...")
                    self.move_keep_orientation(pre_flange, a=0.5, v=0.12,
                                               joint_space=True,
                                               rot=grasp_rot)
                    if not self.wait_motion_done(**self._motion_target):
                        return False, "快速接近收回超时"
                    # 重拍：清空旧目标，等感知节点发来新检测帧
                    self.latest_target = None
                    self.latest_target_quat = None
                    self.latest_target_time = 0.0
                    if not self._wait_target(3.0):
                        return False, "重拍未检测到目标"
                    obj = self._check_fresh_target()
                    if obj is None:
                        return False, "重拍未检测到目标"
                    print(f"   [重拍] 新目标: [{obj[0]:.4f}, {obj[1]:.4f}, "
                          f"{obj[2]:.4f}]")
                    continue
                # done：确认真正到位，避免旧位姿导致下探点算错
                tcp = self.robot.get_tcp_pose()
                if tcp is not None:
                    arrive_err = float(np.linalg.norm(
                        np.array(tcp[0]) - approach_flange))
                    if arrive_err > 0.03:
                        print(f"   !! 快速接近未到位"
                              f"（偏差 {arrive_err*1000:.0f}mm），放弃")
                        return False, "快速接近未到位"
            else:
                ok = self.send_movel_keep_orientation(approach_flange)
                if not ok:
                    print("   !! 无法读取当前位姿，放弃")
                    return False, "无法读取当前位姿"
                if not self.wait_motion_done(**self._motion_target):
                    print("   !! movel 接近超时，放弃")
                    return False, "movel 接近超时"
            break

        self.run_state.advance(GraspPhase.CONTACTING)
        print("6. 慢速力控下探（触力即停）...")
        # 接触力方向（世界上）转到法兰系，用于软接触投影判据
        contact_dir_flange = grasp_rot.T @ V_UP_IN_BASE
        contact_dir_flange /= np.linalg.norm(contact_dir_flange)

        # 慢速力控下探：只下探一次，触力即进入闭合流程
        dive_total = self.workflow.force_dive_total
        contact = self.force_guided_descend(
            -V_UP_IN_BASE, dive_total,
            contact_dir_flange=contact_dir_flange,
            joint_space=joint_space)
        if contact is None:
            return False, "力传感器异常或无法读取位姿"
        if not contact:
            # 力反馈是抓取的必要条件：探到底都没力说明目标不在，不闭合
            print("   !! 下探到底未触到力，退回预抓取点")
            if joint_space:
                self.move_keep_orientation(pre_flange, a=0.5, v=0.12,
                                           joint_space=True, rot=grasp_rot)
            else:
                self.send_movel_keep_orientation(pre_flange)
            self.wait_motion_done(**self._motion_target)
            return False, "未触到物体（抓空）"

        # 灵巧手闭手前上抬 3mm，其他末端保持原来的上抬量。
        lift_before_close = self.workflow.lift_before_close
        print(f"   [力控] 触力到位，上抬 {lift_before_close*1000:.0f}mm 再闭合...")
        tcp = self.robot.get_tcp_pose()
        if tcp is None:
            return False, "无法读取当前位姿"
        lift_flange = np.array(tcp[0]) + lift_before_close * V_UP_IN_BASE
        if joint_space:
            ok = self.move_keep_orientation(lift_flange, a=0.3, v=0.05,
                                            joint_space=True, rot=grasp_rot)
        else:
            ok = self.send_movel_keep_orientation(lift_flange)
        if not ok:
            return False, "无法读取当前位姿"
        if not self.wait_motion_done(**self._motion_target):
            print("   !! 上抬超时，放弃")
            return False, "触力后上抬超时"

        # 5. 闭合（一次性攥紧，带力控卸力兜底）
        self.run_state.advance(GraspPhase.CLOSING)
        print(f"7. 闭合 [{gripper.name}]...")
        close_lifted = self.close_with_force_relief(
            V_UP_IN_BASE, joint_space=joint_space)
        if close_lifted is None:
            self._suppress_auto_home = True
            return False, "夹爪闭合、压力或卸力运动未确认，已保持当前位姿"

        # 5'. 根据当前夹爪的夹持反馈确认抓取结果。
        if self.workflow.require_grasp_confirmation and gripper.is_grasping() is not True:
            print("   !! 夹持结果未确认，退回预抓取点")
            if joint_space:
                self.move_keep_orientation(pre_flange, a=0.5, v=0.12,
                                           joint_space=True, rot=grasp_rot)
            else:
                self.send_movel_keep_orientation(pre_flange)
            self.wait_motion_done(**self._motion_target)
            return False, "未确认夹住物体（空夹或反馈无效）"

        # 6. 退回
        self.run_state.advance(GraspPhase.RETRACTING)
        print(f"8. {'movej' if joint_space else 'movel'} 退回...")
        if joint_space:
            ok = self.move_keep_orientation(pre_flange, a=0.5, v=0.12,
                                            joint_space=True, rot=grasp_rot)
        else:
            ok = self.send_movel_keep_orientation(pre_flange)
        if not ok:
            print("   !! 无法读取当前位姿")
            return False, "退回失败（无法读取位姿，物体可能已夹住）"
        if not self.wait_motion_done(**self._motion_target):
            return False, "退回超时（物体可能已夹住，注意检查）"

        print(f"======= 抓取完成 [{gripper.name}] =======\n")
        return True, "抓取完成"

    def _grasp_side(self, grasp_tip, joint_space=False):
        """夹爪指向基座 +X，水平接近抓取点、闭合并退回。"""
        gripper = self.gripper
        self.run_state.advance(GraspPhase.APPROACHING)
        print(f"\n--- 沿基座 +X 侧抓 [{gripper.name}] ---")

        # 法兰 Z 指向 +X，二指的开合轴（法兰 Y）沿基座 Y。
        z = WORLD_X_IN_BASE
        y = WORLD_Y_IN_BASE
        x = np.cross(y, z)
        grasp_rot = np.column_stack([x, y, z])
        print(f"   法兰面(法兰Z): {np.round(z, 3)}  "
              f"手心(法兰Y): {np.round(y, 3)}")

        reach_flange = grasp_tip - gripper.tool_length * z
        pre_flange = reach_flange - SIDE_GRASP_PRE_DIST * z

        dist = float(np.linalg.norm(pre_flange - np.array([0, 0, SHOULDER_Z])))
        if dist > ARM_REACH:
            return False, f"目标不可达（距肩关节 {dist:.2f}m）"

        self.spin(10)
        q_guess = self.robot.get_joint_positions()
        if q_guess is None:
            return False, "无法获取当前关节角"
        flange_points = (np.linspace(pre_flange, reach_flange, SIDE_GRASP_STEPS + 1)
                         if joint_space else (pre_flange,))
        joint_path = []
        for point in flange_points:
            joint_target = cs66_inverse_kinematics(point, grasp_rot, q_guess)
            if joint_target is None:
                return False, f"侧抓 IK 解算失败（目标 {np.round(point, 4)}）"
            fk_pos, fk_rot = cs66_forward_kinematics(joint_target)
            pos_err = float(np.linalg.norm(fk_pos - point))
            rot_err = math.degrees(float(Rot.from_matrix(fk_rot.T @ grasp_rot).magnitude()))
            if pos_err > (0.003 if joint_space else 0.02) or rot_err > 5.0:
                return False, (f"侧抓 IK 误差过大（位置 {pos_err*1000:.1f}mm，"
                               f"方向 {rot_err:.2f}°）")
            joint_path.append(joint_target)
            q_guess = joint_target

        # 1. 张开，movej 到侧后方预抓取点
        print("1. 张开，movej 到预抓取点...")
        if gripper.open() is not True:
            print("   !! 夹爪张开失败，放弃")
            return False, "夹爪张开失败"
        time.sleep(0.5)
        self.send_movej(joint_path[0])
        if not self.wait_motion_done(**self._motion_target):
            return False, "movej 运动超时"

        print("2. 沿基座 +X 水平接近...")
        if joint_space:
            base = self._force_baseline()
            if base is None:
                return False, "力传感器无数据"
            for joint_target in joint_path[1:]:
                self.send_movej(joint_target, a=0.3, v=0.05)
                status = self.wait_motion_done_force_guarded(
                    base, FORCE_APPROACH_THRESHOLD, **self._motion_target)
                if status != 'done':
                    self._suppress_auto_home = True
                    if status == 'triggered':
                        return False, "水平接近触发力保护，已停止"
                    self.send_stopj()
                    return False, "水平接近到位未确认，已请求停止"
        else:
            if not self.send_movel_keep_orientation(reach_flange, v=0.03):
                return False, "无法读取当前位姿"
            if not self.wait_motion_done(**self._motion_target):
                return False, "movel 前伸超时"

        self.run_state.advance(GraspPhase.CLOSING)
        print(f"3. 闭合 [{gripper.name}]...")
        if gripper.close() is not True:
            if joint_space:
                self._suppress_auto_home = True
            print("   !! 夹爪闭合失败")
            return False, "夹爪闭合失败"
        time.sleep(gripper.close_delay)
        grip_confirmed = (not self.workflow.require_grasp_confirmation
                          or gripper.is_grasping() is True)
        if not grip_confirmed and not joint_space:
            return False, "未确认夹住物体（空夹或反馈无效）"

        self.run_state.advance(GraspPhase.RETRACTING)
        print("4. 沿原路退回预抓取点...")
        if joint_space:
            for joint_target in reversed(joint_path[:-1]):
                self.send_movej(joint_target, a=0.3, v=0.05)
                if not self.wait_motion_done(**self._motion_target):
                    self._suppress_auto_home = True
                    self.send_stopj()
                    return False, "退回到位未确认，已请求停止"
        else:
            if not self.send_movel_keep_orientation(pre_flange):
                return False, "退回失败（物体可能已夹住）"
            if not self.wait_motion_done(**self._motion_target):
                return False, "退回超时（物体可能已夹住，注意检查）"
        if not grip_confirmed:
            return False, "未确认夹住物体（空夹或反馈无效）"

        print(f"--- 侧抓完成 [{gripper.name}] ---\n")
        return True, "抓取完成"

    def home(self):
        print("回导航 Home 位姿...")
        self.send_movej(self.workflow.home_joints)
        result = self.wait_motion_done(target_joints=self.workflow.home_joints)
        if result:
            print("已到导航 Home 位姿")
        return result

    def home2(self):
        print("回 Home2 位姿...")
        self.send_movej(self.workflow.home2_joints)
        result = self.wait_motion_done(target_joints=self.workflow.home2_joints)
        if result:
            print("已到 Home2 位姿")
        return result

    def go_ready(self):
        target = self._observe_pose()
        self.send_movej(target)
        result = self.wait_motion_done(target_joints=target)
        if result:
            print('已到' + self.workflow.observation_label)
        return result

    def place(self):
        self.run_state.advance(GraspPhase.PLACING)
        ok, message = self._run_place()
        self.run_state.finish(ok, message)
        return ok, message

    def _run_place(self):
        """移动到示教放置位姿 → 张手放下 → 退回 Home2 收拢位姿。返回 (成功与否, 描述)。"""
        print(f"\n======= 开始放置流程 [{self.gripper.name}] =======")
        if self.place_joints is None:
            print("   !! 放置位姿未示教，请先按 j 示教")
            return False, "放置位姿未示教"

        # 1. movej 到放置位姿
        print("1. movej 到放置位姿...")
        self.send_movej(self.place_joints)
        if not self.wait_motion_done(**self._motion_target):
            print("   !! 运动超时，放弃")
            return False, "movej 到放置位姿超时"

        # 2. 张手放下
        print(f"2. 张开 [{self.gripper.name}] 放下物体...")
        if self.gripper.open() is not True:
            print("   !! 张开失败，禁止回 Home2（物体可能仍被夹持）")
            return False, "张开放置失败，禁止回 Home2（物体可能仍被夹持）"
        time.sleep(self.gripper.close_delay)

        # 3. 放置后退回 Home2。
        print("3. 退回 Home2 位姿...")
        self.send_movej(self.workflow.home2_joints)
        if not self.wait_motion_done(**self._motion_target):
            return False, "退回 Home2 超时（物体已放下）"

        print(f"======= 放置完成 [{self.gripper.name}] =======\n")
        return True, "放置完成"

    def resend_external_script(self):
        self.ros.resend_external_script()


def main():
    from kybot_grasp.grasp_ros_interface import ArmStopped

    parser = argparse.ArgumentParser(description="YOLO 视觉抓取主程序")
    parser.add_argument("--gripper", default="linkerhand",
                        choices=["linkerhand", "two_finger", "soft_touch"],
                        help="夹爪类型（默认 linkerhand）")
    parser.add_argument("--headless", action="store_true",
                        help="无人值守模式：跳过键盘交互，仅 ROS 服务驱动")
    parser.add_argument("--target-class", default="apple",
                        help="检测类别（逗号分隔），如 bottle；"
                             "默认 apple（兼容旧抓果流程）。"
                             "会发布到 /yolo/target_class 同步给感知节点")
    args = parser.parse_args()

    rclpy.init()
    g = YoloGrasp(gripper_name=args.gripper)

    if not g.robot.wait_for_state(timeout=60.0):
        print("错误：收不到机械臂状态，请确认驱动已启动")
        g.robot.destroy_node()
        rclpy.shutdown()
        return

    # 后台线程：处理 ROS 服务请求
    executor = MultiThreadedExecutor()
    executor.add_node(g.robot)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # 初始化夹爪：先等服务上线（USB 串口可能启动较慢），再清故障。
    # 柔触控制通道是后续抓取/放置的安全前提：初始化失败时直接退出，
    # 避免创建出一套“机械臂在线、但柔触没配置”的半初始化服务。
    # 柔触给更长初始化窗口：导航/定位同时启动时 CPU 峰值会拉长服务发现时间。
    gripper_wait_timeout = 45.0 if g.gripper.name == 'soft_touch' else 30.0
    gripper_ready = g.gripper.wait_ready(timeout=gripper_wait_timeout)
    if not gripper_ready:
        print(f"错误：夹爪控制通道未就绪（超过 {gripper_wait_timeout:.0f}s），"
              "请检查 Gripper_control_node / 串口")
        if g.gripper.name == 'soft_touch':
            print("柔触控制通道未就绪，yolo_grasp 退出（fail-fast）")
            executor.shutdown()
            g.robot.destroy_node()
            rclpy.shutdown()
            return
    else:
        setup_result = g.gripper.setup()
        if setup_result is not True:
            print("错误：夹爪初始化失败（例如柔触压力参数下发失败），yolo_grasp 退出")
            executor.shutdown()
            g.robot.destroy_node()
            rclpy.shutdown()
            return

    # 同步检测类别给臂上 YOLO 感知（默认 apple；二指抓瓶用 bottle）
    g.set_target_class(args.target_class)
    print(f"已设置检测类别: {args.target_class}")

    print("=" * 60)
    print(f"YOLO 抓取主程序（夹爪: {g.gripper.name}）")
    print(f"  IK: {g.gripper.ik_mode}  偏移: {g.gripper.grasp_offset_world}")
    print(f"  工具长度: {g.gripper.tool_length:.3f}m")
    print("  键盘: g=抓取  o=张开  c=闭合  p=打印目标  f=打印力  h=导航 Home  2=Home2  r=预备位姿")
    print("        j=示教放置位姿  l=放置  e=开关持续识别(调试)  t=切换目标类别  q=退出")
    print("  ROS服务: /yolo_grasp/grasp /grasp_hold /open /close /home /home2 /ready /place /status")
    print("  注意: 识别默认关闭（按需识别），抓取时自动临时开启；"
          "调试看图像/目标请先按 e 开启")
    print("=" * 60)

    try:
        if args.headless:
            print("headless 模式：仅 ROS 服务驱动，Ctrl+C 退出")
            try:
                while True:
                    time.sleep(1.0)
            except KeyboardInterrupt:
                pass
        else:
            try:
                while True:
                    g.spin(2)
                    try:
                        cmd = input("cmd> ").strip().lower()
                    except EOFError:
                        break
                    if cmd == 'q':
                        break
                    elif cmd in ('g', 'h', '2', 'r', 'l'):
                        if not g.command_lock.acquire(blocking=False):
                            print('  机械臂正在执行动作或保存位姿')
                            continue
                        try:
                            if cmd in ('g', 'l'):
                                action = g.grasp if cmd == 'g' else g.place
                                ok, msg = action()
                                print(f"  结果: {'成功' if ok else '失败'} - {msg}")
                            else:
                                {'h': g.home, '2': g.home2, 'r': g.go_ready}[cmd]()
                        finally:
                            g.command_lock.release()
                    elif cmd == 'o':
                        open_ok = g.gripper.open()
                        print("  已张开" if open_ok is True else "  张开失败")
                    elif cmd == 'c':
                        close_ok = g.gripper.close()
                        print("  已闭合" if close_ok is True else "  闭合失败")
                    elif cmd == 'p':
                        if g.latest_target is None:
                            print("  无目标")
                        else:
                            print(f"  目标: {np.round(g.latest_target, 4)}"
                                  f"（{time.time()-g.latest_target_time:.1f}s 前）")
                    elif cmd == 'f':
                        if g.latest_force is None:
                            print(f"  无力数据（{FT_TOPIC}）")
                        else:
                            print(f"  力: {np.round(g.latest_force, 2)}N  "
                                  f"幅值: {np.linalg.norm(g.latest_force):.2f}N")
                    elif cmd == 'j':
                        g.teach_place_pose()
                    elif cmd == 'e':
                        g.perception_on = not getattr(g, 'perception_on', False)
                        if g._set_perception(g.perception_on):
                            print(f"  持续识别: {'开' if g.perception_on else '关'}")
                        else:
                            g.perception_on = False
                    elif cmd.startswith('t'):
                        parts = cmd.split(maxsplit=1)
                        cls = parts[1] if len(parts) > 1 else 'apple'
                        g.set_target_class(cls)
                    elif cmd == '':
                        pass
                    else:
                        print("  未知命令。g=抓取 o=张开 c=闭合 p=打印 f=打印力 "
                              "h=导航 Home 2=Home2 r=预备 j=示教放置 l=放置 "
                              "e=开关识别 t=切换目标 q=退出")
            except KeyboardInterrupt:
                pass
    except ArmStopped as error:
        print(error)
    finally:
        executor.shutdown()
        g.resend_external_script()
        g.robot.destroy_node()
        rclpy.shutdown()
        print("已退出")


if __name__ == '__main__':
    main()

from dataclasses import dataclass
import time

import numpy as np


@dataclass(frozen=True)
class DepthSample:
    raw_depth: float
    u: float
    v: float


def sample_depth(depth_image, box, mode):
    height, width = depth_image.shape[:2]
    x1, y1, x2, y2 = [int(value) for value in box]
    center_u = int((x1 + x2) / 2)
    center_v = int((y1 + y2) / 2)
    if mode == 'two_finger':
        box_width = x2 - x1
        box_height = y2 - y1
        roi_x1 = max(0, int(x1 + 0.20 * box_width))
        roi_x2 = min(width, int(x2 - 0.20 * box_width))
        roi_y1 = max(0, int(y1 + 0.35 * box_height))
        roi_y2 = min(height, int(y2 - 0.05 * box_height))
        u0, v0 = roi_x1, roi_y1
        roi = depth_image[v0:roi_y2, u0:roi_x2]
        valid = roi[roi > 0]
        if valid.size < 3:
            u0 = max(0, center_u - 3)
            v0 = max(0, center_v - 3)
            roi = depth_image[v0:min(height, center_v + 4),
                              u0:min(width, center_u + 4)]
            valid = roi[roi > 0]
        if valid.size == 0:
            return None
        threshold = float(np.percentile(valid, 15))
        mask = (roi > 0) & (roi <= threshold)
        ys, xs = np.nonzero(mask)
        if xs.size:
            return DepthSample(float(np.median(roi[mask])),
                               u0 + float(np.mean(xs)), v0 + float(np.mean(ys)))
        return DepthSample(float(np.percentile(valid, 15)),
                           float(center_u), float(center_v))
    patch = depth_image[max(0, center_v - 3):min(height, center_v + 4),
                        max(0, center_u - 3):min(width, center_u + 4)]
    valid = patch[patch > 0]
    if valid.size > 0:
        return DepthSample(float(np.median(valid)), float(center_u), float(center_v))

    # 中心 7x7 落入反光/结构光空洞时，回退到检测框内缩 20% 区域的前景有效深度，
    # 避免物体明明有大片有效深度却整帧被判“深度无效”。
    box_width = max(0, x2 - x1)
    box_height = max(0, y2 - y1)
    roi_x1 = max(0, int(x1 + 0.20 * box_width))
    roi_x2 = min(width, int(x2 - 0.20 * box_width))
    roi_y1 = max(0, int(y1 + 0.20 * box_height))
    roi_y2 = min(height, int(y2 - 0.20 * box_height))
    roi = depth_image[roi_y1:roi_y2, roi_x1:roi_x2]
    valid = roi[roi > 0]
    if valid.size == 0:
        return None
    threshold = float(np.percentile(valid, 25))
    mask = (roi > 0) & (roi <= threshold)
    ys, xs = np.nonzero(mask)
    if xs.size:
        return DepthSample(float(np.median(roi[mask])),
                           roi_x1 + float(np.mean(xs)), roi_y1 + float(np.mean(ys)))
    return DepthSample(float(np.median(valid)), float(center_u), float(center_v))


def project_depth(sample, fx, fy, cx, cy, depth_scale=0.00025):
    z = sample.raw_depth * depth_scale
    if z < 0.1 or z > 3.0:
        return None
    return np.array([(sample.u - cx) * z / fx,
                     (sample.v - cy) * z / fy, z, 1.0])


class PoseConsistencyGate:
    def __init__(self, required_frames=3, tolerance_m=0.015,
                 max_tries=4, max_seconds=2.0, clock=time.time):
        self.required_frames = required_frames
        self.tolerance_m = tolerance_m
        self.max_tries = max_tries
        self.max_seconds = max_seconds
        self.clock = clock
        self.reset()

    def reset(self):
        self.class_name = None
        self.positions = []
        self.tries = 0
        self.started_at = None

    def evaluate(self, position, class_name):
        position = np.asarray(position, dtype=float)[:3]
        if self.class_name != class_name:
            self.class_name = class_name
            self.positions.clear()
            self.tries = 0
            self.started_at = self.clock()
        self.tries += 1
        self.positions.append(position.copy())
        self.positions = self.positions[-5:]
        if len(self.positions) < self.required_frames:
            return None
        values = np.asarray(self.positions)
        spread = float(np.max(values.max(axis=0) - values.min(axis=0)))
        elapsed = self.clock() - self.started_at
        if (spread <= self.tolerance_m or self.tries >= self.max_tries
                or elapsed >= self.max_seconds):
            return position.copy()
        return None


class DepthFreshness:
    def __init__(self, mode):
        self.mode = mode
        self.stamp_at_enable = None
        self.rejected_old = 0
        self.rejected_before_color = 0

    def enable(self, latest_depth_stamp=None):
        self.stamp_at_enable = latest_depth_stamp

    def accept(self, depth_stamp, color_stamp):
        if (self.stamp_at_enable is not None
                and depth_stamp <= self.stamp_at_enable):
            self.rejected_old += 1
            return False
        if self.mode == 'two_finger' and depth_stamp < color_stamp:
            self.rejected_before_color += 1
            return False
        return True

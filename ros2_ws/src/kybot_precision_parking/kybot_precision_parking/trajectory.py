"""Geometry and speed profile for a short, forward-only parking path."""

from bisect import bisect_right
from dataclasses import dataclass
from itertools import product
from math import atan2, cos, hypot, radians, sin, sqrt


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float


def pose_error(pose, goal):
    """Return longitudinal, lateral and yaw errors in the goal frame."""
    dx, dy = pose.x - goal.x, pose.y - goal.y
    c, s = cos(goal.yaw), sin(goal.yaw)
    angle = pose.yaw - goal.yaw
    return c * dx + s * dy, -s * dx + c * dy, atan2(sin(angle), cos(angle))


@dataclass(frozen=True)
class Path:
    points: tuple[tuple[float, float], ...]
    arc_lengths: tuple[float, ...]
    goal: Pose

    @property
    def length(self):
        return self.arc_lengths[-1]

    def project(self, pose):
        best_error = float('inf')
        best_s = 0.0
        for i, ((x, y), (nx, ny)) in enumerate(zip(self.points, self.points[1:])):
            dx, dy = nx - x, ny - y
            fraction = ((pose.x - x) * dx + (pose.y - y) * dy) / (dx * dx + dy * dy)
            fraction = max(0.0, min(1.0, fraction))
            error = (pose.x - x - fraction * dx)**2 + (pose.y - y - fraction * dy)**2
            if error < best_error:
                best_error = error
                start, end = self.arc_lengths[i:i + 2]
                best_s = start + fraction * (end - start)
        return best_s, sqrt(best_error)

    def lookahead(self, s):
        if s >= self.length:
            # Keep the tracking point ahead as the car reaches the end.
            extra = s - self.length
            return self.goal.x + extra * cos(self.goal.yaw), self.goal.y + extra * sin(self.goal.yaw)
        i = bisect_right(self.arc_lengths, s) - 1
        start, end = self.arc_lengths[i:i + 2]
        fraction = (s - start) / (end - start)
        (x, y), (nx, ny) = self.points[i:i + 2]
        return x + fraction * (nx - x), y + fraction * (ny - y)


def _curve(start, goal, first_handle, last_handle, curvature_limit):
    cx, cy = cos(goal.yaw), sin(goal.yaw)
    p1 = (start.x + first_handle * cos(start.yaw), start.y + first_handle * sin(start.yaw))
    p2 = (goal.x - last_handle * cx, goal.y - last_handle * cy)
    p0, p3 = (start.x, start.y), (goal.x, goal.y)
    tangents = tuple((b[0] - a[0], b[1] - a[1]) for a, b in zip((p0, p1, p2), (p1, p2, p3)))

    # Derivatives are formed from the three edges of the control polygon.
    points, lengths = [], [0.0]
    peak = 0.0
    for sample in range(121):
        t = sample / 120
        u = 1.0 - t
        dv = [3.0 * (u*u*e0 + 2*u*t*e1 + t*t*e2) for e0, e1, e2 in zip(*tangents)]
        ddv = [6.0 * (u*(e1 - e0) + t*(e2 - e1)) for e0, e1, e2 in zip(*tangents)]
        if dv[0] * cx + dv[1] * cy <= 1e-6:
            return None
        curvature = abs(dv[0] * ddv[1] - dv[1] * ddv[0]) / hypot(*dv)**3
        if curvature > curvature_limit:
            return None
        peak = max(peak, curvature)
        x, y = (u**3*a + 3*u*u*t*b + 3*u*t*t*c + t**3*d for a, b, c, d in zip(p0, p1, p2, p3))
        if points:
            lengths.append(lengths[-1] + hypot(x - points[-1][0], y - points[-1][1]))
        points.append((x, y))
    return peak, Path(tuple(points), tuple(lengths), goal)


def plan_path(start, goal, min_radius, max_distance):
    longitudinal, _, angle = pose_error(start, goal)
    distance = hypot(goal.x - start.x, goal.y - start.y)
    if distance > max_distance:
        raise ValueError(f'离目标 {distance:.2f} m，超过实验接管距离 {max_distance:.2f} m')
    if longitudinal >= 0 or abs(angle) >= radians(90):
        raise ValueError('请把车开到停车点的来车一侧并朝向进站方向')

    # Leave steering margin for feedback while tracking the nominal curve.
    handles = (0.25, 1 / 3, 0.45, 0.55)
    candidates = [
        result for first, last in product(handles, repeat=2)
        if (result := _curve(start, goal, first*distance, last*distance, 0.95 / min_radius))
        is not None
    ]
    if not candidates:
        raise ValueError('当前位姿的单向曲线超出转弯能力，请离终点远一点或减小车头偏差')
    return min(candidates, key=lambda result: (result[0], result[1].length))[1]


def pursuit_curvature(pose, target, min_radius):
    dx, dy = target[0] - pose.x, target[1] - pose.y
    lateral = -sin(pose.yaw) * dx + cos(pose.yaw) * dy
    if cos(pose.yaw) * dx + sin(pose.yaw) * dy <= 0:
        raise ValueError('前视点不在车头前方')
    kappa = 2.0 * lateral / (dx*dx + dy*dy)
    return min(1.0 / min_radius, max(-1.0 / min_radius, kappa))


def approach_speed(remaining, max_speed, crawl_speed, slowdown_distance):
    return max(crawl_speed, min(max_speed, max_speed * remaining / slowdown_distance))


def braking_distance(speed, delay, deceleration):
    speed = max(speed, 0.0)
    return speed * delay + speed * speed / (2.0 * deceleration)

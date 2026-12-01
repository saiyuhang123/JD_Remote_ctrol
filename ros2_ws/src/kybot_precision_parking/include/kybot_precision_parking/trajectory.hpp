#ifndef KYBOT_PRECISION_PARKING__TRAJECTORY_HPP_
#define KYBOT_PRECISION_PARKING__TRAJECTORY_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace kybot_precision_parking
{

struct Pose
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct PoseError
{
  double longitudinal{0.0};
  double lateral{0.0};
  double yaw{0.0};
};

inline PoseError pose_error(const Pose & pose, const Pose & goal)
{
  const double dx = pose.x - goal.x;
  const double dy = pose.y - goal.y;
  const double c = std::cos(goal.yaw);
  const double s = std::sin(goal.yaw);
  const double angle = pose.yaw - goal.yaw;
  return PoseError{
    c * dx + s * dy,
    -s * dx + c * dy,
    std::atan2(std::sin(angle), std::cos(angle))
  };
}

struct Path
{
  std::vector<std::pair<double, double>> points;
  std::vector<double> arc_lengths;
  Pose goal;

  double length() const
  {
    return arc_lengths.empty() ? 0.0 : arc_lengths.back();
  }

  std::pair<double, double> project(const Pose & pose) const
  {
    double best_error = std::numeric_limits<double>::infinity();
    double best_s = 0.0;
    for (size_t i = 0; i + 1 < points.size(); ++i) {
      const double x = points[i].first;
      const double y = points[i].second;
      const double nx = points[i + 1].first;
      const double ny = points[i + 1].second;
      const double dx = nx - x;
      const double dy = ny - y;
      double fraction = ((pose.x - x) * dx + (pose.y - y) * dy) / (dx * dx + dy * dy);
      fraction = std::clamp(fraction, 0.0, 1.0);
      const double ex = pose.x - x - fraction * dx;
      const double ey = pose.y - y - fraction * dy;
      const double err = ex * ex + ey * ey;
      if (err < best_error) {
        best_error = err;
        const double start = arc_lengths[i];
        const double end = arc_lengths[i + 1];
        best_s = start + fraction * (end - start);
      }
    }
    return {best_s, std::sqrt(best_error)};
  }

  std::pair<double, double> lookahead(double s) const
  {
    const double len = length();
    if (s >= len) {
      const double extra = s - len;
      return {
        goal.x + extra * std::cos(goal.yaw),
        goal.y + extra * std::sin(goal.yaw)
      };
    }
    auto it = std::upper_bound(arc_lengths.begin(), arc_lengths.end(), s);
    size_t i = (it == arc_lengths.begin()) ? 0 : static_cast<size_t>((it - arc_lengths.begin()) - 1);
    if (i + 1 >= arc_lengths.size()) {
      i = arc_lengths.size() - 2;
    }
    const double start = arc_lengths[i];
    const double end = arc_lengths[i + 1];
    const double fraction = (s - start) / (end - start);
    const double x = points[i].first;
    const double y = points[i].second;
    const double nx = points[i + 1].first;
    const double ny = points[i + 1].second;
    return {x + fraction * (nx - x), y + fraction * (ny - y)};
  }
};

namespace detail
{

inline std::optional<std::pair<double, Path>> make_curve(
  const Pose & start,
  const Pose & goal,
  double first_handle,
  double last_handle,
  double curvature_limit)
{
  const double cx = std::cos(goal.yaw);
  const double cy = std::sin(goal.yaw);
  const std::pair<double, double> p0{start.x, start.y};
  const std::pair<double, double> p1{
    start.x + first_handle * std::cos(start.yaw),
    start.y + first_handle * std::sin(start.yaw)
  };
  const std::pair<double, double> p2{
    goal.x - last_handle * cx,
    goal.y - last_handle * cy
  };
  const std::pair<double, double> p3{goal.x, goal.y};

  const double e0x = p1.first - p0.first;
  const double e0y = p1.second - p0.second;
  const double e1x = p2.first - p1.first;
  const double e1y = p2.second - p1.second;
  const double e2x = p3.first - p2.first;
  const double e2y = p3.second - p2.second;

  std::vector<std::pair<double, double>> points;
  points.reserve(121);
  std::vector<double> lengths;
  lengths.reserve(121);
  lengths.push_back(0.0);
  double peak = 0.0;

  for (int sample = 0; sample <= 120; ++sample) {
    const double t = static_cast<double>(sample) / 120.0;
    const double u = 1.0 - t;
    const double dvx = 3.0 * (u * u * e0x + 2.0 * u * t * e1x + t * t * e2x);
    const double dvy = 3.0 * (u * u * e0y + 2.0 * u * t * e1y + t * t * e2y);
    const double ddvx = 6.0 * (u * (e1x - e0x) + t * (e2x - e1x));
    const double ddvy = 6.0 * (u * (e1y - e0y) + t * (e2y - e1y));

    if (dvx * cx + dvy * cy <= 1e-6) {
      return std::nullopt;
    }
    const double speed = std::hypot(dvx, dvy);
    const double curvature = std::abs(dvx * ddvy - dvy * ddvx) / (speed * speed * speed);
    if (curvature > curvature_limit) {
      return std::nullopt;
    }
    peak = std::max(peak, curvature);

    const double u3 = u * u * u;
    const double u2t = 3.0 * u * u * t;
    const double ut2 = 3.0 * u * t * t;
    const double t3 = t * t * t;
    const double x = u3 * p0.first + u2t * p1.first + ut2 * p2.first + t3 * p3.first;
    const double y = u3 * p0.second + u2t * p1.second + ut2 * p2.second + t3 * p3.second;
    if (!points.empty()) {
      lengths.push_back(lengths.back() + std::hypot(x - points.back().first, y - points.back().second));
    }
    points.emplace_back(x, y);
  }
  return std::make_pair(peak, Path{std::move(points), std::move(lengths), goal});
}

}  // namespace detail

inline Path plan_path(const Pose & start, const Pose & goal, double min_radius, double max_distance)
{
  const PoseError err = pose_error(start, goal);
  const double distance = std::hypot(goal.x - start.x, goal.y - start.y);
  if (distance > max_distance) {
    char buf[160];
    std::snprintf(buf, sizeof(buf), "离目标 %.2f m，超过实验接管距离 %.2f m", distance, max_distance);
    throw std::invalid_argument(buf);
  }
  if (err.longitudinal >= 0.0 || std::abs(err.yaw) >= (M_PI / 2.0)) {
    throw std::invalid_argument("请把车开到停车点的来车一侧并朝向进站方向");
  }

  constexpr std::array<double, 4> kHandles = {0.25, 1.0 / 3.0, 0.45, 0.55};
  std::optional<std::pair<double, Path>> best;
  for (double first : kHandles) {
    for (double last : kHandles) {
      auto candidate = detail::make_curve(
        start, goal, first * distance, last * distance, 0.95 / min_radius);
      if (!candidate.has_value()) {
        continue;
      }
      if (!best.has_value() ||
          std::tie(candidate->first, candidate->second.arc_lengths.back()) <
          std::tie(best->first, best->second.arc_lengths.back()))
      {
        best = std::move(candidate);
      }
    }
  }
  if (!best.has_value()) {
    throw std::invalid_argument("当前位姿的单向曲线超出转弯能力，请离终点远一点或减小车头偏差");
  }
  return std::move(best->second);
}

inline double pursuit_curvature(
  const Pose & pose, const std::pair<double, double> & target, double min_radius)
{
  const double dx = target.first - pose.x;
  const double dy = target.second - pose.y;
  const double lateral = -std::sin(pose.yaw) * dx + std::cos(pose.yaw) * dy;
  if (std::cos(pose.yaw) * dx + std::sin(pose.yaw) * dy <= 0.0) {
    throw std::invalid_argument("前视点不在车头前方");
  }
  const double kappa = 2.0 * lateral / (dx * dx + dy * dy);
  const double limit = 1.0 / min_radius;
  return std::clamp(kappa, -limit, limit);
}

inline double approach_speed(
  double remaining, double max_speed, double crawl_speed, double slowdown_distance)
{
  return std::max(crawl_speed, std::min(max_speed, max_speed * remaining / slowdown_distance));
}

inline double braking_distance(double speed, double delay, double deceleration)
{
  speed = std::max(speed, 0.0);
  return speed * delay + speed * speed / (2.0 * deceleration);
}

}  // namespace kybot_precision_parking

#endif  // KYBOT_PRECISION_PARKING__TRAJECTORY_HPP_

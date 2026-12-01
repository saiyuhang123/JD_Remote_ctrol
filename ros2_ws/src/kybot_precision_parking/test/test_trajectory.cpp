#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <utility>

#include "kybot_precision_parking/trajectory.hpp"

using namespace kybot_precision_parking;

namespace
{
double bearing(const std::pair<double, double> & a, const std::pair<double, double> & b)
{
  return std::atan2(b.second - a.second, b.first - a.first);
}
}  // namespace

TEST(TrajectoryTest, PlanUsesActualHeadingAndGoalHeading)
{
  const Pose start{0.0, -0.15, 12.0 * M_PI / 180.0};
  const Pose goal{1.0, 0.0, 0.0};
  const Path path = plan_path(start, goal, 0.8, 2.5);

  EXPECT_DOUBLE_EQ(path.points.front().first, start.x);
  EXPECT_DOUBLE_EQ(path.points.front().second, start.y);
  EXPECT_DOUBLE_EQ(path.points.back().first, goal.x);
  EXPECT_DOUBLE_EQ(path.points.back().second, goal.y);
  EXPECT_NEAR(bearing(path.points[0], path.points[1]), start.yaw, 0.02);
  EXPECT_NEAR(bearing(path.points[path.points.size() - 2], path.points.back()), goal.yaw, 0.02);
  for (size_t i = 0; i + 1 < path.points.size(); ++i) {
    EXPECT_LT(path.points[i].first, path.points[i + 1].first);
  }
  const auto proj_start = path.project(start);
  EXPECT_DOUBLE_EQ(proj_start.first, 0.0);
  EXPECT_DOUBLE_EQ(proj_start.second, 0.0);
  const auto proj_goal = path.project(goal);
  EXPECT_DOUBLE_EQ(proj_goal.first, path.length());
  EXPECT_DOUBLE_EQ(proj_goal.second, 0.0);
  const auto lh = path.lookahead(path.length() + 0.3);
  EXPECT_NEAR(lh.first, 1.3, 1e-6);
  EXPECT_NEAR(lh.second, 0.0, 1e-6);
}

TEST(TrajectoryTest, RejectsUnsupportedForwardPaths)
{
  EXPECT_THROW(plan_path(Pose{0, 0, 0}, Pose{-1, 0, 0}, 0.8, 2.5), std::invalid_argument);
  EXPECT_THROW(plan_path(Pose{0, 0, 0}, Pose{0.05, 0.3, 0}, 0.8, 2.5), std::invalid_argument);
  EXPECT_THROW(plan_path(Pose{0, 0, 0}, Pose{3, 0, 0}, 0.8, 2.5), std::invalid_argument);
}

TEST(TrajectoryTest, TurnAndBrakingLimits)
{
  EXPECT_DOUBLE_EQ(pursuit_curvature(Pose{0, 0, 0}, {0.2, 0.2}, 0.8), 1.25);
  EXPECT_THROW(pursuit_curvature(Pose{0, 0, 0}, {-0.1, 0.0}, 0.8), std::invalid_argument);
  EXPECT_DOUBLE_EQ(approach_speed(1.0, 0.1, 0.04, 0.35), 0.1);
  EXPECT_DOUBLE_EQ(approach_speed(0.04, 0.1, 0.04, 0.35), 0.04);
  EXPECT_NEAR(braking_distance(0.1, 0.2, 0.25), 0.04, 1e-9);
}

TEST(TrajectoryTest, ErrorReportsInGoalFrameAndWrapsHeading)
{
  const Pose goal{0.9, 0.4, M_PI - 0.01};
  const Pose pose{0.9, 0.5, -M_PI + 0.01};
  const PoseError err = pose_error(pose, goal);
  EXPECT_NEAR(err.longitudinal, 0.001, 1e-5);
  EXPECT_NEAR(err.lateral, -0.1, 1e-5);
  EXPECT_NEAR(err.yaw, 0.02, 1e-5);
}

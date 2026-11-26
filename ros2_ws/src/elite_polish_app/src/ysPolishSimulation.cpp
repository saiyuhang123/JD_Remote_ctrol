#include "ysURForceAppControl.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace elite_robot::ur_force_app {
namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
constexpr int32_t simulation_stop_unconfirmed = 206;
constexpr auto simulation_stop_timeout = 10s;
}

void ysURForceAppControl::startSimulation() {
  if (app_cmd_ != NOTHING && app_cmd_ >= 0) {
    RCLCPP_WARN(get_logger(), "模拟打磨请求被拒绝，底层已有任务");
    return;
  }
  if (!ys_tcp_tracik_solver_ || !ys_tcp_fk_solver_ || polishcurve_OriginFrames_.empty() ||
      !simulation_client_->action_server_is_ready() ||
      force_mode_enabled_ || force_mode_enable_pending_ || force_mode_enable_ok_ ||
      force_mode_disable_pending_ || !force_mode_disable_ok_ ||
      !std::isfinite(simulation_clearance_) || simulation_clearance_ <= 0.0) {
    finishSimulation(204, "模拟打磨无法开始，请检查位置控制、打磨轨迹和悬空距离");
    return;
  }

  resetPolishOutcome();
  simulation_plane_valid_ = false;
  simulation_return_attempted_ = false;
  simulation_step_ = SimulationStep::ToolOff;
  simulation_deadline_ = Clock::now() + std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(polish_tool_io_timeout_));
  app_cmd_ = SIMULATE_POLISHING;
  ysPolishTool_Close();
}

bool ysURForceAppControl::simulationFeedbackReady() const {
  return !ys_first_q_ && freshJointStamp(taught_feedback_stamp_) &&
    Clock::now() - taught_feedback_received_ <= 500ms && maxJointSpeed() <= 0.01;
}

void ysURForceAppControl::simulatePolishing() {
  const bool expired = Clock::now() >= simulation_deadline_;
  const double transfer_time = 2.0 * std::max(1, speed_level_);
  switch (simulation_step_) {
    case SimulationStep::ToolOff: {
      if (polish_tool_close_done_ && polish_tool_close_ok_ && simulationFeedbackReady()) {
        trajectory_msgs::msg::JointTrajectory trajectory;
        if (!appendSimulationPoint(trajectory, ys_cur_q_, ys_cameraCapture_q_, transfer_time) ||
            !sendSimulationTrajectory(std::move(trajectory), SimulationStep::Observation)) {
          finishSimulation(204, "模拟打磨无法前往观察位，请检查示教角度和轨迹控制器");
        }
      } else if (expired || (polish_tool_close_done_ && !polish_tool_close_ok_)) {
        finishSimulation(204, polish_tool_close_ok_
          ? "模拟打磨缺少静止关节反馈"
          : "模拟打磨未确认打磨头关闭");
      }
      return;
    }
    case SimulationStep::Vision:
      if (expired) {
        markPolishFailure("模拟打磨等待板面定位超时");
        stopSimulationMotion();
      }
      return;
    case SimulationStep::PlanSweep:
      if (expired) {
        markPolishFailure("模拟打磨轨迹计算超时");
        stopSimulationMotion();
      } else {
        planSimulationSweep();
      }
      return;
    case SimulationStep::Stop:
      if (!simulation_goal_pending_ && simulationFeedbackReady()) {
        if (simulation_return_attempted_) {
          finishSimulation(204, "模拟打磨回位未完成，机械臂已停止");
        } else {
          returnSimulationHome();
        }
      } else if (expired) {
        finishSimulation(simulation_stop_unconfirmed, "模拟打磨停止状态未确认，已锁定新任务");
      }
      return;
    default:
      break;
  }

  if (!simulation_goal_pending_ && simulation_goal_succeeded_ && simulationFeedbackReady() &&
      KDL::Equal(ys_cur_q_, simulation_goal_target_, joint_eps_)) {
    if (simulation_step_ == SimulationStep::Observation) {
      simulation_step_ = SimulationStep::Vision;
      simulation_vision_stamp_ = now();
      simulation_deadline_ = Clock::now() + 20s;
      vision_job_publisher_->publish(std_msgs::msg::Int32().set__data(1));
    } else if (simulation_step_ == SimulationStep::Sweep) {
      finishSimulation(104, "模拟打磨完成，已回打磨 Home");
    } else {
      finishSimulation(polish_cancelled_ ? 205 : 204, polish_result_detail_ + "，已回打磨 Home");
    }
  } else if (expired || (!simulation_goal_pending_ && !simulation_goal_succeeded_)) {
    markPolishFailure(simulation_step_ == SimulationStep::Observation
      ? "模拟打磨前往观察位未完成" : "模拟打磨位置轨迹未完成");
    stopSimulationMotion();
  }
}

void ysURForceAppControl::receiveSimulationVision(const geometry_msgs::msg::PoseStamped &result) {
  if (simulation_step_ != SimulationStep::Vision ||
      rclcpp::Time(result.header.stamp, get_clock()->get_clock_type()) < simulation_vision_stamp_) {
    return;
  }
  const auto &p = result.pose.position;
  const auto &q = result.pose.orientation;
  const double magnitude = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (result.header.frame_id != "tr_camera" || !simulationFeedbackReady() ||
      !KDL::Equal(ys_cur_q_, ys_cameraCapture_q_, joint_eps_) ||
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(magnitude) || std::abs(magnitude - 1.0) > 0.01) {
    markPolishFailure("模拟打磨深度视觉定位失败或观察位反馈无效");
    stopSimulationMotion();
    return;
  }

  frame_polishcloud_transform_ = KDL::Frame(
    KDL::Rotation::Quaternion(q.x / magnitude, q.y / magnitude, q.z / magnitude, q.w / magnitude),
    KDL::Vector(p.x, p.y, p.z));
  simulation_surface_frame_ = frame_polishcloud_transform_ * polishcurve_OriginFrames_.front();
  simulation_plane_valid_ = true;
  simulation_path_.points.clear();
  simulation_path_index_ = 0;
  simulation_ik_attempts_ = 0;
  simulation_last_q_ = ys_cur_q_;
  simulation_step_ = SimulationStep::PlanSweep;
  simulation_deadline_ = Clock::now() + 90s;
}

void ysURForceAppControl::planSimulationSweep() {
  if (!simulationFeedbackReady() || !KDL::Equal(ys_cur_q_, ys_cameraCapture_q_, joint_eps_)) {
    markPolishFailure("模拟轨迹计算期间观察位反馈发生变化");
    stopSimulationMotion();
    return;
  }

  const double transfer_time = 2.0 * std::max(1, speed_level_);
  if (simulation_path_index_ == polishcurve_OriginFrames_.size()) {
    if (!appendSimulationPoint(simulation_path_, simulation_last_q_, ys_cameraCapture_q_, transfer_time) ||
        !appendSimulationPoint(simulation_path_, ys_cameraCapture_q_, ys_home_q_, transfer_time) ||
        !sendSimulationTrajectory(std::move(simulation_path_), SimulationStep::Sweep)) {
      markPolishFailure("模拟打磨无法安排悬空回位轨迹");
      stopSimulationMotion();
    }
    return;
  }

  auto hover = frame_polishcloud_transform_ * polishcurve_OriginFrames_[simulation_path_index_];
  hover.p = hover.p - hover.M.UnitZ() * simulation_clearance_;
  KDL::JntArray target(joint_size_);
  const bool first = simulation_path_index_ == 0;
  bool solved = ys_tcp_tracik_solver_->CartToJnt(simulation_last_q_, hover, target) > 0;
  for (int j = 0; solved && j < joint_size_; ++j) {
    const double limit = first ? (j == joint_size_ - 1 ? M_PI * 0.95 : M_PI / 2) : M_PI / 10;
    solved = std::abs(target(j) - simulation_last_q_(j)) <= limit;
  }
  if (!solved) {
    if (++simulation_ik_attempts_ >= startup_ik_attempts_) {
      markPolishFailure("模拟打磨目标不可达或逆解跳支");
      stopSimulationMotion();
    }
    return;
  }
  simulation_ik_attempts_ = 0;
  if (!appendSimulationPoint(simulation_path_, simulation_last_q_, target,
                              first ? transfer_time : control_dt_count_ * 0.004)) {
    markPolishFailure("模拟打磨轨迹未通过板面间距或关节限位校验");
    stopSimulationMotion();
    return;
  }
  simulation_last_q_ = target;
  ++simulation_path_index_;
}

bool ysURForceAppControl::appendSimulationPoint(trajectory_msgs::msg::JointTrajectory &trajectory,
    const KDL::JntArray &previous, const KDL::JntArray &target, double seconds) const {
  double max_delta = 0.0;
  trajectory_msgs::msg::JointTrajectoryPoint point;
  for (int j = 0; j < joint_size_; ++j) {
    const double value = target(j);
    const double speed = ys_vel_limit_(j);
    if (!std::isfinite(value) || value < ys_min_jnt_(j) || value > ys_max_jnt_(j) ||
        !std::isfinite(speed) || speed <= 0.0) {
      return false;
    }
    const double delta = std::abs(value - previous(j));
    max_delta = std::max(max_delta, delta);
    // 控制器用零端点速度做三次插值。
    seconds = std::max(seconds, 1.5 * delta / speed);
    point.positions.push_back(value);
    point.velocities.push_back(0.0);
  }

  if (simulation_plane_valid_) {
    // 对板前的转场和轨迹逐段采样，按法兰相对名义接触位的法向距离保留余量。
    const auto inward = simulation_surface_frame_.M.UnitZ();
    const int samples = std::max(1, static_cast<int>(std::ceil(max_delta / 0.04)));
    KDL::JntArray interpolated(joint_size_);
    for (int i = 0; i <= samples; ++i) {
      const double fraction = static_cast<double>(i) / samples;
      interpolated.data = previous.data + fraction * (target.data - previous.data);
      KDL::Frame flange;
      if (ys_tcp_fk_solver_->JntToCart(interpolated, flange) < 0 ||
          !(KDL::dot(simulation_surface_frame_.p - flange.p, inward) >= simulation_clearance_ / 2)) {
        return false;
      }
    }
  }
  const double previous_time = trajectory.points.empty() ? 0.0
    : rclcpp::Duration(trajectory.points.back().time_from_start).seconds();
  point.time_from_start = rclcpp::Duration::from_seconds(previous_time + seconds);
  trajectory.points.push_back(std::move(point));
  return true;
}

bool ysURForceAppControl::sendSimulationTrajectory(
    trajectory_msgs::msg::JointTrajectory trajectory, SimulationStep step) {
  if (!simulation_client_->action_server_is_ready()) return false;

  for (const auto &name : joint_names_) trajectory.joint_names.push_back(ys_prefix_ + name);
  const auto &last = trajectory.points.back();
  simulation_goal_target_.resize(joint_size_);
  for (int j = 0; j < joint_size_; ++j) simulation_goal_target_(j) = last.positions[j];
  const double duration = rclcpp::Duration(last.time_from_start).seconds();
  simulation_deadline_ = Clock::now() + std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(4.0 * duration + 15.0));
  simulation_goal_pending_ = true;
  simulation_goal_succeeded_ = false;
  simulation_step_ = step;
  auto options = rclcpp_action::Client<FollowTrajectory>::SendGoalOptions();
  options.goal_response_callback = [this](const TrajectoryHandle::SharedPtr &handle) {
    simulation_goal_ = handle;
    if (!handle) {
      simulation_goal_pending_ = false;
    } else if (arm_stop_latched_ || simulation_fault_latched_ ||
               simulation_step_ == SimulationStep::Stop) {
      cancelSimulationGoal();
    }
  };
  options.result_callback = [this](const TrajectoryHandle::WrappedResult &result) {
    simulation_goal_.reset();
    simulation_goal_succeeded_ = result.code == rclcpp_action::ResultCode::SUCCEEDED &&
      result.result && result.result->error_code == FollowTrajectory::Result::SUCCESSFUL;
    simulation_goal_pending_ = false;
  };
  FollowTrajectory::Goal goal;
  goal.trajectory = std::move(trajectory);
  try {
    simulation_client_->async_send_goal(goal, options);
  } catch (const std::exception &error) {
    RCLCPP_ERROR(get_logger(), "模拟打磨轨迹发送失败: %s", error.what());
    simulation_goal_pending_ = false;
    return false;
  }
  return true;
}

void ysURForceAppControl::cancelSimulation() {
  if (simulation_step_ == SimulationStep::ToolOff) {
    finishSimulation(205, "模拟打磨已取消，机械臂尚未移动");
    return;
  }
  polish_cancelled_ = true;
  polish_result_detail_ = "模拟打磨已取消";
  if (simulation_step_ != SimulationStep::ReturnHome) stopSimulationMotion();
}

void ysURForceAppControl::stopSimulationMotion() {
  if (simulation_step_ == SimulationStep::Stop) return;
  simulation_step_ = SimulationStep::Stop;
  simulation_deadline_ = Clock::now() + simulation_stop_timeout;
  cancelSimulationGoal();
}

void ysURForceAppControl::cancelSimulationGoal() {
  if (!simulation_goal_) return;
  try {
    simulation_client_->async_cancel_goal(simulation_goal_);
  } catch (const std::exception &error) {
    RCLCPP_WARN(get_logger(), "模拟打磨暂未确认轨迹取消: %s", error.what());
  }
}

void ysURForceAppControl::returnSimulationHome() {
  const double transfer_time = 2.0 * std::max(1, speed_level_);
  trajectory_msgs::msg::JointTrajectory returning;
  const auto &from = simulation_plane_valid_ ? ys_cameraCapture_q_ : ys_cur_q_;
  simulation_return_attempted_ = true;
  if ((simulation_plane_valid_ &&
       !appendSimulationPoint(returning, ys_cur_q_, from, transfer_time)) ||
      !appendSimulationPoint(returning, from, ys_home_q_, transfer_time) ||
      !sendSimulationTrajectory(std::move(returning), SimulationStep::ReturnHome)) {
    finishSimulation(204, polish_result_detail_ + "，回位轨迹未通过校验");
  }
}

void ysURForceAppControl::finishSimulation(int32_t code, const std::string &detail) {
  simulation_fault_latched_ = code == simulation_stop_unconfirmed;
  app_cmd_ = NOTHING;
  sub_step_ = -1;
  simulation_path_.points.clear();
  publishPolishResult(code, detail);
}
}

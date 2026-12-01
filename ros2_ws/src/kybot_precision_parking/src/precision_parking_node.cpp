#include <sys/stat.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "patrol_interfaces/action/precision_park.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "kybot_precision_parking/trajectory.hpp"

namespace kybot_precision_parking
{

namespace
{

constexpr double CONTROL_PERIOD = 0.05;
constexpr double FEEDBACK_AGE = 0.6;
constexpr double ICP_AGE = 5.0;
constexpr double SETTLE_TIME = 0.6;
constexpr double STOPPED_LINEAR = 0.015;
constexpr double STOPPED_ANGULAR = 0.03;
constexpr double HANDOFF_TIMEOUT = 5.0;
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;

double monotonic_seconds()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::filesystem::path expand_user(const std::string & raw)
{
  if (raw.empty() || raw[0] != '~') {
    return std::filesystem::path(raw);
  }
  const char * home = std::getenv("HOME");
  if (!home) {
    return std::filesystem::path(raw);
  }
  if (raw.size() == 1) {
    return std::filesystem::path(home);
  }
  if (raw[1] == '/') {
    return std::filesystem::path(home) / raw.substr(2);
  }
  return std::filesystem::path(raw);
}

struct ParkingConfig
{
  double max_speed{0.10};
  double crawl_speed{0.04};
  double slowdown_distance{0.35};
  double max_acceleration{0.20};
  double braking_deceleration{0.25};
  double braking_delay{0.20};
  double stop_margin{0.02};
  double lookahead{0.32};
  double min_turning_radius{0.80};
  double max_start_distance{3.50};
  double position_tolerance{0.10};
  double yaw_tolerance_deg{5.0};
};

}  // namespace

class PrecisionParking : public rclcpp::Node
{
public:
  using PrecisionPark = patrol_interfaces::action::PrecisionPark;
  using GoalHandlePrecisionPark = rclcpp_action::ServerGoalHandle<PrecisionPark>;

  PrecisionParking()
  : Node("precision_parking"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_, this, false)
  {
    config_.max_speed = declare_numeric_parameter("max_speed", 0.10);
    config_.crawl_speed = declare_numeric_parameter("crawl_speed", 0.04);
    config_.slowdown_distance = declare_numeric_parameter("slowdown_distance", 0.35);
    config_.max_acceleration = declare_numeric_parameter("max_acceleration", 0.20);
    config_.braking_deceleration = declare_numeric_parameter("braking_deceleration", 0.25);
    config_.braking_delay = declare_numeric_parameter("braking_delay", 0.20);
    config_.stop_margin = declare_numeric_parameter("stop_margin", 0.02);
    config_.lookahead = declare_numeric_parameter("lookahead", 0.32);
    config_.min_turning_radius = declare_numeric_parameter("min_turning_radius", 0.80);
    config_.max_start_distance = declare_numeric_parameter("max_start_distance", 3.50);
    config_.position_tolerance = declare_numeric_parameter("position_tolerance", 0.10);
    config_.yaw_tolerance_deg = declare_numeric_parameter("yaw_tolerance_deg", 5.0);

    const double all_params[] = {
      config_.max_speed, config_.crawl_speed, config_.slowdown_distance,
      config_.max_acceleration, config_.braking_deceleration, config_.braking_delay,
      config_.stop_margin, config_.lookahead, config_.min_turning_radius,
      config_.max_start_distance, config_.position_tolerance, config_.yaw_tolerance_deg
    };
    for (double v : all_params) {
      if (!std::isfinite(v) || v <= 0.0) {
        throw std::invalid_argument("停车参数必须为正的有限值");
      }
    }
    if (!(0.01 < config_.crawl_speed && config_.crawl_speed <= config_.max_speed &&
        config_.max_speed <= 0.20))
    {
      throw std::invalid_argument("速度须满足 0.01 < crawl_speed ≤ max_speed ≤ 0.20 m/s");
    }
    if (config_.stop_margin >= config_.position_tolerance) {
      throw std::invalid_argument("stop_margin 须小于验收位置容差");
    }

    const char * env_root = std::getenv("ROBOT_PROJECT_ROOT");
    const char * home = std::getenv("HOME");
    std::filesystem::path project = (env_root && env_root[0] != '\0')
      ? std::filesystem::path(env_root)
      : (std::filesystem::path(home ? home : "/home/nvidia") / "Remote_ctrol");
    const auto map_default = project / "maps" / "fastlio" / "map.pcd";
    const std::string pcd_param = declare_parameter<std::string>("pcd_map", map_default.string());
    const auto map_file = std::filesystem::canonical(expand_user(pcd_param));

    struct stat info {};
    if (::stat(map_file.c_str(), &info) != 0 || !S_ISREG(info.st_mode) || info.st_size == 0) {
      throw std::invalid_argument("无效的定位 PCD 地图 " + map_file.string());
    }
    const int64_t mtime_ns =
      static_cast<int64_t>(info.st_mtim.tv_sec) * 1000000000LL +
      static_cast<int64_t>(info.st_mtim.tv_nsec);
    map_key_ = nlohmann::json::array({map_file.string(), static_cast<int64_t>(info.st_size), mtime_ns});

    const auto default_goal =
      std::filesystem::path(home ? home : "/home/nvidia") / ".ros" / "kybot_precision_parking" / "goal.json";
    goal_file_ = expand_user(declare_parameter<std::string>("goal_file", default_goal.string()));

    saved_goal_ = load_goal();
    goal_ = saved_goal_;

    command_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_final", 1);
    rclcpp::QoS preview_qos(1);
    preview_qos.transient_local();
    preview_pub_ = create_publisher<nav_msgs::msg::Path>("~/path", preview_qos);

    auto sensor_qos = rclcpp::SensorDataQoS();
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) { on_odom(msg); });
    loc_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization", sensor_qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) { localization_ = msg; });
    icp_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/map_to_odom", sensor_qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) { icp_ = msg; });

    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/emergency_stop", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) { on_estop(*msg); });
    patrol_lock_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/patrol/stop_lock", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) { on_patrol_lock(*msg); });
    teleop_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_teleop", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr) { on_teleop(); });
    nav_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_auto", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) { on_nav(*msg); });
    init_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr) { on_initial_pose(); });

    save_goal_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/save_goal",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr resp) { handle_save_goal(resp); });
    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/start",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr resp) { handle_start(resp); });
    cancel_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/cancel",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr resp) { handle_cancel(resp); });
    status_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/status",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr resp) { handle_status(resp); });

    parking_server_ = rclcpp_action::create_server<PrecisionPark>(
      this,
      "~/park",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const PrecisionPark::Goal> goal) {
        return accept_parking(goal);
      },
      [this](const std::shared_ptr<GoalHandlePrecisionPark>) {
        action_cancel_ = true;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandlePrecisionPark> handle) {
        execute_parking(handle);
      });

    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(CONTROL_PERIOD)),
      [this]() { tick(); });

    RCLCPP_INFO(get_logger(), "精准停车实验就绪。记点文件 %s", goal_file_.c_str());
  }

  bool busy() const
  {
    return state_ == "WAITING" || state_ == "RUNNING" ||
      state_ == "BRAKING" || state_ == "STOP_UNCONFIRMED";
  }

  void publish_zero_on_shutdown()
  {
    if (timer_) {
      timer_->cancel();
    }
    if (busy() && rclcpp::ok()) {
      command_pub_->publish(geometry_msgs::msg::Twist());
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }

private:
  double declare_numeric_parameter(const std::string & name, double default_value)
  {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.dynamic_typing = true;
    const auto val = declare_parameter(name, rclcpp::ParameterValue(default_value), desc);
    if (val.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      return static_cast<double>(val.get<int64_t>());
    }
    if (val.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      return val.get<double>();
    }
    throw std::invalid_argument("Parameter '" + name + "' must be numeric");
  }

  std::optional<Pose> load_goal()
  {
    if (!std::filesystem::exists(goal_file_)) {
      return std::nullopt;
    }
    try {
      std::ifstream in(goal_file_);
      if (!in.is_open()) {
        return std::nullopt;
      }
      nlohmann::json data;
      in >> data;
      if (!data.contains("map") || data["map"] != map_key_) {
        throw std::invalid_argument("记点的地图版本与当前 PCD 不一致");
      }
      if (!data.contains("pose") || !data["pose"].is_array() || data["pose"].size() != 3) {
        throw std::invalid_argument("停车位姿格式无效");
      }
      const double x = data["pose"][0].get<double>();
      const double y = data["pose"][1].get<double>();
      const double yaw = data["pose"][2].get<double>();
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {
        throw std::invalid_argument("停车位姿格式无效");
      }
      return Pose{x, y, yaw};
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "请重新记点。%s", e.what());
      return std::nullopt;
    }
  }

  bool is_fresh_stamp(const builtin_interfaces::msg::Time & stamp_msg, double max_age = FEEDBACK_AGE)
  {
    const rclcpp::Time stamp(stamp_msg, get_clock()->get_clock_type());
    const double age = (get_clock()->now() - stamp).seconds();
    return stamp.nanoseconds() > 0 && age >= -0.1 && age <= max_age;
  }

  bool is_fresh_odom(const nav_msgs::msg::Odometry::SharedPtr & msg, double max_age = FEEDBACK_AGE)
  {
    return msg != nullptr && is_fresh_stamp(msg->header.stamp, max_age);
  }

  Pose current_pose()
  {
    if (!is_fresh_odom(localization_) || !is_fresh_odom(icp_, ICP_AGE)) {
      throw std::invalid_argument("等待 FAST-LIO＋ICP 定位，请在 RViz 设置初始位姿并确认匹配成功");
    }
    const auto tf = tf_buffer_.lookupTransform("map", "base_link", tf2::TimePointZero);
    if (!is_fresh_stamp(tf.header.stamp)) {
      throw std::invalid_argument("map → base_link 的 TF 已过期");
    }
    const auto & pos = tf.transform.translation;
    const auto & q = tf.transform.rotation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    if (!std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(yaw)) {
      throw std::invalid_argument("定位位姿无效");
    }
    return Pose{pos.x, pos.y, yaw};
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr & msg)
  {
    const bool continuous = is_fresh_odom(odom_);
    odom_ = msg;
    const auto & twist = msg->twist.twist;
    const bool still = is_fresh_odom(msg) &&
      std::abs(twist.linear.x) <= STOPPED_LINEAR &&
      std::abs(twist.angular.z) <= STOPPED_ANGULAR;
    if (!still) {
      still_since_.reset();
    } else if (!still_since_.has_value() || !continuous) {
      still_since_ = monotonic_seconds();
    }
  }

  bool is_stopped(std::optional<double> since = std::nullopt)
  {
    if (!still_since_.has_value() || !is_fresh_odom(odom_)) {
      return false;
    }
    const double start = since.has_value() ? std::max(*still_since_, *since) : *still_since_;
    return monotonic_seconds() - start >= SETTLE_TIME;
  }

  void on_estop(const std_msgs::msg::Bool & msg)
  {
    estopped_ = msg.data;
    if (estopped_ && busy()) {
      brake("FAILED", "急停已触发");
    }
  }

  void on_patrol_lock(const std_msgs::msg::Bool & msg)
  {
    patrol_locked_ = msg.data;
    if (patrol_locked_ && busy() && state_ != "WAITING") {
      brake("FAILED", "巡航联锁已停车");
    }
  }

  void on_teleop()
  {
    last_other_command_ = monotonic_seconds();
    if (busy()) {
      brake("CANCELED", "检测到手动接管");
    }
  }

  void on_nav(const geometry_msgs::msg::Twist & msg)
  {
    if (std::abs(msg.linear.x) > 1e-6 || std::abs(msg.angular.z) > 1e-6) {
      last_other_command_ = monotonic_seconds();
      if (busy() && state_ != "WAITING") {
        brake("FAILED", "检测到导航速度指令");
      }
    }
  }

  void on_initial_pose()
  {
    icp_.reset();
    if (busy()) {
      brake("FAILED", "收到新的初始位姿");
    }
  }

  Pose safe_pose()
  {
    if (estopped_) {
      throw std::invalid_argument("软件急停保持中");
    }
    if (patrol_locked_) {
      throw std::invalid_argument("巡航联锁保持中");
    }
    if (count_publishers(command_pub_->get_topic_name()) > 1) {
      throw std::invalid_argument("检测到多个精准停车速度发布者");
    }
    if (monotonic_seconds() - last_other_command_ < FEEDBACK_AGE) {
      throw std::invalid_argument("等待释放手动或导航速度指令");
    }
    if (!is_fresh_odom(odom_)) {
      throw std::invalid_argument("底盘 /odom 反馈缺失或无效");
    }
    const auto & twist = odom_->twist.twist;
    if (!std::isfinite(twist.linear.x) || !std::isfinite(twist.angular.z)) {
      throw std::invalid_argument("底盘实际车速无效");
    }
    return current_pose();
  }

  void set_state(const std::string & state, const std::string & detail)
  {
    state_ = state;
    detail_ = detail;
    RCLCPP_INFO(get_logger(), "%s　%s", state_.c_str(), detail_.c_str());

    if (action_handle_) {
      auto feedback = std::make_shared<PrecisionPark::Feedback>();
      feedback->state = state_;
      feedback->message = detail_;
      action_handle_->publish_feedback(feedback);

      if (state_ == "SUCCEEDED" || state_ == "FAILED" || state_ == "CANCELED") {
        auto result = std::make_shared<PrecisionPark::Result>();
        result->message = detail_;
        auto handle = action_handle_;
        action_handle_.reset();
        action_reserved_ = false;
        action_cancel_ = false;

        if (handle->is_canceling()) {
          result->success = false;
          handle->canceled(result);
        } else if (state_ == "SUCCEEDED") {
          result->success = true;
          handle->succeed(result);
        } else {
          result->success = false;
          handle->abort(result);
        }
      }
    }
  }

  void handle_save_goal(std_srvs::srv::Trigger::Response::SharedPtr resp)
  {
    try {
      if (busy() || action_reserved_ || !is_stopped()) {
        throw std::invalid_argument("车停稳后再保存目标");
      }
      const Pose pose = current_pose();
      std::filesystem::create_directories(goal_file_.parent_path());

      std::string tmpl = (goal_file_.parent_path() / ".goal_XXXXXX").string();
      std::vector<char> tmpl_buf(tmpl.begin(), tmpl.end());
      tmpl_buf.push_back('\0');
      const int tmp_fd = ::mkstemp(tmpl_buf.data());
      if (tmp_fd < 0) {
        throw std::runtime_error("创建临时记点文件失败");
      }
      ::close(tmp_fd);
      const std::filesystem::path tmp_path(tmpl_buf.data());
      try {
        nlohmann::json payload = {
          {"map", map_key_},
          {"pose", {pose.x, pose.y, pose.yaw}}
        };
        {
          std::ofstream out(tmp_path);
          out << payload.dump();
          out.flush();
          if (!out.good()) {
            throw std::runtime_error("写入记点文件失败");
          }
        }
        std::filesystem::rename(tmp_path, goal_file_);
      } catch (...) {
        std::error_code ec;
        std::filesystem::remove(tmp_path, ec);
        throw;
      }

      saved_goal_ = pose;
      goal_ = pose;
      path_.reset();
      publish_path();

      char buf[160];
      std::snprintf(buf, sizeof(buf), "已保存 x=%.3f m, y=%.3f m, yaw=%.1f°",
        pose.x, pose.y, pose.yaw * kRadToDeg);
      resp->success = true;
      resp->message = buf;
      set_state("IDLE", resp->message);
    } catch (const std::exception & e) {
      resp->success = false;
      resp->message = e.what();
    }
  }

  void handle_start(std_srvs::srv::Trigger::Response::SharedPtr resp)
  {
    try {
      if (busy() || action_reserved_) {
        throw std::invalid_argument("已有停车或停稳确认在进行");
      }
      if (!saved_goal_.has_value()) {
        throw std::invalid_argument("先调用 save_goal 记停车点");
      }
      begin_parking(*saved_goal_);
      resp->success = true;
      resp->message = detail_;
    } catch (const std::exception & e) {
      resp->success = false;
      resp->message = e.what();
    }
  }

  void begin_parking(const Pose & goal)
  {
    if (command_pub_->get_subscription_count() == 0) {
      throw std::invalid_argument("等待 /cmd_vel_final 接通速度仲裁");
    }
    if (!is_stopped()) {
      throw std::invalid_argument("等底盘停稳后再开始停车");
    }
    const Pose pose = safe_pose();
    goal_ = goal;
    if (at_goal(pose)) {
      set_state("SUCCEEDED", "车已在目标容差内并停稳。" + error_text(pose));
      return;
    }
    path_ = plan_path(pose, goal, config_.min_turning_radius, config_.max_start_distance);
    publish_path();

    const double now = monotonic_seconds();
    const double len = path_->length();
    const double slow_length = std::min(config_.slowdown_distance, len);
    const double drive_time = (len - slow_length) / config_.max_speed + slow_length / config_.crawl_speed;
    run_deadline_ = now + std::max(40.0, 1.25 * drive_time + 5.0);
    last_tick_ = now;
    progress_at_ = now;
    previous_pose_ = pose;
    progress_ = 0.0;
    progress_mark_ = 0.0;
    commanded_speed_ = 0.0;

    char buf[128];
    std::snprintf(buf, sizeof(buf), "开始跟踪 %.2f m 单向路径", len);
    set_state("RUNNING", buf);
  }

  rclcpp_action::GoalResponse accept_parking(std::shared_ptr<const PrecisionPark::Goal> request)
  {
    if (busy() || action_reserved_ || request->pose.header.frame_id != "map") {
      return rclcpp_action::GoalResponse::REJECT;
    }
    const auto & p = request->pose.pose.position;
    const auto & q = request->pose.pose.orientation;
    const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(norm) ||
        std::abs(norm - 1.0) > 0.01)
    {
      return rclcpp_action::GoalResponse::REJECT;
    }
    action_reserved_ = true;
    action_cancel_ = false;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void execute_parking(const std::shared_ptr<GoalHandlePrecisionPark> & handle)
  {
    const auto & p = handle->get_goal()->pose.pose.position;
    const auto & q = handle->get_goal()->pose.pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    goal_ = Pose{p.x, p.y, yaw};
    action_handle_ = handle;
    handoff_deadline_ = monotonic_seconds() + HANDOFF_TIMEOUT;
    set_state("WAITING", "等待 Nav2 交接和底盘停稳");
  }

  void handle_cancel(std_srvs::srv::Trigger::Response::SharedPtr resp)
  {
    if (busy()) {
      brake("CANCELED", "操作员取消停车");
    }
    resp->success = true;
    resp->message = busy() ? detail_ : "当前没有停车任务";
  }

  void handle_status(std_srvs::srv::Trigger::Response::SharedPtr resp)
  {
    resp->success = true;
    resp->message = state_ + "　" + detail_;
    if (goal_.has_value() && (busy() || state_ == "IDLE")) {
      try {
        resp->message += "。" + error_text(current_pose());
      } catch (const std::exception &) {
        resp->message += "。等待定位";
      }
    }
  }

  void publish_path()
  {
    nav_msgs::msg::Path msg;
    msg.header.frame_id = "map";
    msg.header.stamp = get_clock()->now();
    if (path_.has_value()) {
      msg.poses.reserve(path_->points.size());
      for (const auto & pt : path_->points) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = msg.header;
        ps.pose.position.x = pt.first;
        ps.pose.position.y = pt.second;
        ps.pose.orientation.w = 1.0;
        msg.poses.push_back(std::move(ps));
      }
    }
    preview_pub_->publish(msg);
  }

  bool at_goal(const Pose & pose) const
  {
    const PoseError err = pose_error(pose, *goal_);
    return std::hypot(err.longitudinal, err.lateral) <= config_.position_tolerance &&
      std::abs(err.yaw) <= config_.yaw_tolerance_deg * kDegToRad;
  }

  std::string error_text(const Pose & pose) const
  {
    const PoseError err = pose_error(pose, *goal_);
    char buf[160];
    std::snprintf(buf, sizeof(buf), "纵向 %+.1f cm，横向 %+.1f cm，朝向 %+.1f°",
      err.longitudinal * 100.0, err.lateral * 100.0, err.yaw * kRadToDeg);
    return buf;
  }

  void brake(const std::string & outcome, const std::string & reason)
  {
    if (state_ == "WAITING" || state_ == "RUNNING") {
      stop_since_ = monotonic_seconds();
      brake_outcome_ = outcome;
      set_state("BRAKING", reason);
    } else if (state_ == "BRAKING" && brake_outcome_ == "SUCCEEDED") {
      brake_outcome_ = outcome;
      set_state("BRAKING", reason);
    }
    command_pub_->publish(geometry_msgs::msg::Twist());
  }

  void finish_stop()
  {
    command_pub_->publish(geometry_msgs::msg::Twist());
    if (!is_stopped(stop_since_)) {
      if (state_ == "BRAKING" && stop_since_.has_value() &&
          (monotonic_seconds() - *stop_since_ > 4.0))
      {
        brake_outcome_ = "FAILED";
        set_state("STOP_UNCONFIRMED", "等待底盘停稳反馈，持续发送零速");
      }
      return;
    }
    std::string outcome = brake_outcome_;
    std::string detail = detail_;
    if (outcome == "SUCCEEDED") {
      try {
        const Pose pose = current_pose();
        if (at_goal(pose)) {
          outcome = "SUCCEEDED";
          detail = "停车完成。" + error_text(pose);
        } else {
          outcome = "FAILED";
          detail = "停稳后超出目标容差。" + error_text(pose);
        }
      } catch (const std::exception & e) {
        outcome = "FAILED";
        detail = std::string("已停稳，无法确认停车误差。") + e.what();
      }
    }
    set_state(outcome, detail);
  }

  void tick()
  {
    if (!busy()) {
      return;
    }
    if (action_cancel_ && (state_ == "WAITING" || state_ == "RUNNING" ||
        (state_ == "BRAKING" && brake_outcome_ == "SUCCEEDED")))
    {
      brake("CANCELED", "巡检已取消精停");
    }
    if (state_ == "WAITING") {
      handoff();
      return;
    }
    if (state_ != "RUNNING") {
      finish_stop();
      return;
    }
    try {
      track();
    } catch (const std::exception & e) {
      brake("FAILED", e.what());
    }
  }

  void handoff()
  {
    const double now = monotonic_seconds();
    if (!patrol_locked_ && is_stopped() && (now - last_other_command_ >= FEEDBACK_AGE)) {
      try {
        begin_parking(*goal_);
      } catch (const std::exception & e) {
        set_state("FAILED", e.what());
      }
    } else if (now >= handoff_deadline_) {
      const std::string reason = patrol_locked_
        ? "交接超时，巡航联锁仍保持停车"
        : "交接超时，未确认 Nav2 停车";
      brake("FAILED", reason);
    }
  }

  void track()
  {
    const Pose pose = safe_pose();
    const double now = monotonic_seconds();
    const double dt = now - last_tick_;
    if (now > run_deadline_ || dt > FEEDBACK_AGE) {
      throw std::invalid_argument("停车超时或控制周期中断");
    }
    last_tick_ = now;

    const PoseError step_err = pose_error(pose, previous_pose_);
    if (std::hypot(step_err.longitudinal, step_err.lateral) > 0.15 ||
        std::abs(step_err.yaw) > 15.0 * kDegToRad)
    {
      throw std::invalid_argument("定位出现突变");
    }
    previous_pose_ = pose;

    const auto [progress, deviation] = path_->project(pose);
    progress_ = std::max(progress_, progress);
    const double measured = odom_->twist.twist.linear.x;
    if (deviation > 0.20 || measured < -0.025) {
      throw std::invalid_argument("车辆偏离规划路径或出现反向运动");
    }
    if (progress_ >= progress_mark_ + 0.01) {
      progress_mark_ = progress_;
      progress_at_ = now;
    }
    if (now - progress_at_ > 3.0) {
      throw std::invalid_argument("持续无进展，请核对底盘状态和最低稳定车速");
    }

    const double remaining = path_->length() - progress_;
    const double brake_at = config_.stop_margin +
      braking_distance(measured, config_.braking_delay, config_.braking_deceleration);
    const PoseError goal_err = pose_error(pose, *goal_);
    if (remaining <= brake_at || goal_err.longitudinal >= 0.0) {
      brake("SUCCEEDED", "到达刹停点");
      return;
    }

    const auto target = path_->lookahead(progress_ + config_.lookahead);
    const double curvature = pursuit_curvature(pose, target, config_.min_turning_radius);
    const double desired = approach_speed(
      remaining, config_.max_speed, config_.crawl_speed, config_.slowdown_distance);
    const double speed = std::min(commanded_speed_ + config_.max_acceleration * dt, desired);
    commanded_speed_ = speed;

    geometry_msgs::msg::Twist command;
    command.linear.x = speed;
    command.angular.z = speed * curvature;
    command_pub_->publish(command);
  }

  ParkingConfig config_;
  nlohmann::json map_key_;
  std::filesystem::path goal_file_;

  std::string state_{"IDLE"};
  std::string detail_{"等待记点或开始停车"};
  std::string brake_outcome_{"FAILED"};
  std::optional<Pose> saved_goal_;
  std::optional<Pose> goal_;
  std::optional<Path> path_;

  nav_msgs::msg::Odometry::SharedPtr odom_;
  nav_msgs::msg::Odometry::SharedPtr localization_;
  nav_msgs::msg::Odometry::SharedPtr icp_;
  std::optional<double> still_since_;
  std::optional<double> stop_since_;
  double last_other_command_{-std::numeric_limits<double>::infinity()};
  bool estopped_{true};
  bool patrol_locked_{false};

  bool action_reserved_{false};
  bool action_cancel_{false};
  std::shared_ptr<GoalHandlePrecisionPark> action_handle_;
  double handoff_deadline_{0.0};

  double run_deadline_{0.0};
  double last_tick_{0.0};
  double progress_at_{0.0};
  Pose previous_pose_{};
  double progress_{0.0};
  double progress_mark_{0.0};
  double commanded_speed_{0.0};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr preview_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr loc_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr icp_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr patrol_lock_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr teleop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_goal_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr status_srv_;
  rclcpp_action::Server<PrecisionPark>::SharedPtr parking_server_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace kybot_precision_parking

namespace
{
std::atomic<bool> g_stop_requested{false};

void signal_handler(int)
{
  g_stop_requested.store(true, std::memory_order_relaxed);
}
}  // namespace

int main(int argc, char ** argv)
{
  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);

  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  auto node = std::make_shared<kybot_precision_parking::PrecisionParking>();

  auto shutdown_timer = node->create_wall_timer(
    std::chrono::milliseconds(50),
    [node]() {
      if (g_stop_requested.load(std::memory_order_relaxed)) {
        node->publish_zero_on_shutdown();
        rclcpp::shutdown();
      }
    });

  rclcpp::spin(node);
  if (rclcpp::ok()) {
    node->publish_zero_on_shutdown();
    rclcpp::shutdown();
  }
  return 0;
}

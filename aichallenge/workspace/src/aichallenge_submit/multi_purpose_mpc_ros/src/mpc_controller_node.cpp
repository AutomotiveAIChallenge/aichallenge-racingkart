#include "mpc_controller_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <array>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
constexpr char package_name[] = "multi_purpose_mpc_ros";
// Messages that can be printed every cycle are throttled per kind, about every 5 s as in
// https://docs.autoware.org/main/contributing/coding-guidelines/ros-nodes/console-logging/
constexpr int log_throttle_ms = 5000;
// Inputs whose header stamp is older than this are reported (the control goes on with them).
constexpr double input_timeout = 10.0;  // [s]
// Only the latest samples matter to the V2X tracker (two samples per vehicle).
constexpr std::size_t max_pending_v2x = 2;
constexpr std::size_t stats_window_size = 50;
constexpr int stats_record_count_threshold = 1000;

// Dummy topic names used to show the markers in RViz of the evaluation environment.
constexpr char prediction_dummy_topic[] =
  "/planning/scenario_planning/lane_driving/motion_planning/obstacle_stop_planner/virtual_wall";
constexpr char ref_path_dummy_topic[] =
  "/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/debug/bound";

std::string package_share_directory()
{
  return ament_index_cpp::get_package_share_directory(package_name);
}

std::string read_file(const std::string & path)
{
  std::ifstream stream(path);
  std::stringstream ss;
  ss << stream.rdbuf();
  return ss.str();
}

void log_banner(const rclcpp::Logger & logger, const std::string & message)
{
  RCLCPP_WARN(logger, "------------------------------------");
  RCLCPP_WARN(logger, "%s", message.c_str());
  RCLCPP_WARN(logger, "------------------------------------");
}
}  // namespace

bool is_stale(const rclcpp::Time & stamp, const rclcpp::Time & now, const double timeout)
{
  return (now - stamp).seconds() > timeout;
}

MpcControllerNode::MpcControllerNode(const rclcpp::NodeOptions & options)
: Node("mpc_controller", options), stats_(stats_window_size, stats_record_count_threshold)
{
  const bool use_obstacle_avoidance = declare_parameter<bool>("use_obstacle_avoidance", false);
  use_stats_ = declare_parameter<bool>("use_stats", false);
  config_path_ = declare_parameter<std::string>("config_path");

  RCLCPP_INFO(
    get_logger(), "\n----- %s -----\n%s\n-----------------------",
    std::filesystem::path(config_path_).filename().c_str(), read_file(config_path_).c_str());
  config_ = load_config(config_path_, use_obstacle_avoidance);
  map_.emplace(load_occupancy_grid_map(package_share_directory() + "/" + config_.map_yaml_path));
  if (use_obstacle_avoidance) {
    // The OGM-based avoidance works with the trajectory input but has not been tested on the
    // track yet.
    RCLCPP_WARN(get_logger(), "obstacle avoidance with the trajectory input is not tested yet");
  }
  if (config_.save_config) {
    save_config();
  }

  declare_tuning_parameters();
  create_publishers_and_subscriptions();

  if (get_parameter("use_sim_time").as_bool()) {
    log_banner(get_logger(), "use_sim_time is enabled!");
  }
  if (use_obstacle_avoidance) {
    log_banner(get_logger(), "USE_OBSTACLE_AVOIDANCE is enabled!");
  }
}

void MpcControllerNode::declare_tuning_parameters()
{
  const MpcControllerConfig & c = config_.controller;
  declare_parameter<double>("v_max", c.v_max_kmh);
  declare_parameter<double>("steering_tire_angle_gain_var", c.steering_tire_angle_gain_var);
  for (std::size_t i = 0; i < c.q.size(); ++i) {
    declare_parameter<double>("Q" + std::to_string(i), c.q[i]);
  }
  for (std::size_t i = 0; i < c.r.size(); ++i) {
    declare_parameter<double>("R" + std::to_string(i), c.r[i]);
  }
  for (std::size_t i = 0; i < c.qn.size(); ++i) {
    declare_parameter<double>("QN" + std::to_string(i), c.qn[i]);
  }
  declare_parameter<double>("ay_max", c.ay_max);
  declare_parameter<double>("accel_low_pass_gain", c.accel_low_pass_gain);
  declare_parameter<double>("steer_low_pass_gain", c.steer_low_pass_gain);
  declare_parameter<int>("wp_id_offset", c.wp_id_offset);

  parameter_callback_ =
    add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & parameters) {
      return on_parameters(parameters);
    });
}

rcl_interfaces::msg::SetParametersResult MpcControllerNode::on_parameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  TuningUpdate update;
  std::vector<const rclcpp::Parameter *> updated;
  for (const auto & p : parameters) {
    const std::string & name = p.get_name();
    if (name == "wp_id_offset" && p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      update.wp_id_offset = static_cast<int>(p.as_int());
    } else if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
      continue;
    } else if (name == "v_max") {
      update.v_max_kmh = p.as_double();
    } else if (name == "steering_tire_angle_gain_var") {
      update.steering_tire_angle_gain_var = p.as_double();
    } else if (name == "Q0" || name == "Q1" || name == "Q2") {
      update.q[static_cast<std::size_t>(name[1] - '0')] = p.as_double();
    } else if (name == "R0" || name == "R1") {
      update.r[static_cast<std::size_t>(name[1] - '0')] = p.as_double();
    } else if (name == "QN0" || name == "QN1" || name == "QN2") {
      update.qn[static_cast<std::size_t>(name[2] - '0')] = p.as_double();
    } else if (name == "ay_max") {
      update.ay_max = p.as_double();
    } else if (name == "accel_low_pass_gain") {
      update.accel_low_pass_gain = p.as_double();
    } else if (name == "steer_low_pass_gain") {
      update.steer_low_pass_gain = p.as_double();
    } else {
      continue;
    }
    updated.push_back(&p);
  }
  if (const std::optional<std::string> reason = find_invalid_tuning(update)) {
    // ROS 2 keeps the current values of all the parameters of this request and returns the
    // reason to the caller (e.g. ros2 param set).
    result.successful = false;
    result.reason = *reason;
    return result;
  }
  for (const rclcpp::Parameter * p : updated) {
    RCLCPP_WARN(
      get_logger(), "%s was updated to '%s'", p->get_name().c_str(), p->value_to_string().c_str());
  }
  // Also kept in the config, so that a change made before the controller is created (before the
  // odometry and the trajectory arrive) is used when it is created.
  apply_tuning(config_.controller, update);
  if (controller_) {
    controller_->update_tuning(update);
  }
  return result;
}

void MpcControllerNode::create_publishers_and_subscriptions()
{
  pub_command_ = create_publisher<AckermannControlCommand>("/control/command/control_cmd", 1);
  pub_command_raw_ =
    create_publisher<AckermannControlCommand>("/control/command/control_cmd_raw", 1);
  pub_prediction_ = create_publisher<MarkerArray>("/mpc/prediction", 1);
  pub_prediction_dummy_ = create_publisher<MarkerArray>(prediction_dummy_topic, 1);
  const auto latching_qos = rclcpp::QoS(1).transient_local();
  pub_ref_path_ = create_publisher<MarkerArray>("/mpc/ref_path", latching_qos);
  pub_ref_path_dummy_ = create_publisher<MarkerArray>(ref_path_dummy_topic, latching_qos);

  sub_odometry_ = create_subscription<Odometry>(
    "/localization/kinematic_state", 1,
    [this](const Odometry::ConstSharedPtr msg) { odometry_ = msg; });
  sub_control_mode_request_ = create_subscription<std_msgs::msg::Bool>(
    "control/control_mode_request_topic", 1,
    [this](const std_msgs::msg::Bool::ConstSharedPtr msg) { on_control_mode_request(msg); });
  // simple_trajectory_generator publishes with BEST_EFFORT / KEEP_LAST(1).
  sub_trajectory_ = create_subscription<Trajectory>(
    "planning/scenario_planning/trajectory", rclcpp::QoS(1).best_effort(),
    [this](const Trajectory::ConstSharedPtr msg) { trajectory_ = msg; });
  sub_stop_request_ = create_subscription<std_msgs::msg::Empty>(
    "/control/mpc/stop_request", 1,
    [this](const std_msgs::msg::Empty::ConstSharedPtr msg) { on_stop_request(msg); });
  if (config_.controller.use_obstacle_avoidance) {
    sub_v2x_ = create_subscription<V2XVehiclePositionArray>(
      "/v2x/vehicle_positions", 1,
      [this](const V2XVehiclePositionArray::ConstSharedPtr msg) { on_v2x(msg); });
  }

  const auto period = std::chrono::duration<double>(1.0 / config_.controller.control_rate);
  timer_ = rclcpp::create_timer(
    this, get_clock(), std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    [this]() { on_timer(); });
}

void MpcControllerNode::save_config() const
{
  const std::time_t now = std::time(nullptr);
  std::array<char, 32> stamp{};
  std::strftime(stamp.data(), stamp.size(), "%Y%m%d_%H%M%S", std::localtime(&now));
  const std::filesystem::path dst_dir =
    std::filesystem::path(package_share_directory()) / "log" / stamp.data();
  std::filesystem::create_directories(dst_dir);
  std::filesystem::copy_file(
    config_path_, dst_dir / "config.yaml", std::filesystem::copy_options::overwrite_existing);
}

void MpcControllerNode::on_timer()
{
  const rclcpp::Time now = get_clock()->now();
  if (!controller_) {
    try_create_controller(now);
    return;
  }

  if (use_stats_) {
    if (const auto lines = stats_.record(ExecutionStats::Clock::now())) {
      for (const auto & line : *lines) {
        RCLCPP_INFO(get_logger(), "%s", line.c_str());
      }
    }
  }
  const rclcpp::Time odometry_stamp(odometry_->header.stamp);
  if (is_stale(odometry_stamp, now, input_timeout)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), log_throttle_ms,
      "odometry is %.1f s old; the MPC keeps using it", (now - odometry_stamp).seconds());
  }
  const rclcpp::Time trajectory_stamp(trajectory_->header.stamp);
  if (is_stale(trajectory_stamp, now, input_timeout)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), log_throttle_ms,
      "trajectory is %.1f s old; the MPC keeps using it", (now - trajectory_stamp).seconds());
  }
  const auto start = ExecutionStats::Clock::now();
  const ControlResult result = controller_->run(*odometry_, *trajectory_, now, control_enabled_);
  stats_.add_execution_time(
    "control", std::chrono::duration<double>(ExecutionStats::Clock::now() - start).count());

  publish(result);
  write_logs(result.log_messages);
}

bool MpcControllerNode::try_create_controller(const rclcpp::Time & now)
{
  if (!odometry_ || !trajectory_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), log_throttle_ms, "waiting for %s",
      !odometry_ ? "odometry" : "trajectory");
    return false;
  }
  controller_ = MpcController::create(config_.controller, *map_, *trajectory_, *odometry_, now);
  if (!controller_) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), log_throttle_ms,
      "cannot build the reference path from the received trajectory");
    return false;
  }
  for (const auto & msg : pending_v2x_) {
    write_logs(controller_->update_v2x(*msg));
  }
  pending_v2x_.clear();

  const MarkerArray ref_path = controller_->create_reference_path_marker();
  pub_ref_path_->publish(ref_path);
  pub_ref_path_dummy_->publish(ref_path);
  RCLCPP_INFO(get_logger(), "MPC controller started");
  return true;
}

void MpcControllerNode::publish(const ControlResult & result)
{
  pub_command_raw_->publish(result.command_raw);
  pub_command_->publish(result.command);
  if (result.prediction_marker) {
    pub_prediction_->publish(*result.prediction_marker);
    pub_prediction_dummy_->publish(*result.prediction_marker);
  }
}

void MpcControllerNode::write_logs(const std::vector<LogMessage> & log_messages)
{
  for (const auto & message : log_messages) {
    write_log(message);
  }
}

void MpcControllerNode::write_log(const LogMessage & message)
{
  // RCLCPP_*_THROTTLE keeps one state per call site, so each kind has its own call site to keep a
  // message repeated every cycle from hiding the other messages. Do not merge the cases even when
  // they have the same level.
  const char * text = message.text.c_str();
  switch (message.kind) {
    case LogMessageKind::PathRebuildFailed:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), log_throttle_ms, "%s", text);
      break;
    case LogMessageKind::SafetyMarginRelaxed:
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), log_throttle_ms, "%s", text);
      break;
    case LogMessageKind::NoControlSignal:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), log_throttle_ms, "%s", text);
      break;
    case LogMessageKind::SolvedAfterInfeasible:
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), log_throttle_ms, "%s", text);
      break;
    case LogMessageKind::NoFreeSegment:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), log_throttle_ms, "%s", text);
      break;
    case LogMessageKind::InfeasiblePath:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), log_throttle_ms, "%s", text);
      break;
    case LogMessageKind::V2xPositionJump:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), log_throttle_ms, "%s", text);
      break;
    case LogMessageKind::V2xVelocityTooHigh:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), log_throttle_ms, "%s", text);
      break;
    case LogMessageKind::QpSolverFailed:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), log_throttle_ms, "%s", text);
      break;
    case LogMessageKind::QpSolutionInaccurate:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), log_throttle_ms, "%s", text);
      break;
  }
}

void MpcControllerNode::on_v2x(const V2XVehiclePositionArray::ConstSharedPtr msg)
{
  if (controller_) {
    write_logs(controller_->update_v2x(*msg));
    return;
  }
  pending_v2x_.push_back(msg);
  if (pending_v2x_.size() > max_pending_v2x) {
    pending_v2x_.pop_front();
  }
}

void MpcControllerNode::on_stop_request(const std_msgs::msg::Empty::ConstSharedPtr /*msg*/)
{
  if (control_enabled_) {
    RCLCPP_WARN(get_logger(), "Stop request received");
    control_enabled_ = false;
  }
}

void MpcControllerNode::on_control_mode_request(const std_msgs::msg::Bool::ConstSharedPtr msg)
{
  if (msg->data && !control_enabled_) {
    RCLCPP_INFO(get_logger(), "Control mode request received");
    control_enabled_ = true;
  }
}

}  // namespace multi_purpose_mpc_ros

RCLCPP_COMPONENTS_REGISTER_NODE(multi_purpose_mpc_ros::MpcControllerNode)

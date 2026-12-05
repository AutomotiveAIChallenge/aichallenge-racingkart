#include "mpc_controller.hpp"

#include "message_conversion.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

namespace multi_purpose_mpc_ros
{
namespace
{
// Gain from the velocity error to the acceleration command.
constexpr double velocity_feedback_gain = 100.0;
// The reference path is rebuilt from the latest trajectory every this number of cycles.
constexpr int path_rebuild_interval = 100;
// After a stop request, the velocity command becomes 0 when it has decreased below this [m/s].
constexpr double stop_velocity_threshold = 0.5;
// Margin added to the corridor used to select the V2X obstacles [m].
constexpr double corridor_margin = 0.5;

double kmh_to_m_per_sec(const double kmh)
{
  return kmh / 3.6;
}

MpcParams create_mpc_params(const MpcControllerConfig & config)
{
  const double delta_max = config.delta_max_deg * (pi / 180.0);
  MpcParams params;
  params.horizon = config.horizon;
  params.qp.q = config.q;
  params.qp.r = config.r;
  params.qp.qn = config.qn;
  params.qp.v_max = kmh_to_m_per_sec(config.v_max_kmh);
  params.qp.kappa_max = std::tan(delta_max) / config.wheel_base;
  params.qp.ay_max = config.ay_max;
  // The steering command is multiplied by the gain before the vehicle applies its steering rate
  // limit, so the MPC uses the rate limit divided by the gain.
  params.qp.max_steering_rate = config.steer_rate_max / config.steering_tire_angle_gain_var;
  params.wp_id_offset = config.wp_id_offset;
  params.use_obstacle_avoidance = config.use_obstacle_avoidance;
  params.qp.use_max_kappa_pred = config.use_max_kappa_pred;
  params.qp.follow_center_of_drivable_area = config.follow_center_of_drivable_area;
  params.wheel_base = config.wheel_base;
  params.vehicle_width = config.vehicle_width;
  params.control_period = 1.0 / config.control_rate;
  return params;
}

// Times from now [s] at which the positions of the V2X vehicles are predicted: N times spread
// evenly from 0 to N / control_rate seconds.
std::vector<double> create_v2x_prediction_times(const MpcControllerConfig & config)
{
  const double last_time = config.horizon / config.control_rate;
  std::vector<double> times;
  for (int k = 0; k < config.horizon; ++k) {
    times.push_back(k * last_time / std::max(config.horizon - 1, 1));
  }
  return times;
}

}  // namespace

std::optional<MpcController> MpcController::create(
  const MpcControllerConfig & config, OccupancyGridMap map,
  const autoware_auto_planning_msgs::msg::Trajectory & trajectory,
  const nav_msgs::msg::Odometry & odometry, const rclcpp::Time & stamp)
{
  std::optional<ReferencePath> path = create_reference_path(map, trajectory, config.reference_path);
  if (!path) {
    return std::nullopt;
  }
  MpcController controller(
    config, std::move(map), std::move(*path), trajectory.header.frame_id, stamp);
  controller.set_vehicle_pose(odometry_to_pose(odometry));
  return controller;
}

MpcController::MpcController(
  const MpcControllerConfig & config, OccupancyGridMap map, ReferencePath path,
  std::string frame_id, const rclcpp::Time & stamp)
: config_(config),
  map_(std::move(map)),
  path_(std::move(path)),
  frame_id_(std::move(frame_id)),
  mpc_(create_mpc_params(config)),
  v2x_tracker_(config.v_max_safety, config.position_jump_threshold),
  v2x_prediction_times_(create_v2x_prediction_times(config)),
  last_time_(stamp)
{
}

ControlResult MpcController::run(
  const nav_msgs::msg::Odometry & odometry,
  const autoware_auto_planning_msgs::msg::Trajectory & trajectory, const rclcpp::Time & stamp,
  const bool control_enabled)
{
  ControlResult result;
  const double dt = static_cast<double>((stamp - last_time_).nanoseconds()) / 1e9;
  last_time_ = stamp;
  ++cycle_count_;

  if (cycle_count_ % path_rebuild_interval == 0) {
    PathRebuildResult rebuild = rebuild_reference_path(trajectory);
    result.path_rebuilt = rebuild.rebuilt;
    if (rebuild.log_message) {
      result.log_messages.push_back(std::move(*rebuild.log_message));
    }
  }
  if (config_.use_obstacle_avoidance && obstacles_updated_) {
    redraw_obstacles();
  }

  set_vehicle_pose(odometry_to_pose(odometry));
  result.mpc = mpc_.compute_control(path_, map_, state_);

  const double vehicle_speed = odometry.twist.twist.linear.x;
  ShapedCommand shaped = shape_command(result.mpc, vehicle_speed, dt, control_enabled);
  if (shaped.log_message) {
    result.log_messages.push_back(std::move(*shaped.log_message));
  }
  const Command & command = shaped.command;
  result.command_raw = create_command(stamp, command.speed, command.steering, command.acceleration);
  // The steering gain compensates the steering characteristics of the vehicle (also in AWSIM,
  // whose actuation converter takes the gain into account).
  result.command = create_command(
    stamp, command.speed, command.steering * config_.steering_tire_angle_gain_var,
    command.acceleration);

  // About every 0.25 s, and every cycle when the control rate is below 4 Hz.
  const int marker_period = std::max(1, static_cast<int>(config_.control_rate / 4));
  if (result.mpc.prediction && cycle_count_ % marker_period == 0) {
    result.prediction_marker = create_prediction_marker(*result.mpc.prediction, frame_id_);
  }
  const std::vector<LogMessage> & mpc_logs = result.mpc.log_messages;
  result.log_messages.insert(result.log_messages.end(), mpc_logs.begin(), mpc_logs.end());
  return result;
}

MpcController::ShapedCommand MpcController::shape_command(
  const MpcResult & mpc_result, const double vehicle_speed, const double dt,
  const bool control_enabled)
{
  Command command;
  command.speed = mpc_result.v;
  if (!control_enabled) {
    // After a stop request, decrease the previous velocity command with a_min.
    const double v_max = kmh_to_m_per_sec(config_.v_max_kmh);
    command.speed = (last_speed_ < stop_velocity_threshold)
                      ? 0.0
                      : std::clamp(last_speed_ + config_.a_min * dt, 0.0, v_max);
  }
  // The acceleration follows the velocity command: the error times a gain, within the limits.
  const double acceleration = std::clamp(
    velocity_feedback_gain * (command.speed - vehicle_speed), config_.a_min, config_.a_max);
  // First-order low-pass filters (the gain 1 does not filter).
  command.acceleration =
    last_acceleration_ + (acceleration - last_acceleration_) * config_.accel_low_pass_gain;
  command.steering =
    last_steering_ + (mpc_result.steering - last_steering_) * config_.steer_low_pass_gain;

  ShapedCommand shaped;
  const bool command_is_finite = std::isfinite(command.speed) && std::isfinite(command.steering) &&
                                 std::isfinite(command.acceleration);
  if (!command_is_finite) {
    // A NaN or an infinite value (e.g. from a NaN in the odometry) must not be sent to the
    // vehicle. It must not be kept as the previous command either: the low-pass filters would
    // never get rid of it. A stop command is sent instead: decelerate with a_min and keep the
    // steering of the previous cycle.
    command.speed = 0.0;
    command.steering = last_steering_;
    command.acceleration = config_.a_min;
    shaped.log_message = LogMessage{
      LogMessageKind::CommandNotFinite,
      "the command is NaN or infinite; a stop command is sent instead"};
  }
  last_speed_ = command.speed;
  last_steering_ = command.steering;
  last_acceleration_ = command.acceleration;
  shaped.command = command;
  return shaped;
}

PathRebuildResult MpcController::rebuild_reference_path(
  const autoware_auto_planning_msgs::msg::Trajectory & trajectory)
{
  if (config_.use_obstacle_avoidance) {
    // Build the static corridor on the map without obstacles. run() draws the obstacles again
    // after this function (obstacles_updated_).
    map_.reset();
    obstacles_updated_ = true;
  }
  std::optional<ReferencePath> path =
    create_reference_path(map_, trajectory, config_.reference_path);
  if (!path) {
    return {
      false, LogMessage{
               LogMessageKind::PathRebuildFailed,
               "failed to rebuild the reference path from the trajectory"}};
  }
  path_ = std::move(*path);
  frame_id_ = trajectory.header.frame_id;
  set_vehicle_pose(state_.pose);
  return {true, std::nullopt};
}

void MpcController::set_vehicle_pose(const Pose2d & pose)
{
  state_.pose = pose;
  state_.wp_id = find_closest_waypoint(path_, pose.x, pose.y);
}

void MpcController::redraw_obstacles()
{
  obstacles_updated_ = false;
  map_.reset();
  map_.add_obstacles(filter_obstacles_to_corridor(dynamic_obstacles_));
}

std::vector<Obstacle> MpcController::filter_obstacles_to_corridor(
  const std::vector<Obstacle> & obstacles) const
{
  // Keep only the obstacles near the reference path so that obstacles outside the corridor do
  // not narrow or invert it.
  const double threshold =
    config_.reference_path.max_width / 2.0 + config_.vehicle_radius + corridor_margin;
  const double threshold_sq = threshold * threshold;
  std::vector<Obstacle> kept;
  for (const auto & obstacle : obstacles) {
    double min_d2 = std::numeric_limits<double>::infinity();
    for (const auto & wp : path_.waypoints()) {
      const double dx = wp.x - obstacle.cx;
      const double dy = wp.y - obstacle.cy;
      min_d2 = std::min(min_d2, dx * dx + dy * dy);
    }
    if (min_d2 <= threshold_sq) {
      kept.push_back(obstacle);
    }
  }
  return kept;
}

std::vector<LogMessage> MpcController::update_v2x(
  const v2x_msgs::msg::V2XVehiclePositionArray & msg)
{
  std::vector<LogMessage> log_messages = v2x_tracker_.update(msg);
  dynamic_obstacles_ = predictions_to_obstacles(
    v2x_tracker_.predict_all(v2x_prediction_times_), config_.vehicle_radius);
  obstacles_updated_ = true;
  return log_messages;
}

void MpcController::update_tuning(const MpcControllerConfig & config)
{
  // The MPC parameters are computed again from the config, as when the controller is created.
  // v_max is an upper limit only: the reference velocity keeps coming from the trajectory.
  config_ = config;
  mpc_.set_params(create_mpc_params(config_));
}

visualization_msgs::msg::MarkerArray MpcController::create_reference_path_marker() const
{
  return reference_path_to_marker(path_, frame_id_);
}

}  // namespace multi_purpose_mpc_ros

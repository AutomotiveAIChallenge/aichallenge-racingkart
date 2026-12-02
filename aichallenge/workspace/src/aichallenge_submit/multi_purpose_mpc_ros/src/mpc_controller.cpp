#include "mpc_controller.hpp"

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
constexpr double steering_tire_rotation_rate = 2.0;
// The reference path is rebuilt from the latest trajectory every this number of cycles.
constexpr int path_rebuild_interval = 100;
constexpr double stop_velocity_threshold = 0.5;
// Margin added to the corridor used to select the V2X obstacles [m].
constexpr double corridor_margin = 0.5;

double kmh_to_m_per_sec(const double kmh)
{
  return kmh / 3.6;
}

MpcSolverParams create_solver_params(const MpcControllerConfig & config)
{
  const double delta_max = config.delta_max_deg * (pi / 180.0);
  MpcSolverParams params;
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
  params.wheel_base = config.wheel_base;
  params.vehicle_width = config.vehicle_width;
  params.qp.ts = 1.0 / config.control_rate;
  return params;
}

// Times of the V2X predictions: N samples over N / control_rate seconds.
std::vector<double> create_v2x_t_samples(const MpcControllerConfig & config)
{
  const double t_horizon = config.horizon / config.control_rate;
  std::vector<double> t_samples;
  for (int k = 0; k < config.horizon; ++k) {
    t_samples.push_back(k * t_horizon / std::max(config.horizon - 1, 1));
  }
  return t_samples;
}

Pose2d to_pose(const nav_msgs::msg::Odometry & odometry)
{
  const auto & p = odometry.pose.pose;
  return Pose2d{
    p.position.x, p.position.y,
    yaw_from_quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)};
}

autoware_auto_control_msgs::msg::AckermannControlCommand create_command(
  const rclcpp::Time & stamp, const double speed, const double steering, const double acc)
{
  autoware_auto_control_msgs::msg::AckermannControlCommand msg;
  msg.stamp = stamp;
  msg.lateral.stamp = stamp;
  msg.lateral.steering_tire_angle = static_cast<float>(steering);
  msg.lateral.steering_tire_rotation_rate = static_cast<float>(steering_tire_rotation_rate);
  msg.longitudinal.stamp = stamp;
  msg.longitudinal.speed = static_cast<float>(speed);
  msg.longitudinal.acceleration = static_cast<float>(acc);
  return msg;
}

visualization_msgs::msg::MarkerArray create_prediction_marker(
  const std::vector<Point2d> & prediction, const std::string & frame_id)
{
  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker base;
  base.header.frame_id = frame_id;
  base.ns = "mpc_pred";
  base.type = visualization_msgs::msg::Marker::SPHERE;
  base.action = visualization_msgs::msg::Marker::ADD;
  base.scale.x = 0.5;
  base.scale.y = 0.5;
  base.scale.z = 0.5;
  base.color.r = 0.0F;
  base.color.g = 156.0F / 255.0F;
  base.color.b = 209.0F / 255.0F;
  base.color.a = 1.0F;
  for (std::size_t i = 0; i < prediction.size(); ++i) {
    visualization_msgs::msg::Marker m = base;
    m.id = static_cast<int>(i);
    m.pose.position.x = prediction[i].x;
    m.pose.position.y = prediction[i].y;
    markers.markers.push_back(m);
  }
  return markers;
}
}  // namespace

double yaw_from_quaternion(const double x, const double y, const double z, const double w)
{
  const double sqx = x * x;
  const double sqy = y * y;
  const double sqz = z * z;
  const double sqw = w * w;
  const double sarg = -2 * (x * z - w * y) / (sqx + sqy + sqz + sqw);
  if (sarg <= -0.99999) {
    return -2. * std::atan2(y, x);
  }
  if (sarg >= 0.99999) {
    return 2. * std::atan2(y, x);
  }
  return std::atan2(2. * (x * y + w * z), sqw + sqx - sqy - sqz);
}

std::optional<ReferencePath> create_reference_path(
  const OccupancyGridMap & map, const autoware_auto_planning_msgs::msg::Trajectory & trajectory,
  const ReferencePathParams & params)
{
  std::vector<double> x;
  std::vector<double> y;
  std::vector<double> v;
  for (const auto & p : trajectory.points) {
    x.push_back(p.pose.position.x);
    y.push_back(p.pose.position.y);
    v.push_back(p.longitudinal_velocity_mps);
  }
  return ReferencePath::create(map, x, y, v, params);
}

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
  controller.set_vehicle_pose(to_pose(odometry));
  return controller;
}

MpcController::MpcController(
  const MpcControllerConfig & config, OccupancyGridMap map, ReferencePath path,
  std::string frame_id, const rclcpp::Time & stamp)
: config_(config),
  map_(std::move(map)),
  path_(std::move(path)),
  frame_id_(std::move(frame_id)),
  solver_(create_solver_params(config)),
  v2x_tracker_(config.v_max_safety, config.position_jump_threshold),
  v2x_t_samples_(create_v2x_t_samples(config)),
  decel_v_max_(kmh_to_m_per_sec(config.v_max_kmh)),
  last_t_(stamp)
{
  if (!config_.use_obstacle_avoidance) {
    solver_.update_simple_path_constraints(path_);
  }
}

ControlResult MpcController::run(
  const nav_msgs::msg::Odometry & odometry,
  const autoware_auto_planning_msgs::msg::Trajectory & trajectory, const rclcpp::Time & stamp,
  const bool control_enabled)
{
  ControlResult result;
  const double dt = static_cast<double>((stamp - last_t_).nanoseconds()) / 1e9;
  last_t_ = stamp;
  ++loop_;

  if (loop_ % path_rebuild_interval == 0) {
    PathRebuildResult rebuild = rebuild_reference_path(trajectory);
    result.path_rebuilt = rebuild.rebuilt;
    if (rebuild.log_message) {
      result.log_messages.push_back(std::move(*rebuild.log_message));
    }
  }
  if (config_.use_obstacle_avoidance && obstacles_updated_) {
    redraw_obstacles();
  }

  const double v = odometry.twist.twist.linear.x;
  set_vehicle_pose(to_pose(odometry));
  result.solver = solver_.solve(path_, map_, state_);
  double speed = result.solver.v;
  double steering = result.solver.steering;

  // Decelerate with a_min after a stop request.
  if (!control_enabled) {
    const double last_v_cmd = last_u_[0];
    speed = (last_v_cmd < stop_velocity_threshold)
              ? 0.0
              : std::clamp(last_v_cmd + config_.a_min * dt, 0.0, decel_v_max_);
  }

  double acc = std::clamp(velocity_feedback_gain * (speed - v), config_.a_min, config_.a_max);
  acc = last_acc_ + (acc - last_acc_) * config_.accel_low_pass_gain;
  steering = last_u_[1] + (steering - last_u_[1]) * config_.steer_low_pass_gain;
  last_acc_ = acc;
  last_u_ = {speed, steering};

  result.command_raw = create_command(stamp, speed, steering, acc);
  // The steering gain compensates the steering characteristics of the vehicle (also in AWSIM,
  // whose actuation converter takes the gain into account).
  result.command =
    create_command(stamp, speed, steering * config_.steering_tire_angle_gain_var, acc);

  // About every 0.25 s, and every cycle when the control rate is below 4 Hz.
  const int marker_period = std::max(1, static_cast<int>(config_.control_rate / 4));
  if (result.solver.prediction && loop_ % marker_period == 0) {
    result.prediction_marker = create_prediction_marker(*result.solver.prediction, frame_id_);
  }
  const std::vector<LogMessage> & solver_logs = result.solver.log_messages;
  result.log_messages.insert(result.log_messages.end(), solver_logs.begin(), solver_logs.end());
  return result;
}

PathRebuildResult MpcController::rebuild_reference_path(
  const autoware_auto_planning_msgs::msg::Trajectory & trajectory)
{
  if (config_.use_obstacle_avoidance) {
    // Build the static corridor on the map without obstacles. The obstacles are drawn again
    // below.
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
  if (!config_.use_obstacle_avoidance) {
    solver_.update_simple_path_constraints(path_);
  }
  frame_id_ = trajectory.header.frame_id;
  set_vehicle_pose(state_.pose);
  return {true, std::nullopt};
}

void MpcController::set_vehicle_pose(const Pose2d & pose)
{
  const PathPosition position = locate_on_path(path_, pose);
  state_.pose = pose;
  state_.s = position.s;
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
  dynamic_obstacles_ =
    predictions_to_obstacles(v2x_tracker_.predict_all(v2x_t_samples_), config_.vehicle_radius);
  obstacles_updated_ = true;
  return log_messages;
}

void apply_tuning(MpcControllerConfig & config, const TuningUpdate & update)
{
  if (update.v_max_kmh) {
    config.v_max_kmh = *update.v_max_kmh;
  }
  if (update.steering_tire_angle_gain_var) {
    config.steering_tire_angle_gain_var = *update.steering_tire_angle_gain_var;
  }
  for (std::size_t i = 0; i < update.q.size(); ++i) {
    if (update.q[i]) {
      config.q[i] = *update.q[i];
    }
  }
  for (std::size_t i = 0; i < update.r.size(); ++i) {
    if (update.r[i]) {
      config.r[i] = *update.r[i];
    }
  }
  for (std::size_t i = 0; i < update.qn.size(); ++i) {
    if (update.qn[i]) {
      config.qn[i] = *update.qn[i];
    }
  }
  if (update.ay_max) {
    config.ay_max = *update.ay_max;
  }
  if (update.accel_low_pass_gain) {
    config.accel_low_pass_gain = *update.accel_low_pass_gain;
  }
  if (update.steer_low_pass_gain) {
    config.steer_low_pass_gain = *update.steer_low_pass_gain;
  }
  if (update.wp_id_offset) {
    config.wp_id_offset = *update.wp_id_offset;
  }
}

void MpcController::update_tuning(const TuningUpdate & update)
{
  MpcSolverParams params = solver_.params();
  if (update.v_max_kmh) {
    // v_max is an upper limit only: the reference velocity keeps coming from the trajectory.
    decel_v_max_ = kmh_to_m_per_sec(*update.v_max_kmh);
    params.qp.v_max = kmh_to_m_per_sec(*update.v_max_kmh);
  }
  if (update.steering_tire_angle_gain_var) {
    config_.steering_tire_angle_gain_var = *update.steering_tire_angle_gain_var;
    // The rate limit of the MPC depends on the gain (see create_solver_params).
    params.qp.max_steering_rate = config_.steer_rate_max / config_.steering_tire_angle_gain_var;
  }
  for (std::size_t i = 0; i < update.q.size(); ++i) {
    if (update.q[i]) {
      params.qp.q[i] = *update.q[i];
    }
  }
  for (std::size_t i = 0; i < update.r.size(); ++i) {
    if (update.r[i]) {
      params.qp.r[i] = *update.r[i];
    }
  }
  for (std::size_t i = 0; i < update.qn.size(); ++i) {
    if (update.qn[i]) {
      params.qp.qn[i] = *update.qn[i];
    }
  }
  if (update.ay_max) {
    params.qp.ay_max = *update.ay_max;
  }
  if (update.accel_low_pass_gain) {
    config_.accel_low_pass_gain = *update.accel_low_pass_gain;
  }
  if (update.steer_low_pass_gain) {
    config_.steer_low_pass_gain = *update.steer_low_pass_gain;
  }
  if (update.wp_id_offset) {
    params.wp_id_offset = *update.wp_id_offset;
  }
  solver_.set_params(params);
}

visualization_msgs::msg::MarkerArray MpcController::create_reference_path_marker() const
{
  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker base;
  base.header.frame_id = frame_id_;
  base.ns = "ref_path";
  base.type = visualization_msgs::msg::Marker::LINE_STRIP;
  base.action = visualization_msgs::msg::Marker::ADD;
  base.scale.x = 0.2;
  base.color.r = 0.0F;
  base.color.g = 0.0F;
  base.color.b = 1.0F;
  base.color.a = 0.7F;
  const auto & waypoints = path_.waypoints();
  for (std::size_t i = 0; i + 1 < waypoints.size(); ++i) {
    visualization_msgs::msg::Marker m = base;
    m.id = static_cast<int>(i);
    geometry_msgs::msg::Point start;
    start.x = waypoints[i].x;
    start.y = waypoints[i].y;
    geometry_msgs::msg::Point end;
    end.x = waypoints[i + 1].x;
    end.y = waypoints[i + 1].y;
    m.points.push_back(start);
    m.points.push_back(end);
    markers.markers.push_back(m);
  }
  return markers;
}

}  // namespace multi_purpose_mpc_ros

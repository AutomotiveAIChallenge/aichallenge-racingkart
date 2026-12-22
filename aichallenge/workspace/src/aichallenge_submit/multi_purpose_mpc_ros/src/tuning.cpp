#include "tuning.hpp"

#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

namespace multi_purpose_mpc_ros
{
namespace
{
// NaN and infinity are never valid: an infinite weight makes the commands NaN.
bool is_zero_or_more(const double value)
{
  return std::isfinite(value) && value >= 0.0;
}

bool is_more_than_zero(const double value)
{
  return std::isfinite(value) && value > 0.0;
}

bool is_from_zero_to_one(const double value)
{
  return value >= 0.0 && value <= 1.0;
}
}  // namespace

void declare_tuning_parameters(rclcpp::Node & node, MpcControllerConfig & config)
{
  // The value of the config is the default. A value given at startup (<param> in a launch file or
  // --ros-args -p) replaces it and is written into the config, so that the controller uses the
  // value the parameter shows.
  config.v_max_kmh = node.declare_parameter<double>("v_max", config.v_max_kmh);
  config.steering_tire_angle_gain_var = node.declare_parameter<double>(
    "steering_tire_angle_gain_var", config.steering_tire_angle_gain_var);
  config.q[0] = node.declare_parameter<double>("Q0", config.q[0]);
  config.q[1] = node.declare_parameter<double>("Q1", config.q[1]);
  config.q[2] = node.declare_parameter<double>("Q2", config.q[2]);
  config.r[0] = node.declare_parameter<double>("R0", config.r[0]);
  config.r[1] = node.declare_parameter<double>("R1", config.r[1]);
  config.qn[0] = node.declare_parameter<double>("QN0", config.qn[0]);
  config.qn[1] = node.declare_parameter<double>("QN1", config.qn[1]);
  config.qn[2] = node.declare_parameter<double>("QN2", config.qn[2]);
  config.ay_max = node.declare_parameter<double>("ay_max", config.ay_max);
  config.accel_low_pass_gain =
    node.declare_parameter<double>("accel_low_pass_gain", config.accel_low_pass_gain);
  config.steer_low_pass_gain =
    node.declare_parameter<double>("steer_low_pass_gain", config.steer_low_pass_gain);
  config.wp_id_offset = node.declare_parameter<int>("wp_id_offset", config.wp_id_offset);

  if (const std::optional<std::string> reason = find_invalid_tuning(config)) {
    throw std::invalid_argument("invalid tuning parameter at startup: " + *reason);
  }
}

bool apply_tuning_parameter(MpcControllerConfig & config, const rclcpp::Parameter & parameter)
{
  // ROS 2 has already rejected a value of another type than the declared one, so as_double() and
  // as_int() do not fail here.
  const std::string & name = parameter.get_name();
  if (name == "v_max") {
    config.v_max_kmh = parameter.as_double();
  } else if (name == "steering_tire_angle_gain_var") {
    config.steering_tire_angle_gain_var = parameter.as_double();
  } else if (name == "Q0") {
    config.q[0] = parameter.as_double();
  } else if (name == "Q1") {
    config.q[1] = parameter.as_double();
  } else if (name == "Q2") {
    config.q[2] = parameter.as_double();
  } else if (name == "R0") {
    config.r[0] = parameter.as_double();
  } else if (name == "R1") {
    config.r[1] = parameter.as_double();
  } else if (name == "QN0") {
    config.qn[0] = parameter.as_double();
  } else if (name == "QN1") {
    config.qn[1] = parameter.as_double();
  } else if (name == "QN2") {
    config.qn[2] = parameter.as_double();
  } else if (name == "ay_max") {
    config.ay_max = parameter.as_double();
  } else if (name == "accel_low_pass_gain") {
    config.accel_low_pass_gain = parameter.as_double();
  } else if (name == "steer_low_pass_gain") {
    config.steer_low_pass_gain = parameter.as_double();
  } else if (name == "wp_id_offset") {
    config.wp_id_offset = static_cast<int>(parameter.as_int());
  } else {
    return false;
  }
  return true;
}

std::optional<std::string> find_invalid_tuning(const MpcControllerConfig & config)
{
  // v_max is the upper bound of std::clamp(v_ref, 0, v_max).
  if (!is_zero_or_more(config.v_max_kmh)) {
    return "v_max must be a finite number, 0 or more";
  }
  // The steering rate limit is divided by the gain.
  if (!is_more_than_zero(config.steering_tire_angle_gain_var)) {
    return "steering_tire_angle_gain_var must be a finite number, more than 0";
  }
  if (!is_zero_or_more(config.q[0])) {
    return "Q0 must be a finite number, 0 or more";
  }
  if (!is_zero_or_more(config.q[1])) {
    return "Q1 must be a finite number, 0 or more";
  }
  if (!is_zero_or_more(config.q[2])) {
    return "Q2 must be a finite number, 0 or more";
  }
  if (!is_zero_or_more(config.r[0])) {
    return "R0 must be a finite number, 0 or more";
  }
  if (!is_zero_or_more(config.r[1])) {
    return "R1 must be a finite number, 0 or more";
  }
  if (!is_zero_or_more(config.qn[0])) {
    return "QN0 must be a finite number, 0 or more";
  }
  if (!is_zero_or_more(config.qn[1])) {
    return "QN1 must be a finite number, 0 or more";
  }
  if (!is_zero_or_more(config.qn[2])) {
    return "QN2 must be a finite number, 0 or more";
  }
  // The speed limit in curves is sqrt(ay_max / curvature).
  if (!is_zero_or_more(config.ay_max)) {
    return "ay_max must be a finite number, 0 or more";
  }
  if (!is_from_zero_to_one(config.accel_low_pass_gain)) {
    return "accel_low_pass_gain must be a number from 0 to 1";
  }
  if (!is_from_zero_to_one(config.steer_low_pass_gain)) {
    return "steer_low_pass_gain must be a number from 0 to 1";
  }
  if (config.wp_id_offset < 0) {
    return "wp_id_offset must be 0 or more";
  }
  return std::nullopt;
}

}  // namespace multi_purpose_mpc_ros

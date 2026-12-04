#include "tuning.hpp"

#include <string>

namespace multi_purpose_mpc_ros
{
void declare_tuning_parameters(rclcpp::Node & node, const MpcControllerConfig & config)
{
  // The value of the config is the default of each parameter.
  node.declare_parameter<double>("v_max", config.v_max_kmh);
  node.declare_parameter<double>(
    "steering_tire_angle_gain_var", config.steering_tire_angle_gain_var);
  node.declare_parameter<double>("Q0", config.q[0]);
  node.declare_parameter<double>("Q1", config.q[1]);
  node.declare_parameter<double>("Q2", config.q[2]);
  node.declare_parameter<double>("R0", config.r[0]);
  node.declare_parameter<double>("R1", config.r[1]);
  node.declare_parameter<double>("QN0", config.qn[0]);
  node.declare_parameter<double>("QN1", config.qn[1]);
  node.declare_parameter<double>("QN2", config.qn[2]);
  node.declare_parameter<double>("ay_max", config.ay_max);
  node.declare_parameter<double>("accel_low_pass_gain", config.accel_low_pass_gain);
  node.declare_parameter<double>("steer_low_pass_gain", config.steer_low_pass_gain);
  node.declare_parameter<int>("wp_id_offset", config.wp_id_offset);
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

}  // namespace multi_purpose_mpc_ros

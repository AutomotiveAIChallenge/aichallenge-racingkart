#ifndef TUNING_HPP_
#define TUNING_HPP_

// Tuning parameters (node layer): the ROS parameters that can be changed at run time with
// `ros2 param set` (v_max, Q0, ...). This file declares them and writes a new value into the
// config.
//
// To add a tuning parameter, add it to the two functions below (and its field to
// MpcControllerConfig and config_loader, if it is new).

#include "mpc_controller_config.hpp"

#include <rclcpp/rclcpp.hpp>

namespace multi_purpose_mpc_ros
{

// Declares the tuning parameters of the node with the values of the config as the defaults.
void declare_tuning_parameters(rclcpp::Node & node, const MpcControllerConfig & config);

// Writes the new value of a tuning parameter into its field of the config. Returns false when the
// parameter is not a tuning parameter; the config is not changed then.
bool apply_tuning_parameter(MpcControllerConfig & config, const rclcpp::Parameter & parameter);

}  // namespace multi_purpose_mpc_ros

#endif  // TUNING_HPP_

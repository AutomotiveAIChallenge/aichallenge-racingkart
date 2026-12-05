#ifndef TUNING_HPP_
#define TUNING_HPP_

// Tuning parameters (node layer): the ROS parameters that can be changed at run time with
// `ros2 param set` (v_max, Q0, ...). This file declares them, writes a new value into the config
// and checks the values.
//
// To add a tuning parameter, add it to the three functions below (and its field to
// MpcControllerConfig and config_loader, if it is new).

#include "mpc_controller_config.hpp"

#include <rclcpp/rclcpp.hpp>

#include <optional>
#include <string>

namespace multi_purpose_mpc_ros
{

// Declares the tuning parameters of the node with the values of the config as the defaults, and
// writes the declared values back into the config. Throws std::invalid_argument when a value
// cannot be used (find_invalid_tuning()).
void declare_tuning_parameters(rclcpp::Node & node, MpcControllerConfig & config);

// Writes the new value of a tuning parameter into its field of the config. Returns false when the
// parameter is not a tuning parameter; the config is not changed then.
bool apply_tuning_parameter(MpcControllerConfig & config, const rclcpp::Parameter & parameter);

// Reason why a tuning parameter of the config cannot be used (e.g. a negative v_max, or a value
// that is NaN or infinite), or std::nullopt when all of them can be used.
std::optional<std::string> find_invalid_tuning(const MpcControllerConfig & config);

}  // namespace multi_purpose_mpc_ros

#endif  // TUNING_HPP_

#ifndef CMD_SELECTOR_NODE_HPP_
#define CMD_SELECTOR_NODE_HPP_

// ROS 2 node of the command selector (node layer): parameters, subscriptions, publishers, the
// timer of the mode report and the logs.
//
// Topics (the node runs in the namespace /control, so `~` is /control/cmd_selector):
//   Subscriptions
//     ~/auto<N>/control_cmd    AckermannControlCommand  control command of the autonomous input N
//     ~/auto<N>/gear_cmd       GearCommand              gear command of the autonomous input N
//     ~/manual/control_cmd     AckermannControlCommand  control command of the manual controller
//     ~/manual/gear_cmd        GearCommand              gear command of the manual controller
//     ~/control_mode_request   ControlModeReport        requested driving mode
//     ~/auto_input_request     std_msgs/UInt8           requested autonomous input (0 .. 2)
//   Publishers
//     ~/output/control_cmd     AckermannControlCommand  selected command, remapped to
//                                                       /control/command/control_cmd
//     ~/output/gear_cmd        GearCommand              selected gear, remapped to
//                                                       /control/command/gear_cmd
//     ~/control_mode           ControlModeReport        current driving mode, published
//                                                       periodically
//     ~/auto_input             std_msgs/UInt8           selected autonomous input, same period
//
// The commands are forwarded in the subscription callbacks, not on a timer, so their period and
// stamps stay those of the controller that produced them.

#include "cmd_selector.hpp"

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/u_int8.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace cmd_selector
{

// Converts the `initial_mode` parameter to a ControlModeReport mode. Accepts "manual",
// "autonomous_steer_only" and "autonomous"; throws std::invalid_argument for any other value.
std::uint8_t parse_initial_mode(const std::string & name);

// Name of a ControlModeReport mode for the logs ("MANUAL", "AUTONOMOUS", ...).
const char * mode_name(std::uint8_t mode);

class CmdSelectorNode : public rclcpp::Node
{
public:
  explicit CmdSelectorNode(const rclcpp::NodeOptions & options);

  // Number of publishers on the output topics other than this node. A controller that publishes
  // straight to the output topic instead of an input of the selector shows up here, and its
  // commands get mixed with the selected ones.
  std::size_t count_foreign_control_cmd_publishers() const;
  std::size_t count_foreign_gear_cmd_publishers() const;

private:
  void on_auto_control_cmd(std::size_t index, const AckermannControlCommand & msg);
  void on_auto_gear_cmd(std::size_t index, const GearCommand & msg);
  void on_manual_control_cmd(const AckermannControlCommand & msg);
  void on_manual_gear_cmd(const GearCommand & msg);
  void on_control_mode_request(const ControlModeReport & msg);
  void on_auto_input_request(const std_msgs::msg::UInt8 & msg);
  // Publishes the mode report and warns about foreign publishers on the output topics.
  void on_timer();

  CmdSelector selector_;

  std::array<rclcpp::Subscription<AckermannControlCommand>::SharedPtr, auto_input_count>
    auto_control_cmd_subs_;
  std::array<rclcpp::Subscription<GearCommand>::SharedPtr, auto_input_count> auto_gear_cmd_subs_;
  rclcpp::Subscription<AckermannControlCommand>::SharedPtr manual_control_cmd_sub_;
  rclcpp::Subscription<GearCommand>::SharedPtr manual_gear_cmd_sub_;
  rclcpp::Subscription<ControlModeReport>::SharedPtr control_mode_request_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr auto_input_request_sub_;

  rclcpp::Publisher<AckermannControlCommand>::SharedPtr control_cmd_pub_;
  rclcpp::Publisher<GearCommand>::SharedPtr gear_cmd_pub_;
  rclcpp::Publisher<ControlModeReport>::SharedPtr control_mode_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr auto_input_pub_;

  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cmd_selector

#endif  // CMD_SELECTOR_NODE_HPP_

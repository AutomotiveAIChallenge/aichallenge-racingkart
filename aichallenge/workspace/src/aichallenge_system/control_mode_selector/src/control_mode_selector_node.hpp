// Copyright 2026 Tier IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef CONTROL_MODE_SELECTOR_NODE_HPP_
#define CONTROL_MODE_SELECTOR_NODE_HPP_

// ROS 2 node of the control mode selector (node layer): parameters, subscriptions, publishers,
// the timer of the mode report and the logs.
//
// Topics. The inputs are ~/input/..., the outputs ~/output/... (`~` is
// /control/control_mode_selector). The launch file remaps each of them to the name given on its
// right, which is the name the other nodes use.
//   Subscriptions
//     ~/input/auto/control_cmd       /control/control_mode_selector/auto/control_cmd
//                                    AckermannControlCommand of the autonomous controller
//     ~/input/auto/gear_cmd          /control/control_mode_selector/auto/gear_cmd
//                                    GearCommand of the autonomous controller
//     ~/input/manual/control_cmd     /control/control_mode_selector/manual/control_cmd
//                                    AckermannControlCommand of the manual controller
//     ~/input/manual/gear_cmd        /control/control_mode_selector/manual/gear_cmd
//                                    GearCommand of the manual controller
//     ~/input/control_mode_request   /control/control_mode_selector/control_mode_request
//                                    ControlModeReport, the requested control mode
//     ~/input/velocity_status        /vehicle/status/velocity_status
//                                    VelocityReport; the gear commands are dropped while the
//                                    vehicle moves
//   Publishers
//     ~/output/control_cmd           /control/command/control_cmd
//                                    AckermannControlCommand, the selected command
//     ~/output/gear_cmd              /control/command/gear_cmd
//                                    GearCommand, the selected gear
//     ~/output/control_mode          /control/control_mode_selector/control_mode
//                                    ControlModeReport, the current control mode, published
//                                    periodically
//
// The commands are forwarded in the subscription callbacks, not on a timer, so their period and
// stamps stay those of the controller that produced them.

#include "control_mode_selector.hpp"

#include <rclcpp/rclcpp.hpp>

#include <autoware_auto_vehicle_msgs/msg/gear_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/velocity_report.hpp>

#include <cstddef>
#include <cstdint>
#include <string>

namespace control_mode_selector
{

using autoware_auto_vehicle_msgs::msg::GearCommand;
using autoware_auto_vehicle_msgs::msg::VelocityReport;

// Converts the `initial_mode` parameter to a ControlModeReport mode. Accepts "manual",
// "autonomous_steer_only" and "autonomous"; throws std::invalid_argument for any other value.
std::uint8_t parse_initial_mode(const std::string & name);

// Name of a ControlModeReport mode for the logs ("MANUAL", "AUTONOMOUS", ...).
const char * mode_name(std::uint8_t mode);

class ControlModeSelectorNode : public rclcpp::Node
{
public:
  explicit ControlModeSelectorNode(const rclcpp::NodeOptions & options);

  // Number of publishers on the output topics other than this node. A controller that publishes
  // straight to the output topic instead of an input of the selector shows up here, and its
  // commands get mixed with the selected ones.
  std::size_t count_foreign_control_cmd_publishers() const;
  std::size_t count_foreign_gear_cmd_publishers() const;

private:
  void on_auto_control_cmd(const AckermannControlCommand & msg);
  void on_auto_gear_cmd(const GearCommand & msg);
  void on_manual_control_cmd(const AckermannControlCommand & msg);
  void on_manual_gear_cmd(const GearCommand & msg);
  // Publishes the gear command or drops it, as the selector decided.
  void handle_gear_cmd(GearCmdResult result, const GearCommand & msg);
  void on_control_mode_request(const ControlModeReport & msg);
  // Publishes the mode report and warns about foreign publishers on the output topics.
  void on_timer();

  ControlModeSelector selector_;

  rclcpp::Subscription<AckermannControlCommand>::SharedPtr auto_control_cmd_sub_;
  rclcpp::Subscription<GearCommand>::SharedPtr auto_gear_cmd_sub_;
  rclcpp::Subscription<AckermannControlCommand>::SharedPtr manual_control_cmd_sub_;
  rclcpp::Subscription<GearCommand>::SharedPtr manual_gear_cmd_sub_;
  rclcpp::Subscription<ControlModeReport>::SharedPtr control_mode_request_sub_;
  rclcpp::Subscription<VelocityReport>::SharedPtr velocity_status_sub_;

  rclcpp::Publisher<AckermannControlCommand>::SharedPtr control_cmd_pub_;
  rclcpp::Publisher<GearCommand>::SharedPtr gear_cmd_pub_;
  rclcpp::Publisher<ControlModeReport>::SharedPtr control_mode_pub_;

  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace control_mode_selector

#endif  // CONTROL_MODE_SELECTOR_NODE_HPP_

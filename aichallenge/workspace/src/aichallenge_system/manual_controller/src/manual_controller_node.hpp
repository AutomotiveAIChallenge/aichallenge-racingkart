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

#ifndef MANUAL_CONTROLLER_NODE_HPP_
#define MANUAL_CONTROLLER_NODE_HPP_

// ROS 2 node of the manual controller (node layer): parameters, the joystick subscription, the
// timer of the command and the publishers.
//
// Topics (the node runs in the namespace /control, so `~` is /control/manual_controller):
//   Subscription
//     ~/joy                          sensor_msgs/Joy          joystick of the participant
//   Publishers (remapped to the inputs of the control mode selector by the launch file)
//     ~/output/control_cmd           AckermannControlCommand  manual command, every cycle
//     ~/output/gear_cmd              GearCommand              only in the cycles with a gear
//                                                             request (D-pad)
//     ~/output/control_mode_request  ControlModeReport        only in the cycles with a mode
//                                                             request (mode button held)
//
// The command is published on a timer, like the control loop of the vehicle driver, from the
// latest joystick message. When the messages stop arriving, the controller coasts and then brakes
// (see manual_controller.hpp).

#include "manual_controller.hpp"
#include "pedal_converter.hpp"

#include <rclcpp/rclcpp.hpp>

#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_auto_vehicle_msgs/msg/gear_command.hpp>
#include <sensor_msgs/msg/joy.hpp>

namespace manual_controller
{

using autoware_auto_control_msgs::msg::AckermannControlCommand;
using autoware_auto_vehicle_msgs::msg::ControlModeReport;
using autoware_auto_vehicle_msgs::msg::GearCommand;

class ManualControllerNode : public rclcpp::Node
{
public:
  explicit ManualControllerNode(const rclcpp::NodeOptions & options);

private:
  ManualControllerConfig declare_controller_config();
  PedalConverterConfig declare_pedal_converter_config();
  void on_timer();

  ManualController controller_;
  PedalConverter pedal_converter_;
  double steer_angle_range_;  // tire angle [rad] at the steering ratio 1.0
  JoyState last_joy_state_{JoyState::Unusable};

  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Publisher<AckermannControlCommand>::SharedPtr control_cmd_pub_;
  rclcpp::Publisher<GearCommand>::SharedPtr gear_cmd_pub_;
  rclcpp::Publisher<ControlModeReport>::SharedPtr control_mode_request_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace manual_controller

#endif  // MANUAL_CONTROLLER_NODE_HPP_

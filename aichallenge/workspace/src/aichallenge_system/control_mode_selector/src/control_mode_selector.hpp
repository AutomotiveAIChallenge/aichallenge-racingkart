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

#ifndef CONTROL_MODE_SELECTOR_HPP_
#define CONTROL_MODE_SELECTOR_HPP_

// Core logic of the control mode selector (independent of rclcpp::Node).
//
// The selector owns the control mode of the participant and chooses which control and gear
// commands are forwarded to the vehicle:
//   - AUTONOMOUS            : the commands of the autonomous input
//   - AUTONOMOUS_STEER_ONLY : the steering of the autonomous input combined with the longitudinal
//                             command of the manual input
//   - MANUAL                : the commands of the manual input
//
// There is one autonomous input. Choosing between several controllers of the participant is the
// job of the participant's own stack, before this selector.
//
// It is driven by the received messages: each on_*() call returns the message to publish for that
// input, or std::nullopt when the input is not the active one. Nothing is published on its own, so
// the period and the stamps of the commands stay those of the controller that produced them.
//
// In AUTONOMOUS_STEER_ONLY both inputs are active: a command is published when either of them
// arrives, combined with the latest command of the other. The manual brake therefore reaches the
// vehicle when the autonomous controller stops publishing.
//
// The gear commands are passed on only while the vehicle is standing still: changing the gear of a
// moving vehicle can damage it. This is a precaution on the commands that pass through the
// selector; it does not replace a check in the vehicle driver.

#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_lateral_command.hpp>
#include <autoware_auto_control_msgs/msg/longitudinal_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/control_mode_report.hpp>

#include <cstdint>
#include <optional>

namespace control_mode_selector
{

using autoware_auto_control_msgs::msg::AckermannControlCommand;
using autoware_auto_control_msgs::msg::AckermannLateralCommand;
using autoware_auto_control_msgs::msg::LongitudinalCommand;
using autoware_auto_vehicle_msgs::msg::ControlModeReport;

// Result of a mode request.
enum class RequestResult {
  Changed,    // the request was accepted and changed the state
  Unchanged,  // the request was accepted but the state already had that value
  Rejected,   // the requested value is not supported, the state is kept
};

// What to do with a received gear command.
enum class GearCmdResult {
  Publish,        // publish it as received
  NotSelected,    // its input is not the active one: drop it
  VehicleMoving,  // the vehicle is not standing still: drop it
  SpeedUnknown,   // the speed of the vehicle has not been received: drop it
};

class ControlModeSelector
{
public:
  // initial_mode is a ControlModeReport mode. gear_change_max_speed is the speed [m/s] at and above
  // which the gear commands are dropped. Throws std::invalid_argument when initial_mode is not one
  // of MANUAL, AUTONOMOUS_STEER_ONLY and AUTONOMOUS, or gear_change_max_speed is not positive.
  ControlModeSelector(std::uint8_t initial_mode, double gear_change_max_speed);

  // True for MANUAL, AUTONOMOUS_STEER_ONLY and AUTONOMOUS.
  static bool is_supported_mode(std::uint8_t mode);

  // Requests the driving mode (a ControlModeReport mode). The mode is kept until the next request.
  RequestResult request_mode(std::uint8_t mode);

  // Control command of the autonomous input. Its lateral part is always remembered for
  // AUTONOMOUS_STEER_ONLY. Returns the command to publish:
  //   - AUTONOMOUS            : the command as received
  //   - AUTONOMOUS_STEER_ONLY : the command with its longitudinal part replaced by the latest one
  //                             of the manual input, when a manual command has been received
  //   - otherwise             : std::nullopt
  std::optional<AckermannControlCommand> on_auto_control_cmd(const AckermannControlCommand & cmd);

  // Control command of the manual input. Its longitudinal part is always remembered for
  // AUTONOMOUS_STEER_ONLY. Returns the command to publish:
  //   - MANUAL                : the command as received
  //   - AUTONOMOUS_STEER_ONLY : the command with its lateral part replaced by the latest one of
  //                             the autonomous input, when that input has sent a command
  //   - otherwise             : std::nullopt
  std::optional<AckermannControlCommand> on_manual_control_cmd(const AckermannControlCommand & cmd);

  // Stores the latest longitudinal velocity of the vehicle [m/s]. Its sign is not used.
  void set_vehicle_velocity(double velocity);

  // A gear command of the autonomous input was received. The input is the active one in
  // AUTONOMOUS. A dropped command is not applied later.
  GearCmdResult on_auto_gear_cmd() const;

  // A gear command of the manual input was received. The input is the active one in MANUAL and
  // AUTONOMOUS_STEER_ONLY. A dropped command is not applied later.
  GearCmdResult on_manual_gear_cmd() const;

  std::uint8_t mode() const { return mode_; }

private:
  // Publish when the vehicle is standing still, the reason to drop the command otherwise.
  GearCmdResult check_vehicle_speed() const;

  std::uint8_t mode_;
  double gear_change_max_speed_;
  std::optional<double> vehicle_speed_;  // absolute value [m/s]
  // Latest commands of each input, empty until the first one: AUTONOMOUS_STEER_ONLY combines them.
  std::optional<LongitudinalCommand> manual_longitudinal_;
  std::optional<AckermannLateralCommand> auto_lateral_;
};

}  // namespace control_mode_selector

#endif  // CONTROL_MODE_SELECTOR_HPP_

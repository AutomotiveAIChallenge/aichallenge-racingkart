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

#ifndef CMD_SELECTOR_HPP_
#define CMD_SELECTOR_HPP_

// Core logic of the command selector (independent of rclcpp::Node).
//
// The selector owns the driving mode and chooses which control and gear commands are forwarded to
// the vehicle:
//   - AUTONOMOUS            : the commands of the selected autonomous input
//   - AUTONOMOUS_STEER_ONLY : the steering of the selected autonomous input combined with the
//                             longitudinal command of the manual input
//   - MANUAL                : the commands of the manual input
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

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace cmd_selector
{

using autoware_auto_control_msgs::msg::AckermannControlCommand;
using autoware_auto_control_msgs::msg::AckermannLateralCommand;
using autoware_auto_control_msgs::msg::LongitudinalCommand;
using autoware_auto_vehicle_msgs::msg::ControlModeReport;

// Number of autonomous inputs (auto0, auto1, auto2).
constexpr std::size_t auto_input_count = 3;

// Result of a mode or autonomous input request.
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

class CmdSelector
{
public:
  // initial_mode is a ControlModeReport mode. gear_change_max_speed is the speed [m/s] at and above
  // which the gear commands are dropped. Throws std::invalid_argument when initial_mode is not one
  // of MANUAL, AUTONOMOUS_STEER_ONLY and AUTONOMOUS, or gear_change_max_speed is not positive.
  CmdSelector(std::uint8_t initial_mode, double gear_change_max_speed);

  // True for MANUAL, AUTONOMOUS_STEER_ONLY and AUTONOMOUS.
  static bool is_supported_mode(std::uint8_t mode);

  // Requests the driving mode (a ControlModeReport mode). The mode is kept until the next request.
  RequestResult request_mode(std::uint8_t mode);

  // Requests the autonomous input to use (0 .. auto_input_count - 1).
  RequestResult request_auto_index(std::size_t index);

  // Control command of the autonomous input `index`. Its lateral part is always remembered for
  // AUTONOMOUS_STEER_ONLY. Returns the command to publish:
  //   - AUTONOMOUS            : the command as received, when `index` is the selected input
  //   - AUTONOMOUS_STEER_ONLY : the command with its longitudinal part replaced by the latest one
  //                             of the manual input, when `index` is the selected input and a
  //                             manual command has been received
  //   - otherwise             : std::nullopt
  std::optional<AckermannControlCommand> on_auto_control_cmd(
    std::size_t index, const AckermannControlCommand & cmd);

  // Control command of the manual input. Its longitudinal part is always remembered for
  // AUTONOMOUS_STEER_ONLY. Returns the command to publish:
  //   - MANUAL                : the command as received
  //   - AUTONOMOUS_STEER_ONLY : the command with its lateral part replaced by the latest one of
  //                             the selected autonomous input, when that input has sent a command
  //   - otherwise             : std::nullopt
  std::optional<AckermannControlCommand> on_manual_control_cmd(const AckermannControlCommand & cmd);

  // Stores the latest longitudinal velocity of the vehicle [m/s]. Its sign is not used.
  void set_vehicle_velocity(double velocity);

  // A gear command of the autonomous input `index` was received. The input is the active one in
  // AUTONOMOUS when `index` is the selected input. A dropped command is not applied later.
  GearCmdResult on_auto_gear_cmd(std::size_t index) const;

  // A gear command of the manual input was received. The input is the active one in MANUAL and
  // AUTONOMOUS_STEER_ONLY. A dropped command is not applied later.
  GearCmdResult on_manual_gear_cmd() const;

  std::uint8_t mode() const { return mode_; }
  std::size_t auto_index() const { return auto_index_; }

private:
  // Publish when the vehicle is standing still, the reason to drop the command otherwise.
  GearCmdResult check_vehicle_speed() const;

  std::uint8_t mode_;
  double gear_change_max_speed_;
  std::optional<double> vehicle_speed_;  // absolute value [m/s]
  std::size_t auto_index_{0};
  std::optional<LongitudinalCommand> manual_longitudinal_;
  // Latest lateral command of each autonomous input.
  std::array<std::optional<AckermannLateralCommand>, auto_input_count> auto_laterals_;
};

}  // namespace cmd_selector

#endif  // CMD_SELECTOR_HPP_

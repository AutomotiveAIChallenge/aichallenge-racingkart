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

#ifndef MANUAL_CONTROLLER_HPP_
#define MANUAL_CONTROLLER_HPP_

// Core logic of the manual controller (independent of rclcpp::Node): turns the joystick input
// into the manual driving command, the driving mode request and the gear request.
//
// The operation is the same as the manual driving of the vehicle driver (racing_kart_driver),
// except that there is no emergency stop: it stays with the operator.
//   - mode buttons   : MANUAL / AUTONOMOUS_STEER_ONLY / AUTONOMOUS, requested while held
//   - steering       : stick axis, limited to max_steer_ratio
//   - accelerator    : trigger axis, +1 released .. -1 fully pressed
//   - brake          : trigger axis, +1 released .. -1 fully pressed
//   - gear           : D-pad, NEUTRAL / DRIVE / REVERSE
//
// When the joystick messages stop arriving (the link to the computer of the participant is lost):
//   - up to joy_lost_coast_timeout_sec : the last message keeps being used
//   - then, up to joy_lost_brake_timeout_sec : coasting. The accelerator is released, the steering
//     and the brake keep their last value, and nothing is requested
//   - after joy_lost_brake_timeout_sec : the stop command, as when no message has been received
// A new message ends both immediately.

#include <sensor_msgs/msg/joy.hpp>

#include <cstdint>
#include <optional>
#include <vector>

namespace manual_controller
{

// Indices of sensor_msgs/Joy used for each operation.
struct JoyMapping
{
  int steer_axis;
  int accel_axis;
  int brake_axis;
  int gear_neutral_axis;        // +1: NEUTRAL
  int gear_drive_reverse_axis;  // +1: DRIVE, -1: REVERSE
  int manual_button;
  int steer_only_button;
  int autonomous_button;
  // Values of the accelerator and brake axes when the trigger is released and when it is fully
  // pressed. They must differ.
  double trigger_released_value;
  double trigger_pressed_value;
};

struct ManualControllerConfig
{
  JoyMapping mapping;
  double max_steer_ratio;  // limit of |steer_ratio|
  // Time without a joystick message after which the accelerator is released [s]. Must be positive.
  double joy_lost_coast_timeout_sec;
  // Time without a joystick message after which the stop command is output [s]. Must not be
  // shorter than joy_lost_coast_timeout_sec.
  double joy_lost_brake_timeout_sec;
};

// State of the joystick input, decided once per cycle.
enum class JoyState {
  // No usable message: none has been received, the last one does not cover every index of the
  // mapping, or none has arrived for joy_lost_brake_timeout_sec. The command is the stop command
  // and nothing is read from the joystick.
  Unusable,
  // Messages are arriving: the last one is used as it is.
  Alive,
  // No message has arrived for joy_lost_coast_timeout_sec: the accelerator is released, the
  // steering and the brake keep their last value, and nothing is requested from the buttons or the
  // D-pad.
  Coasting,
};

struct ManualOutput
{
  JoyState joy_state{JoyState::Unusable};

  // Driving command as ratios. The stop command is steer 0, accelerator 0 and full brake.
  double steer_ratio{0.0};  // -max_steer_ratio .. +max_steer_ratio, positive to the left
  double accel_ratio{0.0};  // 0 (released) .. 1 (fully pressed)
  double brake_ratio{1.0};  // 0 (released) .. 1 (fully pressed)

  // ControlModeReport mode to request in this cycle, if any.
  std::optional<std::uint8_t> mode_request;
  // GearCommand command to request in this cycle, if any.
  std::optional<std::uint8_t> gear_request;
};

class ManualController
{
public:
  // Throws std::invalid_argument when the timeouts are not valid.
  explicit ManualController(const ManualControllerConfig & config);

  // Stores the latest joystick message and the time it was received [s].
  void set_joy(const sensor_msgs::msg::Joy & joy, double receive_time_sec);

  // Computes the output of one cycle. now_sec is the current time [s], on the same clock as the
  // receive time. It is used to measure how long ago the last joystick message arrived.
  ManualOutput update(double now_sec) const;

private:
  bool is_joy_valid() const;
  JoyState get_joy_state(double now_sec) const;
  std::optional<std::uint8_t> read_gear_request() const;
  std::optional<std::uint8_t> read_mode_request() const;

  ManualControllerConfig config_;
  std::optional<sensor_msgs::msg::Joy> joy_;
  double joy_receive_time_sec_{0.0};
};

}  // namespace manual_controller

#endif  // MANUAL_CONTROLLER_HPP_

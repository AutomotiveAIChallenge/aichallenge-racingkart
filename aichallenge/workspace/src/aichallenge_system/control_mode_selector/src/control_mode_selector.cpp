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

#include "control_mode_selector.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace control_mode_selector
{

ControlModeSelector::ControlModeSelector(
  const std::uint8_t initial_mode, const double gear_change_max_speed)
: mode_(initial_mode), gear_change_max_speed_(gear_change_max_speed)
{
  if (!is_supported_mode(initial_mode)) {
    throw std::invalid_argument("unsupported initial mode: " + std::to_string(initial_mode));
  }
  if (!(gear_change_max_speed > 0.0)) {
    throw std::invalid_argument("gear_change_max_speed must be positive");
  }
}

bool ControlModeSelector::is_supported_mode(const std::uint8_t mode)
{
  return mode == ControlModeReport::MANUAL || mode == ControlModeReport::AUTONOMOUS_STEER_ONLY ||
         mode == ControlModeReport::AUTONOMOUS;
}

RequestResult ControlModeSelector::request_mode(const std::uint8_t mode)
{
  if (!is_supported_mode(mode)) {
    return RequestResult::Rejected;
  }
  if (mode == mode_) {
    return RequestResult::Unchanged;
  }
  mode_ = mode;
  return RequestResult::Changed;
}

std::optional<AckermannControlCommand> ControlModeSelector::on_auto_control_cmd(
  const AckermannControlCommand & cmd)
{
  auto_lateral_ = cmd.lateral;
  if (mode_ == ControlModeReport::AUTONOMOUS) {
    return cmd;
  }
  if (mode_ == ControlModeReport::AUTONOMOUS_STEER_ONLY && manual_longitudinal_) {
    AckermannControlCommand output = cmd;
    output.longitudinal = *manual_longitudinal_;
    return output;
  }
  return std::nullopt;
}

std::optional<AckermannControlCommand> ControlModeSelector::on_manual_control_cmd(
  const AckermannControlCommand & cmd)
{
  manual_longitudinal_ = cmd.longitudinal;
  if (mode_ == ControlModeReport::MANUAL) {
    return cmd;
  }
  if (mode_ == ControlModeReport::AUTONOMOUS_STEER_ONLY && auto_lateral_) {
    AckermannControlCommand output = cmd;
    output.lateral = *auto_lateral_;
    return output;
  }
  return std::nullopt;
}

void ControlModeSelector::set_vehicle_velocity(const double velocity)
{
  vehicle_speed_ = std::abs(velocity);
}

GearCmdResult ControlModeSelector::check_vehicle_speed() const
{
  if (!vehicle_speed_) {
    return GearCmdResult::SpeedUnknown;
  }
  return *vehicle_speed_ >= gear_change_max_speed_ ? GearCmdResult::VehicleMoving :
         GearCmdResult::Publish;
}

GearCmdResult ControlModeSelector::on_auto_gear_cmd() const
{
  if (mode_ != ControlModeReport::AUTONOMOUS) {
    return GearCmdResult::NotSelected;
  }
  return check_vehicle_speed();
}

GearCmdResult ControlModeSelector::on_manual_gear_cmd() const
{
  if (mode_ == ControlModeReport::AUTONOMOUS) {
    return GearCmdResult::NotSelected;
  }
  return check_vehicle_speed();
}

}  // namespace control_mode_selector

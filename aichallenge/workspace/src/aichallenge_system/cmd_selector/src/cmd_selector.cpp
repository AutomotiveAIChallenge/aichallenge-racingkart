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

#include "cmd_selector.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace cmd_selector
{

CmdSelector::CmdSelector(const std::uint8_t initial_mode, const double gear_change_max_speed)
: mode_(initial_mode), gear_change_max_speed_(gear_change_max_speed)
{
  if (!is_supported_mode(initial_mode)) {
    throw std::invalid_argument("unsupported initial mode: " + std::to_string(initial_mode));
  }
  if (!(gear_change_max_speed > 0.0)) {
    throw std::invalid_argument("gear_change_max_speed must be positive");
  }
}

bool CmdSelector::is_supported_mode(const std::uint8_t mode)
{
  return mode == ControlModeReport::MANUAL || mode == ControlModeReport::AUTONOMOUS_STEER_ONLY ||
         mode == ControlModeReport::AUTONOMOUS;
}

RequestResult CmdSelector::request_mode(const std::uint8_t mode)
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

RequestResult CmdSelector::request_auto_index(const std::size_t index)
{
  if (index >= auto_input_count) {
    return RequestResult::Rejected;
  }
  if (index == auto_index_) {
    return RequestResult::Unchanged;
  }
  auto_index_ = index;
  return RequestResult::Changed;
}

std::optional<AckermannControlCommand> CmdSelector::on_auto_control_cmd(
  const std::size_t index, const AckermannControlCommand & cmd)
{
  if (index < auto_input_count) {
    auto_laterals_[index] = cmd.lateral;
  }
  if (index != auto_index_) {
    return std::nullopt;
  }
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

std::optional<AckermannControlCommand> CmdSelector::on_manual_control_cmd(
  const AckermannControlCommand & cmd)
{
  manual_longitudinal_ = cmd.longitudinal;
  if (mode_ == ControlModeReport::MANUAL) {
    return cmd;
  }
  if (mode_ == ControlModeReport::AUTONOMOUS_STEER_ONLY && auto_laterals_[auto_index_]) {
    AckermannControlCommand output = cmd;
    output.lateral = *auto_laterals_[auto_index_];
    return output;
  }
  return std::nullopt;
}

void CmdSelector::set_vehicle_velocity(const double velocity)
{
  vehicle_speed_ = std::abs(velocity);
}

GearCmdResult CmdSelector::check_vehicle_speed() const
{
  if (!vehicle_speed_) {
    return GearCmdResult::SpeedUnknown;
  }
  return *vehicle_speed_ >= gear_change_max_speed_ ? GearCmdResult::VehicleMoving :
         GearCmdResult::Publish;
}

GearCmdResult CmdSelector::on_auto_gear_cmd(const std::size_t index) const
{
  if (index != auto_index_ || mode_ != ControlModeReport::AUTONOMOUS) {
    return GearCmdResult::NotSelected;
  }
  return check_vehicle_speed();
}

GearCmdResult CmdSelector::on_manual_gear_cmd() const
{
  if (mode_ == ControlModeReport::AUTONOMOUS) {
    return GearCmdResult::NotSelected;
  }
  return check_vehicle_speed();
}

}  // namespace cmd_selector

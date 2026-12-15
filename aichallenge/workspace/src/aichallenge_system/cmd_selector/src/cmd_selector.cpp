#include "cmd_selector.hpp"

#include <stdexcept>
#include <string>

namespace cmd_selector
{

CmdSelector::CmdSelector(const std::uint8_t initial_mode) : mode_(initial_mode)
{
  if (!is_supported_mode(initial_mode)) {
    throw std::invalid_argument("unsupported initial mode: " + std::to_string(initial_mode));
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

RequestResult CmdSelector::request_auto_input(const std::size_t index)
{
  if (index >= auto_input_count) {
    return RequestResult::Rejected;
  }
  if (index == auto_input_) {
    return RequestResult::Unchanged;
  }
  auto_input_ = index;
  return RequestResult::Changed;
}

std::optional<AckermannControlCommand> CmdSelector::on_auto_control_cmd(
  const std::size_t index, const AckermannControlCommand & cmd)
{
  if (index < auto_input_count) {
    auto_laterals_[index] = cmd.lateral;
  }
  if (index != auto_input_) {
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
  if (mode_ == ControlModeReport::AUTONOMOUS_STEER_ONLY && auto_laterals_[auto_input_]) {
    AckermannControlCommand output = cmd;
    output.lateral = *auto_laterals_[auto_input_];
    return output;
  }
  return std::nullopt;
}

std::optional<GearCommand> CmdSelector::on_auto_gear_cmd(
  const std::size_t index, const GearCommand & cmd) const
{
  if (index == auto_input_ && mode_ == ControlModeReport::AUTONOMOUS) {
    return cmd;
  }
  return std::nullopt;
}

std::optional<GearCommand> CmdSelector::on_manual_gear_cmd(const GearCommand & cmd) const
{
  if (mode_ != ControlModeReport::AUTONOMOUS) {
    return cmd;
  }
  return std::nullopt;
}

}  // namespace cmd_selector

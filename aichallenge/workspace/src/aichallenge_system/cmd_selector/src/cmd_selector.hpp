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

#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_lateral_command.hpp>
#include <autoware_auto_control_msgs/msg/longitudinal_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_auto_vehicle_msgs/msg/gear_command.hpp>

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
using autoware_auto_vehicle_msgs::msg::GearCommand;

// Number of autonomous inputs (auto0, auto1, auto2).
constexpr std::size_t auto_input_count = 3;

// Result of a mode or autonomous input request.
enum class RequestResult {
  Changed,    // the request was accepted and changed the state
  Unchanged,  // the request was accepted but the state already had that value
  Rejected,   // the requested value is not supported, the state is kept
};

class CmdSelector
{
public:
  // initial_mode is a ControlModeReport mode. Throws std::invalid_argument when it is not one of
  // MANUAL, AUTONOMOUS_STEER_ONLY and AUTONOMOUS.
  explicit CmdSelector(std::uint8_t initial_mode);

  // True for MANUAL, AUTONOMOUS_STEER_ONLY and AUTONOMOUS.
  static bool is_supported_mode(std::uint8_t mode);

  // Requests the driving mode (a ControlModeReport mode). The mode is kept until the next request.
  RequestResult request_mode(std::uint8_t mode);

  // Requests the autonomous input to use (0 .. auto_input_count - 1).
  RequestResult request_auto_input(std::size_t index);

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

  // Gear command of the autonomous input `index`. Returns the command as received in AUTONOMOUS
  // when `index` is the selected input, std::nullopt otherwise.
  std::optional<GearCommand> on_auto_gear_cmd(std::size_t index, const GearCommand & cmd) const;

  // Gear command of the manual input. Returns the command as received in MANUAL and
  // AUTONOMOUS_STEER_ONLY, std::nullopt in AUTONOMOUS.
  std::optional<GearCommand> on_manual_gear_cmd(const GearCommand & cmd) const;

  std::uint8_t mode() const { return mode_; }
  std::size_t auto_input() const { return auto_input_; }

private:
  std::uint8_t mode_;
  std::size_t auto_input_{0};
  std::optional<LongitudinalCommand> manual_longitudinal_;
  // Latest lateral command of each autonomous input.
  std::array<std::optional<AckermannLateralCommand>, auto_input_count> auto_laterals_;
};

}  // namespace cmd_selector

#endif  // CMD_SELECTOR_HPP_

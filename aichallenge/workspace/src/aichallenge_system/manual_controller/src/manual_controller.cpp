#include "manual_controller.hpp"

#include <autoware_auto_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_auto_vehicle_msgs/msg/gear_command.hpp>

#include <algorithm>
#include <stdexcept>

namespace manual_controller
{
namespace
{
using autoware_auto_vehicle_msgs::msg::ControlModeReport;
using autoware_auto_vehicle_msgs::msg::GearCommand;

// The D-pad axes are -1, 0 or +1: a direction counts as pressed beyond this value.
constexpr float dpad_threshold = 0.5F;

bool is_index_in(const int index, const std::size_t size)
{
  return index >= 0 && static_cast<std::size_t>(index) < size;
}

// Pedal ratio of a trigger axis: the released value -> 0, the fully pressed value -> 1.
double trigger_to_ratio(const float axis, const JoyMapping & mapping)
{
  const double range = mapping.trigger_released_value - mapping.trigger_pressed_value;
  return std::clamp((mapping.trigger_released_value - static_cast<double>(axis)) / range, 0.0, 1.0);
}
}  // namespace

ManualController::ManualController(const ManualControllerConfig & config) : config_(config)
{
  if (config_.mapping.trigger_released_value == config_.mapping.trigger_pressed_value) {
    throw std::invalid_argument("trigger_released_value and trigger_pressed_value must differ");
  }
  if (config_.joy_lost_coast_timeout_sec <= 0.0) {
    throw std::invalid_argument("joy_lost_coast_timeout_sec must be positive");
  }
  if (config_.joy_lost_brake_timeout_sec < config_.joy_lost_coast_timeout_sec) {
    throw std::invalid_argument(
            "joy_lost_brake_timeout_sec must not be shorter than joy_lost_coast_timeout_sec");
  }
}

void ManualController::set_joy(const sensor_msgs::msg::Joy & joy, const double receive_time_sec)
{
  joy_ = joy;
  joy_receive_time_sec_ = receive_time_sec;
}

bool ManualController::is_joy_valid() const
{
  if (!joy_) {
    return false;
  }
  const auto & mapping = config_.mapping;
  for (const int axis : {mapping.steer_axis, mapping.accel_axis, mapping.brake_axis,
      mapping.gear_neutral_axis, mapping.gear_drive_reverse_axis})
  {
    if (!is_index_in(axis, joy_->axes.size())) {
      return false;
    }
  }
  std::vector<int> buttons{
    mapping.manual_button, mapping.steer_only_button, mapping.autonomous_button};
  buttons.insert(buttons.end(), mapping.stop_buttons.begin(), mapping.stop_buttons.end());
  buttons.insert(
    buttons.end(), mapping.stop_release_buttons.begin(), mapping.stop_release_buttons.end());
  return std::all_of(buttons.begin(), buttons.end(), [this](const int button) {
             return is_index_in(button, joy_->buttons.size());
           });
}

bool ManualController::is_any_pressed(const std::vector<int> & buttons) const
{
  return std::any_of(
    buttons.begin(), buttons.end(), [this](const int button) { return joy_->buttons[button] != 0; });
}

bool ManualController::are_all_pressed(const std::vector<int> & buttons) const
{
  return !buttons.empty() && std::all_of(buttons.begin(), buttons.end(), [this](const int button) {
             return joy_->buttons[button] != 0;
           });
}

// Same order as the vehicle driver: the release is checked before the stop buttons are read, so a
// stop button that is held wins over a release that matures in the same cycle.
void ManualController::update_stop_state(const double now_sec)
{
  if (stopped_ && are_all_pressed(config_.mapping.stop_release_buttons)) {
    if (!release_hold_start_sec_) {
      release_hold_start_sec_ = now_sec;
    } else if (now_sec - *release_hold_start_sec_ >= config_.stop_release_hold_sec) {
      stopped_ = false;
      release_hold_start_sec_.reset();
    }
  } else {
    release_hold_start_sec_.reset();
  }
  if (is_any_pressed(config_.mapping.stop_buttons)) {
    stopped_ = true;
  }
}

ManualOutput ManualController::update(const double now_sec)
{
  ManualOutput output;  // the stop command, without any request
  output.stopped = stopped_;
  if (stopped_) {
    // The stop state does not depend on the joystick: MANUAL keeps being requested.
    output.mode_request = ControlModeReport::MANUAL;
  }

  // Time since the last joystick message. A clock that jumped back is not a loss.
  const double elapsed_sec = std::max(0.0, now_sec - joy_receive_time_sec_);
  if (!is_joy_valid() || elapsed_sec > config_.joy_lost_brake_timeout_sec) {
    release_hold_start_sec_.reset();
    return output;
  }
  output.joy_valid = true;

  const auto & mapping = config_.mapping;
  const bool is_lost = elapsed_sec > config_.joy_lost_coast_timeout_sec;
  if (is_lost) {
    // The last message arrived while the link was up, so its stop buttons are honoured, but the
    // release is counted only while messages are arriving.
    release_hold_start_sec_.reset();
    if (is_any_pressed(mapping.stop_buttons)) {
      stopped_ = true;
    }
  } else {
    update_stop_state(now_sec);
  }
  output.stopped = stopped_;

  if (!is_lost) {
    if (joy_->axes[mapping.gear_neutral_axis] > dpad_threshold) {
      output.gear_request = GearCommand::NEUTRAL;
    } else if (joy_->axes[mapping.gear_drive_reverse_axis] > dpad_threshold) {
      output.gear_request = GearCommand::DRIVE;
    } else if (joy_->axes[mapping.gear_drive_reverse_axis] < -dpad_threshold) {
      output.gear_request = GearCommand::REVERSE;
    }
  }

  if (stopped_) {
    output.mode_request = ControlModeReport::MANUAL;
    return output;
  }
  output.mode_request.reset();

  output.steer_ratio = std::clamp(
    static_cast<double>(joy_->axes[mapping.steer_axis]), -config_.max_steer_ratio,
    config_.max_steer_ratio);
  output.brake_ratio = trigger_to_ratio(joy_->axes[mapping.brake_axis], mapping);
  if (is_lost) {
    // Coasting: the accelerator is released, the steering and the brake keep their last value, and
    // the buttons of the last message request nothing.
    output.coasting = true;
    output.accel_ratio = 0.0;
    return output;
  }
  output.accel_ratio = trigger_to_ratio(joy_->axes[mapping.accel_axis], mapping);

  if (joy_->buttons[mapping.manual_button] != 0) {
    output.mode_request = ControlModeReport::MANUAL;
  } else if (joy_->buttons[mapping.steer_only_button] != 0) {
    output.mode_request = ControlModeReport::AUTONOMOUS_STEER_ONLY;
  } else if (joy_->buttons[mapping.autonomous_button] != 0) {
    output.mode_request = ControlModeReport::AUTONOMOUS;
  }
  return output;
}

}  // namespace manual_controller

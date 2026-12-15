#ifndef MANUAL_CONTROLLER_HPP_
#define MANUAL_CONTROLLER_HPP_

// Core logic of the manual controller (independent of rclcpp::Node): turns the joystick input
// into the manual driving command, the driving mode request and the gear request.
//
// The operation is the same as the manual driving of the vehicle driver (racing_kart_driver):
//   - mode buttons   : MANUAL / AUTONOMOUS_STEER_ONLY / AUTONOMOUS, requested while held
//   - steering       : stick axis, limited to max_steer_ratio
//   - accelerator    : trigger axis, +1 released .. -1 fully pressed
//   - brake          : trigger axis, +1 released .. -1 fully pressed
//   - gear           : D-pad, NEUTRAL / DRIVE / REVERSE
//   - stop buttons   : enter the stop state (full brake), which is kept until released
//   - release buttons: leave the stop state after both are held for stop_release_hold_sec
//
// When the joystick messages stop arriving (the link to the computer of the participant is lost):
//   - up to joy_lost_coast_timeout_sec : the last message keeps being used
//   - then, up to joy_lost_brake_timeout_sec : coasting. The accelerator is released, the steering
//     and the brake keep their last value, and nothing is requested
//   - after joy_lost_brake_timeout_sec : the stop command, as when no message has been received
// A new message ends both immediately.
//
// The stop state belongs to this controller only. It is not the emergency stop of the vehicle
// driver, which stays with the operator.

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
  std::vector<int> stop_buttons;
  std::vector<int> stop_release_buttons;  // all of them must be held
  // Values of the accelerator and brake axes when the trigger is released and when it is fully
  // pressed. They must differ.
  double trigger_released_value;
  double trigger_pressed_value;
};

struct ManualControllerConfig
{
  JoyMapping mapping;
  double max_steer_ratio;        // limit of |steer_ratio|
  double stop_release_hold_sec;  // how long the release buttons must be held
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
  // D-pad. The stop buttons of the last message are still honoured.
  Coasting,
};

struct ManualOutput
{
  JoyState joy_state{JoyState::Unusable};
  // True in the stop state. The command is then the stop command below and MANUAL is requested,
  // whatever the state of the joystick.
  bool stopped{false};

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
  // receive time. It is used to measure how long the release buttons are held and how long ago the
  // last joystick message arrived.
  ManualOutput update(double now_sec);

  bool is_stopped() const { return stopped_; }

private:
  bool is_joy_valid() const;
  JoyState get_joy_state(double now_sec) const;
  bool is_any_pressed(const std::vector<int> & buttons) const;
  bool are_all_pressed(const std::vector<int> & buttons) const;
  void update_stop_state(JoyState joy_state, double now_sec);
  std::optional<std::uint8_t> read_gear_request() const;
  std::optional<std::uint8_t> read_mode_request() const;

  ManualControllerConfig config_;
  std::optional<sensor_msgs::msg::Joy> joy_;
  double joy_receive_time_sec_{0.0};
  bool stopped_{false};
  std::optional<double> release_hold_start_sec_;
};

}  // namespace manual_controller

#endif  // MANUAL_CONTROLLER_HPP_

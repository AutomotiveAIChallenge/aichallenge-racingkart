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
};

struct ManualControllerConfig
{
  JoyMapping mapping;
  double max_steer_ratio;        // limit of |steer_ratio|
  double stop_release_hold_sec;  // how long the release buttons must be held
};

struct ManualOutput
{
  // False until a joystick message whose axes and buttons cover every index of the mapping has
  // been received. The command is then the stop command below and there is no request.
  bool joy_valid{false};
  // True in the stop state. The command is then the stop command below.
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
  explicit ManualController(const ManualControllerConfig & config);

  // Stores the latest joystick message. There is no timeout: the last message is used until the
  // next one arrives.
  void set_joy(const sensor_msgs::msg::Joy & joy);

  // Computes the output of one cycle. now_sec is the current time [s], used only to measure how
  // long the release buttons are held.
  ManualOutput update(double now_sec);

  bool is_stopped() const { return stopped_; }

private:
  bool is_joy_valid() const;
  bool is_any_pressed(const std::vector<int> & buttons) const;
  bool are_all_pressed(const std::vector<int> & buttons) const;
  void update_stop_state(double now_sec);

  ManualControllerConfig config_;
  std::optional<sensor_msgs::msg::Joy> joy_;
  bool stopped_{false};
  std::optional<double> release_hold_start_sec_;
};

}  // namespace manual_controller

#endif  // MANUAL_CONTROLLER_HPP_

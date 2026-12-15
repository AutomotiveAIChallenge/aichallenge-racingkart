#ifndef KEYBOARD_JOY_HPP_
#define KEYBOARD_JOY_HPP_

// Builds the joystick message of the keyboard input nodes (independent of rclcpp::Node).
//
// The message has the layout of the Logitech Gamepad F310, which is the default mapping of the
// manual controller, so the keyboard drives the manual controller the same way as the gamepad:
//   steer left / right : left stick horizontal +1 / -1
//   accelerator, brake : right / left trigger fully pressed (-1), released otherwise (+1)
//   manual, steer only, autonomous : buttons A, X, Y
//   gear NEUTRAL       : D-pad horizontal +1
//   gear DRIVE, REVERSE: D-pad vertical +1 / -1
// The stop and stop release buttons are not available from the keyboard.

#include <sensor_msgs/msg/joy.hpp>

namespace manual_controller
{

// Which operations are held on the keyboard.
struct KeyState
{
  bool steer_left{false};
  bool steer_right{false};
  bool accel{false};
  bool brake{false};
  bool manual{false};
  bool steer_only{false};
  bool autonomous{false};
  bool gear_drive{false};
  bool gear_reverse{false};
  bool gear_neutral{false};
};

// The joystick message for the key state. The header is left empty.
sensor_msgs::msg::Joy make_joy(const KeyState & keys);

}  // namespace manual_controller

#endif  // KEYBOARD_JOY_HPP_

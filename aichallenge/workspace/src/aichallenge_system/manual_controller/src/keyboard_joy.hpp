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

#ifndef KEYBOARD_JOY_HPP_
#define KEYBOARD_JOY_HPP_

// Keyboard input of the manual controller, independent of rclcpp::Node and of how the keys are
// read: which key does what, and the joystick message for the keys that are held. The keyboard
// input nodes (keyboard_to_joy_node.cpp, keyboard_x11_to_joy_node.cpp) read the keys and publish
// the message.
//
// The message has the layout of the Logitech Gamepad F310, which is the default mapping of the
// manual controller, so the keyboard drives the manual controller the same way as the gamepad:
//   steer left / right : left stick horizontal +1 / -1
//   accelerator, brake : right / left trigger fully pressed (-1), released otherwise (+1)
//   manual, steer only, autonomous : buttons A, X, Y
//   gear NEUTRAL       : D-pad horizontal +1
//   gear DRIVE, REVERSE: D-pad vertical +1 / -1

#include <sensor_msgs/msg/joy.hpp>

#include <array>
#include <cstddef>

namespace manual_controller
{

// The keys that are read.
enum class Key { A, D, W, S, Left, Right, Up, Down, Z, X, C, F, B, N };

inline constexpr std::array<Key, 14> all_keys{
  Key::A, Key::D, Key::W, Key::S, Key::Left, Key::Right, Key::Up,
  Key::Down, Key::Z, Key::X, Key::C, Key::F, Key::B, Key::N};

// Which keys are held, one entry per key in the order of all_keys.
using PressedKeys = std::array<bool, all_keys.size()>;

// Index of a key in PressedKeys.
constexpr std::size_t key_index(const Key key) {return static_cast<std::size_t>(key);}

// What the keys do, for the log.
inline constexpr char key_help[] =
  "a/d or left/right: steer, w or up: accelerator, s or down: brake, z/x/c: "
  "MANUAL/STEER_ONLY/AUTONOMOUS, f/b/n: gear D/R/N";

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

// The operations for the keys that are held. This is the only place that binds keys to
// operations.
KeyState to_key_state(const PressedKeys & pressed);

// The joystick message for the key state. The header is left empty.
sensor_msgs::msg::Joy make_joy(const KeyState & keys);

}  // namespace manual_controller

#endif  // KEYBOARD_JOY_HPP_

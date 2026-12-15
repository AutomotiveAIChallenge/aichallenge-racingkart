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

#include "keyboard_joy.hpp"

namespace manual_controller
{
namespace
{
// Logitech Gamepad F310 (keybind/joystick.hpp of racing_kart_driver).
constexpr std::size_t num_axes = 8;
constexpr std::size_t num_buttons = 11;
constexpr std::size_t left_stick_horizontal = 0;
constexpr std::size_t left_trigger = 2;
constexpr std::size_t right_trigger = 5;
constexpr std::size_t dpad_horizontal = 6;
constexpr std::size_t dpad_vertical = 7;
constexpr std::size_t button_a = 0;
constexpr std::size_t button_x = 2;
constexpr std::size_t button_y = 3;

constexpr float trigger_released = 1.0F;
constexpr float trigger_pressed = -1.0F;
}  // namespace

KeyState to_key_state(const PressedKeys & pressed)
{
  const auto is_pressed = [&pressed](const Key key) { return pressed[key_index(key)]; };
  KeyState keys;
  keys.steer_left = is_pressed(Key::A) || is_pressed(Key::Left);
  keys.steer_right = is_pressed(Key::D) || is_pressed(Key::Right);
  keys.accel = is_pressed(Key::W) || is_pressed(Key::Up);
  keys.brake = is_pressed(Key::S) || is_pressed(Key::Down);
  keys.manual = is_pressed(Key::Z);
  keys.steer_only = is_pressed(Key::X);
  keys.autonomous = is_pressed(Key::C);
  keys.gear_drive = is_pressed(Key::F);
  keys.gear_reverse = is_pressed(Key::B);
  keys.gear_neutral = is_pressed(Key::N);
  return keys;
}

sensor_msgs::msg::Joy make_joy(const KeyState & keys)
{
  sensor_msgs::msg::Joy joy;
  joy.axes.assign(num_axes, 0.0F);
  joy.buttons.assign(num_buttons, 0);

  // Opposite keys cancel each other.
  joy.axes[left_stick_horizontal] =
    (keys.steer_left ? 1.0F : 0.0F) - (keys.steer_right ? 1.0F : 0.0F);
  joy.axes[right_trigger] = keys.accel ? trigger_pressed : trigger_released;
  joy.axes[left_trigger] = keys.brake ? trigger_pressed : trigger_released;
  joy.axes[dpad_horizontal] = keys.gear_neutral ? 1.0F : 0.0F;
  joy.axes[dpad_vertical] = (keys.gear_drive ? 1.0F : 0.0F) - (keys.gear_reverse ? 1.0F : 0.0F);

  joy.buttons[button_a] = keys.manual ? 1 : 0;
  joy.buttons[button_x] = keys.steer_only ? 1 : 0;
  joy.buttons[button_y] = keys.autonomous ? 1 : 0;
  return joy;
}

}  // namespace manual_controller

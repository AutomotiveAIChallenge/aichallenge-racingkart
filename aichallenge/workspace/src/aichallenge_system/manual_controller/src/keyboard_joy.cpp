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

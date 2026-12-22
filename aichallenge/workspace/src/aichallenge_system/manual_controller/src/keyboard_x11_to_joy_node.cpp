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

// Keyboard -> sensor_msgs/Joy, read from the X server.
//
// Same role and keys as keyboard_to_joy_node, but the state of the keys is asked from the X
// server (XQueryKeymap) instead of the input devices. Use this over a remote desktop (VNC, RDP),
// where the keystrokes are injected into the X server and never reach the input devices. It needs
// DISPLAY and the X authority, but no TTY and no `input` group. The keys are read whichever
// window has the focus. The keys are listed in keyboard_joy.hpp.

#include "keyboard_joy.hpp"

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/joy.hpp>

#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>

// The X11 headers define macros (None, Status, Bool, ...) that break the ROS headers, so they
// are included last.
#include <X11/Xlib.h>
#include <X11/keysym.h>

namespace manual_controller
{
namespace
{
// Interval between the attempts to open the display while it is not open.
constexpr std::chrono::seconds reopen_interval{1};
// Interval of the repeated log while the keyboard cannot be read [ms].
constexpr int unreadable_log_throttle_ms = 5000;

KeySym to_keysym(const Key key)
{
  switch (key) {
    case Key::A: return XK_a;
    case Key::D: return XK_d;
    case Key::W: return XK_w;
    case Key::S: return XK_s;
    case Key::Left: return XK_Left;
    case Key::Right: return XK_Right;
    case Key::Up: return XK_Up;
    case Key::Down: return XK_Down;
    case Key::Z: return XK_z;
    case Key::X: return XK_x;
    case Key::C: return XK_c;
    case Key::F: return XK_f;
    case Key::B: return XK_b;
    case Key::N: return XK_n;
  }
  return NoSymbol;
}

class KeyboardX11ToJoyNode : public rclcpp::Node
{
public:
  KeyboardX11ToJoyNode() : Node("keyboard_x11_to_joy")
  {
    const double publish_rate = declare_parameter<double>("publish_rate");
    if (publish_rate <= 0.0) {
      throw std::invalid_argument("publish_rate must be positive");
    }

    joy_pub_ = create_publisher<sensor_msgs::msg::Joy>("joy", rclcpp::QoS(1));
    open_display();

    // A wall timer: the keyboard is read in real time, whatever the simulation clock does.
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate), [this]() { on_timer(); });

    RCLCPP_INFO(get_logger(), "Keys (read whichever window has the focus): %s", key_help);
  }

  ~KeyboardX11ToJoyNode() override
  {
    if (display_ != nullptr) {
      XCloseDisplay(display_);
    }
  }

private:
  // While the keyboard cannot be read, nothing is published: the manual controller then sees
  // that it has no joystick, instead of a joystick with nothing pressed.
  void on_timer()
  {
    const std::optional<PressedKeys> pressed = read_keys();
    if (!pressed) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), unreadable_log_throttle_ms,
        "The keyboard cannot be read: no joystick message is published.");
      return;
    }
    sensor_msgs::msg::Joy joy = make_joy(to_key_state(*pressed));
    joy.header.stamp = now();
    joy_pub_->publish(joy);
  }

  // The keys held now, or nothing when the display is not open. While it is not open, opening
  // is tried again every reopen_interval.
  std::optional<PressedKeys> read_keys()
  {
    if (display_ == nullptr) {
      if (std::chrono::steady_clock::now() - last_open_time_ >= reopen_interval) {
        open_display();
      }
      if (display_ == nullptr) {
        return std::nullopt;
      }
    }
    char keymap[32];
    XQueryKeymap(display_, keymap);
    PressedKeys pressed{};
    for (const Key key : all_keys) {
      const KeyCode keycode = XKeysymToKeycode(display_, to_keysym(key));
      pressed[key_index(key)] =
        keycode != 0 && (keymap[keycode / 8] & (1 << (keycode % 8))) != 0;
    }
    return pressed;
  }

  void open_display()
  {
    last_open_time_ = std::chrono::steady_clock::now();
    display_ = XOpenDisplay(nullptr);
    if (display_ != nullptr) {
      RCLCPP_INFO(get_logger(), "X display: %s", XDisplayString(display_));
    } else if (!has_reported_no_display_) {
      RCLCPP_ERROR(get_logger(), "Cannot open the X display (are DISPLAY and XAUTHORITY set?).");
      has_reported_no_display_ = true;
    }
  }

  Display * display_{nullptr};
  std::chrono::steady_clock::time_point last_open_time_;
  bool has_reported_no_display_{false};

  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace manual_controller

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<manual_controller::KeyboardX11ToJoyNode>());
  rclcpp::shutdown();
  return 0;
}

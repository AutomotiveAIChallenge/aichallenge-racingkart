// Keyboard -> sensor_msgs/Joy (X11, key state of the display server).
//
// Same role and keys as keyboard_to_joy_node, but the key state is read from the X server with
// XQueryKeymap instead of /dev/input/event*. Use this over a remote desktop (VNC, RDP), where the
// keystrokes are injected into the X server and never reach the kernel input layer. It needs
// DISPLAY and the X authority, but no TTY and no `input` group. The keys are read whichever window
// has the focus.
//
// Keys (chosen not to overlap the keys AWSIM uses while driving):
//   a / d or left / right : steer
//   w or up               : accelerator
//   s or down             : brake
//   z / x / v             : MANUAL / AUTONOMOUS_STEER_ONLY / AUTONOMOUS
//   f / b / n             : gear DRIVE / REVERSE / NEUTRAL

#include "keyboard_joy.hpp"

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/joy.hpp>

#include <chrono>
#include <memory>
#include <stdexcept>

// The X11 headers define macros (None, Status, Bool, ...) that break the ROS headers, so they
// are included last.
#include <X11/Xlib.h>
#include <X11/keysym.h>

namespace manual_controller
{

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

    display_ = XOpenDisplay(nullptr);
    if (display_ == nullptr) {
      RCLCPP_ERROR(
        get_logger(), "Cannot open the X display (are DISPLAY and XAUTHORITY set?): keyboard "
        "disabled.");
    } else {
      RCLCPP_INFO(
        get_logger(),
        "Display '%s'. Keys: a/d or left/right steer, w or up accelerator, s or down brake, z/x/v "
        "MANUAL/STEER_ONLY/AUTONOMOUS, f/b/n gear D/R/N. Keys are read whichever window has the "
        "focus.",
        XDisplayString(display_));
    }

    // A wall timer: the keyboard is read in real time, whatever the simulation clock does.
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate), [this]() { on_timer(); });
  }

  ~KeyboardX11ToJoyNode() override
  {
    if (display_ != nullptr) {
      XCloseDisplay(display_);
    }
  }

private:
  bool is_pressed(const char keymap[32], const KeySym keysym) const
  {
    const KeyCode keycode = XKeysymToKeycode(display_, keysym);
    return keycode != 0 && (keymap[keycode / 8] & (1 << (keycode % 8))) != 0;
  }

  KeyState read_keys() const
  {
    KeyState keys;
    if (display_ == nullptr) {
      return keys;
    }
    char keymap[32];
    XQueryKeymap(display_, keymap);
    keys.steer_left = is_pressed(keymap, XK_a) || is_pressed(keymap, XK_Left);
    keys.steer_right = is_pressed(keymap, XK_d) || is_pressed(keymap, XK_Right);
    keys.accel = is_pressed(keymap, XK_w) || is_pressed(keymap, XK_Up);
    keys.brake = is_pressed(keymap, XK_s) || is_pressed(keymap, XK_Down);
    keys.manual = is_pressed(keymap, XK_z);
    keys.steer_only = is_pressed(keymap, XK_x);
    keys.autonomous = is_pressed(keymap, XK_v);
    keys.gear_drive = is_pressed(keymap, XK_f);
    keys.gear_reverse = is_pressed(keymap, XK_b);
    keys.gear_neutral = is_pressed(keymap, XK_n);
    return keys;
  }

  void on_timer()
  {
    sensor_msgs::msg::Joy joy = make_joy(read_keys());
    joy.header.stamp = now();
    joy_pub_->publish(joy);
  }

  Display * display_{nullptr};
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace manual_controller

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<manual_controller::KeyboardX11ToJoyNode>());
  rclcpp::shutdown();
  return 0;
}

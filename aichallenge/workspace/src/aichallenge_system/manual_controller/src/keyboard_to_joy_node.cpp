// Keyboard -> sensor_msgs/Joy (evdev, OS-level key events).
//
// Publishes the joystick message of the manual controller from a keyboard instead of a gamepad.
// The keys are read from a Linux input device (/dev/input/event*), so they are read whichever
// window has the focus, simultaneous holds work, and no TTY or X11 is needed (only the `input`
// group). Use keyboard_x11_to_joy_node over a remote desktop.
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

#include <dirent.h>
#include <fcntl.h>
#include <linux/input.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

namespace manual_controller
{
namespace
{
bool is_key_supported(const int fd, const int code)
{
  unsigned long bits[(KEY_MAX / (8 * sizeof(unsigned long))) + 1];  // NOLINT(runtime/int): ioctl
  std::memset(bits, 0, sizeof(bits));
  if (ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(bits)), bits) < 0) {
    return false;
  }
  const std::size_t bits_per_word = 8 * sizeof(bits[0]);
  return ((bits[code / bits_per_word] >> (code % bits_per_word)) & 1UL) != 0;
}
}  // namespace

class KeyboardToJoyNode : public rclcpp::Node
{
public:
  KeyboardToJoyNode() : Node("keyboard_to_joy")
  {
    const double publish_rate = declare_parameter<double>("publish_rate");
    if (publish_rate <= 0.0) {
      throw std::invalid_argument("publish_rate must be positive");
    }
    const std::string device_path = declare_parameter<std::string>("device_path");

    joy_pub_ = create_publisher<sensor_msgs::msg::Joy>("joy", rclcpp::QoS(1));
    open_device(device_path);

    // A wall timer: the keyboard is read in real time, whatever the simulation clock does.
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate), [this]() { on_timer(); });

    RCLCPP_INFO(
      get_logger(),
      "Keys: a/d or left/right steer, w or up accelerator, s or down brake, z/x/v "
      "MANUAL/STEER_ONLY/AUTONOMOUS, f/b/n gear D/R/N. Keys are read whichever window has the "
      "focus.");
  }

  ~KeyboardToJoyNode() override
  {
    if (fd_ >= 0) {
      close(fd_);
    }
  }

private:
  void open_device(const std::string & device_path)
  {
    if (!device_path.empty()) {
      fd_ = open(device_path.c_str(), O_RDONLY | O_NONBLOCK);
      if (fd_ < 0) {
        RCLCPP_ERROR(get_logger(), "Cannot open '%s': keyboard disabled.", device_path.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "Keyboard device: %s", device_path.c_str());
      }
      return;
    }

    // Auto-detect: the first /dev/input/event* that reports the W, A, S and D keys.
    DIR * dir = opendir("/dev/input");
    if (dir == nullptr) {
      RCLCPP_ERROR(get_logger(), "Cannot open /dev/input: keyboard disabled.");
      return;
    }
    for (const dirent * entry = readdir(dir); entry != nullptr && fd_ < 0; entry = readdir(dir)) {
      if (std::strncmp(entry->d_name, "event", 5) != 0) {
        continue;
      }
      const std::string path = std::string("/dev/input/") + entry->d_name;
      const int fd = open(path.c_str(), O_RDONLY | O_NONBLOCK);
      if (fd < 0) {
        continue;
      }
      if (
        is_key_supported(fd, KEY_W) && is_key_supported(fd, KEY_A) &&
        is_key_supported(fd, KEY_S) && is_key_supported(fd, KEY_D))
      {
        fd_ = fd;
        RCLCPP_INFO(get_logger(), "Keyboard device (auto-detected): %s", path.c_str());
      } else {
        close(fd);
      }
    }
    closedir(dir);
    if (fd_ < 0) {
      RCLCPP_ERROR(
        get_logger(), "No keyboard found under /dev/input: set the device_path parameter.");
    }
  }

  void read_events()
  {
    if (fd_ < 0) {
      return;
    }
    input_event event;
    while (read(fd_, &event, sizeof(event)) == sizeof(event)) {
      if (event.type != EV_KEY) {
        continue;
      }
      const bool down = event.value != 0;  // 1: press, 2: repeat, 0: release
      switch (event.code) {
        case KEY_A: a_ = down; break;
        case KEY_D: d_ = down; break;
        case KEY_W: w_ = down; break;
        case KEY_S: s_ = down; break;
        case KEY_LEFT: left_ = down; break;
        case KEY_RIGHT: right_ = down; break;
        case KEY_UP: up_ = down; break;
        case KEY_DOWN: down_ = down; break;
        case KEY_Z: keys_.manual = down; break;
        case KEY_X: keys_.steer_only = down; break;
        case KEY_V: keys_.autonomous = down; break;
        case KEY_F: keys_.gear_drive = down; break;
        case KEY_B: keys_.gear_reverse = down; break;
        case KEY_N: keys_.gear_neutral = down; break;
        default: break;
      }
    }
    keys_.steer_left = a_ || left_;
    keys_.steer_right = d_ || right_;
    keys_.accel = w_ || up_;
    keys_.brake = s_ || down_;
  }

  void on_timer()
  {
    read_events();
    sensor_msgs::msg::Joy joy = make_joy(keys_);
    joy.header.stamp = now();
    joy_pub_->publish(joy);
  }

  KeyState keys_;
  // The letter and the arrow key of the same operation are tracked separately, so releasing one
  // while the other is held keeps the operation.
  bool a_{false}, d_{false}, w_{false}, s_{false};
  bool left_{false}, right_{false}, up_{false}, down_{false};
  int fd_{-1};

  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace manual_controller

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<manual_controller::KeyboardToJoyNode>());
  rclcpp::shutdown();
  return 0;
}

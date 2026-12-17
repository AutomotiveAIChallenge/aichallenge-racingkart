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

// Keyboard -> sensor_msgs/Joy, read from the Linux input devices (/dev/input/event*).
//
// The keys are read whichever window has the focus, and no TTY or X11 is needed (only the `input`
// group). Use keyboard_x11_to_joy_node over a remote desktop, where the keystrokes do not reach
// the input devices. The keys are listed in keyboard_joy.hpp.
//
// Every keyboard is read, so it does not matter which one is used. The state of the keys is
// asked from the device in every cycle (EVIOCGKEY) instead of following the press and release
// events, so a key cannot stay held because an event was missed.

#include "keyboard_joy.hpp"

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/joy.hpp>

#include <dirent.h>
#include <fcntl.h>
#include <linux/input.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstring>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace manual_controller
{
namespace
{
// Interval between the attempts to open the keyboards while none is open.
constexpr std::chrono::seconds reopen_interval{1};
// Interval of the repeated log while the keyboard cannot be read [ms].
constexpr int unreadable_log_throttle_ms = 5000;

// Bit array of the key codes, as the input devices report it.
using KeyBits = std::array<unsigned long, KEY_MAX / (8 * sizeof(unsigned long)) + 1>;  // NOLINT

bool is_bit_set(const KeyBits & bits, const int code)
{
  const std::size_t bits_per_word = 8 * sizeof(bits[0]);
  return ((bits[code / bits_per_word] >> (code % bits_per_word)) & 1UL) != 0;
}

int to_key_code(const Key key)
{
  switch (key) {
    case Key::A: return KEY_A;
    case Key::D: return KEY_D;
    case Key::W: return KEY_W;
    case Key::S: return KEY_S;
    case Key::Left: return KEY_LEFT;
    case Key::Right: return KEY_RIGHT;
    case Key::Up: return KEY_UP;
    case Key::Down: return KEY_DOWN;
    case Key::Z: return KEY_Z;
    case Key::X: return KEY_X;
    case Key::C: return KEY_C;
    case Key::F: return KEY_F;
    case Key::B: return KEY_B;
    case Key::N: return KEY_N;
  }
  return KEY_RESERVED;
}

// A device is a keyboard when it has every key that is read.
bool is_keyboard(const int fd)
{
  KeyBits supported{};
  if (ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(supported)), supported.data()) < 0) {
    return false;
  }
  for (const Key key : all_keys) {
    if (!is_bit_set(supported, to_key_code(key))) {
      return false;
    }
  }
  return true;
}

std::vector<std::string> list_input_devices()
{
  std::vector<std::string> paths;
  DIR * dir = opendir("/dev/input");
  if (dir == nullptr) {
    return paths;
  }
  for (const dirent * entry = readdir(dir); entry != nullptr; entry = readdir(dir)) {
    if (std::strncmp(entry->d_name, "event", 5) == 0) {
      paths.push_back(std::string("/dev/input/") + entry->d_name);
    }
  }
  closedir(dir);
  return paths;
}

class KeyboardToJoyNode : public rclcpp::Node
{
public:
  KeyboardToJoyNode() : Node("keyboard_to_joy")
  {
    const double publish_rate = declare_parameter<double>("publish_rate");
    if (publish_rate <= 0.0) {
      throw std::invalid_argument("publish_rate must be positive");
    }
    // The device to read, or empty to read every keyboard under /dev/input.
    device_path_ = declare_parameter<std::string>("device_path");

    joy_pub_ = create_publisher<sensor_msgs::msg::Joy>("joy", rclcpp::QoS(1));
    open_devices();

    // A wall timer: the keyboard is read in real time, whatever the simulation clock does.
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate), [this]() { on_timer(); });

    RCLCPP_INFO(get_logger(), "Keys (read whichever window has the focus): %s", key_help);
  }

  ~KeyboardToJoyNode() override
  {
    for (const Device & device : devices_) {
      close(device.fd);
    }
  }

private:
  struct Device
  {
    std::string path;
    int fd;
  };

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

  // The keys held now, or nothing when no keyboard can be read. While none is open, opening is
  // tried again every reopen_interval.
  std::optional<PressedKeys> read_keys()
  {
    if (devices_.empty()) {
      const auto now = std::chrono::steady_clock::now();
      if (now - last_open_time_ >= reopen_interval) {
        open_devices();
      }
    }

    // A key is held when it is held on any of the keyboards.
    KeyBits held{};
    for (auto device = devices_.begin(); device != devices_.end(); ) {
      KeyBits bits{};
      if (ioctl(device->fd, EVIOCGKEY(sizeof(bits)), bits.data()) < 0) {
        // The keyboard was unplugged.
        RCLCPP_WARN(get_logger(), "Keyboard device lost: %s", device->path.c_str());
        close(device->fd);
        device = devices_.erase(device);
        continue;
      }
      for (std::size_t i = 0; i < held.size(); ++i) {
        held[i] |= bits[i];
      }
      ++device;
    }
    if (devices_.empty()) {
      return std::nullopt;
    }
    PressedKeys pressed{};
    for (const Key key : all_keys) {
      pressed[key_index(key)] = is_bit_set(held, to_key_code(key));
    }
    return pressed;
  }

  void open_devices()
  {
    last_open_time_ = std::chrono::steady_clock::now();
    const bool is_auto = device_path_.empty();
    for (const std::string & path :
      is_auto ? list_input_devices() : std::vector<std::string>{device_path_})
    {
      const int fd = open(path.c_str(), O_RDONLY | O_NONBLOCK);
      if (fd < 0) {
        continue;
      }
      // A device given by the parameter is used as it is.
      if (is_auto && !is_keyboard(fd)) {
        close(fd);
        continue;
      }
      RCLCPP_INFO(get_logger(), "Keyboard device: %s", path.c_str());
      devices_.push_back({path, fd});
    }
    if (!devices_.empty() || has_reported_no_device_) {
      return;
    }
    has_reported_no_device_ = true;
    if (is_auto) {
      RCLCPP_ERROR(
        get_logger(),
        "No readable keyboard under /dev/input (is the user in the `input` group?).");
    } else {
      RCLCPP_ERROR(get_logger(), "Cannot open the keyboard device '%s'.", device_path_.c_str());
    }
  }

  std::string device_path_;
  std::vector<Device> devices_;
  std::chrono::steady_clock::time_point last_open_time_;
  bool has_reported_no_device_{false};

  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace manual_controller

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<manual_controller::KeyboardToJoyNode>());
  rclcpp::shutdown();
  return 0;
}

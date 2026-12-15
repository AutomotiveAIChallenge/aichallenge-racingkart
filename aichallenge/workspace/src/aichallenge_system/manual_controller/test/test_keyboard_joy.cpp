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

// Tests of the keyboard input: which key does what, and the joystick message built from the
// keys. The message is checked through the manual controller with the mapping of the shipped
// parameter file (Logitech Gamepad F310): what matters is what the manual controller does with it.

#include "keyboard_joy.hpp"
#include "manual_controller.hpp"

#include <autoware_auto_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_auto_vehicle_msgs/msg/gear_command.hpp>

#include <gtest/gtest.h>

#include <set>

namespace manual_controller
{
namespace
{
using autoware_auto_vehicle_msgs::msg::ControlModeReport;
using autoware_auto_vehicle_msgs::msg::GearCommand;

// The mapping of config/manual_controller.param.yaml.
ManualControllerConfig make_config()
{
  ManualControllerConfig config;
  config.mapping.steer_axis = 0;
  config.mapping.accel_axis = 5;
  config.mapping.brake_axis = 2;
  config.mapping.gear_neutral_axis = 6;
  config.mapping.gear_drive_reverse_axis = 7;
  config.mapping.manual_button = 0;
  config.mapping.steer_only_button = 2;
  config.mapping.autonomous_button = 3;
  config.mapping.trigger_released_value = 1.0;
  config.mapping.trigger_pressed_value = -1.0;
  config.max_steer_ratio = 0.9;
  config.joy_lost_coast_timeout_sec = 2.0;
  config.joy_lost_brake_timeout_sec = 600.0;
  return config;
}

ManualOutput output_for(const KeyState & keys)
{
  ManualController controller(make_config());
  controller.set_joy(make_joy(keys), 0.0);
  return controller.update(0.0);
}

// The operations for the keys that are held.
KeyState keys_for(const std::set<Key> & held)
{
  PressedKeys pressed{};
  for (const Key key : held) {
    pressed[key_index(key)] = true;
  }
  return to_key_state(pressed);
}

TEST(KeyboardKeys, NoKeyHoldsNothing)
{
  const KeyState keys = keys_for({});

  EXPECT_FALSE(keys.steer_left || keys.steer_right || keys.accel || keys.brake);
  EXPECT_FALSE(keys.manual || keys.steer_only || keys.autonomous);
  EXPECT_FALSE(keys.gear_drive || keys.gear_reverse || keys.gear_neutral);
}

// Driving has a letter key and an arrow key: either of them holds the operation.
TEST(KeyboardKeys, LetterAndArrowKeysDrive)
{
  EXPECT_TRUE(keys_for({Key::A}).steer_left);
  EXPECT_TRUE(keys_for({Key::Left}).steer_left);
  EXPECT_TRUE(keys_for({Key::D}).steer_right);
  EXPECT_TRUE(keys_for({Key::Right}).steer_right);
  EXPECT_TRUE(keys_for({Key::W}).accel);
  EXPECT_TRUE(keys_for({Key::Up}).accel);
  EXPECT_TRUE(keys_for({Key::S}).brake);
  EXPECT_TRUE(keys_for({Key::Down}).brake);
}

TEST(KeyboardKeys, ModeAndGearKeys)
{
  EXPECT_TRUE(keys_for({Key::Z}).manual);
  EXPECT_TRUE(keys_for({Key::X}).steer_only);
  EXPECT_TRUE(keys_for({Key::C}).autonomous);
  EXPECT_TRUE(keys_for({Key::F}).gear_drive);
  EXPECT_TRUE(keys_for({Key::B}).gear_reverse);
  EXPECT_TRUE(keys_for({Key::N}).gear_neutral);
}

// Each key holds one operation only.
TEST(KeyboardKeys, AKeyHoldsOneOperation)
{
  for (const Key key : all_keys) {
    const KeyState keys = keys_for({key});
    const int count = keys.steer_left + keys.steer_right + keys.accel + keys.brake + keys.manual +
      keys.steer_only + keys.autonomous + keys.gear_drive + keys.gear_reverse + keys.gear_neutral;
    EXPECT_EQ(count, 1) << "key " << static_cast<int>(key);
  }
}

TEST(KeyboardJoy, HasTheLayoutOfTheGamepad)
{
  const auto joy = make_joy(KeyState{});

  EXPECT_EQ(joy.axes.size(), 8U);
  EXPECT_EQ(joy.buttons.size(), 11U);
}

// No key: a valid joystick with everything released (coasting), not the stop command.
TEST(KeyboardJoy, NoKeyReleasesEverything)
{
  const auto output = output_for(KeyState{});

  EXPECT_EQ(output.joy_state, JoyState::Alive);
  EXPECT_DOUBLE_EQ(output.steer_ratio, 0.0);
  EXPECT_DOUBLE_EQ(output.accel_ratio, 0.0);
  EXPECT_DOUBLE_EQ(output.brake_ratio, 0.0);
  EXPECT_FALSE(output.mode_request.has_value());
  EXPECT_FALSE(output.gear_request.has_value());
}

// A key is on or off, so the steering goes to its limit.
TEST(KeyboardJoy, SteerKeysSteerToTheLimit)
{
  KeyState left;
  left.steer_left = true;
  KeyState right;
  right.steer_right = true;
  KeyState both;
  both.steer_left = true;
  both.steer_right = true;

  EXPECT_DOUBLE_EQ(output_for(left).steer_ratio, 0.9);  // positive to the left
  EXPECT_DOUBLE_EQ(output_for(right).steer_ratio, -0.9);
  EXPECT_DOUBLE_EQ(output_for(both).steer_ratio, 0.0);
}

TEST(KeyboardJoy, AccelAndBrakeKeysPressThePedalsFully)
{
  KeyState accel;
  accel.accel = true;
  KeyState brake;
  brake.brake = true;

  EXPECT_DOUBLE_EQ(output_for(accel).accel_ratio, 1.0);
  EXPECT_DOUBLE_EQ(output_for(accel).brake_ratio, 0.0);
  EXPECT_DOUBLE_EQ(output_for(brake).accel_ratio, 0.0);
  EXPECT_DOUBLE_EQ(output_for(brake).brake_ratio, 1.0);
}

TEST(KeyboardJoy, ModeKeysRequestTheMode)
{
  KeyState manual;
  manual.manual = true;
  KeyState steer_only;
  steer_only.steer_only = true;
  KeyState autonomous;
  autonomous.autonomous = true;

  EXPECT_EQ(output_for(manual).mode_request, ControlModeReport::MANUAL);
  EXPECT_EQ(output_for(steer_only).mode_request, ControlModeReport::AUTONOMOUS_STEER_ONLY);
  EXPECT_EQ(output_for(autonomous).mode_request, ControlModeReport::AUTONOMOUS);
}

TEST(KeyboardJoy, GearKeysRequestTheGear)
{
  KeyState drive;
  drive.gear_drive = true;
  KeyState reverse;
  reverse.gear_reverse = true;
  KeyState neutral;
  neutral.gear_neutral = true;

  EXPECT_EQ(output_for(drive).gear_request, GearCommand::DRIVE);
  EXPECT_EQ(output_for(reverse).gear_request, GearCommand::REVERSE);
  EXPECT_EQ(output_for(neutral).gear_request, GearCommand::NEUTRAL);
}

}  // namespace
}  // namespace manual_controller

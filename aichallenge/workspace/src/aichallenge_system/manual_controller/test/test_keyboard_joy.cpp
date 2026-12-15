// Tests of the joystick message built from the keyboard, checked through the manual controller
// with the mapping of the shipped parameter file (Logitech Gamepad F310): what matters is what
// the manual controller does with the message.

#include "keyboard_joy.hpp"
#include "manual_controller.hpp"

#include <autoware_auto_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_auto_vehicle_msgs/msg/gear_command.hpp>

#include <gtest/gtest.h>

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
  config.mapping.stop_buttons = {4, 5, 6, 7};
  config.mapping.stop_release_buttons = {9, 10};
  config.mapping.trigger_released_value = 1.0;
  config.mapping.trigger_pressed_value = -1.0;
  config.max_steer_ratio = 0.9;
  config.stop_release_hold_sec = 3.0;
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
  EXPECT_FALSE(output.stopped);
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

// The keyboard has no stop key: no key combination enters the stop state.
TEST(KeyboardJoy, NeverStops)
{
  KeyState all;
  all.steer_left = all.steer_right = all.accel = all.brake = true;
  all.manual = all.steer_only = all.autonomous = true;
  all.gear_drive = all.gear_reverse = all.gear_neutral = true;

  EXPECT_FALSE(output_for(all).stopped);
}

}  // namespace
}  // namespace manual_controller

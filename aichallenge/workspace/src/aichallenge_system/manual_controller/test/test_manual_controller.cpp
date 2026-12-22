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

#include "manual_controller.hpp"

#include <autoware_auto_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_auto_vehicle_msgs/msg/gear_command.hpp>

#include <gtest/gtest.h>

#include <initializer_list>
#include <stdexcept>

namespace manual_controller
{
namespace
{
using autoware_auto_vehicle_msgs::msg::ControlModeReport;
using autoware_auto_vehicle_msgs::msg::GearCommand;
using sensor_msgs::msg::Joy;

// Logitech Gamepad F310, the layout of the vehicle driver (keybind/joystick.hpp and mapping.hpp of
// racing_kart_driver).
namespace f310
{
constexpr int left_stick_horizontal = 0;
constexpr int left_trigger = 2;
constexpr int right_trigger = 5;
constexpr int dpad_horizontal = 6;
constexpr int dpad_vertical = 7;
constexpr int button_a = 0;
constexpr int button_b = 1;
constexpr int button_x = 2;
constexpr int button_y = 3;
constexpr std::size_t num_axes = 8;
constexpr std::size_t num_buttons = 11;
}  // namespace f310

constexpr double max_steer_ratio = 0.9;
constexpr double joy_lost_coast_timeout_sec = 2.0;
constexpr double joy_lost_brake_timeout_sec = 600.0;

ManualControllerConfig make_config()
{
  ManualControllerConfig config;
  config.mapping.steer_axis = f310::left_stick_horizontal;
  config.mapping.accel_axis = f310::right_trigger;
  config.mapping.brake_axis = f310::left_trigger;
  config.mapping.gear_neutral_axis = f310::dpad_horizontal;
  config.mapping.gear_drive_reverse_axis = f310::dpad_vertical;
  config.mapping.manual_button = f310::button_a;
  config.mapping.steer_only_button = f310::button_x;
  config.mapping.autonomous_button = f310::button_y;
  config.mapping.trigger_released_value = 1.0;
  config.mapping.trigger_pressed_value = -1.0;
  config.max_steer_ratio = max_steer_ratio;
  config.joy_lost_coast_timeout_sec = joy_lost_coast_timeout_sec;
  config.joy_lost_brake_timeout_sec = joy_lost_brake_timeout_sec;
  return config;
}

// Nothing touched: the sticks at 0 and the triggers released (+1).
Joy make_neutral_joy()
{
  Joy joy;
  joy.axes.assign(f310::num_axes, 0.0F);
  joy.axes[f310::left_trigger] = 1.0F;
  joy.axes[f310::right_trigger] = 1.0F;
  joy.buttons.assign(f310::num_buttons, 0);
  return joy;
}

Joy make_joy_with_buttons(const std::initializer_list<int> pressed)
{
  Joy joy = make_neutral_joy();
  for (const int button : pressed) {
    joy.buttons[button] = 1;
  }
  return joy;
}

Joy make_joy_with_axis(const int axis, const float value)
{
  Joy joy = make_neutral_joy();
  joy.axes[axis] = value;
  return joy;
}

// The output of one cycle for the joystick message.
ManualOutput update_with(ManualController & controller, const Joy & joy, const double now_sec = 0.0)
{
  controller.set_joy(joy, now_sec);
  return controller.update(now_sec);
}

void expect_stop_command(const ManualOutput & output)
{
  EXPECT_DOUBLE_EQ(output.steer_ratio, 0.0);
  EXPECT_DOUBLE_EQ(output.accel_ratio, 0.0);
  EXPECT_DOUBLE_EQ(output.brake_ratio, 1.0);
}

// ---------------------------------------------------------------------------------------------
// Joystick availability
// ---------------------------------------------------------------------------------------------

// The driver publishes the stop commands while it waits for the joystick input.
TEST(ManualControllerJoy, OutputsTheStopCommandBeforeAnyJoy)
{
  ManualController controller(make_config());

  const auto output = controller.update(0.0);

  EXPECT_EQ(output.joy_state, JoyState::Unusable);
  expect_stop_command(output);
  EXPECT_FALSE(output.mode_request.has_value());
  EXPECT_FALSE(output.gear_request.has_value());
}

// A joystick whose axes or buttons do not cover the mapping cannot be read, so it is treated as no
// joystick. Extra axes and buttons are fine: only the indices of the mapping are required.
TEST(ManualControllerJoy, TreatsAJoyThatDoesNotCoverTheMappingAsNoJoy)
{
  ManualController controller(make_config());
  Joy short_axes = make_joy_with_buttons({f310::button_a});
  short_axes.axes.resize(f310::dpad_vertical);  // the last mapped axis is missing
  Joy short_buttons = make_joy_with_buttons({f310::button_a});
  short_buttons.buttons.resize(f310::button_y);  // the last mapped button is missing

  for (const auto & joy : {short_axes, short_buttons, Joy()}) {
    const auto output = update_with(controller, joy);
    EXPECT_EQ(output.joy_state, JoyState::Unusable);
    expect_stop_command(output);
    EXPECT_FALSE(output.mode_request.has_value());
  }
}

TEST(ManualControllerJoy, AcceptsAJoyWithMoreAxesAndButtonsThanTheMapping)
{
  ManualController controller(make_config());
  Joy joy = make_joy_with_buttons({f310::button_a});
  joy.axes.resize(f310::num_axes + 2, 0.0F);
  joy.buttons.resize(f310::num_buttons + 2, 0);

  const auto output = update_with(controller, joy);

  EXPECT_EQ(output.joy_state, JoyState::Alive);
  EXPECT_EQ(output.mode_request, ControlModeReport::MANUAL);
}

// With nothing touched the pedals are released: the kart coasts, it does not brake.
TEST(ManualControllerJoy, NeutralJoyReleasesEverything)
{
  ManualController controller(make_config());

  const auto output = update_with(controller, make_neutral_joy());

  EXPECT_EQ(output.joy_state, JoyState::Alive);
  EXPECT_DOUBLE_EQ(output.steer_ratio, 0.0);
  EXPECT_DOUBLE_EQ(output.accel_ratio, 0.0);
  EXPECT_DOUBLE_EQ(output.brake_ratio, 0.0);
  EXPECT_FALSE(output.mode_request.has_value());
  EXPECT_FALSE(output.gear_request.has_value());
}

// ---------------------------------------------------------------------------------------------
// Steering, accelerator and brake
// ---------------------------------------------------------------------------------------------

TEST(ManualControllerAxes, SteerFollowsTheStickAndIsLimited)
{
  ManualController controller(make_config());
  const auto steer = [&controller](const float axis) {
      return update_with(controller, make_joy_with_axis(f310::left_stick_horizontal, axis))
             .steer_ratio;
    };

  EXPECT_DOUBLE_EQ(steer(0.5F), 0.5);
  EXPECT_DOUBLE_EQ(steer(-0.5F), -0.5);
  EXPECT_DOUBLE_EQ(steer(1.0F), max_steer_ratio);
  EXPECT_DOUBLE_EQ(steer(-1.0F), -max_steer_ratio);
}

// With the default values the trigger axis is +1 when released and -1 when fully pressed.
TEST(ManualControllerAxes, AcceleratorFollowsTheRightTrigger)
{
  ManualController controller(make_config());
  const auto accel = [&controller](const float axis) {
      return update_with(controller, make_joy_with_axis(f310::right_trigger, axis)).accel_ratio;
    };

  EXPECT_DOUBLE_EQ(accel(1.0F), 0.0);
  EXPECT_DOUBLE_EQ(accel(0.0F), 0.5);
  EXPECT_DOUBLE_EQ(accel(-1.0F), 1.0);
}

TEST(ManualControllerAxes, BrakeFollowsTheLeftTrigger)
{
  ManualController controller(make_config());
  const auto brake = [&controller](const float axis) {
      return update_with(controller, make_joy_with_axis(f310::left_trigger, axis)).brake_ratio;
    };

  EXPECT_DOUBLE_EQ(brake(1.0F), 0.0);
  EXPECT_DOUBLE_EQ(brake(0.0F), 0.5);
  EXPECT_DOUBLE_EQ(brake(-1.0F), 1.0);
}

// A gamepad whose triggers are 0 when released and -1 when fully pressed.
TEST(ManualControllerAxes, TriggerValuesAreConfigurable)
{
  auto config = make_config();
  config.mapping.trigger_released_value = 0.0;
  config.mapping.trigger_pressed_value = -1.0;
  ManualController controller(config);
  const auto pedals = [&controller](const float axis) {
      Joy joy = make_neutral_joy();
      joy.axes[f310::right_trigger] = axis;
      joy.axes[f310::left_trigger] = axis;
      return update_with(controller, joy);
    };

  EXPECT_DOUBLE_EQ(pedals(0.0F).accel_ratio, 0.0);
  EXPECT_DOUBLE_EQ(pedals(0.0F).brake_ratio, 0.0);
  EXPECT_DOUBLE_EQ(pedals(-0.5F).accel_ratio, 0.5);
  EXPECT_DOUBLE_EQ(pedals(-0.5F).brake_ratio, 0.5);
  EXPECT_DOUBLE_EQ(pedals(-1.0F).accel_ratio, 1.0);
  EXPECT_DOUBLE_EQ(pedals(-1.0F).brake_ratio, 1.0);
  // Outside the range the ratio is limited to 0 and 1.
  EXPECT_DOUBLE_EQ(pedals(1.0F).accel_ratio, 0.0);
  EXPECT_DOUBLE_EQ(pedals(-2.0F).accel_ratio, 1.0);
}

// A gamepad whose triggers grow when pressed: 0 when released and +1 when fully pressed.
TEST(ManualControllerAxes, TriggerValuesMayGrowWhenPressed)
{
  auto config = make_config();
  config.mapping.trigger_released_value = 0.0;
  config.mapping.trigger_pressed_value = 1.0;
  ManualController controller(config);
  const auto accel = [&controller](const float axis) {
      return update_with(controller, make_joy_with_axis(f310::right_trigger, axis)).accel_ratio;
    };

  EXPECT_DOUBLE_EQ(accel(0.0F), 0.0);
  EXPECT_DOUBLE_EQ(accel(0.5F), 0.5);
  EXPECT_DOUBLE_EQ(accel(1.0F), 1.0);
  EXPECT_DOUBLE_EQ(accel(-1.0F), 0.0);
}

TEST(ManualControllerAxes, RejectsEqualTriggerValues)
{
  auto config = make_config();
  config.mapping.trigger_released_value = 1.0;
  config.mapping.trigger_pressed_value = 1.0;
  EXPECT_THROW(ManualController{config}, std::invalid_argument);
}

// Both ratios are reported as they are. Which one wins is decided when they are converted to an
// acceleration (PedalConverter).
TEST(ManualControllerAxes, ReportsBothPedalsWhenBothArePressed)
{
  ManualController controller(make_config());
  Joy joy = make_neutral_joy();
  joy.axes[f310::right_trigger] = -1.0F;
  joy.axes[f310::left_trigger] = 0.0F;

  const auto output = update_with(controller, joy);

  EXPECT_DOUBLE_EQ(output.accel_ratio, 1.0);
  EXPECT_DOUBLE_EQ(output.brake_ratio, 0.5);
}

// ---------------------------------------------------------------------------------------------
// Driving mode request
// ---------------------------------------------------------------------------------------------

TEST(ManualControllerMode, RequestsTheModeOfTheHeldButton)
{
  ManualController controller(make_config());

  EXPECT_EQ(
    update_with(controller, make_joy_with_buttons({f310::button_a})).mode_request,
    ControlModeReport::MANUAL);
  EXPECT_EQ(
    update_with(controller, make_joy_with_buttons({f310::button_x})).mode_request,
    ControlModeReport::AUTONOMOUS_STEER_ONLY);
  EXPECT_EQ(
    update_with(controller, make_joy_with_buttons({f310::button_y})).mode_request,
    ControlModeReport::AUTONOMOUS);
  EXPECT_FALSE(
    update_with(controller, make_joy_with_buttons({f310::button_b})).mode_request.has_value());
}

// Same order as the driver: MANUAL, then AUTONOMOUS_STEER_ONLY, then AUTONOMOUS.
TEST(ManualControllerMode, PrefersTheSaferModeWhenSeveralButtonsAreHeld)
{
  ManualController controller(make_config());

  EXPECT_EQ(
    update_with(
      controller, make_joy_with_buttons({f310::button_a, f310::button_x, f310::button_y}))
    .mode_request,
    ControlModeReport::MANUAL);
  EXPECT_EQ(
    update_with(controller, make_joy_with_buttons({f310::button_x, f310::button_y})).mode_request,
    ControlModeReport::AUTONOMOUS_STEER_ONLY);
}

// The request is repeated every cycle while the button is held, so the selector gets it even if
// one message is lost. It stops when the button is released: the selector keeps the mode.
TEST(ManualControllerMode, RepeatsTheRequestWhileHeldAndStopsWhenReleased)
{
  ManualController controller(make_config());
  controller.set_joy(make_joy_with_buttons({f310::button_y}), 0.0);

  EXPECT_EQ(controller.update(0.00).mode_request, ControlModeReport::AUTONOMOUS);
  EXPECT_EQ(controller.update(0.05).mode_request, ControlModeReport::AUTONOMOUS);
  EXPECT_EQ(controller.update(0.10).mode_request, ControlModeReport::AUTONOMOUS);

  controller.set_joy(make_neutral_joy(), 0.15);
  EXPECT_FALSE(controller.update(0.15).mode_request.has_value());
}

// ---------------------------------------------------------------------------------------------
// Gear request (D-pad, same axes and order as the driver)
// ---------------------------------------------------------------------------------------------

TEST(ManualControllerGear, RequestsTheGearOfTheDpad)
{
  ManualController controller(make_config());

  EXPECT_EQ(
    update_with(controller, make_joy_with_axis(f310::dpad_horizontal, 1.0F)).gear_request,
    GearCommand::NEUTRAL);
  EXPECT_EQ(
    update_with(controller, make_joy_with_axis(f310::dpad_vertical, 1.0F)).gear_request,
    GearCommand::DRIVE);
  EXPECT_EQ(
    update_with(controller, make_joy_with_axis(f310::dpad_vertical, -1.0F)).gear_request,
    GearCommand::REVERSE);
}

TEST(ManualControllerGear, RequestsNothingWithoutTheDpad)
{
  ManualController controller(make_config());

  EXPECT_FALSE(update_with(controller, make_neutral_joy()).gear_request.has_value());
  // The other horizontal direction has no gear, as in the driver.
  EXPECT_FALSE(
    update_with(controller, make_joy_with_axis(f310::dpad_horizontal, -1.0F))
    .gear_request.has_value());
}

TEST(ManualControllerGear, PrefersNeutralWhenBothDpadAxesArePressed)
{
  ManualController controller(make_config());
  Joy joy = make_neutral_joy();
  joy.axes[f310::dpad_horizontal] = 1.0F;
  joy.axes[f310::dpad_vertical] = 1.0F;

  EXPECT_EQ(update_with(controller, joy).gear_request, GearCommand::NEUTRAL);
}

// ---------------------------------------------------------------------------------------------
// Loss of the joystick messages (the link to the computer of the participant)
// ---------------------------------------------------------------------------------------------

// A joystick with the stick to the left, the accelerator fully pressed and the brake half pressed.
Joy make_driving_joy()
{
  Joy joy = make_neutral_joy();
  joy.axes[f310::left_stick_horizontal] = 0.5F;
  joy.axes[f310::right_trigger] = -1.0F;
  joy.axes[f310::left_trigger] = 0.0F;
  return joy;
}

// A short interruption changes nothing: the last message keeps being used, up to and including
// joy_lost_coast_timeout_sec.
TEST(ManualControllerJoyLoss, KeepsUsingTheLastJoyUntilTheCoastTimeout)
{
  ManualController controller(make_config());
  controller.set_joy(make_driving_joy(), 10.0);

  for (const double now : {10.0, 11.0, 10.0 + joy_lost_coast_timeout_sec}) {
    const auto output = controller.update(now);
    EXPECT_EQ(output.joy_state, JoyState::Alive) << now;
    EXPECT_DOUBLE_EQ(output.steer_ratio, 0.5) << now;
    EXPECT_DOUBLE_EQ(output.accel_ratio, 1.0) << now;
    EXPECT_DOUBLE_EQ(output.brake_ratio, 0.5) << now;
  }
}

// After joy_lost_coast_timeout_sec the accelerator is released. The steering and the brake keep
// their last value, so nothing else changes at that moment.
TEST(ManualControllerJoyLoss, CoastsAfterTheCoastTimeout)
{
  ManualController controller(make_config());
  controller.set_joy(make_driving_joy(), 10.0);

  for (const double now :
    {10.0 + joy_lost_coast_timeout_sec + 0.1, 100.0, 10.0 + joy_lost_brake_timeout_sec})
  {
    const auto output = controller.update(now);
    EXPECT_EQ(output.joy_state, JoyState::Coasting) << now;
    EXPECT_DOUBLE_EQ(output.steer_ratio, 0.5) << now;
    EXPECT_DOUBLE_EQ(output.accel_ratio, 0.0) << now;
    EXPECT_DOUBLE_EQ(output.brake_ratio, 0.5) << now;
  }
}

TEST(ManualControllerJoyLoss, CoastingKeepsTheSteeringLimit)
{
  ManualController controller(make_config());
  controller.set_joy(make_joy_with_axis(f310::left_stick_horizontal, -1.0F), 10.0);

  EXPECT_DOUBLE_EQ(controller.update(20.0).steer_ratio, -max_steer_ratio);
}

// The buttons and the D-pad of the last message are not used while coasting: a button that was
// held when the link was lost must not keep requesting a mode or a gear.
TEST(ManualControllerJoyLoss, CoastingRequestsNothing)
{
  ManualController controller(make_config());
  Joy joy = make_joy_with_buttons({f310::button_y});
  joy.axes[f310::dpad_vertical] = 1.0F;
  controller.set_joy(joy, 10.0);
  ASSERT_EQ(controller.update(10.0).mode_request, ControlModeReport::AUTONOMOUS);
  ASSERT_EQ(controller.update(10.0).gear_request, GearCommand::DRIVE);

  const auto output = controller.update(20.0);

  EXPECT_EQ(output.joy_state, JoyState::Coasting);
  EXPECT_FALSE(output.mode_request.has_value());
  EXPECT_FALSE(output.gear_request.has_value());
}

// After joy_lost_brake_timeout_sec it is the stop command, as when no message has been received.
TEST(ManualControllerJoyLoss, StopsAfterTheStopTimeout)
{
  ManualController controller(make_config());
  controller.set_joy(make_driving_joy(), 10.0);

  const auto output = controller.update(10.0 + joy_lost_brake_timeout_sec + 0.1);

  EXPECT_EQ(output.joy_state, JoyState::Unusable);
  expect_stop_command(output);
  EXPECT_FALSE(output.mode_request.has_value());
  EXPECT_FALSE(output.gear_request.has_value());
}

// A new message ends the coasting and the stop command at once.
TEST(ManualControllerJoyLoss, ANewJoyEndsTheCoastingAndTheStopImmediately)
{
  ManualController controller(make_config());
  controller.set_joy(make_driving_joy(), 10.0);
  ASSERT_EQ(controller.update(20.0).joy_state, JoyState::Coasting);

  auto output = update_with(controller, make_driving_joy(), 20.5);
  EXPECT_EQ(output.joy_state, JoyState::Alive);
  EXPECT_DOUBLE_EQ(output.accel_ratio, 1.0);

  ASSERT_EQ(
    controller.update(20.5 + joy_lost_brake_timeout_sec + 1.0).joy_state, JoyState::Unusable);
  output = update_with(controller, make_driving_joy(), 2000.0);
  EXPECT_EQ(output.joy_state, JoyState::Alive);
  EXPECT_DOUBLE_EQ(output.accel_ratio, 1.0);
  EXPECT_DOUBLE_EQ(output.brake_ratio, 0.5);
}

// A clock that jumps back (a simulation reset) must not be taken as a loss.
TEST(ManualControllerJoyLoss, AClockThatJumpsBackIsNotALoss)
{
  ManualController controller(make_config());
  controller.set_joy(make_driving_joy(), 1000.0);

  const auto output = controller.update(5.0);

  EXPECT_EQ(output.joy_state, JoyState::Alive);
  EXPECT_DOUBLE_EQ(output.accel_ratio, 1.0);
}

TEST(ManualControllerJoyLoss, RejectsInvalidTimeouts)
{
  auto zero_coast = make_config();
  zero_coast.joy_lost_coast_timeout_sec = 0.0;
  EXPECT_THROW(ManualController{zero_coast}, std::invalid_argument);

  auto negative_coast = make_config();
  negative_coast.joy_lost_coast_timeout_sec = -1.0;
  EXPECT_THROW(ManualController{negative_coast}, std::invalid_argument);

  auto stop_before_coast = make_config();
  stop_before_coast.joy_lost_brake_timeout_sec = stop_before_coast.joy_lost_coast_timeout_sec - 0.1;
  EXPECT_THROW(ManualController{stop_before_coast}, std::invalid_argument);

  // Equal timeouts are valid: the stop command comes without a coasting phase.
  auto equal = make_config();
  equal.joy_lost_brake_timeout_sec = equal.joy_lost_coast_timeout_sec;
  EXPECT_NO_THROW(ManualController{equal});
}

// ---------------------------------------------------------------------------------------------
// Mapping
// ---------------------------------------------------------------------------------------------

// Another gamepad is supported by changing the indices of the mapping.
TEST(ManualControllerMapping, UsesTheConfiguredIndices)
{
  ManualControllerConfig config = make_config();
  config.mapping.steer_axis = 3;
  config.mapping.accel_axis = f310::left_trigger;
  config.mapping.brake_axis = f310::right_trigger;
  config.mapping.manual_button = f310::button_b;
  ManualController controller(config);

  Joy joy = make_neutral_joy();
  joy.axes[3] = 0.25F;
  joy.axes[f310::left_trigger] = -1.0F;
  joy.buttons[f310::button_b] = 1;
  const auto output = update_with(controller, joy);

  EXPECT_DOUBLE_EQ(output.steer_ratio, 0.25);
  EXPECT_DOUBLE_EQ(output.accel_ratio, 1.0);
  EXPECT_DOUBLE_EQ(output.brake_ratio, 0.0);
  EXPECT_EQ(output.mode_request, ControlModeReport::MANUAL);
}

}  // namespace
}  // namespace manual_controller

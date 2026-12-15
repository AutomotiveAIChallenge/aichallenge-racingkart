#include "manual_controller.hpp"

#include <autoware_auto_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_auto_vehicle_msgs/msg/gear_command.hpp>

#include <gtest/gtest.h>

#include <initializer_list>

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
constexpr int button_lb = 4;
constexpr int button_rb = 5;
constexpr int button_start = 6;
constexpr int button_back = 7;
constexpr int button_left_stick = 9;
constexpr int button_right_stick = 10;
constexpr std::size_t num_axes = 8;
constexpr std::size_t num_buttons = 11;
}  // namespace f310

constexpr double max_steer_ratio = 0.9;
constexpr double stop_release_hold_sec = 3.0;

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
  config.mapping.stop_buttons = {
    f310::button_lb, f310::button_rb, f310::button_start, f310::button_back};
  config.mapping.stop_release_buttons = {f310::button_left_stick, f310::button_right_stick};
  config.max_steer_ratio = max_steer_ratio;
  config.stop_release_hold_sec = stop_release_hold_sec;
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
  controller.set_joy(joy);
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

  EXPECT_FALSE(output.joy_valid);
  EXPECT_FALSE(output.stopped);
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
  short_buttons.buttons.resize(f310::button_right_stick);  // the last mapped button is missing

  for (const auto & joy : {short_axes, short_buttons, Joy()}) {
    const auto output = update_with(controller, joy);
    EXPECT_FALSE(output.joy_valid);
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

  EXPECT_TRUE(output.joy_valid);
  EXPECT_EQ(output.mode_request, ControlModeReport::MANUAL);
}

// With nothing touched the pedals are released: the kart coasts, it does not brake.
TEST(ManualControllerJoy, NeutralJoyReleasesEverything)
{
  ManualController controller(make_config());

  const auto output = update_with(controller, make_neutral_joy());

  EXPECT_TRUE(output.joy_valid);
  EXPECT_FALSE(output.stopped);
  EXPECT_DOUBLE_EQ(output.steer_ratio, 0.0);
  EXPECT_DOUBLE_EQ(output.accel_ratio, 0.0);
  EXPECT_DOUBLE_EQ(output.brake_ratio, 0.0);
  EXPECT_FALSE(output.mode_request.has_value());
  EXPECT_FALSE(output.gear_request.has_value());
}

// There is no timeout: the last joystick message keeps being used.
TEST(ManualControllerJoy, KeepsUsingTheLastJoy)
{
  ManualController controller(make_config());
  controller.set_joy(make_joy_with_axis(f310::left_stick_horizontal, 0.5F));

  EXPECT_DOUBLE_EQ(controller.update(0.0).steer_ratio, 0.5);
  EXPECT_DOUBLE_EQ(controller.update(1000.0).steer_ratio, 0.5);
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

// The trigger axis is +1 when released and -1 when fully pressed.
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
  controller.set_joy(make_joy_with_buttons({f310::button_y}));

  EXPECT_EQ(controller.update(0.00).mode_request, ControlModeReport::AUTONOMOUS);
  EXPECT_EQ(controller.update(0.05).mode_request, ControlModeReport::AUTONOMOUS);
  EXPECT_EQ(controller.update(0.10).mode_request, ControlModeReport::AUTONOMOUS);

  controller.set_joy(make_neutral_joy());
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
// Stop state
// ---------------------------------------------------------------------------------------------

TEST(ManualControllerStop, EachStopButtonEntersTheStopState)
{
  for (const int button :
    {f310::button_lb, f310::button_rb, f310::button_start, f310::button_back})
  {
    ManualController controller(make_config());

    const auto output = update_with(controller, make_joy_with_buttons({button}));

    EXPECT_TRUE(output.stopped) << "button " << button;
    EXPECT_TRUE(controller.is_stopped());
  }
}

// Full brake, no steering and no accelerator whatever the sticks and triggers say, and MANUAL is
// requested every cycle so the selector uses this command.
TEST(ManualControllerStop, OutputsTheStopCommandAndRequestsManual)
{
  ManualController controller(make_config());
  Joy joy = make_joy_with_buttons({f310::button_rb});
  joy.axes[f310::left_stick_horizontal] = 0.5F;
  joy.axes[f310::right_trigger] = -1.0F;

  const auto output = update_with(controller, joy);

  EXPECT_TRUE(output.stopped);
  expect_stop_command(output);
  EXPECT_EQ(output.mode_request, ControlModeReport::MANUAL);
}

TEST(ManualControllerStop, IsKeptAfterTheStopButtonIsReleased)
{
  ManualController controller(make_config());
  update_with(controller, make_joy_with_buttons({f310::button_rb}), 0.0);

  Joy joy = make_neutral_joy();
  joy.axes[f310::right_trigger] = -1.0F;
  const auto output = update_with(controller, joy, 10.0);

  EXPECT_TRUE(output.stopped);
  expect_stop_command(output);
  EXPECT_EQ(output.mode_request, ControlModeReport::MANUAL);
}

// The mode buttons cannot take the kart out of MANUAL while it is stopped.
TEST(ManualControllerStop, IgnoresTheModeButtons)
{
  ManualController controller(make_config());
  update_with(controller, make_joy_with_buttons({f310::button_rb}));

  EXPECT_EQ(
    update_with(controller, make_joy_with_buttons({f310::button_y})).mode_request,
    ControlModeReport::MANUAL);
  EXPECT_EQ(
    update_with(controller, make_joy_with_buttons({f310::button_x})).mode_request,
    ControlModeReport::MANUAL);
}

// Stopping does not change the gear by itself, but the gear can still be chosen with the D-pad
// (the driver also reads the D-pad during its emergency stop).
TEST(ManualControllerStop, DoesNotRequestAGearByItselfButStillReadsTheDpad)
{
  ManualController controller(make_config());

  EXPECT_FALSE(
    update_with(controller, make_joy_with_buttons({f310::button_rb})).gear_request.has_value());

  EXPECT_EQ(
    update_with(controller, make_joy_with_axis(f310::dpad_vertical, -1.0F)).gear_request,
    GearCommand::REVERSE);
  EXPECT_TRUE(controller.is_stopped());
}

TEST(ManualControllerStop, IsReleasedAfterBothReleaseButtonsAreHeldLongEnough)
{
  ManualController controller(make_config());
  update_with(controller, make_joy_with_buttons({f310::button_rb}), 0.0);
  const Joy release = make_joy_with_buttons({f310::button_left_stick, f310::button_right_stick});

  EXPECT_TRUE(update_with(controller, release, 10.0).stopped);  // the hold starts here
  EXPECT_TRUE(update_with(controller, release, 10.0 + stop_release_hold_sec - 0.1).stopped);
  const auto output = update_with(controller, release, 10.0 + stop_release_hold_sec);

  EXPECT_FALSE(output.stopped);
  EXPECT_FALSE(controller.is_stopped());
  EXPECT_DOUBLE_EQ(output.brake_ratio, 0.0);
  EXPECT_FALSE(output.mode_request.has_value());  // the mode stays MANUAL until a mode button
}

TEST(ManualControllerStop, NeedsBothReleaseButtons)
{
  ManualController controller(make_config());
  update_with(controller, make_joy_with_buttons({f310::button_rb}), 0.0);

  update_with(controller, make_joy_with_buttons({f310::button_left_stick}), 10.0);
  EXPECT_TRUE(update_with(controller, make_joy_with_buttons({f310::button_left_stick}), 20.0).stopped);
  update_with(controller, make_joy_with_buttons({f310::button_right_stick}), 30.0);
  EXPECT_TRUE(
    update_with(controller, make_joy_with_buttons({f310::button_right_stick}), 40.0).stopped);
}

// Letting go of a release button restarts the hold.
TEST(ManualControllerStop, RestartsTheHoldWhenAReleaseButtonIsLetGo)
{
  ManualController controller(make_config());
  update_with(controller, make_joy_with_buttons({f310::button_rb}), 0.0);
  const Joy release = make_joy_with_buttons({f310::button_left_stick, f310::button_right_stick});

  update_with(controller, release, 10.0);
  update_with(controller, make_joy_with_buttons({f310::button_left_stick}), 12.0);
  update_with(controller, release, 12.5);  // the hold restarts here

  EXPECT_TRUE(update_with(controller, release, 12.5 + stop_release_hold_sec - 0.1).stopped);
  EXPECT_FALSE(update_with(controller, release, 12.5 + stop_release_hold_sec).stopped);
}

// A stop button held together with the release buttons wins, as in the driver.
TEST(ManualControllerStop, StopButtonWinsOverTheRelease)
{
  ManualController controller(make_config());
  const Joy stop_and_release = make_joy_with_buttons(
    {f310::button_rb, f310::button_left_stick, f310::button_right_stick});

  update_with(controller, stop_and_release, 0.0);
  const auto output = update_with(controller, stop_and_release, 0.0 + stop_release_hold_sec + 1.0);

  EXPECT_TRUE(output.stopped);
}

TEST(ManualControllerStop, ReleaseButtonsDoNothingWhenNotStopped)
{
  ManualController controller(make_config());
  const Joy release = make_joy_with_buttons({f310::button_left_stick, f310::button_right_stick});

  update_with(controller, release, 0.0);
  const auto output = update_with(controller, release, 10.0);

  EXPECT_FALSE(output.stopped);
  EXPECT_FALSE(output.mode_request.has_value());
}

// The stop state does not depend on the joystick staying readable.
TEST(ManualControllerStop, IsKeptWhileTheJoyIsNotReadableAndTheHoldRestarts)
{
  ManualController controller(make_config());
  update_with(controller, make_joy_with_buttons({f310::button_rb}), 0.0);
  const Joy release = make_joy_with_buttons({f310::button_left_stick, f310::button_right_stick});

  update_with(controller, release, 10.0);
  const auto unreadable = update_with(controller, Joy(), 11.0);
  EXPECT_FALSE(unreadable.joy_valid);
  EXPECT_TRUE(controller.is_stopped());

  update_with(controller, release, 12.0);  // the hold restarts here
  EXPECT_TRUE(update_with(controller, release, 12.0 + stop_release_hold_sec - 0.1).stopped);
  EXPECT_FALSE(update_with(controller, release, 12.0 + stop_release_hold_sec).stopped);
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
  config.mapping.stop_buttons = {8};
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

  // The default stop button is not a stop button any more, the configured one is.
  EXPECT_FALSE(update_with(controller, make_joy_with_buttons({f310::button_rb})).stopped);
  EXPECT_TRUE(update_with(controller, make_joy_with_buttons({8})).stopped);
}

}  // namespace
}  // namespace manual_controller

#include "cmd_selector.hpp"

#include <gtest/gtest.h>

#include <stdexcept>

namespace cmd_selector
{
namespace
{

// A control command whose fields are all derived from `seed`, so two commands built from
// different seeds differ in every field.
AckermannControlCommand make_control_cmd(const int seed)
{
  AckermannControlCommand cmd;
  cmd.stamp.sec = seed;
  cmd.lateral.stamp.sec = seed + 1;
  cmd.lateral.steering_tire_angle = 0.01F * static_cast<float>(seed);
  cmd.lateral.steering_tire_rotation_rate = 0.02F * static_cast<float>(seed);
  cmd.longitudinal.stamp.sec = seed + 2;
  cmd.longitudinal.speed = 0.1F * static_cast<float>(seed);
  cmd.longitudinal.acceleration = 0.2F * static_cast<float>(seed);
  cmd.longitudinal.jerk = 0.3F * static_cast<float>(seed);
  return cmd;
}

GearCommand make_gear_cmd(const std::uint8_t command, const int stamp_sec)
{
  GearCommand cmd;
  cmd.stamp.sec = stamp_sec;
  cmd.command = command;
  return cmd;
}

// ---------------------------------------------------------------------------------------------
// Driving mode
// ---------------------------------------------------------------------------------------------

TEST(CmdSelectorMode, StartsInTheGivenMode)
{
  EXPECT_EQ(CmdSelector(ControlModeReport::AUTONOMOUS).mode(), ControlModeReport::AUTONOMOUS);
  EXPECT_EQ(CmdSelector(ControlModeReport::MANUAL).mode(), ControlModeReport::MANUAL);
  EXPECT_EQ(
    CmdSelector(ControlModeReport::AUTONOMOUS_STEER_ONLY).mode(),
    ControlModeReport::AUTONOMOUS_STEER_ONLY);
}

TEST(CmdSelectorMode, RejectsUnsupportedInitialMode)
{
  EXPECT_THROW(CmdSelector(ControlModeReport::NO_COMMAND), std::invalid_argument);
  EXPECT_THROW(CmdSelector(ControlModeReport::AUTONOMOUS_VELOCITY_ONLY), std::invalid_argument);
  EXPECT_THROW(CmdSelector(ControlModeReport::DISENGAGED), std::invalid_argument);
  EXPECT_THROW(CmdSelector(ControlModeReport::NOT_READY), std::invalid_argument);
}

TEST(CmdSelectorMode, SupportsOnlyManualSteerOnlyAndAutonomous)
{
  EXPECT_TRUE(CmdSelector::is_supported_mode(ControlModeReport::MANUAL));
  EXPECT_TRUE(CmdSelector::is_supported_mode(ControlModeReport::AUTONOMOUS_STEER_ONLY));
  EXPECT_TRUE(CmdSelector::is_supported_mode(ControlModeReport::AUTONOMOUS));
  EXPECT_FALSE(CmdSelector::is_supported_mode(ControlModeReport::NO_COMMAND));
  EXPECT_FALSE(CmdSelector::is_supported_mode(ControlModeReport::AUTONOMOUS_VELOCITY_ONLY));
  EXPECT_FALSE(CmdSelector::is_supported_mode(ControlModeReport::DISENGAGED));
  EXPECT_FALSE(CmdSelector::is_supported_mode(ControlModeReport::NOT_READY));
  EXPECT_FALSE(CmdSelector::is_supported_mode(200));
}

TEST(CmdSelectorMode, ChangesAndKeepsTheRequestedMode)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);

  EXPECT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Changed);
  EXPECT_EQ(selector.mode(), ControlModeReport::MANUAL);

  EXPECT_EQ(
    selector.request_mode(ControlModeReport::AUTONOMOUS_STEER_ONLY), RequestResult::Changed);
  EXPECT_EQ(selector.mode(), ControlModeReport::AUTONOMOUS_STEER_ONLY);

  EXPECT_EQ(selector.request_mode(ControlModeReport::AUTONOMOUS), RequestResult::Changed);
  EXPECT_EQ(selector.mode(), ControlModeReport::AUTONOMOUS);
}

// The manual controller sends the request on every joy frame while the button is held, so the same
// mode arrives many times.
TEST(CmdSelectorMode, RepeatedRequestOfTheCurrentModeIsUnchanged)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);

  EXPECT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Changed);
  EXPECT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Unchanged);
  EXPECT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Unchanged);
  EXPECT_EQ(selector.mode(), ControlModeReport::MANUAL);
}

TEST(CmdSelectorMode, RejectsUnsupportedModeAndKeepsTheCurrentOne)
{
  CmdSelector selector(ControlModeReport::MANUAL);

  EXPECT_EQ(selector.request_mode(ControlModeReport::NO_COMMAND), RequestResult::Rejected);
  EXPECT_EQ(
    selector.request_mode(ControlModeReport::AUTONOMOUS_VELOCITY_ONLY), RequestResult::Rejected);
  EXPECT_EQ(selector.request_mode(ControlModeReport::DISENGAGED), RequestResult::Rejected);
  EXPECT_EQ(selector.request_mode(ControlModeReport::NOT_READY), RequestResult::Rejected);
  EXPECT_EQ(selector.request_mode(200), RequestResult::Rejected);
  EXPECT_EQ(selector.mode(), ControlModeReport::MANUAL);
}

// ---------------------------------------------------------------------------------------------
// Autonomous input selection
// ---------------------------------------------------------------------------------------------

TEST(CmdSelectorAutoInput, StartsWithInputZero)
{
  EXPECT_EQ(CmdSelector(ControlModeReport::AUTONOMOUS).auto_input(), 0U);
  EXPECT_EQ(CmdSelector(ControlModeReport::MANUAL).auto_input(), 0U);
}

TEST(CmdSelectorAutoInput, SelectsEachInput)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);

  EXPECT_EQ(selector.request_auto_input(0), RequestResult::Unchanged);
  EXPECT_EQ(selector.request_auto_input(1), RequestResult::Changed);
  EXPECT_EQ(selector.auto_input(), 1U);
  EXPECT_EQ(selector.request_auto_input(2), RequestResult::Changed);
  EXPECT_EQ(selector.auto_input(), 2U);
  EXPECT_EQ(selector.request_auto_input(2), RequestResult::Unchanged);
  EXPECT_EQ(selector.request_auto_input(0), RequestResult::Changed);
  EXPECT_EQ(selector.auto_input(), 0U);
}

TEST(CmdSelectorAutoInput, RejectsIndexOutOfRange)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);
  ASSERT_EQ(selector.request_auto_input(1), RequestResult::Changed);

  EXPECT_EQ(selector.request_auto_input(auto_input_count), RequestResult::Rejected);
  EXPECT_EQ(selector.request_auto_input(255), RequestResult::Rejected);
  EXPECT_EQ(selector.auto_input(), 1U);
}

// The selection is independent of the driving mode: it can be changed in MANUAL and is used when
// the mode returns to an autonomous one.
TEST(CmdSelectorAutoInput, IsKeptAcrossModeChanges)
{
  CmdSelector selector(ControlModeReport::MANUAL);

  EXPECT_EQ(selector.request_auto_input(2), RequestResult::Changed);
  EXPECT_EQ(selector.request_mode(ControlModeReport::AUTONOMOUS), RequestResult::Changed);
  EXPECT_EQ(selector.auto_input(), 2U);
  EXPECT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Changed);
  EXPECT_EQ(selector.auto_input(), 2U);
}

// ---------------------------------------------------------------------------------------------
// Control command
// ---------------------------------------------------------------------------------------------

TEST(CmdSelectorControlCmd, AutonomousForwardsTheSelectedAutoInputUnchanged)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);
  const auto auto_cmd = make_control_cmd(10);

  const auto output = selector.on_auto_control_cmd(0, auto_cmd);

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, auto_cmd);  // every field, including the stamps
}

TEST(CmdSelectorControlCmd, AutonomousIgnoresTheOtherAutoInputsAndTheManualInput)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);

  EXPECT_FALSE(selector.on_auto_control_cmd(1, make_control_cmd(10)).has_value());
  EXPECT_FALSE(selector.on_auto_control_cmd(2, make_control_cmd(20)).has_value());
  EXPECT_FALSE(selector.on_manual_control_cmd(make_control_cmd(30)).has_value());
}

TEST(CmdSelectorControlCmd, AutonomousFollowsTheAutoInputSelection)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);
  ASSERT_EQ(selector.request_auto_input(1), RequestResult::Changed);
  const auto auto1_cmd = make_control_cmd(10);

  EXPECT_FALSE(selector.on_auto_control_cmd(0, make_control_cmd(20)).has_value());
  const auto output = selector.on_auto_control_cmd(1, auto1_cmd);
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, auto1_cmd);
  EXPECT_FALSE(selector.on_auto_control_cmd(2, make_control_cmd(30)).has_value());
}

TEST(CmdSelectorControlCmd, IgnoresAutoInputIndexOutOfRange)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);

  EXPECT_FALSE(selector.on_auto_control_cmd(auto_input_count, make_control_cmd(10)).has_value());
}

TEST(CmdSelectorControlCmd, ManualForwardsTheManualInputUnchanged)
{
  CmdSelector selector(ControlModeReport::MANUAL);
  const auto manual_cmd = make_control_cmd(10);

  const auto output = selector.on_manual_control_cmd(manual_cmd);

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, manual_cmd);
}

TEST(CmdSelectorControlCmd, ManualIgnoresEveryAutoInput)
{
  CmdSelector selector(ControlModeReport::MANUAL);

  EXPECT_FALSE(selector.on_auto_control_cmd(0, make_control_cmd(10)).has_value());
  EXPECT_FALSE(selector.on_auto_control_cmd(1, make_control_cmd(20)).has_value());
  EXPECT_FALSE(selector.on_auto_control_cmd(2, make_control_cmd(30)).has_value());
}

// Steering from the autonomous input, acceleration from the manual input. A command is published
// when either of them arrives, combined with the latest command of the other.
TEST(CmdSelectorControlCmd, SteerOnlyCombinesAutoLateralWithManualLongitudinal)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY);
  const auto manual_cmd = make_control_cmd(10);
  const auto auto_cmd = make_control_cmd(20);

  // No autonomous command yet: there is no steering to combine.
  EXPECT_FALSE(selector.on_manual_control_cmd(manual_cmd).has_value());
  const auto output = selector.on_auto_control_cmd(0, auto_cmd);

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->stamp, auto_cmd.stamp);
  EXPECT_EQ(output->lateral, auto_cmd.lateral);
  EXPECT_EQ(output->longitudinal, manual_cmd.longitudinal);
}

// The manual command is forwarded too, so the manual brake reaches the vehicle when the autonomous
// controller stops publishing. The steering stays the last one of the autonomous input.
TEST(CmdSelectorControlCmd, SteerOnlyForwardsTheManualCommandWithTheLatestAutoLateral)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY);
  const auto latest_auto_cmd = make_control_cmd(21);
  selector.on_auto_control_cmd(0, make_control_cmd(20));
  selector.on_auto_control_cmd(0, latest_auto_cmd);
  const auto manual_cmd = make_control_cmd(10);

  const auto output = selector.on_manual_control_cmd(manual_cmd);

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->stamp, manual_cmd.stamp);
  EXPECT_EQ(output->lateral, latest_auto_cmd.lateral);
  EXPECT_EQ(output->longitudinal, manual_cmd.longitudinal);
}

// The autonomous lateral command is remembered in every mode, so it is available as soon as the
// mode changes to AUTONOMOUS_STEER_ONLY.
TEST(CmdSelectorControlCmd, SteerOnlyUsesAutoLateralReceivedInAnotherMode)
{
  CmdSelector selector(ControlModeReport::MANUAL);
  const auto auto_cmd = make_control_cmd(20);
  selector.on_auto_control_cmd(0, auto_cmd);
  ASSERT_EQ(
    selector.request_mode(ControlModeReport::AUTONOMOUS_STEER_ONLY), RequestResult::Changed);

  const auto output = selector.on_manual_control_cmd(make_control_cmd(10));

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->lateral, auto_cmd.lateral);
}

// The steering is that of the selected autonomous input, not of the one that sent last. An input
// that has not sent anything has no steering to combine.
TEST(CmdSelectorControlCmd, SteerOnlyManualCommandUsesTheLateralOfTheSelectedAutoInput)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY);
  const auto auto0_cmd = make_control_cmd(20);
  const auto auto1_cmd = make_control_cmd(30);
  selector.on_auto_control_cmd(0, auto0_cmd);
  selector.on_auto_control_cmd(1, auto1_cmd);

  auto output = selector.on_manual_control_cmd(make_control_cmd(10));
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->lateral, auto0_cmd.lateral);

  ASSERT_EQ(selector.request_auto_input(1), RequestResult::Changed);
  output = selector.on_manual_control_cmd(make_control_cmd(11));
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->lateral, auto1_cmd.lateral);

  ASSERT_EQ(selector.request_auto_input(2), RequestResult::Changed);
  EXPECT_FALSE(selector.on_manual_control_cmd(make_control_cmd(12)).has_value());
}

TEST(CmdSelectorControlCmd, AutonomousDoesNotForwardTheManualCommand)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);
  selector.on_auto_control_cmd(0, make_control_cmd(20));

  EXPECT_FALSE(selector.on_manual_control_cmd(make_control_cmd(10)).has_value());
}

TEST(CmdSelectorControlCmd, SteerOnlyUsesTheLatestManualLongitudinal)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY);
  const auto latest_manual_cmd = make_control_cmd(11);
  selector.on_manual_control_cmd(make_control_cmd(10));
  selector.on_manual_control_cmd(latest_manual_cmd);

  const auto output = selector.on_auto_control_cmd(0, make_control_cmd(20));

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->longitudinal, latest_manual_cmd.longitudinal);
}

// The manual longitudinal command is remembered in every mode, so it is available as soon as the
// mode changes to AUTONOMOUS_STEER_ONLY.
TEST(CmdSelectorControlCmd, SteerOnlyUsesManualLongitudinalReceivedInAnotherMode)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);
  const auto manual_cmd = make_control_cmd(10);
  selector.on_manual_control_cmd(manual_cmd);
  ASSERT_EQ(
    selector.request_mode(ControlModeReport::AUTONOMOUS_STEER_ONLY), RequestResult::Changed);

  const auto output = selector.on_auto_control_cmd(0, make_control_cmd(20));

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->longitudinal, manual_cmd.longitudinal);
}

// Without any manual command there is no acceleration to combine, so nothing is published.
TEST(CmdSelectorControlCmd, SteerOnlyPublishesNothingBeforeAnyManualCommand)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY);

  EXPECT_FALSE(selector.on_auto_control_cmd(0, make_control_cmd(20)).has_value());
}

TEST(CmdSelectorControlCmd, SteerOnlyIgnoresTheOtherAutoInputs)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY);
  selector.on_manual_control_cmd(make_control_cmd(10));

  EXPECT_FALSE(selector.on_auto_control_cmd(1, make_control_cmd(20)).has_value());
  EXPECT_FALSE(selector.on_auto_control_cmd(2, make_control_cmd(30)).has_value());
}

TEST(CmdSelectorControlCmd, SteerOnlyFollowsTheAutoInputSelection)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY);
  selector.on_manual_control_cmd(make_control_cmd(10));
  ASSERT_EQ(selector.request_auto_input(2), RequestResult::Changed);
  const auto auto2_cmd = make_control_cmd(30);

  EXPECT_FALSE(selector.on_auto_control_cmd(0, make_control_cmd(20)).has_value());
  const auto output = selector.on_auto_control_cmd(2, auto2_cmd);
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->lateral, auto2_cmd.lateral);
}

TEST(CmdSelectorControlCmd, FollowsTheModeChange)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);
  const auto auto_cmd = make_control_cmd(10);
  const auto manual_cmd = make_control_cmd(20);

  EXPECT_TRUE(selector.on_auto_control_cmd(0, auto_cmd).has_value());
  EXPECT_FALSE(selector.on_manual_control_cmd(manual_cmd).has_value());

  ASSERT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Changed);
  EXPECT_FALSE(selector.on_auto_control_cmd(0, auto_cmd).has_value());
  EXPECT_TRUE(selector.on_manual_control_cmd(manual_cmd).has_value());

  ASSERT_EQ(selector.request_mode(ControlModeReport::AUTONOMOUS), RequestResult::Changed);
  EXPECT_TRUE(selector.on_auto_control_cmd(0, auto_cmd).has_value());
  EXPECT_FALSE(selector.on_manual_control_cmd(manual_cmd).has_value());
}

// ---------------------------------------------------------------------------------------------
// Gear command (same rule as the gear arbiter of the vehicle driver: the autonomous gear is used
// only in AUTONOMOUS, the manual gear in the other modes)
// ---------------------------------------------------------------------------------------------

TEST(CmdSelectorGearCmd, AutonomousForwardsTheSelectedAutoInputUnchanged)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);
  const auto auto_gear = make_gear_cmd(GearCommand::REVERSE, 10);

  const auto output = selector.on_auto_gear_cmd(0, auto_gear);

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, auto_gear);
}

TEST(CmdSelectorGearCmd, AutonomousIgnoresTheOtherAutoInputsAndTheManualInput)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);

  EXPECT_FALSE(selector.on_auto_gear_cmd(1, make_gear_cmd(GearCommand::REVERSE, 10)).has_value());
  EXPECT_FALSE(selector.on_auto_gear_cmd(2, make_gear_cmd(GearCommand::REVERSE, 20)).has_value());
  EXPECT_FALSE(selector.on_manual_gear_cmd(make_gear_cmd(GearCommand::NEUTRAL, 30)).has_value());
}

TEST(CmdSelectorGearCmd, AutonomousFollowsTheAutoInputSelection)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);
  ASSERT_EQ(selector.request_auto_input(1), RequestResult::Changed);
  const auto auto1_gear = make_gear_cmd(GearCommand::REVERSE, 10);

  EXPECT_FALSE(selector.on_auto_gear_cmd(0, make_gear_cmd(GearCommand::DRIVE, 20)).has_value());
  const auto output = selector.on_auto_gear_cmd(1, auto1_gear);
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, auto1_gear);
}

TEST(CmdSelectorGearCmd, IgnoresAutoInputIndexOutOfRange)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS);

  EXPECT_FALSE(
    selector.on_auto_gear_cmd(auto_input_count, make_gear_cmd(GearCommand::DRIVE, 10)).has_value());
}

TEST(CmdSelectorGearCmd, ManualForwardsTheManualInputAndIgnoresEveryAutoInput)
{
  CmdSelector selector(ControlModeReport::MANUAL);
  const auto manual_gear = make_gear_cmd(GearCommand::REVERSE, 10);

  const auto output = selector.on_manual_gear_cmd(manual_gear);
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, manual_gear);

  EXPECT_FALSE(selector.on_auto_gear_cmd(0, make_gear_cmd(GearCommand::DRIVE, 20)).has_value());
  EXPECT_FALSE(selector.on_auto_gear_cmd(1, make_gear_cmd(GearCommand::DRIVE, 30)).has_value());
  EXPECT_FALSE(selector.on_auto_gear_cmd(2, make_gear_cmd(GearCommand::DRIVE, 40)).has_value());
}

// In AUTONOMOUS_STEER_ONLY the acceleration is manual, so the gear is manual too.
TEST(CmdSelectorGearCmd, SteerOnlyForwardsTheManualInputAndIgnoresEveryAutoInput)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY);
  const auto manual_gear = make_gear_cmd(GearCommand::NEUTRAL, 10);

  const auto output = selector.on_manual_gear_cmd(manual_gear);
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, manual_gear);

  EXPECT_FALSE(selector.on_auto_gear_cmd(0, make_gear_cmd(GearCommand::DRIVE, 20)).has_value());
}

// A gear command that arrived while its source was inactive is dropped, not applied later when
// the mode changes: the gear stays as it was until the active source sends a new command.
TEST(CmdSelectorGearCmd, InactiveSourceCommandIsNotAppliedAfterTheModeChange)
{
  CmdSelector selector(ControlModeReport::MANUAL);

  // The autonomous controller asks for REVERSE while the mode is MANUAL: dropped.
  EXPECT_FALSE(selector.on_auto_gear_cmd(0, make_gear_cmd(GearCommand::REVERSE, 10)).has_value());

  // Changing to AUTONOMOUS publishes nothing by itself (there is no call that returns a gear
  // command here), and the next manual command is now the inactive one.
  ASSERT_EQ(selector.request_mode(ControlModeReport::AUTONOMOUS), RequestResult::Changed);
  EXPECT_FALSE(selector.on_manual_gear_cmd(make_gear_cmd(GearCommand::NEUTRAL, 20)).has_value());

  // Only a new autonomous command changes the gear.
  const auto new_auto_gear = make_gear_cmd(GearCommand::DRIVE, 30);
  const auto output = selector.on_auto_gear_cmd(0, new_auto_gear);
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, new_auto_gear);
}

}  // namespace
}  // namespace cmd_selector

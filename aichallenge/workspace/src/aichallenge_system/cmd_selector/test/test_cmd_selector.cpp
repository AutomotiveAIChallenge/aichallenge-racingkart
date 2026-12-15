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

// Speed at and above which the gear commands are dropped [m/s].
constexpr double gear_change_max_speed = 0.5;

CmdSelector make_selector(const std::uint8_t mode)
{
  return CmdSelector(mode, gear_change_max_speed);
}

// A selector that has received the velocity of a vehicle standing still.
CmdSelector make_stopped_selector(const std::uint8_t mode)
{
  CmdSelector selector = make_selector(mode);
  selector.set_vehicle_velocity(0.0);
  return selector;
}

// ---------------------------------------------------------------------------------------------
// Driving mode
// ---------------------------------------------------------------------------------------------

TEST(CmdSelectorMode, StartsInTheGivenMode)
{
  EXPECT_EQ(make_selector(ControlModeReport::AUTONOMOUS).mode(), ControlModeReport::AUTONOMOUS);
  EXPECT_EQ(make_selector(ControlModeReport::MANUAL).mode(), ControlModeReport::MANUAL);
  EXPECT_EQ(
    make_selector(ControlModeReport::AUTONOMOUS_STEER_ONLY).mode(),
    ControlModeReport::AUTONOMOUS_STEER_ONLY);
}

TEST(CmdSelectorMode, RejectsUnsupportedInitialMode)
{
  EXPECT_THROW(make_selector(ControlModeReport::NO_COMMAND), std::invalid_argument);
  EXPECT_THROW(make_selector(ControlModeReport::AUTONOMOUS_VELOCITY_ONLY), std::invalid_argument);
  EXPECT_THROW(make_selector(ControlModeReport::DISENGAGED), std::invalid_argument);
  EXPECT_THROW(make_selector(ControlModeReport::NOT_READY), std::invalid_argument);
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
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);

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
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);

  EXPECT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Changed);
  EXPECT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Unchanged);
  EXPECT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Unchanged);
  EXPECT_EQ(selector.mode(), ControlModeReport::MANUAL);
}

TEST(CmdSelectorMode, RejectsUnsupportedModeAndKeepsTheCurrentOne)
{
  CmdSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);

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
  EXPECT_EQ(make_selector(ControlModeReport::AUTONOMOUS).auto_index(), 0U);
  EXPECT_EQ(make_selector(ControlModeReport::MANUAL).auto_index(), 0U);
}

TEST(CmdSelectorAutoInput, SelectsEachInput)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);

  EXPECT_EQ(selector.request_auto_index(0), RequestResult::Unchanged);
  EXPECT_EQ(selector.request_auto_index(1), RequestResult::Changed);
  EXPECT_EQ(selector.auto_index(), 1U);
  EXPECT_EQ(selector.request_auto_index(2), RequestResult::Changed);
  EXPECT_EQ(selector.auto_index(), 2U);
  EXPECT_EQ(selector.request_auto_index(2), RequestResult::Unchanged);
  EXPECT_EQ(selector.request_auto_index(0), RequestResult::Changed);
  EXPECT_EQ(selector.auto_index(), 0U);
}

TEST(CmdSelectorAutoInput, RejectsIndexOutOfRange)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);
  ASSERT_EQ(selector.request_auto_index(1), RequestResult::Changed);

  EXPECT_EQ(selector.request_auto_index(auto_input_count), RequestResult::Rejected);
  EXPECT_EQ(selector.request_auto_index(255), RequestResult::Rejected);
  EXPECT_EQ(selector.auto_index(), 1U);
}

// The selection is independent of the driving mode: it can be changed in MANUAL and is used when
// the mode returns to an autonomous one.
TEST(CmdSelectorAutoInput, IsKeptAcrossModeChanges)
{
  CmdSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);

  EXPECT_EQ(selector.request_auto_index(2), RequestResult::Changed);
  EXPECT_EQ(selector.request_mode(ControlModeReport::AUTONOMOUS), RequestResult::Changed);
  EXPECT_EQ(selector.auto_index(), 2U);
  EXPECT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Changed);
  EXPECT_EQ(selector.auto_index(), 2U);
}

// ---------------------------------------------------------------------------------------------
// Control command
// ---------------------------------------------------------------------------------------------

TEST(CmdSelectorControlCmd, AutonomousForwardsTheSelectedAutoInputUnchanged)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);
  const auto auto_cmd = make_control_cmd(10);

  const auto output = selector.on_auto_control_cmd(0, auto_cmd);

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, auto_cmd);  // every field, including the stamps
}

TEST(CmdSelectorControlCmd, AutonomousIgnoresTheOtherAutoInputsAndTheManualInput)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);

  EXPECT_FALSE(selector.on_auto_control_cmd(1, make_control_cmd(10)).has_value());
  EXPECT_FALSE(selector.on_auto_control_cmd(2, make_control_cmd(20)).has_value());
  EXPECT_FALSE(selector.on_manual_control_cmd(make_control_cmd(30)).has_value());
}

TEST(CmdSelectorControlCmd, AutonomousFollowsTheAutoInputSelection)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);
  ASSERT_EQ(selector.request_auto_index(1), RequestResult::Changed);
  const auto auto1_cmd = make_control_cmd(10);

  EXPECT_FALSE(selector.on_auto_control_cmd(0, make_control_cmd(20)).has_value());
  const auto output = selector.on_auto_control_cmd(1, auto1_cmd);
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, auto1_cmd);
  EXPECT_FALSE(selector.on_auto_control_cmd(2, make_control_cmd(30)).has_value());
}

TEST(CmdSelectorControlCmd, IgnoresAutoInputIndexOutOfRange)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);

  EXPECT_FALSE(selector.on_auto_control_cmd(auto_input_count, make_control_cmd(10)).has_value());
}

TEST(CmdSelectorControlCmd, ManualForwardsTheManualInputUnchanged)
{
  CmdSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);
  const auto manual_cmd = make_control_cmd(10);

  const auto output = selector.on_manual_control_cmd(manual_cmd);

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, manual_cmd);
}

TEST(CmdSelectorControlCmd, ManualIgnoresEveryAutoInput)
{
  CmdSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);

  EXPECT_FALSE(selector.on_auto_control_cmd(0, make_control_cmd(10)).has_value());
  EXPECT_FALSE(selector.on_auto_control_cmd(1, make_control_cmd(20)).has_value());
  EXPECT_FALSE(selector.on_auto_control_cmd(2, make_control_cmd(30)).has_value());
}

// Steering from the autonomous input, acceleration from the manual input. A command is published
// when either of them arrives, combined with the latest command of the other.
TEST(CmdSelectorControlCmd, SteerOnlyCombinesAutoLateralWithManualLongitudinal)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY, gear_change_max_speed);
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
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY, gear_change_max_speed);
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
  CmdSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);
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
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY, gear_change_max_speed);
  const auto auto0_cmd = make_control_cmd(20);
  const auto auto1_cmd = make_control_cmd(30);
  selector.on_auto_control_cmd(0, auto0_cmd);
  selector.on_auto_control_cmd(1, auto1_cmd);

  auto output = selector.on_manual_control_cmd(make_control_cmd(10));
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->lateral, auto0_cmd.lateral);

  ASSERT_EQ(selector.request_auto_index(1), RequestResult::Changed);
  output = selector.on_manual_control_cmd(make_control_cmd(11));
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->lateral, auto1_cmd.lateral);

  ASSERT_EQ(selector.request_auto_index(2), RequestResult::Changed);
  EXPECT_FALSE(selector.on_manual_control_cmd(make_control_cmd(12)).has_value());
}

TEST(CmdSelectorControlCmd, AutonomousDoesNotForwardTheManualCommand)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);
  selector.on_auto_control_cmd(0, make_control_cmd(20));

  EXPECT_FALSE(selector.on_manual_control_cmd(make_control_cmd(10)).has_value());
}

TEST(CmdSelectorControlCmd, SteerOnlyUsesTheLatestManualLongitudinal)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY, gear_change_max_speed);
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
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);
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
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY, gear_change_max_speed);

  EXPECT_FALSE(selector.on_auto_control_cmd(0, make_control_cmd(20)).has_value());
}

TEST(CmdSelectorControlCmd, SteerOnlyIgnoresTheOtherAutoInputs)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY, gear_change_max_speed);
  selector.on_manual_control_cmd(make_control_cmd(10));

  EXPECT_FALSE(selector.on_auto_control_cmd(1, make_control_cmd(20)).has_value());
  EXPECT_FALSE(selector.on_auto_control_cmd(2, make_control_cmd(30)).has_value());
}

TEST(CmdSelectorControlCmd, SteerOnlyFollowsTheAutoInputSelection)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY, gear_change_max_speed);
  selector.on_manual_control_cmd(make_control_cmd(10));
  ASSERT_EQ(selector.request_auto_index(2), RequestResult::Changed);
  const auto auto2_cmd = make_control_cmd(30);

  EXPECT_FALSE(selector.on_auto_control_cmd(0, make_control_cmd(20)).has_value());
  const auto output = selector.on_auto_control_cmd(2, auto2_cmd);
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->lateral, auto2_cmd.lateral);
}

TEST(CmdSelectorControlCmd, FollowsTheModeChange)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);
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

TEST(CmdSelectorGearCmd, AutonomousPublishesTheSelectedAutoInputUnchanged)
{
  CmdSelector selector = make_stopped_selector(ControlModeReport::AUTONOMOUS);
  EXPECT_EQ(selector.on_auto_gear_cmd(0), GearCmdResult::Publish);
}

TEST(CmdSelectorGearCmd, AutonomousIgnoresTheOtherAutoInputsAndTheManualInput)
{
  CmdSelector selector = make_stopped_selector(ControlModeReport::AUTONOMOUS);

  EXPECT_EQ(selector.on_auto_gear_cmd(1), GearCmdResult::NotSelected);
  EXPECT_EQ(selector.on_auto_gear_cmd(2), GearCmdResult::NotSelected);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::NotSelected);
}

TEST(CmdSelectorGearCmd, AutonomousFollowsTheAutoInputSelection)
{
  CmdSelector selector = make_stopped_selector(ControlModeReport::AUTONOMOUS);
  ASSERT_EQ(selector.request_auto_index(1), RequestResult::Changed);

  EXPECT_EQ(selector.on_auto_gear_cmd(0), GearCmdResult::NotSelected);
  EXPECT_EQ(selector.on_auto_gear_cmd(1), GearCmdResult::Publish);
}

TEST(CmdSelectorGearCmd, IgnoresAutoInputIndexOutOfRange)
{
  CmdSelector selector = make_stopped_selector(ControlModeReport::AUTONOMOUS);

  EXPECT_EQ(selector.on_auto_gear_cmd(auto_input_count), GearCmdResult::NotSelected);
}

TEST(CmdSelectorGearCmd, ManualPublishesTheManualInputAndIgnoresEveryAutoInput)
{
  CmdSelector selector = make_stopped_selector(ControlModeReport::MANUAL);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::Publish);

  EXPECT_EQ(selector.on_auto_gear_cmd(0), GearCmdResult::NotSelected);
  EXPECT_EQ(selector.on_auto_gear_cmd(1), GearCmdResult::NotSelected);
  EXPECT_EQ(selector.on_auto_gear_cmd(2), GearCmdResult::NotSelected);
}

// In AUTONOMOUS_STEER_ONLY the acceleration is manual, so the gear is manual too.
TEST(CmdSelectorGearCmd, SteerOnlyPublishesTheManualInputAndIgnoresEveryAutoInput)
{
  CmdSelector selector = make_stopped_selector(ControlModeReport::AUTONOMOUS_STEER_ONLY);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::Publish);

  EXPECT_EQ(selector.on_auto_gear_cmd(0), GearCmdResult::NotSelected);
}

// A gear command that arrived while its source was inactive is dropped, not applied later when
// the mode changes: the gear stays as it was until the active source sends a new command.
TEST(CmdSelectorGearCmd, InactiveSourceCommandIsNotAppliedAfterTheModeChange)
{
  CmdSelector selector = make_stopped_selector(ControlModeReport::MANUAL);

  // The autonomous controller asks for REVERSE while the mode is MANUAL: dropped.
  EXPECT_EQ(selector.on_auto_gear_cmd(0), GearCmdResult::NotSelected);

  // Changing to AUTONOMOUS publishes nothing by itself (there is no call that returns a gear
  // command here), and the next manual command is now the inactive one.
  ASSERT_EQ(selector.request_mode(ControlModeReport::AUTONOMOUS), RequestResult::Changed);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::NotSelected);

  // Only a new autonomous command changes the gear.
  EXPECT_EQ(selector.on_auto_gear_cmd(0), GearCmdResult::Publish);
}

// ---------------------------------------------------------------------------------------------
// Gear command and the speed of the vehicle (the gear is not changed while the vehicle moves)
// ---------------------------------------------------------------------------------------------

// Until the velocity of the vehicle is received, it is not known to be standing still.
TEST(CmdSelectorGearSpeed, DropsTheGearCommandBeforeAnyVelocity)
{
  const CmdSelector manual(ControlModeReport::MANUAL, gear_change_max_speed);
  const CmdSelector autonomous(ControlModeReport::AUTONOMOUS, gear_change_max_speed);

  EXPECT_EQ(manual.on_manual_gear_cmd(), GearCmdResult::SpeedUnknown);
  EXPECT_EQ(autonomous.on_auto_gear_cmd(0), GearCmdResult::SpeedUnknown);
}

TEST(CmdSelectorGearSpeed, PublishesBelowTheLimitAndDropsAtAndAboveIt)
{
  CmdSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);

  selector.set_vehicle_velocity(gear_change_max_speed - 0.01);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::Publish);
  selector.set_vehicle_velocity(gear_change_max_speed);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::VehicleMoving);
  selector.set_vehicle_velocity(5.0);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::VehicleMoving);
}

// The velocity is negative in reverse: only its magnitude counts.
TEST(CmdSelectorGearSpeed, UsesTheMagnitudeOfTheVelocity)
{
  CmdSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);

  selector.set_vehicle_velocity(-(gear_change_max_speed - 0.01));
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::Publish);
  selector.set_vehicle_velocity(-gear_change_max_speed);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::VehicleMoving);
}

TEST(CmdSelectorGearSpeed, AppliesToTheAutonomousInputToo)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);

  selector.set_vehicle_velocity(3.0);
  EXPECT_EQ(selector.on_auto_gear_cmd(0), GearCmdResult::VehicleMoving);
  selector.set_vehicle_velocity(0.0);
  EXPECT_EQ(selector.on_auto_gear_cmd(0), GearCmdResult::Publish);
}

// An input that is not the active one is reported as such, whatever the speed.
TEST(CmdSelectorGearSpeed, ReportsAnInactiveInputAsNotSelectedWhileMoving)
{
  CmdSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);
  selector.set_vehicle_velocity(3.0);

  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::NotSelected);
  EXPECT_EQ(selector.on_auto_gear_cmd(1), GearCmdResult::NotSelected);
}

TEST(CmdSelectorGearSpeed, RejectsANonPositiveLimit)
{
  EXPECT_THROW(CmdSelector(ControlModeReport::MANUAL, 0.0), std::invalid_argument);
  EXPECT_THROW(CmdSelector(ControlModeReport::MANUAL, -0.5), std::invalid_argument);
}

}  // namespace
}  // namespace cmd_selector

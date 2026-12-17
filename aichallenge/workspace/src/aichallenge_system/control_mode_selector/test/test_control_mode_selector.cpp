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

#include "control_mode_selector.hpp"

#include <gtest/gtest.h>

#include <stdexcept>

namespace control_mode_selector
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

ControlModeSelector make_selector(const std::uint8_t mode)
{
  return ControlModeSelector(mode, gear_change_max_speed);
}

// A selector that has received the velocity of a vehicle standing still.
ControlModeSelector make_stopped_selector(const std::uint8_t mode)
{
  ControlModeSelector selector = make_selector(mode);
  selector.set_vehicle_velocity(0.0);
  return selector;
}

// ---------------------------------------------------------------------------------------------
// Driving mode
// ---------------------------------------------------------------------------------------------

TEST(ControlModeSelectorMode, StartsInTheGivenMode)
{
  EXPECT_EQ(make_selector(ControlModeReport::AUTONOMOUS).mode(), ControlModeReport::AUTONOMOUS);
  EXPECT_EQ(make_selector(ControlModeReport::MANUAL).mode(), ControlModeReport::MANUAL);
  EXPECT_EQ(
    make_selector(ControlModeReport::AUTONOMOUS_STEER_ONLY).mode(),
    ControlModeReport::AUTONOMOUS_STEER_ONLY);
}

TEST(ControlModeSelectorMode, RejectsUnsupportedInitialMode)
{
  EXPECT_THROW(make_selector(ControlModeReport::NO_COMMAND), std::invalid_argument);
  EXPECT_THROW(make_selector(ControlModeReport::AUTONOMOUS_VELOCITY_ONLY), std::invalid_argument);
  EXPECT_THROW(make_selector(ControlModeReport::DISENGAGED), std::invalid_argument);
  EXPECT_THROW(make_selector(ControlModeReport::NOT_READY), std::invalid_argument);
}

TEST(ControlModeSelectorMode, SupportsOnlyManualSteerOnlyAndAutonomous)
{
  EXPECT_TRUE(ControlModeSelector::is_supported_mode(ControlModeReport::MANUAL));
  EXPECT_TRUE(ControlModeSelector::is_supported_mode(ControlModeReport::AUTONOMOUS_STEER_ONLY));
  EXPECT_TRUE(ControlModeSelector::is_supported_mode(ControlModeReport::AUTONOMOUS));
  EXPECT_FALSE(ControlModeSelector::is_supported_mode(ControlModeReport::NO_COMMAND));
  EXPECT_FALSE(ControlModeSelector::is_supported_mode(ControlModeReport::AUTONOMOUS_VELOCITY_ONLY));
  EXPECT_FALSE(ControlModeSelector::is_supported_mode(ControlModeReport::DISENGAGED));
  EXPECT_FALSE(ControlModeSelector::is_supported_mode(ControlModeReport::NOT_READY));
  EXPECT_FALSE(ControlModeSelector::is_supported_mode(200));
}

TEST(ControlModeSelectorMode, ChangesAndKeepsTheRequestedMode)
{
  ControlModeSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);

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
TEST(ControlModeSelectorMode, RepeatedRequestOfTheCurrentModeIsUnchanged)
{
  ControlModeSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);

  EXPECT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Changed);
  EXPECT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Unchanged);
  EXPECT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Unchanged);
  EXPECT_EQ(selector.mode(), ControlModeReport::MANUAL);
}

TEST(ControlModeSelectorMode, RejectsUnsupportedModeAndKeepsTheCurrentOne)
{
  ControlModeSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);

  EXPECT_EQ(selector.request_mode(ControlModeReport::NO_COMMAND), RequestResult::Rejected);
  EXPECT_EQ(
    selector.request_mode(ControlModeReport::AUTONOMOUS_VELOCITY_ONLY), RequestResult::Rejected);
  EXPECT_EQ(selector.request_mode(ControlModeReport::DISENGAGED), RequestResult::Rejected);
  EXPECT_EQ(selector.request_mode(ControlModeReport::NOT_READY), RequestResult::Rejected);
  EXPECT_EQ(selector.request_mode(200), RequestResult::Rejected);
  EXPECT_EQ(selector.mode(), ControlModeReport::MANUAL);
}

// ---------------------------------------------------------------------------------------------
// Control command
// ---------------------------------------------------------------------------------------------

TEST(ControlModeSelectorControlCmd, AutonomousForwardsTheAutoInputUnchanged)
{
  ControlModeSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);
  const auto auto_cmd = make_control_cmd(10);

  const auto output = selector.on_auto_control_cmd(auto_cmd);

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, auto_cmd);  // every field, including the stamps
}

TEST(ControlModeSelectorControlCmd, AutonomousIgnoresTheManualInput)
{
  ControlModeSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);

  EXPECT_FALSE(selector.on_manual_control_cmd(make_control_cmd(30)).has_value());
}

TEST(ControlModeSelectorControlCmd, ManualForwardsTheManualInputUnchanged)
{
  ControlModeSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);
  const auto manual_cmd = make_control_cmd(10);

  const auto output = selector.on_manual_control_cmd(manual_cmd);

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(*output, manual_cmd);
}

TEST(ControlModeSelectorControlCmd, ManualIgnoresTheAutoInput)
{
  ControlModeSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);

  EXPECT_FALSE(selector.on_auto_control_cmd(make_control_cmd(10)).has_value());
}

// Steering from the autonomous input, acceleration from the manual input. A command is published
// when either of them arrives, combined with the latest command of the other.
TEST(ControlModeSelectorControlCmd, SteerOnlyCombinesAutoLateralWithManualLongitudinal)
{
  ControlModeSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY, gear_change_max_speed);
  const auto manual_cmd = make_control_cmd(10);
  const auto auto_cmd = make_control_cmd(20);

  // No autonomous command yet: there is no steering to combine.
  EXPECT_FALSE(selector.on_manual_control_cmd(manual_cmd).has_value());
  const auto output = selector.on_auto_control_cmd(auto_cmd);

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->stamp, auto_cmd.stamp);
  EXPECT_EQ(output->lateral, auto_cmd.lateral);
  EXPECT_EQ(output->longitudinal, manual_cmd.longitudinal);
}

// The manual command is forwarded too, so the manual brake reaches the vehicle when the autonomous
// controller stops publishing. The steering stays the last one of the autonomous input.
TEST(ControlModeSelectorControlCmd, SteerOnlyForwardsTheManualCommandWithTheLatestAutoLateral)
{
  ControlModeSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY, gear_change_max_speed);
  const auto latest_auto_cmd = make_control_cmd(21);
  selector.on_auto_control_cmd(make_control_cmd(20));
  selector.on_auto_control_cmd(latest_auto_cmd);
  const auto manual_cmd = make_control_cmd(10);

  const auto output = selector.on_manual_control_cmd(manual_cmd);

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->stamp, manual_cmd.stamp);
  EXPECT_EQ(output->lateral, latest_auto_cmd.lateral);
  EXPECT_EQ(output->longitudinal, manual_cmd.longitudinal);
}

// The autonomous lateral command is remembered in every mode, so it is available as soon as the
// mode changes to AUTONOMOUS_STEER_ONLY.
TEST(ControlModeSelectorControlCmd, SteerOnlyUsesAutoLateralReceivedInAnotherMode)
{
  ControlModeSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);
  const auto auto_cmd = make_control_cmd(20);
  selector.on_auto_control_cmd(auto_cmd);
  ASSERT_EQ(
    selector.request_mode(ControlModeReport::AUTONOMOUS_STEER_ONLY), RequestResult::Changed);

  const auto output = selector.on_manual_control_cmd(make_control_cmd(10));

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->lateral, auto_cmd.lateral);
}

TEST(ControlModeSelectorControlCmd, AutonomousDoesNotForwardTheManualCommand)
{
  ControlModeSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);
  selector.on_auto_control_cmd(make_control_cmd(20));

  EXPECT_FALSE(selector.on_manual_control_cmd(make_control_cmd(10)).has_value());
}

TEST(ControlModeSelectorControlCmd, SteerOnlyUsesTheLatestManualLongitudinal)
{
  ControlModeSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY, gear_change_max_speed);
  const auto latest_manual_cmd = make_control_cmd(11);
  selector.on_manual_control_cmd(make_control_cmd(10));
  selector.on_manual_control_cmd(latest_manual_cmd);

  const auto output = selector.on_auto_control_cmd(make_control_cmd(20));

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->longitudinal, latest_manual_cmd.longitudinal);
}

// The manual longitudinal command is remembered in every mode, so it is available as soon as the
// mode changes to AUTONOMOUS_STEER_ONLY.
TEST(ControlModeSelectorControlCmd, SteerOnlyUsesManualLongitudinalReceivedInAnotherMode)
{
  ControlModeSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);
  const auto manual_cmd = make_control_cmd(10);
  selector.on_manual_control_cmd(manual_cmd);
  ASSERT_EQ(
    selector.request_mode(ControlModeReport::AUTONOMOUS_STEER_ONLY), RequestResult::Changed);

  const auto output = selector.on_auto_control_cmd(make_control_cmd(20));

  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->longitudinal, manual_cmd.longitudinal);
}

// Without any manual command there is no acceleration to combine, so nothing is published.
TEST(ControlModeSelectorControlCmd, SteerOnlyPublishesNothingBeforeAnyManualCommand)
{
  ControlModeSelector selector(ControlModeReport::AUTONOMOUS_STEER_ONLY, gear_change_max_speed);

  EXPECT_FALSE(selector.on_auto_control_cmd(make_control_cmd(20)).has_value());
}

TEST(ControlModeSelectorControlCmd, FollowsTheModeChange)
{
  ControlModeSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);
  const auto auto_cmd = make_control_cmd(10);
  const auto manual_cmd = make_control_cmd(20);

  EXPECT_TRUE(selector.on_auto_control_cmd(auto_cmd).has_value());
  EXPECT_FALSE(selector.on_manual_control_cmd(manual_cmd).has_value());

  ASSERT_EQ(selector.request_mode(ControlModeReport::MANUAL), RequestResult::Changed);
  EXPECT_FALSE(selector.on_auto_control_cmd(auto_cmd).has_value());
  EXPECT_TRUE(selector.on_manual_control_cmd(manual_cmd).has_value());

  ASSERT_EQ(selector.request_mode(ControlModeReport::AUTONOMOUS), RequestResult::Changed);
  EXPECT_TRUE(selector.on_auto_control_cmd(auto_cmd).has_value());
  EXPECT_FALSE(selector.on_manual_control_cmd(manual_cmd).has_value());
}

// ---------------------------------------------------------------------------------------------
// Gear command (same rule as the gear arbiter of the vehicle driver: the autonomous gear is used
// only in AUTONOMOUS, the manual gear in the other modes)
// ---------------------------------------------------------------------------------------------

TEST(ControlModeSelectorGearCmd, AutonomousPublishesTheAutoInputUnchanged)
{
  ControlModeSelector selector = make_stopped_selector(ControlModeReport::AUTONOMOUS);
  EXPECT_EQ(selector.on_auto_gear_cmd(), GearCmdResult::Publish);
}

TEST(ControlModeSelectorGearCmd, AutonomousIgnoresTheManualInput)
{
  ControlModeSelector selector = make_stopped_selector(ControlModeReport::AUTONOMOUS);

  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::NotSelected);
}

TEST(ControlModeSelectorGearCmd, ManualPublishesTheManualInputAndIgnoresTheAutoInput)
{
  ControlModeSelector selector = make_stopped_selector(ControlModeReport::MANUAL);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::Publish);

  EXPECT_EQ(selector.on_auto_gear_cmd(), GearCmdResult::NotSelected);
}

// In AUTONOMOUS_STEER_ONLY the acceleration is manual, so the gear is manual too.
TEST(ControlModeSelectorGearCmd, SteerOnlyPublishesTheManualInputAndIgnoresTheAutoInput)
{
  ControlModeSelector selector = make_stopped_selector(ControlModeReport::AUTONOMOUS_STEER_ONLY);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::Publish);

  EXPECT_EQ(selector.on_auto_gear_cmd(), GearCmdResult::NotSelected);
}

// A gear command that arrived while its source was inactive is dropped, not applied later when
// the mode changes: the gear stays as it was until the active source sends a new command.
TEST(ControlModeSelectorGearCmd, InactiveSourceCommandIsNotAppliedAfterTheModeChange)
{
  ControlModeSelector selector = make_stopped_selector(ControlModeReport::MANUAL);

  // The autonomous controller asks for REVERSE while the mode is MANUAL: dropped.
  EXPECT_EQ(selector.on_auto_gear_cmd(), GearCmdResult::NotSelected);

  // Changing to AUTONOMOUS publishes nothing by itself (there is no call that returns a gear
  // command here), and the next manual command is now the inactive one.
  ASSERT_EQ(selector.request_mode(ControlModeReport::AUTONOMOUS), RequestResult::Changed);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::NotSelected);

  // Only a new autonomous command changes the gear.
  EXPECT_EQ(selector.on_auto_gear_cmd(), GearCmdResult::Publish);
}

// ---------------------------------------------------------------------------------------------
// Gear command and the speed of the vehicle (the gear is not changed while the vehicle moves)
// ---------------------------------------------------------------------------------------------

// Until the velocity of the vehicle is received, it is not known to be standing still.
TEST(ControlModeSelectorGearSpeed, DropsTheGearCommandBeforeAnyVelocity)
{
  const ControlModeSelector manual(ControlModeReport::MANUAL, gear_change_max_speed);
  const ControlModeSelector autonomous(ControlModeReport::AUTONOMOUS, gear_change_max_speed);

  EXPECT_EQ(manual.on_manual_gear_cmd(), GearCmdResult::SpeedUnknown);
  EXPECT_EQ(autonomous.on_auto_gear_cmd(), GearCmdResult::SpeedUnknown);
}

TEST(ControlModeSelectorGearSpeed, PublishesBelowTheLimitAndDropsAtAndAboveIt)
{
  ControlModeSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);

  selector.set_vehicle_velocity(gear_change_max_speed - 0.01);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::Publish);
  selector.set_vehicle_velocity(gear_change_max_speed);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::VehicleMoving);
  selector.set_vehicle_velocity(5.0);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::VehicleMoving);
}

// The velocity is negative in reverse: only its magnitude counts.
TEST(ControlModeSelectorGearSpeed, UsesTheMagnitudeOfTheVelocity)
{
  ControlModeSelector selector(ControlModeReport::MANUAL, gear_change_max_speed);

  selector.set_vehicle_velocity(-(gear_change_max_speed - 0.01));
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::Publish);
  selector.set_vehicle_velocity(-gear_change_max_speed);
  EXPECT_EQ(selector.on_manual_gear_cmd(), GearCmdResult::VehicleMoving);
}

TEST(ControlModeSelectorGearSpeed, AppliesToTheAutonomousInputToo)
{
  ControlModeSelector selector(ControlModeReport::AUTONOMOUS, gear_change_max_speed);

  selector.set_vehicle_velocity(3.0);
  EXPECT_EQ(selector.on_auto_gear_cmd(), GearCmdResult::VehicleMoving);
  selector.set_vehicle_velocity(0.0);
  EXPECT_EQ(selector.on_auto_gear_cmd(), GearCmdResult::Publish);
}

// An input that is not the active one is reported as such, whatever the speed.
TEST(ControlModeSelectorGearSpeed, ReportsAnInactiveInputAsNotSelectedWhileMoving)
{
  ControlModeSelector autonomous(ControlModeReport::AUTONOMOUS, gear_change_max_speed);
  autonomous.set_vehicle_velocity(3.0);
  ControlModeSelector manual(ControlModeReport::MANUAL, gear_change_max_speed);
  manual.set_vehicle_velocity(3.0);

  EXPECT_EQ(autonomous.on_manual_gear_cmd(), GearCmdResult::NotSelected);
  EXPECT_EQ(manual.on_auto_gear_cmd(), GearCmdResult::NotSelected);
}

TEST(ControlModeSelectorGearSpeed, RejectsANonPositiveLimit)
{
  EXPECT_THROW(ControlModeSelector(ControlModeReport::MANUAL, 0.0), std::invalid_argument);
  EXPECT_THROW(ControlModeSelector(ControlModeReport::MANUAL, -0.5), std::invalid_argument);
}

}  // namespace
}  // namespace control_mode_selector

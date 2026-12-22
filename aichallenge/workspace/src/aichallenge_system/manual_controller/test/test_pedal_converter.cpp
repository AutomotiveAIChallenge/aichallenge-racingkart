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

#include "pedal_converter.hpp"

#include <gtest/gtest.h>

#include <stdexcept>

namespace manual_controller
{
namespace
{
constexpr double tolerance = 1e-9;

// The points of accel_map.csv and brake_map.csv of aichallenge_submit_launch at the time this test
// was written (those maps have the same values at every velocity). The values used by the node are
// in config/manual_controller.param.yaml.
PedalConverterConfig make_config()
{
  PedalConverterConfig config;
  config.accel.ratios = {0.0, 0.2, 0.4, 0.6, 0.8, 1.0};
  config.accel.accelerations = {-0.50, -0.45, -0.08, 0.32, 0.55, 0.60};
  config.brake.ratios = {0.0, 0.1, 0.2, 0.4, 0.5, 0.6, 0.8, 1.0};
  config.brake.accelerations = {-0.5, -0.6, -0.7, -1.2, -2.2, -2.5, -13.3, -34.0};
  config.brake_priority_threshold = 0.01;
  return config;
}

// ---------------------------------------------------------------------------------------------
// Validation of the tables
// ---------------------------------------------------------------------------------------------

TEST(PedalConverterConfig, AcceptsTheDefaultTables)
{
  EXPECT_NO_THROW(PedalConverter{make_config()});
}

TEST(PedalConverterConfig, RejectsTablesWhoseSizesDiffer)
{
  auto accel_broken = make_config();
  accel_broken.accel.accelerations.pop_back();
  EXPECT_THROW(PedalConverter{accel_broken}, std::invalid_argument);

  auto brake_broken = make_config();
  brake_broken.brake.ratios.pop_back();
  EXPECT_THROW(PedalConverter{brake_broken}, std::invalid_argument);
}

TEST(PedalConverterConfig, RejectsTablesWithFewerThanTwoPoints)
{
  auto config = make_config();
  config.accel.ratios = {0.0};
  config.accel.accelerations = {-0.5};
  EXPECT_THROW(PedalConverter{config}, std::invalid_argument);

  config = make_config();
  config.brake.ratios = {};
  config.brake.accelerations = {};
  EXPECT_THROW(PedalConverter{config}, std::invalid_argument);
}

TEST(PedalConverterConfig, RejectsRatiosThatAreNotStrictlyIncreasing)
{
  auto repeated = make_config();
  repeated.accel.ratios = {0.0, 0.2, 0.2, 0.6, 0.8, 1.0};
  EXPECT_THROW(PedalConverter{repeated}, std::invalid_argument);

  auto decreasing = make_config();
  decreasing.brake.ratios = {0.0, 0.1, 0.2, 0.4, 0.5, 0.6, 1.0, 0.8};
  EXPECT_THROW(PedalConverter{decreasing}, std::invalid_argument);
}

// ---------------------------------------------------------------------------------------------
// Conversion
// ---------------------------------------------------------------------------------------------

TEST(PedalConverter, AcceleratorFollowsTheAccelTable)
{
  const PedalConverter converter(make_config());

  EXPECT_NEAR(converter.to_acceleration(1.0, 0.0), 0.60, tolerance);
  EXPECT_NEAR(converter.to_acceleration(0.8, 0.0), 0.55, tolerance);
  EXPECT_NEAR(converter.to_acceleration(0.5, 0.0), 0.12, tolerance);    // between 0.4 and 0.6
  EXPECT_NEAR(converter.to_acceleration(0.1, 0.0), -0.475, tolerance);  // between 0.0 and 0.2
}

// With both pedals released the kart coasts: the acceleration of the released accelerator, not 0
// (0 m/s^2 would be about 44 % of the accelerator on this table).
TEST(PedalConverter, BothPedalsReleasedIsCoasting)
{
  const PedalConverter converter(make_config());

  EXPECT_NEAR(converter.to_acceleration(0.0, 0.0), -0.50, tolerance);
}

TEST(PedalConverter, BrakeFollowsTheBrakeTable)
{
  const PedalConverter converter(make_config());

  EXPECT_NEAR(converter.to_acceleration(0.0, 1.0), -34.0, tolerance);
  EXPECT_NEAR(converter.to_acceleration(0.0, 0.5), -2.2, tolerance);
  EXPECT_NEAR(converter.to_acceleration(0.0, 0.3), -0.95, tolerance);  // between 0.2 and 0.4
  EXPECT_NEAR(converter.to_acceleration(0.0, 0.9), -23.65, tolerance);  // between 0.8 and 1.0
}

TEST(PedalConverter, BrakeHasPriorityOverTheAccelerator)
{
  const PedalConverter converter(make_config());

  EXPECT_NEAR(converter.to_acceleration(1.0, 0.5), -2.2, tolerance);
  EXPECT_NEAR(converter.to_acceleration(1.0, 1.0), -34.0, tolerance);
}

// A trigger that is not exactly at its released position must not cancel the accelerator.
TEST(PedalConverter, IgnoresABrakeAtOrBelowTheThreshold)
{
  const PedalConverter converter(make_config());

  EXPECT_NEAR(converter.to_acceleration(1.0, 0.005), 0.60, tolerance);
  EXPECT_NEAR(converter.to_acceleration(1.0, 0.01), 0.60, tolerance);
  EXPECT_LT(converter.to_acceleration(1.0, 0.02), -0.5);  // above the threshold: the brake table
}

TEST(PedalConverter, RatiosOutsideATableAreLimitedToItsEnds)
{
  const PedalConverter converter(make_config());

  EXPECT_NEAR(converter.to_acceleration(1.5, 0.0), 0.60, tolerance);
  EXPECT_NEAR(converter.to_acceleration(-0.5, 0.0), -0.50, tolerance);
  EXPECT_NEAR(converter.to_acceleration(0.0, 1.5), -34.0, tolerance);
}

}  // namespace
}  // namespace manual_controller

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

// Integration test of ManualControllerNode: checks the wiring of the node (the parameter file,
// topic names, the joystick subscription, the timer and the publishers) and the conversion of the
// ratios to the command. The joystick logic and the pedal tables are covered by
// test_manual_controller.cpp and test_pedal_converter.cpp.

#include "manual_controller_node.hpp"

#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace manual_controller
{
namespace
{
using sensor_msgs::msg::Joy;

constexpr std::chrono::seconds timeout{10};
// The parameter file shipped with the package (CONFIG_DIR is set by CMake).
const std::string param_file = std::string(CONFIG_DIR) + "/manual_controller.param.yaml";
// The values for the simulation, loaded after it.
const std::string awsim_param_file =
  std::string(CONFIG_DIR) + "/manual_controller.awsim.param.yaml";
// Values of the parameter file, checked through the published command.
constexpr double steer_angle_range = 0.6981317;  // 40 deg
constexpr double coast_acceleration = -0.50;
constexpr double full_accel_acceleration = 0.60;
constexpr double full_brake_acceleration = -34.0;
constexpr double tolerance = 1e-5;

// Logitech Gamepad F310, the layout of the parameter file.
namespace f310
{
constexpr int left_stick_horizontal = 0;
constexpr int left_trigger = 2;
constexpr int right_trigger = 5;
constexpr int dpad_vertical = 7;
constexpr int button_a = 0;
constexpr int button_y = 3;
}  // namespace f310

Joy make_neutral_joy()
{
  Joy joy;
  joy.axes.assign(8, 0.0F);
  joy.axes[f310::left_trigger] = 1.0F;
  joy.axes[f310::right_trigger] = 1.0F;
  joy.buttons.assign(11, 0);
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

// The node under test, started the way the launch file starts it (namespace /control, outputs
// remapped to the inputs of the control mode selector, the shipped parameter file), and a helper
// node that publishes the joystick and receives the outputs.
class NodeHarness
{
public:
  explicit NodeHarness(const std::vector<rclcpp::Parameter> & parameter_overrides = {})
  : NodeHarness(make_options(parameter_overrides))
  {
  }

  explicit NodeHarness(const rclcpp::NodeOptions & options)
  {
    node_ = std::make_shared<ManualControllerNode>(options);

    io_node_ = std::make_shared<rclcpp::Node>("manual_controller_node_test");
    joy_pub_ = io_node_->create_publisher<Joy>("/control/manual_controller/joy", 1);
    control_cmd_sub_ = io_node_->create_subscription<AckermannControlCommand>(
      "/control/control_mode_selector/manual/control_cmd", 1,
      [this](const AckermannControlCommand::ConstSharedPtr msg) {
        control_cmd_ = *msg;
        ++control_cmd_count_;
      });
    gear_cmd_sub_ = io_node_->create_subscription<GearCommand>(
      "/control/control_mode_selector/manual/gear_cmd", 1,
      [this](const GearCommand::ConstSharedPtr msg) {
        gear_cmd_ = *msg;
        ++gear_cmd_count_;
      });
    control_mode_request_sub_ = io_node_->create_subscription<ControlModeReport>(
      "/control/control_mode_selector/control_mode_request", 1,
      [this](const ControlModeReport::ConstSharedPtr msg) {
        control_mode_request_ = *msg;
        ++control_mode_request_count_;
      });

    executor_.add_node(node_);
    executor_.add_node(io_node_);
  }

  static rclcpp::NodeOptions make_options(
    const std::vector<rclcpp::Parameter> & parameter_overrides = {},
    const bool with_param_file = true, const std::string & override_param_file = "")
  {
    std::vector<std::string> arguments{
      "--ros-args", "-r", "__ns:=/control", "-r",
      "~/output/control_cmd:=/control/control_mode_selector/manual/control_cmd", "-r",
      "~/output/gear_cmd:=/control/control_mode_selector/manual/gear_cmd", "-r",
      "~/output/control_mode_request:=/control/control_mode_selector/control_mode_request"};
    if (with_param_file) {
      arguments.push_back("--params-file");
      arguments.push_back(param_file);
    }
    if (!override_param_file.empty()) {
      arguments.push_back("--params-file");
      arguments.push_back(override_param_file);
    }
    return rclcpp::NodeOptions().arguments(arguments).parameter_overrides(parameter_overrides);
  }

  // Publishes the joystick message (when given) and spins, until the condition holds. Returns
  // false when it does not hold within the timeout.
  bool spin_until(const std::function<bool()> & condition, const std::optional<Joy> & joy = {})
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (joy) {
        joy_pub_->publish(*joy);
      }
      executor_.spin_some(std::chrono::milliseconds(20));
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  }

  // Publishes the joystick message (when given) and spins for the duration.
  void spin_for(const std::chrono::milliseconds duration, const std::optional<Joy> & joy = {})
  {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      if (joy) {
        joy_pub_->publish(*joy);
      }
      executor_.spin_some(std::chrono::milliseconds(20));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  // Spins with the joystick message until the command has the acceleration.
  bool spin_until_acceleration(const double acceleration, const Joy & joy)
  {
    return spin_until(
      [this, acceleration]() {
        return control_cmd_ &&
               std::abs(control_cmd_->longitudinal.acceleration - acceleration) < tolerance;
      },
      joy);
  }

  std::shared_ptr<ManualControllerNode> node_;
  rclcpp::Node::SharedPtr io_node_;
  rclcpp::executors::SingleThreadedExecutor executor_;

  rclcpp::Publisher<Joy>::SharedPtr joy_pub_;
  rclcpp::Subscription<AckermannControlCommand>::SharedPtr control_cmd_sub_;
  rclcpp::Subscription<GearCommand>::SharedPtr gear_cmd_sub_;
  rclcpp::Subscription<ControlModeReport>::SharedPtr control_mode_request_sub_;

  std::optional<AckermannControlCommand> control_cmd_;
  std::optional<GearCommand> gear_cmd_;
  std::optional<ControlModeReport> control_mode_request_;
  int control_cmd_count_{0};
  int gear_cmd_count_{0};
  int control_mode_request_count_{0};
};

class ManualControllerNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

// ---------------------------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------------------------

TEST_F(ManualControllerNodeTest, StartsWithTheShippedParameterFile)
{
  EXPECT_NO_THROW(ManualControllerNode{NodeHarness::make_options()});
}

// The parameters have no default in the code: the parameter file is the single source.
TEST_F(ManualControllerNodeTest, ThrowsWithoutTheParameterFile)
{
  EXPECT_THROW(
    ManualControllerNode{NodeHarness::make_options({}, false)},
    rclcpp::exceptions::UninitializedStaticallyTypedParameterException);
}

TEST_F(ManualControllerNodeTest, ThrowsOnNonPositivePublishRate)
{
  EXPECT_THROW(
    ManualControllerNode{NodeHarness::make_options({{"publish_rate", 0.0}})},
    std::invalid_argument);
}

TEST_F(ManualControllerNodeTest, ThrowsOnAnInvalidPedalTable)
{
  EXPECT_THROW(
    ManualControllerNode{
      NodeHarness::make_options({{"accel.ratios", std::vector<double>{0.0, 1.0}}})},
    std::invalid_argument);
}

// ---------------------------------------------------------------------------------------------
// Command
// ---------------------------------------------------------------------------------------------

// Before any joystick message the command is the stop command (full brake), published
// periodically with the current time as its stamps, and nothing is requested.
TEST_F(ManualControllerNodeTest, PublishesTheStopCommandBeforeAnyJoy)
{
  NodeHarness harness;

  ASSERT_TRUE(harness.spin_until([&harness]() { return harness.control_cmd_count_ >= 5; }));

  const auto & cmd = *harness.control_cmd_;
  EXPECT_NEAR(cmd.longitudinal.acceleration, full_brake_acceleration, tolerance);
  EXPECT_NEAR(cmd.lateral.steering_tire_angle, 0.0, tolerance);
  EXPECT_NE(rclcpp::Time(cmd.stamp).nanoseconds(), 0);
  EXPECT_EQ(cmd.lateral.stamp, cmd.stamp);
  EXPECT_EQ(cmd.longitudinal.stamp, cmd.stamp);
  EXPECT_EQ(harness.control_mode_request_count_, 0);
  EXPECT_EQ(harness.gear_cmd_count_, 0);
}

// With nothing touched the kart coasts, and nothing is requested.
TEST_F(ManualControllerNodeTest, CoastsWithANeutralJoy)
{
  NodeHarness harness;

  ASSERT_TRUE(harness.spin_until_acceleration(coast_acceleration, make_neutral_joy()));
  harness.spin_for(std::chrono::milliseconds(300), make_neutral_joy());

  EXPECT_NEAR(harness.control_cmd_->lateral.steering_tire_angle, 0.0, tolerance);
  EXPECT_EQ(harness.control_mode_request_count_, 0);
  EXPECT_EQ(harness.gear_cmd_count_, 0);
}

TEST_F(ManualControllerNodeTest, ConvertsTheSteeringRatioToTheTireAngle)
{
  NodeHarness harness;
  Joy joy = make_neutral_joy();
  joy.axes[f310::left_stick_horizontal] = 0.5F;

  ASSERT_TRUE(harness.spin_until(
    [&harness]() {
      return harness.control_cmd_ &&
             std::abs(harness.control_cmd_->lateral.steering_tire_angle - 0.5 * steer_angle_range) <
             tolerance;
    },
    joy));
}

// The stick fully to one side is limited to max_steer_ratio (0.9).
TEST_F(ManualControllerNodeTest, LimitsTheSteering)
{
  NodeHarness harness;
  Joy joy = make_neutral_joy();
  joy.axes[f310::left_stick_horizontal] = -1.0F;

  ASSERT_TRUE(harness.spin_until(
    [&harness]() {
      return harness.control_cmd_ &&
             std::abs(harness.control_cmd_->lateral.steering_tire_angle + 0.9 * steer_angle_range) <
             tolerance;
    },
    joy));
}

TEST_F(ManualControllerNodeTest, ConvertsThePedalsWithTheTables)
{
  NodeHarness harness;
  Joy accel = make_neutral_joy();
  accel.axes[f310::right_trigger] = -1.0F;
  Joy brake = make_neutral_joy();
  brake.axes[f310::left_trigger] = -1.0F;
  Joy both = make_neutral_joy();
  both.axes[f310::right_trigger] = -1.0F;
  both.axes[f310::left_trigger] = -1.0F;

  EXPECT_TRUE(harness.spin_until_acceleration(full_accel_acceleration, accel));
  EXPECT_TRUE(harness.spin_until_acceleration(full_brake_acceleration, brake));
  EXPECT_TRUE(harness.spin_until_acceleration(coast_acceleration, make_neutral_joy()));
  EXPECT_TRUE(harness.spin_until_acceleration(full_brake_acceleration, both));  // brake first
}

// In the simulation the parameter file for AWSIM is loaded after the shipped one: the released
// pedals coast with no deceleration command, and the fully pressed accelerator and brake are the
// limits of the reference MPC controller.
TEST_F(ManualControllerNodeTest, ConvertsThePedalsWithTheTablesForAwsim)
{
  NodeHarness harness(NodeHarness::make_options({}, true, awsim_param_file));
  Joy accel = make_neutral_joy();
  accel.axes[f310::right_trigger] = -1.0F;
  Joy brake = make_neutral_joy();
  brake.axes[f310::left_trigger] = -1.0F;

  EXPECT_TRUE(harness.spin_until_acceleration(0.7, accel));
  EXPECT_TRUE(harness.spin_until_acceleration(0.0, make_neutral_joy()));
  EXPECT_TRUE(harness.spin_until_acceleration(-1.6, brake));
}

// ---------------------------------------------------------------------------------------------
// Requests
// ---------------------------------------------------------------------------------------------

// The request is published in every cycle while the button is held, with the current time as its
// stamp, and stops when the button is released.
TEST_F(ManualControllerNodeTest, RequestsTheModeWhileTheButtonIsHeld)
{
  NodeHarness harness;
  const Joy joy = make_joy_with_buttons({f310::button_y});

  ASSERT_TRUE(
    harness.spin_until([&harness]() { return harness.control_mode_request_count_ >= 5; }, joy));
  EXPECT_EQ(harness.control_mode_request_->mode, ControlModeReport::AUTONOMOUS);
  EXPECT_NE(rclcpp::Time(harness.control_mode_request_->stamp).nanoseconds(), 0);

  ASSERT_TRUE(harness.spin_until_acceleration(coast_acceleration, make_neutral_joy()));
  harness.spin_for(std::chrono::milliseconds(200), make_neutral_joy());
  const int count = harness.control_mode_request_count_;
  harness.spin_for(std::chrono::milliseconds(300), make_neutral_joy());
  EXPECT_EQ(harness.control_mode_request_count_, count);
}

TEST_F(ManualControllerNodeTest, RequestsManualWithTheManualButton)
{
  NodeHarness harness;

  ASSERT_TRUE(harness.spin_until(
    [&harness]() { return harness.control_mode_request_.has_value(); },
    make_joy_with_buttons({f310::button_a})));
  EXPECT_EQ(harness.control_mode_request_->mode, ControlModeReport::MANUAL);
}

TEST_F(ManualControllerNodeTest, PublishesTheGearOfTheDpad)
{
  NodeHarness harness;
  Joy joy = make_neutral_joy();
  joy.axes[f310::dpad_vertical] = -1.0F;

  ASSERT_TRUE(harness.spin_until([&harness]() { return harness.gear_cmd_.has_value(); }, joy));
  EXPECT_EQ(harness.gear_cmd_->command, GearCommand::REVERSE);
  EXPECT_NE(rclcpp::Time(harness.gear_cmd_->stamp).nanoseconds(), 0);
}

// ---------------------------------------------------------------------------------------------
// Loss of the joystick messages
// ---------------------------------------------------------------------------------------------

// When the joystick messages stop, the accelerator is released after joy_lost_coast_timeout_sec
// with the steering kept, and the stop command follows after joy_lost_brake_timeout_sec (both
// shortened here). A new message brings the command back at once.
TEST_F(ManualControllerNodeTest, CoastsThenStopsWhenTheJoyIsLost)
{
  NodeHarness harness({{"joy_lost_coast_timeout_sec", 0.3}, {"joy_lost_brake_timeout_sec", 1.0}});
  Joy joy = make_neutral_joy();
  joy.axes[f310::left_stick_horizontal] = 0.5F;
  joy.axes[f310::right_trigger] = -1.0F;
  ASSERT_TRUE(harness.spin_until_acceleration(full_accel_acceleration, joy));

  // No more joystick messages from here.
  ASSERT_TRUE(harness.spin_until([&harness]() {
      return std::abs(harness.control_cmd_->longitudinal.acceleration - coast_acceleration) <
             tolerance;
    }));
  EXPECT_NEAR(
    harness.control_cmd_->lateral.steering_tire_angle, 0.5 * steer_angle_range, tolerance);

  ASSERT_TRUE(harness.spin_until([&harness]() {
      return std::abs(
        harness.control_cmd_->longitudinal.acceleration - full_brake_acceleration) < tolerance;
    }));
  EXPECT_NEAR(harness.control_cmd_->lateral.steering_tire_angle, 0.0, tolerance);

  EXPECT_TRUE(harness.spin_until_acceleration(full_accel_acceleration, joy));
}

TEST_F(ManualControllerNodeTest, ThrowsWhenTheTriggerValuesAreEqual)
{
  EXPECT_THROW(
    ManualControllerNode{NodeHarness::make_options({{"joy.trigger_released_value", -1.0}})},
    std::invalid_argument);
}

TEST_F(ManualControllerNodeTest, ThrowsOnInvalidJoyTimeouts)
{
  EXPECT_THROW(
    ManualControllerNode{NodeHarness::make_options({{"joy_lost_coast_timeout_sec", 0.0}})},
    std::invalid_argument);
  EXPECT_THROW(
    ManualControllerNode{NodeHarness::make_options({{"joy_lost_brake_timeout_sec", 1.0}})},
    std::invalid_argument);
}

}  // namespace
}  // namespace manual_controller

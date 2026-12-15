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

// Integration test of CmdSelectorNode: checks the wiring of the node (parameters, topic names,
// subscriptions, publishers and the timer of the mode report). The selection logic is covered by
// test_cmd_selector.cpp.

#include "cmd_selector_node.hpp"

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/u_int8.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace cmd_selector
{
namespace
{
using std_msgs::msg::UInt8;

constexpr std::chrono::seconds timeout{10};

AckermannControlCommand make_control_cmd(const float steering, const float acceleration)
{
  AckermannControlCommand cmd;
  cmd.lateral.steering_tire_angle = steering;
  cmd.longitudinal.acceleration = acceleration;
  return cmd;
}

GearCommand make_gear_cmd(const std::uint8_t command)
{
  GearCommand cmd;
  cmd.command = command;
  return cmd;
}

// The node under test, started the way the launch file starts it (namespace /control, outputs
// remapped to /control/command/...), and a helper node that publishes its inputs and receives its
// outputs.
class NodeHarness
{
public:
  explicit NodeHarness(const std::string & initial_mode)
  {
    node_ = std::make_shared<CmdSelectorNode>(make_options(initial_mode));

    io_node_ = std::make_shared<rclcpp::Node>("cmd_selector_node_test");
    for (std::size_t i = 0; i < auto_input_count; ++i) {
      const std::string prefix = "/control/cmd_selector/auto" + std::to_string(i);
      auto_control_cmd_pubs_.push_back(
        io_node_->create_publisher<AckermannControlCommand>(prefix + "/control_cmd", 1));
      auto_gear_cmd_pubs_.push_back(
        io_node_->create_publisher<GearCommand>(prefix + "/gear_cmd", 1));
    }
    manual_control_cmd_pub_ = io_node_->create_publisher<AckermannControlCommand>(
      "/control/cmd_selector/manual/control_cmd", 1);
    manual_gear_cmd_pub_ =
      io_node_->create_publisher<GearCommand>("/control/cmd_selector/manual/gear_cmd", 1);
    control_mode_request_pub_ = io_node_->create_publisher<ControlModeReport>(
      "/control/cmd_selector/control_mode_request", 1);
    auto_index_request_pub_ =
      io_node_->create_publisher<UInt8>("/control/cmd_selector/auto_index_request", 1);
    velocity_status_pub_ =
      io_node_->create_publisher<VelocityReport>("/vehicle/status/velocity_status", 1);

    control_cmd_sub_ = io_node_->create_subscription<AckermannControlCommand>(
      "/control/command/control_cmd", 1,
      [this](const AckermannControlCommand::ConstSharedPtr msg) { control_cmd_ = *msg; });
    gear_cmd_sub_ = io_node_->create_subscription<GearCommand>(
      "/control/command/gear_cmd", 1,
      [this](const GearCommand::ConstSharedPtr msg) { gear_cmd_ = *msg; });
    control_mode_sub_ = io_node_->create_subscription<ControlModeReport>(
      "/control/cmd_selector/control_mode", 1, [this](const ControlModeReport::ConstSharedPtr msg) {
        control_mode_ = *msg;
        ++control_mode_count_;
      });
    auto_index_sub_ = io_node_->create_subscription<UInt8>(
      "/control/cmd_selector/auto_index", 1,
      [this](const UInt8::ConstSharedPtr msg) { auto_index_ = *msg; });

    executor_.add_node(node_);
    executor_.add_node(io_node_);
  }

  // The namespace and the remappings of launch/cmd_selector.launch.xml.
  static std::vector<std::string> make_arguments()
  {
    std::vector<std::string> arguments{"--ros-args", "-r", "__ns:=/control"};
    const auto remap = [&arguments](const std::string & from, const std::string & to) {
        arguments.push_back("-r");
        arguments.push_back(from + ":=" + to);
      };
    const std::string selector = "/control/cmd_selector";
    for (std::size_t i = 0; i < auto_input_count; ++i) {
      const std::string input = "/auto" + std::to_string(i);
      remap("~/input" + input + "/control_cmd", selector + input + "/control_cmd");
      remap("~/input" + input + "/gear_cmd", selector + input + "/gear_cmd");
    }
    remap("~/input/manual/control_cmd", selector + "/manual/control_cmd");
    remap("~/input/manual/gear_cmd", selector + "/manual/gear_cmd");
    remap("~/input/control_mode_request", selector + "/control_mode_request");
    remap("~/input/auto_index_request", selector + "/auto_index_request");
    remap("~/input/velocity_status", "/vehicle/status/velocity_status");
    remap("~/output/control_cmd", "/control/command/control_cmd");
    remap("~/output/gear_cmd", "/control/command/gear_cmd");
    remap("~/output/control_mode", selector + "/control_mode");
    remap("~/output/auto_index", selector + "/auto_index");
    return arguments;
  }

  static rclcpp::NodeOptions make_options(
    const std::string & initial_mode, const double control_mode_publish_rate = 20.0,
    const double gear_change_max_speed = 0.5)
  {
    return rclcpp::NodeOptions()
      .arguments(make_arguments())
      .parameter_overrides(
        {{"initial_mode", initial_mode},
          {"control_mode_publish_rate", control_mode_publish_rate},
          {"gear_change_max_speed", gear_change_max_speed}});
  }

  // Calls each_cycle (to publish the inputs) and spins, until the condition holds. Returns false
  // when it does not hold within the timeout. The velocity of the vehicle is published in every
  // cycle, when one is set.
  bool spin_until(
    const std::function<bool()> & condition, const std::function<void()> & each_cycle = nullptr)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (velocity_) {
        VelocityReport velocity;
        velocity.longitudinal_velocity = *velocity_;
        velocity_status_pub_->publish(velocity);
      }
      if (each_cycle) {
        each_cycle();
      }
      executor_.spin_some(std::chrono::milliseconds(20));
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  }

  // Spins for the duration without publishing anything.
  void spin_for(const std::chrono::milliseconds duration)
  {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some(std::chrono::milliseconds(20));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  // Requests the mode until the node reports it.
  bool request_mode(const std::uint8_t mode)
  {
    ControlModeReport request;
    request.mode = mode;
    return spin_until(
      [this, mode]() { return control_mode_ && control_mode_->mode == mode; },
      [this, &request]() { control_mode_request_pub_->publish(request); });
  }

  // Requests the autonomous input until the node reports it.
  bool request_auto_index(const std::uint8_t index)
  {
    UInt8 request;
    request.data = index;
    return spin_until(
      [this, index]() { return auto_index_ && auto_index_->data == index; },
      [this, &request]() { auto_index_request_pub_->publish(request); });
  }

  std::shared_ptr<CmdSelectorNode> node_;
  rclcpp::Node::SharedPtr io_node_;
  rclcpp::executors::SingleThreadedExecutor executor_;

  std::vector<rclcpp::Publisher<AckermannControlCommand>::SharedPtr> auto_control_cmd_pubs_;
  std::vector<rclcpp::Publisher<GearCommand>::SharedPtr> auto_gear_cmd_pubs_;
  rclcpp::Publisher<AckermannControlCommand>::SharedPtr manual_control_cmd_pub_;
  rclcpp::Publisher<GearCommand>::SharedPtr manual_gear_cmd_pub_;
  rclcpp::Publisher<ControlModeReport>::SharedPtr control_mode_request_pub_;
  rclcpp::Publisher<UInt8>::SharedPtr auto_index_request_pub_;
  rclcpp::Publisher<VelocityReport>::SharedPtr velocity_status_pub_;
  // Velocity of the vehicle published while spinning [m/s]: standing still unless a test changes
  // it. Nothing is published when it is empty.
  std::optional<float> velocity_{0.0F};

  rclcpp::Subscription<AckermannControlCommand>::SharedPtr control_cmd_sub_;
  rclcpp::Subscription<GearCommand>::SharedPtr gear_cmd_sub_;
  rclcpp::Subscription<ControlModeReport>::SharedPtr control_mode_sub_;
  rclcpp::Subscription<UInt8>::SharedPtr auto_index_sub_;

  std::optional<AckermannControlCommand> control_cmd_;
  std::optional<GearCommand> gear_cmd_;
  std::optional<ControlModeReport> control_mode_;
  std::optional<UInt8> auto_index_;
  int control_mode_count_{0};
};

class CmdSelectorNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

// ---------------------------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------------------------

TEST(ParseInitialMode, AcceptsTheThreeModes)
{
  EXPECT_EQ(parse_initial_mode("manual"), ControlModeReport::MANUAL);
  EXPECT_EQ(parse_initial_mode("autonomous_steer_only"), ControlModeReport::AUTONOMOUS_STEER_ONLY);
  EXPECT_EQ(parse_initial_mode("autonomous"), ControlModeReport::AUTONOMOUS);
}

TEST(ParseInitialMode, RejectsAnyOtherValue)
{
  EXPECT_THROW(parse_initial_mode(""), std::invalid_argument);
  EXPECT_THROW(parse_initial_mode("MANUAL"), std::invalid_argument);
  EXPECT_THROW(parse_initial_mode("auto"), std::invalid_argument);
}

TEST(ModeName, NamesTheSupportedModes)
{
  EXPECT_STREQ(mode_name(ControlModeReport::MANUAL), "MANUAL");
  EXPECT_STREQ(mode_name(ControlModeReport::AUTONOMOUS_STEER_ONLY), "AUTONOMOUS_STEER_ONLY");
  EXPECT_STREQ(mode_name(ControlModeReport::AUTONOMOUS), "AUTONOMOUS");
  EXPECT_STREQ(mode_name(ControlModeReport::NOT_READY), "UNSUPPORTED");
}

TEST_F(CmdSelectorNodeTest, ThrowsOnInvalidInitialMode)
{
  EXPECT_THROW(CmdSelectorNode(NodeHarness::make_options("auto")), std::invalid_argument);
}

// The parameters have no default in the code: the parameter file is the single source.
TEST_F(CmdSelectorNodeTest, ThrowsWhenAParameterIsMissing)
{
  EXPECT_THROW(
    CmdSelectorNode(rclcpp::NodeOptions()),
    rclcpp::exceptions::UninitializedStaticallyTypedParameterException);
}

TEST_F(CmdSelectorNodeTest, ThrowsOnNonPositivePublishRate)
{
  EXPECT_THROW(
    CmdSelectorNode(NodeHarness::make_options("autonomous", 0.0)), std::invalid_argument);
}

// ---------------------------------------------------------------------------------------------
// Mode report
// ---------------------------------------------------------------------------------------------

// The report is published periodically from the start, with the current time as its stamp, like
// /vehicle/status/control_mode of the vehicle driver.
TEST_F(CmdSelectorNodeTest, ReportsTheInitialModePeriodically)
{
  for (const auto & [name, mode] :
    {std::pair{"autonomous", ControlModeReport::AUTONOMOUS},
      std::pair{"manual", ControlModeReport::MANUAL}})
  {
    NodeHarness harness(name);

    ASSERT_TRUE(harness.spin_until([&harness]() { return harness.control_mode_count_ >= 5; }));
    EXPECT_EQ(harness.control_mode_->mode, mode);
    EXPECT_NE(rclcpp::Time(harness.control_mode_->stamp).nanoseconds(), 0);
    ASSERT_TRUE(harness.auto_index_.has_value());
    EXPECT_EQ(harness.auto_index_->data, 0U);
  }
}

TEST_F(CmdSelectorNodeTest, ReportsTheRequestedMode)
{
  NodeHarness harness("autonomous");

  EXPECT_TRUE(harness.request_mode(ControlModeReport::MANUAL));
  EXPECT_TRUE(harness.request_mode(ControlModeReport::AUTONOMOUS_STEER_ONLY));
  EXPECT_TRUE(harness.request_mode(ControlModeReport::AUTONOMOUS));
}

TEST_F(CmdSelectorNodeTest, KeepsTheModeOnUnsupportedRequest)
{
  NodeHarness harness("manual");
  ControlModeReport request;
  request.mode = ControlModeReport::AUTONOMOUS_VELOCITY_ONLY;
  ASSERT_TRUE(harness.spin_until([&harness]() { return harness.control_mode_.has_value(); }));

  harness.control_mode_count_ = 0;
  ASSERT_TRUE(harness.spin_until(
    [&harness]() { return harness.control_mode_count_ >= 5; },
    [&harness, &request]() { harness.control_mode_request_pub_->publish(request); }));

  EXPECT_EQ(harness.control_mode_->mode, ControlModeReport::MANUAL);
}

// ---------------------------------------------------------------------------------------------
// Forwarding (topic names as used by the launch file)
// ---------------------------------------------------------------------------------------------

TEST_F(CmdSelectorNodeTest, ForwardsAuto0CommandsInAutonomous)
{
  NodeHarness harness("autonomous");
  const auto control_cmd = make_control_cmd(0.1F, 0.5F);
  const auto gear_cmd = make_gear_cmd(GearCommand::REVERSE);

  ASSERT_TRUE(harness.spin_until(
    [&harness]() { return harness.control_cmd_ && harness.gear_cmd_; },
    [&harness, &control_cmd, &gear_cmd]() {
      harness.auto_control_cmd_pubs_[0]->publish(control_cmd);
      harness.auto_gear_cmd_pubs_[0]->publish(gear_cmd);
    }));

  EXPECT_EQ(*harness.control_cmd_, control_cmd);
  EXPECT_EQ(*harness.gear_cmd_, gear_cmd);
}

TEST_F(CmdSelectorNodeTest, ForwardsNothingFromTheManualInputInAutonomous)
{
  NodeHarness harness("autonomous");
  ASSERT_TRUE(harness.spin_until([&harness]() { return harness.control_mode_.has_value(); }));

  for (int i = 0; i < 20; ++i) {
    harness.manual_control_cmd_pub_->publish(make_control_cmd(0.3F, -1.0F));
    harness.manual_gear_cmd_pub_->publish(make_gear_cmd(GearCommand::NEUTRAL));
    harness.spin_for(std::chrono::milliseconds(20));
  }

  EXPECT_FALSE(harness.control_cmd_.has_value());
  EXPECT_FALSE(harness.gear_cmd_.has_value());
}

TEST_F(CmdSelectorNodeTest, ForwardsManualCommandsAfterTheModeRequest)
{
  NodeHarness harness("autonomous");
  const auto auto_cmd = make_control_cmd(0.1F, 0.5F);
  const auto manual_cmd = make_control_cmd(0.3F, -1.0F);
  const auto manual_gear = make_gear_cmd(GearCommand::NEUTRAL);
  ASSERT_TRUE(harness.request_mode(ControlModeReport::MANUAL));

  harness.control_cmd_.reset();
  ASSERT_TRUE(harness.spin_until(
    [&harness]() { return harness.control_cmd_ && harness.gear_cmd_; },
    [&harness, &auto_cmd, &manual_cmd, &manual_gear]() {
      harness.auto_control_cmd_pubs_[0]->publish(auto_cmd);
      harness.auto_gear_cmd_pubs_[0]->publish(make_gear_cmd(GearCommand::REVERSE));
      harness.manual_control_cmd_pub_->publish(manual_cmd);
      harness.manual_gear_cmd_pub_->publish(manual_gear);
    }));
  harness.spin_for(std::chrono::milliseconds(200));

  EXPECT_EQ(*harness.control_cmd_, manual_cmd);
  EXPECT_EQ(*harness.gear_cmd_, manual_gear);
}

// The gear command is dropped while the vehicle moves and until its velocity is received; the
// control command is not affected.
TEST_F(CmdSelectorNodeTest, DropsTheGearCommandWhileTheVehicleMoves)
{
  NodeHarness harness("manual");
  const auto manual_cmd = make_control_cmd(0.3F, -1.0F);
  const auto manual_gear = make_gear_cmd(GearCommand::REVERSE);
  const auto publish_manual = [&harness, &manual_cmd, &manual_gear]() {
      harness.manual_control_cmd_pub_->publish(manual_cmd);
      harness.manual_gear_cmd_pub_->publish(manual_gear);
    };

  // No velocity yet.
  harness.velocity_.reset();
  int cycles = 0;
  harness.spin_until([&cycles]() { return ++cycles >= 20; }, publish_manual);
  EXPECT_TRUE(harness.control_cmd_.has_value());
  EXPECT_FALSE(harness.gear_cmd_.has_value());

  // Moving, forward and in reverse.
  for (const float velocity : {3.0F, -3.0F}) {
    harness.velocity_ = velocity;
    cycles = 0;
    harness.spin_until([&cycles]() { return ++cycles >= 20; }, publish_manual);
    EXPECT_FALSE(harness.gear_cmd_.has_value()) << velocity;
  }

  // Standing still.
  harness.velocity_ = 0.0F;
  ASSERT_TRUE(harness.spin_until([&harness]() { return harness.gear_cmd_.has_value(); },
    publish_manual));
  EXPECT_EQ(*harness.gear_cmd_, manual_gear);
}

TEST_F(CmdSelectorNodeTest, ThrowsOnNonPositiveGearChangeMaxSpeed)
{
  EXPECT_THROW(
    CmdSelectorNode(NodeHarness::make_options("autonomous", 20.0, 0.0)), std::invalid_argument);
}

TEST_F(CmdSelectorNodeTest, CombinesAutoSteeringAndManualAccelerationInSteerOnly)
{
  NodeHarness harness("autonomous");
  const auto auto_cmd = make_control_cmd(0.1F, 0.5F);
  const auto manual_cmd = make_control_cmd(0.3F, -1.0F);
  ASSERT_TRUE(harness.request_mode(ControlModeReport::AUTONOMOUS_STEER_ONLY));

  harness.control_cmd_.reset();
  ASSERT_TRUE(harness.spin_until(
    [&harness]() { return harness.control_cmd_.has_value(); },
    [&harness, &auto_cmd, &manual_cmd]() {
      harness.manual_control_cmd_pub_->publish(manual_cmd);
      harness.auto_control_cmd_pubs_[0]->publish(auto_cmd);
    }));

  EXPECT_EQ(harness.control_cmd_->lateral, auto_cmd.lateral);
  EXPECT_EQ(harness.control_cmd_->longitudinal, manual_cmd.longitudinal);
}

// The autonomous controller sent a command and then stopped: the manual brake is still forwarded,
// with the last steering of the autonomous input.
TEST_F(CmdSelectorNodeTest, ForwardsTheManualBrakeInSteerOnlyAfterTheAutoInputStops)
{
  NodeHarness harness("autonomous");
  const auto auto_cmd = make_control_cmd(0.1F, 0.5F);
  const auto manual_cmd = make_control_cmd(0.3F, -1.0F);
  ASSERT_TRUE(harness.spin_until(
    [&harness]() { return harness.control_cmd_.has_value(); },
    [&harness, &auto_cmd]() { harness.auto_control_cmd_pubs_[0]->publish(auto_cmd); }));
  ASSERT_TRUE(harness.request_mode(ControlModeReport::AUTONOMOUS_STEER_ONLY));
  harness.spin_for(std::chrono::milliseconds(200));

  harness.control_cmd_.reset();
  ASSERT_TRUE(harness.spin_until(
    [&harness]() { return harness.control_cmd_.has_value(); },
    [&harness, &manual_cmd]() { harness.manual_control_cmd_pub_->publish(manual_cmd); }));

  EXPECT_EQ(harness.control_cmd_->lateral, auto_cmd.lateral);
  EXPECT_EQ(harness.control_cmd_->longitudinal, manual_cmd.longitudinal);
}

TEST_F(CmdSelectorNodeTest, ForwardsTheRequestedAutoInput)
{
  NodeHarness harness("autonomous");
  const auto auto0_cmd = make_control_cmd(0.1F, 0.5F);
  const auto auto2_cmd = make_control_cmd(0.2F, 0.6F);
  ASSERT_TRUE(harness.request_auto_index(2));

  ASSERT_TRUE(harness.spin_until(
    [&harness]() { return harness.control_cmd_.has_value(); },
    [&harness, &auto0_cmd, &auto2_cmd]() {
      harness.auto_control_cmd_pubs_[0]->publish(auto0_cmd);
      harness.auto_control_cmd_pubs_[2]->publish(auto2_cmd);
    }));
  harness.spin_for(std::chrono::milliseconds(200));

  EXPECT_EQ(*harness.control_cmd_, auto2_cmd);
}

TEST_F(CmdSelectorNodeTest, KeepsTheAutoInputOnOutOfRangeRequest)
{
  NodeHarness harness("autonomous");
  ASSERT_TRUE(harness.request_auto_index(1));
  UInt8 request;
  request.data = 3;

  harness.control_mode_count_ = 0;
  ASSERT_TRUE(harness.spin_until(
    [&harness]() { return harness.control_mode_count_ >= 5; },
    [&harness, &request]() { harness.auto_index_request_pub_->publish(request); }));

  EXPECT_EQ(harness.auto_index_->data, 1U);
}

// ---------------------------------------------------------------------------------------------
// Detection of a controller that publishes straight to the output topic
// ---------------------------------------------------------------------------------------------

TEST_F(CmdSelectorNodeTest, CountsForeignPublishersOnTheOutputTopics)
{
  NodeHarness harness("autonomous");
  harness.spin_for(std::chrono::milliseconds(200));
  EXPECT_EQ(harness.node_->count_foreign_control_cmd_publishers(), 0U);
  EXPECT_EQ(harness.node_->count_foreign_gear_cmd_publishers(), 0U);

  const auto control_cmd_pub = harness.io_node_->create_publisher<AckermannControlCommand>(
    "/control/command/control_cmd", 1);
  EXPECT_TRUE(harness.spin_until(
    [&harness]() { return harness.node_->count_foreign_control_cmd_publishers() == 1U; }));
  EXPECT_EQ(harness.node_->count_foreign_gear_cmd_publishers(), 0U);

  const auto gear_cmd_pub =
    harness.io_node_->create_publisher<GearCommand>("/control/command/gear_cmd", 1);
  EXPECT_TRUE(harness.spin_until(
    [&harness]() { return harness.node_->count_foreign_gear_cmd_publishers() == 1U; }));
}

}  // namespace
}  // namespace cmd_selector

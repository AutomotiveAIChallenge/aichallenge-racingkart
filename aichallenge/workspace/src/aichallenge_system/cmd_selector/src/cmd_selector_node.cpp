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

#include "cmd_selector_node.hpp"

#include <rclcpp_components/register_node_macro.hpp>

#include <stdexcept>
#include <string>

namespace cmd_selector
{
namespace
{
// Interval of the repeated warnings [ms].
constexpr int warn_throttle_ms = 5000;
}  // namespace

std::uint8_t parse_initial_mode(const std::string & name)
{
  if (name == "manual") {
    return ControlModeReport::MANUAL;
  }
  if (name == "autonomous_steer_only") {
    return ControlModeReport::AUTONOMOUS_STEER_ONLY;
  }
  if (name == "autonomous") {
    return ControlModeReport::AUTONOMOUS;
  }
  throw std::invalid_argument(
          "initial_mode must be manual, autonomous_steer_only or autonomous: '" + name + "'");
}

const char * mode_name(const std::uint8_t mode)
{
  switch (mode) {
    case ControlModeReport::MANUAL:
      return "MANUAL";
    case ControlModeReport::AUTONOMOUS_STEER_ONLY:
      return "AUTONOMOUS_STEER_ONLY";
    case ControlModeReport::AUTONOMOUS:
      return "AUTONOMOUS";
    default:
      return "UNSUPPORTED";
  }
}

CmdSelectorNode::CmdSelectorNode(const rclcpp::NodeOptions & options)
: Node("cmd_selector", options),
  selector_(
    parse_initial_mode(declare_parameter<std::string>("initial_mode")),
    declare_parameter<double>("gear_change_max_speed"))
{
  const double publish_rate = declare_parameter<double>("control_mode_publish_rate");
  if (publish_rate <= 0.0) {
    throw std::invalid_argument("control_mode_publish_rate must be positive");
  }

  // The commands are forwarded as they arrive, so the queues only keep the latest one.
  const rclcpp::QoS command_qos(1);
  for (std::size_t i = 0; i < auto_input_count; ++i) {
    const std::string prefix = "~/input/auto" + std::to_string(i);
    auto_control_cmd_subs_[i] = create_subscription<AckermannControlCommand>(
      prefix + "/control_cmd", command_qos,
      [this, i](const AckermannControlCommand & msg) { on_auto_control_cmd(i, msg); });
    auto_gear_cmd_subs_[i] = create_subscription<GearCommand>(
      prefix + "/gear_cmd", command_qos,
      [this, i](const GearCommand & msg) { on_auto_gear_cmd(i, msg); });
  }
  manual_control_cmd_sub_ = create_subscription<AckermannControlCommand>(
    "~/input/manual/control_cmd", command_qos,
    [this](const AckermannControlCommand & msg) { on_manual_control_cmd(msg); });
  manual_gear_cmd_sub_ = create_subscription<GearCommand>(
    "~/input/manual/gear_cmd", command_qos,
    [this](const GearCommand & msg) { on_manual_gear_cmd(msg); });
  control_mode_request_sub_ = create_subscription<ControlModeReport>(
    "~/input/control_mode_request", rclcpp::QoS(10),
    [this](const ControlModeReport & msg) { on_control_mode_request(msg); });
  auto_index_request_sub_ = create_subscription<std_msgs::msg::UInt8>(
    "~/input/auto_index_request", rclcpp::QoS(10),
    [this](const std_msgs::msg::UInt8 & msg) { on_auto_index_request(msg); });

  // Only the latest velocity is used.
  velocity_status_sub_ = create_subscription<VelocityReport>(
    "~/input/velocity_status", rclcpp::QoS(1),
    [this](const VelocityReport & msg) {
      selector_.set_vehicle_velocity(static_cast<double>(msg.longitudinal_velocity));
    });

  control_cmd_pub_ = create_publisher<AckermannControlCommand>("~/output/control_cmd", command_qos);
  gear_cmd_pub_ = create_publisher<GearCommand>("~/output/gear_cmd", command_qos);
  control_mode_pub_ = create_publisher<ControlModeReport>("~/output/control_mode", rclcpp::QoS(1));
  auto_index_pub_ = create_publisher<std_msgs::msg::UInt8>("~/output/auto_index", rclcpp::QoS(1));

  // rclcpp::create_timer() with the clock of the node follows use_sim_time, unlike
  // create_wall_timer().
  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(1.0 / publish_rate),
    [this]() { on_timer(); });

  RCLCPP_INFO(get_logger(), "Control mode: %s (initial)", mode_name(selector_.mode()));
}

std::size_t CmdSelectorNode::count_foreign_control_cmd_publishers() const
{
  const std::size_t count = count_publishers(control_cmd_pub_->get_topic_name());
  return count > 0 ? count - 1 : 0;
}

std::size_t CmdSelectorNode::count_foreign_gear_cmd_publishers() const
{
  const std::size_t count = count_publishers(gear_cmd_pub_->get_topic_name());
  return count > 0 ? count - 1 : 0;
}

void CmdSelectorNode::on_auto_control_cmd(
  const std::size_t index, const AckermannControlCommand & msg)
{
  if (const auto output = selector_.on_auto_control_cmd(index, msg)) {
    control_cmd_pub_->publish(*output);
  }
}

void CmdSelectorNode::on_auto_gear_cmd(const std::size_t index, const GearCommand & msg)
{
  handle_gear_cmd(selector_.on_auto_gear_cmd(index), msg);
}

void CmdSelectorNode::handle_gear_cmd(const GearCmdResult result, const GearCommand & msg)
{
  switch (result) {
    case GearCmdResult::Publish:
      gear_cmd_pub_->publish(msg);
      break;
    case GearCmdResult::NotSelected:
      break;
    case GearCmdResult::VehicleMoving:
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), warn_throttle_ms,
        "Gear command dropped: the vehicle is moving. Stop the vehicle to change the gear.");
      break;
    case GearCmdResult::SpeedUnknown:
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), warn_throttle_ms,
        "Gear command dropped: the velocity of the vehicle has not been received.");
      break;
  }
}

void CmdSelectorNode::on_manual_control_cmd(const AckermannControlCommand & msg)
{
  if (const auto output = selector_.on_manual_control_cmd(msg)) {
    control_cmd_pub_->publish(*output);
  }
}

void CmdSelectorNode::on_manual_gear_cmd(const GearCommand & msg)
{
  handle_gear_cmd(selector_.on_manual_gear_cmd(), msg);
}

void CmdSelectorNode::on_control_mode_request(const ControlModeReport & msg)
{
  const std::uint8_t previous = selector_.mode();
  switch (selector_.request_mode(msg.mode)) {
    case RequestResult::Changed:
      RCLCPP_INFO(
        get_logger(), "Control mode: %s -> %s", mode_name(previous), mode_name(selector_.mode()));
      break;
    case RequestResult::Rejected:
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), warn_throttle_ms,
        "Ignored the request of an unsupported control mode: %u", msg.mode);
      break;
    case RequestResult::Unchanged:
      break;
  }
}

void CmdSelectorNode::on_auto_index_request(const std_msgs::msg::UInt8 & msg)
{
  const std::size_t previous = selector_.auto_index();
  switch (selector_.request_auto_index(msg.data)) {
    case RequestResult::Changed:
      RCLCPP_INFO(
        get_logger(), "Autonomous input: auto%zu -> auto%zu", previous, selector_.auto_index());
      break;
    case RequestResult::Rejected:
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), warn_throttle_ms,
        "Ignored the request of an autonomous input out of range: %u", msg.data);
      break;
    case RequestResult::Unchanged:
      break;
  }
}

void CmdSelectorNode::on_timer()
{
  ControlModeReport control_mode;
  control_mode.stamp = now();
  control_mode.mode = selector_.mode();
  control_mode_pub_->publish(control_mode);

  std_msgs::msg::UInt8 auto_index;
  auto_index.data = static_cast<std::uint8_t>(selector_.auto_index());
  auto_index_pub_->publish(auto_index);

  // A node that publishes straight to the output topic bypasses the selection, and its commands
  // get mixed with the selected ones.
  if (const std::size_t count = count_foreign_control_cmd_publishers(); count > 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), warn_throttle_ms,
      "%zu other publisher(s) on %s: publish to an input of the selector instead", count,
      control_cmd_pub_->get_topic_name());
  }
  if (const std::size_t count = count_foreign_gear_cmd_publishers(); count > 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), warn_throttle_ms,
      "%zu other publisher(s) on %s: publish to an input of the selector instead", count,
      gear_cmd_pub_->get_topic_name());
  }
}

}  // namespace cmd_selector

RCLCPP_COMPONENTS_REGISTER_NODE(cmd_selector::CmdSelectorNode)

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
  selector_(parse_initial_mode(declare_parameter<std::string>("initial_mode")))
{
  const double publish_rate = declare_parameter<double>("control_mode_publish_rate");
  if (publish_rate <= 0.0) {
    throw std::invalid_argument("control_mode_publish_rate must be positive");
  }

  // The commands are forwarded as they arrive, so the queues only keep the latest one.
  const rclcpp::QoS command_qos(1);
  for (std::size_t i = 0; i < auto_input_count; ++i) {
    const std::string prefix = "~/auto" + std::to_string(i);
    auto_control_cmd_subs_[i] = create_subscription<AckermannControlCommand>(
      prefix + "/control_cmd", command_qos,
      [this, i](const AckermannControlCommand & msg) { on_auto_control_cmd(i, msg); });
    auto_gear_cmd_subs_[i] = create_subscription<GearCommand>(
      prefix + "/gear_cmd", command_qos,
      [this, i](const GearCommand & msg) { on_auto_gear_cmd(i, msg); });
  }
  manual_control_cmd_sub_ = create_subscription<AckermannControlCommand>(
    "~/manual/control_cmd", command_qos,
    [this](const AckermannControlCommand & msg) { on_manual_control_cmd(msg); });
  manual_gear_cmd_sub_ = create_subscription<GearCommand>(
    "~/manual/gear_cmd", command_qos, [this](const GearCommand & msg) { on_manual_gear_cmd(msg); });
  control_mode_request_sub_ = create_subscription<ControlModeReport>(
    "~/control_mode_request", rclcpp::QoS(10),
    [this](const ControlModeReport & msg) { on_control_mode_request(msg); });
  auto_input_request_sub_ = create_subscription<std_msgs::msg::UInt8>(
    "~/auto_input_request", rclcpp::QoS(10),
    [this](const std_msgs::msg::UInt8 & msg) { on_auto_input_request(msg); });

  control_cmd_pub_ = create_publisher<AckermannControlCommand>("~/output/control_cmd", command_qos);
  gear_cmd_pub_ = create_publisher<GearCommand>("~/output/gear_cmd", command_qos);
  control_mode_pub_ = create_publisher<ControlModeReport>("~/control_mode", rclcpp::QoS(1));
  auto_input_pub_ = create_publisher<std_msgs::msg::UInt8>("~/auto_input", rclcpp::QoS(1));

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
  if (const auto output = selector_.on_auto_gear_cmd(index, msg)) {
    gear_cmd_pub_->publish(*output);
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
  if (const auto output = selector_.on_manual_gear_cmd(msg)) {
    gear_cmd_pub_->publish(*output);
  }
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

void CmdSelectorNode::on_auto_input_request(const std_msgs::msg::UInt8 & msg)
{
  const std::size_t previous = selector_.auto_input();
  switch (selector_.request_auto_input(msg.data)) {
    case RequestResult::Changed:
      RCLCPP_INFO(
        get_logger(), "Autonomous input: auto%zu -> auto%zu", previous, selector_.auto_input());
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

  std_msgs::msg::UInt8 auto_input;
  auto_input.data = static_cast<std::uint8_t>(selector_.auto_input());
  auto_input_pub_->publish(auto_input);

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

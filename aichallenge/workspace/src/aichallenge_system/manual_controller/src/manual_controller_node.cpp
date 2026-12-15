#include "manual_controller_node.hpp"

#include <rclcpp_components/register_node_macro.hpp>

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace manual_controller
{
namespace
{
// Interval of the repeated log while there is no usable joystick [ms].
constexpr int waiting_log_throttle_ms = 10000;

std::vector<int> to_int_vector(const std::vector<std::int64_t> & values)
{
  return std::vector<int>(values.begin(), values.end());
}
}  // namespace

ManualControllerNode::ManualControllerNode(const rclcpp::NodeOptions & options)
: Node("manual_controller", options),
  controller_(declare_controller_config()),
  pedal_converter_(declare_pedal_converter_config()),
  steer_angle_range_(declare_parameter<double>("steer_angle_range"))
{
  const double publish_rate = declare_parameter<double>("publish_rate");
  if (publish_rate <= 0.0) {
    throw std::invalid_argument("publish_rate must be positive");
  }

  joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
    "~/joy", rclcpp::QoS(1), [this](const sensor_msgs::msg::Joy & msg) {
      controller_.set_joy(msg, now().seconds());
    });

  control_cmd_pub_ =
    create_publisher<AckermannControlCommand>("~/output/control_cmd", rclcpp::QoS(1));
  gear_cmd_pub_ = create_publisher<GearCommand>("~/output/gear_cmd", rclcpp::QoS(1));
  control_mode_request_pub_ =
    create_publisher<ControlModeReport>("~/output/control_mode_request", rclcpp::QoS(10));

  // rclcpp::create_timer() with the clock of the node follows use_sim_time, unlike
  // create_wall_timer().
  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(1.0 / publish_rate),
    [this]() { on_timer(); });
}

ManualControllerConfig ManualControllerNode::declare_controller_config()
{
  const auto index = [this](const std::string & name) {
      return static_cast<int>(declare_parameter<std::int64_t>("joy." + name));
    };
  const auto indices = [this](const std::string & name) {
      return to_int_vector(declare_parameter<std::vector<std::int64_t>>("joy." + name));
    };

  ManualControllerConfig config;
  config.mapping.steer_axis = index("steer_axis");
  config.mapping.accel_axis = index("accel_axis");
  config.mapping.brake_axis = index("brake_axis");
  config.mapping.gear_neutral_axis = index("gear_neutral_axis");
  config.mapping.gear_drive_reverse_axis = index("gear_drive_reverse_axis");
  config.mapping.manual_button = index("manual_button");
  config.mapping.steer_only_button = index("steer_only_button");
  config.mapping.autonomous_button = index("autonomous_button");
  config.mapping.stop_buttons = indices("stop_buttons");
  config.mapping.stop_release_buttons = indices("stop_release_buttons");
  config.mapping.trigger_released_value = declare_parameter<double>("joy.trigger_released_value");
  config.mapping.trigger_pressed_value = declare_parameter<double>("joy.trigger_pressed_value");
  config.max_steer_ratio = declare_parameter<double>("max_steer_ratio");
  config.stop_release_hold_sec = declare_parameter<double>("stop_release_hold_sec");
  config.joy_lost_coast_timeout_sec = declare_parameter<double>("joy_lost_coast_timeout_sec");
  config.joy_lost_brake_timeout_sec = declare_parameter<double>("joy_lost_brake_timeout_sec");
  return config;
}

PedalConverterConfig ManualControllerNode::declare_pedal_converter_config()
{
  PedalConverterConfig config;
  config.accel.ratios = declare_parameter<std::vector<double>>("accel.ratios");
  config.accel.accelerations = declare_parameter<std::vector<double>>("accel.accelerations");
  config.brake.ratios = declare_parameter<std::vector<double>>("brake.ratios");
  config.brake.accelerations = declare_parameter<std::vector<double>>("brake.accelerations");
  config.brake_priority_threshold = declare_parameter<double>("brake_priority_threshold");
  return config;
}

void ManualControllerNode::on_timer()
{
  const rclcpp::Time stamp = now();
  const ManualOutput output = controller_.update(stamp.seconds());

  if (output.joy_state == JoyState::Unusable) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), waiting_log_throttle_ms,
      "Waiting for a joystick message that covers the configured axes and buttons.");
  }
  if (output.joy_state != last_joy_state_) {
    switch (output.joy_state) {
      case JoyState::Alive:
        RCLCPP_INFO(get_logger(), "Joystick: messages are arriving.");
        break;
      case JoyState::Coasting:
        RCLCPP_WARN(
          get_logger(),
          "Joystick: no message, coasting (accelerator released, steering and brake kept).");
        break;
      case JoyState::Unusable:
        RCLCPP_WARN(get_logger(), "Joystick: no usable message, stop command.");
        break;
    }
    last_joy_state_ = output.joy_state;
  }
  if (output.stopped != was_stopped_) {
    RCLCPP_INFO(get_logger(), output.stopped ? "Manual stop: on" : "Manual stop: released");
    was_stopped_ = output.stopped;
  }

  AckermannControlCommand control_cmd;
  control_cmd.stamp = stamp;
  control_cmd.lateral.stamp = stamp;
  control_cmd.lateral.steering_tire_angle =
    static_cast<float>(output.steer_ratio * steer_angle_range_);
  control_cmd.longitudinal.stamp = stamp;
  control_cmd.longitudinal.acceleration =
    static_cast<float>(pedal_converter_.to_acceleration(output.accel_ratio, output.brake_ratio));
  control_cmd_pub_->publish(control_cmd);

  if (output.mode_request) {
    ControlModeReport request;
    request.stamp = stamp;
    request.mode = *output.mode_request;
    control_mode_request_pub_->publish(request);
  }
  if (output.gear_request) {
    GearCommand gear_cmd;
    gear_cmd.stamp = stamp;
    gear_cmd.command = *output.gear_request;
    gear_cmd_pub_->publish(gear_cmd);
  }
}

}  // namespace manual_controller

RCLCPP_COMPONENTS_REGISTER_NODE(manual_controller::ManualControllerNode)

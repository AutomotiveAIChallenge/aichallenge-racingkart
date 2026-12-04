#ifndef MPC_CONTROLLER_NODE_HPP_
#define MPC_CONTROLLER_NODE_HPP_

// ROS 2 node of the MPC controller (node layer): subscriptions, timer, publishers, parameters
// and the logs of the messages returned by the core.

#include "config_loader.hpp"
#include "execution_stats.hpp"
#include "log_message.hpp"
#include "mpc_controller.hpp"
#include "mpc_controller_config.hpp"
#include "occupancy_grid_map.hpp"
#include "tuning.hpp"

#include <rclcpp/rclcpp.hpp>

#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <v2x_msgs/msg/v2_x_vehicle_position_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{

// True when the header stamp of an input is more than timeout [s] older than now.
bool is_stale(const rclcpp::Time & stamp, const rclcpp::Time & now, double timeout);

// ROS 2 node of the MPC controller: receives the inputs, runs MpcController on a timer and
// publishes the commands.
class MpcControllerNode : public rclcpp::Node
{
public:
  explicit MpcControllerNode(const rclcpp::NodeOptions & options);

private:
  using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;
  using Trajectory = autoware_auto_planning_msgs::msg::Trajectory;
  using Odometry = nav_msgs::msg::Odometry;
  using V2XVehiclePositionArray = v2x_msgs::msg::V2XVehiclePositionArray;
  using MarkerArray = visualization_msgs::msg::MarkerArray;

  rcl_interfaces::msg::SetParametersResult on_parameters(
    const std::vector<rclcpp::Parameter> & parameters);
  void create_publishers_and_subscriptions();
  void save_config() const;

  void on_timer();
  bool try_create_controller(const rclcpp::Time & now);
  void publish(const ControlResult & result);
  void write_logs(const std::vector<LogMessage> & log_messages);
  void write_log(const LogMessage & message);

  void on_v2x(const V2XVehiclePositionArray::ConstSharedPtr msg);
  void on_stop_request(const std_msgs::msg::Empty::ConstSharedPtr msg);
  void on_control_mode_request(const std_msgs::msg::Bool::ConstSharedPtr msg);

  std::string config_path_;
  LoadedConfig config_;
  bool use_stats_{false};
  // Map read at startup, kept until the controller is created with a copy of it.
  std::optional<OccupancyGridMap> map_;
  std::optional<MpcController> controller_;

  Odometry::ConstSharedPtr odometry_;
  Trajectory::ConstSharedPtr trajectory_;
  // V2X messages received before the controller is created; replayed when it is created.
  std::deque<V2XVehiclePositionArray::ConstSharedPtr> pending_v2x_;
  bool control_enabled_{true};
  ExecutionStats stats_;

  rclcpp::Publisher<AckermannControlCommand>::SharedPtr pub_command_;
  rclcpp::Publisher<AckermannControlCommand>::SharedPtr pub_command_raw_;
  rclcpp::Publisher<MarkerArray>::SharedPtr pub_prediction_;
  rclcpp::Publisher<MarkerArray>::SharedPtr pub_prediction_dummy_;
  rclcpp::Publisher<MarkerArray>::SharedPtr pub_ref_path_;
  rclcpp::Publisher<MarkerArray>::SharedPtr pub_ref_path_dummy_;
  rclcpp::Subscription<Odometry>::SharedPtr sub_odometry_;
  rclcpp::Subscription<Trajectory>::SharedPtr sub_trajectory_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_control_mode_request_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_stop_request_;
  rclcpp::Subscription<V2XVehiclePositionArray>::SharedPtr sub_v2x_;
  rclcpp::TimerBase::SharedPtr timer_;
  OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
};

}  // namespace multi_purpose_mpc_ros

#endif  // MPC_CONTROLLER_NODE_HPP_

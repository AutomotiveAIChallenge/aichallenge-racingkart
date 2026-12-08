#ifndef MESSAGE_CONVERSION_HPP_
#define MESSAGE_CONVERSION_HPP_

// Conversion between the ROS messages and the types of the MPC (core, pure functions): the pose
// and the reference path from the inputs, and the command and the markers from the outputs.
// The MPC itself (reference_path, mpc, mpc_qp, ...) does not use the ROS messages.

#include "geometry.hpp"
#include "occupancy_grid_map.hpp"
#include "reference_path.hpp"

#include <rclcpp/time.hpp>

#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <optional>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{

// Yaw angle [rad] of an orientation given as a quaternion.
double yaw_from_quaternion(double x, double y, double z, double w);

// Position and yaw of the odometry.
Pose2d odometry_to_pose(const nav_msgs::msg::Odometry & odometry);

// Reference path built from the trajectory points (x, y and longitudinal velocity).
std::optional<ReferencePath> create_reference_path(
  const OccupancyGridMap & map, const autoware_auto_planning_msgs::msg::Trajectory & trajectory,
  const ReferencePathParams & params);

// Control command with the stamp in all its parts.
autoware_auto_control_msgs::msg::AckermannControlCommand create_command(
  const rclcpp::Time & stamp, double speed, double steering, double acceleration);

// Spheres at the predicted positions.
visualization_msgs::msg::MarkerArray create_prediction_marker(
  const std::vector<Point2d> & prediction, const std::string & frame_id);

// Lines between the waypoints of the reference path. A circular path is closed with the line from
// the last waypoint to the first one.
visualization_msgs::msg::MarkerArray reference_path_to_marker(
  const ReferencePath & path, const std::string & frame_id);

}  // namespace multi_purpose_mpc_ros

#endif  // MESSAGE_CONVERSION_HPP_

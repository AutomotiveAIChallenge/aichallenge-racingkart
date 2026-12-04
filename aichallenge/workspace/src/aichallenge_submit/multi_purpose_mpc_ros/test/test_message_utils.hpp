#ifndef TEST_MESSAGE_UTILS_HPP_
#define TEST_MESSAGE_UTILS_HPP_

// ROS messages for the unit tests of the parts that take them (MpcController and
// message_conversion): the trajectory along the straight test path and the odometry.

#include "test_utils.hpp"

#include <autoware_auto_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <cmath>
#include <utility>
#include <vector>

namespace multi_purpose_mpc_ros::test
{

inline autoware_auto_planning_msgs::msg::Trajectory make_trajectory(
  const std::vector<std::pair<double, double>> & points, const double velocity)
{
  autoware_auto_planning_msgs::msg::Trajectory trajectory;
  trajectory.header.frame_id = "map";
  for (const std::pair<double, double> & point : points) {
    autoware_auto_planning_msgs::msg::TrajectoryPoint p;
    p.pose.position.x = point.first;
    p.pose.position.y = point.second;
    p.longitudinal_velocity_mps = static_cast<float>(velocity);
    trajectory.points.push_back(p);
  }
  return trajectory;
}

inline autoware_auto_planning_msgs::msg::Trajectory make_straight_trajectory(const double velocity)
{
  return make_trajectory({{path_start_x, path_y}, {path_end_x, path_y}}, velocity);
}

inline nav_msgs::msg::Odometry make_odometry(
  const double x, const double y, const double yaw, const double v)
{
  nav_msgs::msg::Odometry msg;
  msg.header.frame_id = "map";
  msg.pose.pose.position.x = x;
  msg.pose.pose.position.y = y;
  msg.pose.pose.orientation.z = std::sin(yaw / 2.0);
  msg.pose.pose.orientation.w = std::cos(yaw / 2.0);
  msg.twist.twist.linear.x = v;
  return msg;
}

}  // namespace multi_purpose_mpc_ros::test

#endif  // TEST_MESSAGE_UTILS_HPP_

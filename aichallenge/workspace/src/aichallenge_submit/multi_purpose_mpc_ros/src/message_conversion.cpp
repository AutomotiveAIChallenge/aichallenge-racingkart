#include "message_conversion.hpp"

#include <cmath>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
// Fixed value written into lateral.steering_tire_rotation_rate of every command (the same value
// as the Python node).
constexpr double steering_tire_rotation_rate = 2.0;
}  // namespace

double yaw_from_quaternion(const double x, const double y, const double z, const double w)
{
  const double sqx = x * x;
  const double sqy = y * y;
  const double sqz = z * z;
  const double sqw = w * w;
  // sarg is the sine of the pitch angle. The two cases below are for a pitch of almost -90 and
  // +90 degrees. (The Python node notes: cases derived from
  // https://orbitalstation.wordpress.com/tag/quaternion/, normalization added from
  // urdfom_headers.)
  const double sarg = -2 * (x * z - w * y) / (sqx + sqy + sqz + sqw);
  if (sarg <= -0.99999) {
    return -2. * std::atan2(y, x);
  }
  if (sarg >= 0.99999) {
    return 2. * std::atan2(y, x);
  }
  return std::atan2(2. * (x * y + w * z), sqw + sqx - sqy - sqz);
}

Pose2d odometry_to_pose(const nav_msgs::msg::Odometry & odometry)
{
  const auto & p = odometry.pose.pose;
  return Pose2d{
    p.position.x, p.position.y,
    yaw_from_quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)};
}

std::optional<ReferencePath> create_reference_path(
  const OccupancyGridMap & map, const autoware_auto_planning_msgs::msg::Trajectory & trajectory,
  const ReferencePathParams & params)
{
  std::vector<double> x;
  std::vector<double> y;
  std::vector<double> v;
  for (const auto & p : trajectory.points) {
    x.push_back(p.pose.position.x);
    y.push_back(p.pose.position.y);
    v.push_back(p.longitudinal_velocity_mps);
  }
  return ReferencePath::create(map, x, y, v, params);
}

autoware_auto_control_msgs::msg::AckermannControlCommand create_command(
  const rclcpp::Time & stamp, const double speed, const double steering, const double acc)
{
  autoware_auto_control_msgs::msg::AckermannControlCommand msg;
  msg.stamp = stamp;
  msg.lateral.stamp = stamp;
  msg.lateral.steering_tire_angle = static_cast<float>(steering);
  msg.lateral.steering_tire_rotation_rate = static_cast<float>(steering_tire_rotation_rate);
  msg.longitudinal.stamp = stamp;
  msg.longitudinal.speed = static_cast<float>(speed);
  msg.longitudinal.acceleration = static_cast<float>(acc);
  return msg;
}

visualization_msgs::msg::MarkerArray create_prediction_marker(
  const std::vector<Point2d> & prediction, const std::string & frame_id)
{
  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker base;
  base.header.frame_id = frame_id;
  base.ns = "mpc_pred";
  base.type = visualization_msgs::msg::Marker::SPHERE;
  base.action = visualization_msgs::msg::Marker::ADD;
  base.scale.x = 0.5;
  base.scale.y = 0.5;
  base.scale.z = 0.5;
  base.color.r = 0.0F;
  base.color.g = 156.0F / 255.0F;
  base.color.b = 209.0F / 255.0F;
  base.color.a = 1.0F;
  for (std::size_t i = 0; i < prediction.size(); ++i) {
    visualization_msgs::msg::Marker m = base;
    m.id = static_cast<int>(i);
    m.pose.position.x = prediction[i].x;
    m.pose.position.y = prediction[i].y;
    markers.markers.push_back(m);
  }
  return markers;
}

visualization_msgs::msg::MarkerArray reference_path_to_marker(
  const ReferencePath & path, const std::string & frame_id)
{
  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker base;
  base.header.frame_id = frame_id;
  base.ns = "ref_path";
  base.type = visualization_msgs::msg::Marker::LINE_STRIP;
  base.action = visualization_msgs::msg::Marker::ADD;
  base.scale.x = 0.2;
  base.color.r = 0.0F;
  base.color.g = 0.0F;
  base.color.b = 1.0F;
  base.color.a = 0.7F;
  const auto & waypoints = path.waypoints();
  // A circular path also gets the line from the last waypoint back to the first one.
  const std::size_t n = waypoints.size();
  const std::size_t n_lines = path.circular() ? n : n - 1;
  for (std::size_t i = 0; i < n_lines; ++i) {
    const std::size_t next = (i + 1) % n;
    visualization_msgs::msg::Marker m = base;
    m.id = static_cast<int>(i);
    geometry_msgs::msg::Point start;
    start.x = waypoints[i].x;
    start.y = waypoints[i].y;
    geometry_msgs::msg::Point end;
    end.x = waypoints[next].x;
    end.y = waypoints[next].y;
    m.points.push_back(start);
    m.points.push_back(end);
    markers.markers.push_back(m);
  }
  return markers;
}

}  // namespace multi_purpose_mpc_ros

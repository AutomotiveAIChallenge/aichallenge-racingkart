#include "spatial_bicycle_model.hpp"

#include <cmath>
#include <limits>
#include <vector>

namespace multi_purpose_mpc_ros
{

SpatialState to_spatial_state(const Waypoint & reference, const Pose2d & pose)
{
  SpatialState state;
  state.e_y = std::cos(reference.psi) * (pose.y - reference.y) -
              std::sin(reference.psi) * (pose.x - reference.x);
  state.e_psi = normalize_angle(pose.psi - reference.psi);
  state.t = 0.0;
  return state;
}

Pose2d to_pose(const Waypoint & reference, const double e_y, const double e_psi)
{
  Pose2d pose;
  pose.x = reference.x - e_y * std::sin(reference.psi);
  pose.y = reference.y + e_y * std::cos(reference.psi);
  pose.psi = reference.psi + e_psi;
  return pose;
}

LinearizedModel linearize(const double v_ref, const double kappa_ref, const double delta_s)
{
  LinearizedModel model;
  model.a[0] = {1.0, delta_s, 0.0};
  model.a[1] = {-(kappa_ref * kappa_ref) * delta_s, 1.0, 0.0};
  model.b[0] = {0.0, 0.0};
  model.b[1] = {0.0, delta_s};
  if (v_ref == 0.0) {
    model.a[2] = {0.0, 0.0, 1.0};
    model.b[2] = {0.0, 0.0};
    model.f = {0.0, 0.0, 0.0};
  } else {
    model.a[2] = {-kappa_ref / v_ref * delta_s, 0.0, 1.0};
    model.b[2] = {-1.0 / (v_ref * v_ref) * delta_s, 0.0};
    model.f = {0.0, 0.0, 1.0 / v_ref * delta_s};
  }
  return model;
}

double safety_margin(const double width)
{
  return width / std::sqrt(2.0);
}

int find_closest_waypoint(const ReferencePath & path, const double x, const double y)
{
  int closest = 0;
  double min_distance = std::numeric_limits<double>::infinity();
  const auto & waypoints = path.waypoints();
  for (std::size_t i = 0; i < waypoints.size(); ++i) {
    const double dx = waypoints[i].x - x;
    const double dy = waypoints[i].y - y;
    const double distance = std::sqrt(dx * dx + dy * dy);
    if (distance < min_distance) {
      min_distance = distance;
      closest = static_cast<int>(i);
    }
  }
  return closest;
}

PathPosition locate_on_path(const ReferencePath & path, const Pose2d & pose)
{
  PathPosition position;
  position.wp_id = find_closest_waypoint(path, pose.x, pose.y);
  position.s = path.cumulative_lengths().at(static_cast<std::size_t>(position.wp_id));
  return position;
}

int find_current_waypoint(const ReferencePath & path, const double s)
{
  const std::vector<double> & length_cum = path.cumulative_lengths();
  const int n = static_cast<int>(length_cum.size());
  int next_wp_id = n;
  for (int i = 0; i < n; ++i) {
    if (length_cum[static_cast<std::size_t>(i)] > s) {
      next_wp_id = i;
      break;
    }
  }
  if (next_wp_id == n) {
    return n - 1;
  }
  const int prev_wp_id = next_wp_id - 1;
  // A negative index counts from the end, as in Python.
  const double s_next = length_cum[static_cast<std::size_t>(next_wp_id)];
  const double s_prev = length_cum[static_cast<std::size_t>(prev_wp_id < 0 ? n - 1 : prev_wp_id)];
  return (std::abs(s - s_next) < std::abs(s - s_prev)) ? next_wp_id : prev_wp_id;
}

}  // namespace multi_purpose_mpc_ros

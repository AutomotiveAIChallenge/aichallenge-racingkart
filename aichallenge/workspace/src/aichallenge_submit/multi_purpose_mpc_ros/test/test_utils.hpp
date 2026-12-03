#ifndef TEST_UTILS_HPP_
#define TEST_UTILS_HPP_

#include "mpc_controller.hpp"
#include "occupancy_grid_map.hpp"
#include "reference_path.hpp"

#include <autoware_auto_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <utility>
#include <vector>

namespace multi_purpose_mpc_ros::test
{

// ---- Maps ----------------------------------------------------------------------------------
// Maps have the resolution 0.1 m and the origin (0, 0). The center of the cell (column, row) is
// (column * 0.1, (height - 1 - row) * 0.1).
constexpr double map_resolution = 0.1;
constexpr std::uint8_t free_pixel = 255;
constexpr std::uint8_t occupied_pixel = 0;
constexpr int large_map_cells = 200;  // 20 m x 20 m

inline OccupancyGridMap make_map(
  const int width, const int height, const std::function<bool(double x, double y)> & is_free)
{
  std::vector<std::uint8_t> image(static_cast<std::size_t>(width * height));
  for (int row = 0; row < height; ++row) {
    for (int col = 0; col < width; ++col) {
      const double x = col * map_resolution;
      const double y = (height - 1 - row) * map_resolution;
      image[static_cast<std::size_t>(row * width + col)] =
        is_free(x, y) ? free_pixel : occupied_pixel;
    }
  }
  OccupancyGridMapParams params;
  params.resolution = map_resolution;
  return OccupancyGridMap(image, width, height, params);
}

inline OccupancyGridMap make_open_map()
{
  return make_map(large_map_cells, large_map_cells, [](double, double) { return true; });
}

inline int count_occupied(const OccupancyGridMap & map)
{
  int count = 0;
  for (int y = 0; y < map.height(); ++y) {
    for (int x = 0; x < map.width(); ++x) {
      count += map.is_free(x, y) ? 0 : 1;
    }
  }
  return count;
}

// ---- Straight path -------------------------------------------------------------------------
// Trajectory from (2, 10) to (14, 10), resampled every 0.5 m (exact in binary) and smoothed with
// 5 points. The waypoints are x = 3.0, 3.5, ..., 12.5 on y = 10 (20 waypoints), i.e.
// waypoint i is at x = 3.0 + 0.5 i and 0.5 i m from the first waypoint.
constexpr double path_y = 10.0;
constexpr double path_start_x = 2.0;
constexpr double path_end_x = 14.0;
constexpr int straight_path_size = 20;

inline double waypoint_x(const int i)
{
  return 3.0 + 0.5 * i;
}

inline ReferencePathParams make_straight_path_params()
{
  ReferencePathParams params;
  params.resolution = 0.5;
  params.smoothing_distance = 2;
  params.max_width = 6.0;
  params.circular = false;
  return params;
}

inline std::optional<ReferencePath> make_straight_path(
  const OccupancyGridMap & map, const double v_start = 1.0, const double v_end = 1.0)
{
  return ReferencePath::create(
    map, {path_start_x, path_end_x}, {path_y, path_y}, {v_start, v_end},
    make_straight_path_params());
}

// ---- Circular path -------------------------------------------------------------------------
// 72 points on a circle of radius 5 m around (10, 10), 0.44 m apart (no resampling at 0.6 m).
constexpr double circle_radius = 5.0;
constexpr int circle_points = 72;

inline std::optional<ReferencePath> make_circle_path(
  const OccupancyGridMap & map, const bool close_trajectory = false)
{
  std::vector<double> x;
  std::vector<double> y;
  std::vector<double> v;
  for (int i = 0; i < circle_points + (close_trajectory ? 1 : 0); ++i) {
    const double theta = 2.0 * pi * (i % circle_points) / circle_points;
    x.push_back(10.0 + circle_radius * std::cos(theta));
    y.push_back(10.0 + circle_radius * std::sin(theta));
    v.push_back(1.0);
  }
  ReferencePathParams params = make_straight_path_params();
  params.resolution = 0.6;
  params.circular = true;
  return ReferencePath::create(map, x, y, v, params);
}

// Band around the straight path: free cells are 8.0 m <= y <= 12.0 m, so the nearest occupied
// cells from the path (y = 10 m) are y = 12.1 m and y = 7.9 m.
constexpr double distance_to_band_wall = 2.1;

inline OccupancyGridMap make_band_map()
{
  return make_map(
    large_map_cells, large_map_cells, [](double, double y) { return y >= 7.95 && y <= 12.05; });
}

// ---- Messages ------------------------------------------------------------------------------
inline autoware_auto_planning_msgs::msg::Trajectory make_trajectory(
  const std::vector<std::pair<double, double>> & points, const double velocity)
{
  autoware_auto_planning_msgs::msg::Trajectory trajectory;
  trajectory.header.frame_id = "map";
  for (const auto & [x, y] : points) {
    autoware_auto_planning_msgs::msg::TrajectoryPoint p;
    p.pose.position.x = x;
    p.pose.position.y = y;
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

// ---- Config --------------------------------------------------------------------------------
// Same values as config/config.yaml except the horizon and the reference path, which are made
// small for the tests.
inline MpcControllerConfig make_default_config()
{
  MpcControllerConfig c;
  c.reference_path = make_straight_path_params();
  c.wheel_base = 1.087;
  c.vehicle_width = 2.30;
  c.horizon = 5;
  c.q = {3000000.0, 90000000.0, 100000.0};
  c.r = {100000.0, 0.0};
  c.qn = {1000000.0, 1000.0, 10000.0};
  c.v_max_kmh = 20.0;
  c.a_min = -1.6;
  c.a_max = 0.7;
  c.ay_max = 6.5;
  c.delta_max_deg = 32.0;
  c.steer_rate_max = 0.35;
  c.control_rate = 40.0;
  c.steering_tire_angle_gain_var = 1.639;
  c.accel_low_pass_gain = 1.0;
  c.steer_low_pass_gain = 1.0;
  c.wp_id_offset = 2;
  c.use_max_kappa_pred = true;
  c.vehicle_radius = 0.5;
  c.v_max_safety = 30.0;
  c.position_jump_threshold = 5.0;
  c.use_obstacle_avoidance = false;
  return c;
}

}  // namespace multi_purpose_mpc_ros::test

#endif  // TEST_UTILS_HPP_

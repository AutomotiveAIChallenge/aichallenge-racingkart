#ifndef PATH_CONSTRAINTS_HPP_
#define PATH_CONSTRAINTS_HPP_

// Path bounds (core): the bounds of e_y for each step of the horizon, from the drivable width of
// the waypoints (simple_path_bounds) or from the map with obstacles (obstacle_path_bounds).
// The search of the free segments around the obstacles is geometry on the occupancy grid map, not
// MPC; to follow the MPC, the two declarations below are enough.

#include "geometry.hpp"
#include "log_message.hpp"
#include "occupancy_grid_map.hpp"
#include "reference_path.hpp"

#include <vector>

namespace multi_purpose_mpc_ros
{

// Upper and lower bounds of e_y for each step of the horizon.
struct PathBounds
{
  std::vector<double> ub;
  std::vector<double> lb;
};

struct PathBoundsResult
{
  PathBounds bounds;
  // Log messages of the search (e.g. no free segment found).
  std::vector<LogMessage> log_messages;
};

// Distance kept between the reference point of the vehicle and the edge of the drivable area:
// width / sqrt(2), which covers the corners of the vehicle.
double safety_margin(double width);

// Bounds without obstacles for the horizon starting at wp_id: the drivable width of each waypoint
// minus the safety margin (both 0 when the margin is wider than the path).
PathBounds simple_path_bounds(
  const ReferencePath & path, int wp_id, int horizon, double safety_margin);

// Bounds with obstacles for the horizon starting at wp_id: for each waypoint the free segments on
// the map with the obstacles are searched, one that connects to its neighbors is selected, and
// the bounds are smoothed. Each call depends only on its arguments.
PathBoundsResult obstacle_path_bounds(
  const ReferencePath & path, const OccupancyGridMap & map, int wp_id, const Pose2d & pose,
  int horizon, double model_width, double safety_margin);

}  // namespace multi_purpose_mpc_ros

#endif  // PATH_CONSTRAINTS_HPP_

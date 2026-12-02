#ifndef PATH_CONSTRAINTS_HPP_
#define PATH_CONSTRAINTS_HPP_

// Bounds of e_y over the horizon (core): from the map with obstacles each cycle, or from the
// table without obstacles that MpcSolver keeps.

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

struct PathConstraintsResult
{
  PathBounds bounds;
  // Messages printed by the Python implementation (e.g. no free segment found).
  std::vector<LogMessage> log_messages;
};

// ReferencePath.update_path_constraints in Python: bounds of the drivable area for each step of
// the horizon on the map with obstacles. Each call depends only on its arguments.
PathConstraintsResult update_path_constraints(
  const ReferencePath & path, const OccupancyGridMap & map, int wp_id, const Pose2d & pose,
  int horizon, double model_width, double safety_margin);

// ReferencePath.update_simple_path_constraints in Python: bounds without obstacles for every
// (waypoint, horizon step), the drivable width minus the safety margin (both 0 when the margin
// is wider). Row i is the horizon starting at waypoint i; there are size() - 1 rows.
std::vector<PathBounds> create_simple_path_constraints(
  const ReferencePath & path, int horizon, double safety_margin);

}  // namespace multi_purpose_mpc_ros

#endif  // PATH_CONSTRAINTS_HPP_

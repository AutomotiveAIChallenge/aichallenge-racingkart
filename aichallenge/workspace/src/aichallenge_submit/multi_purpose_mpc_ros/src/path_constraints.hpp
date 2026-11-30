#ifndef PATH_CONSTRAINTS_HPP_
#define PATH_CONSTRAINTS_HPP_

#include "geometry.hpp"
#include "log_message.hpp"
#include "occupancy_grid_map.hpp"
#include "reference_path.hpp"

#include <vector>

namespace multi_purpose_mpc_ros
{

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

}  // namespace multi_purpose_mpc_ros

#endif  // PATH_CONSTRAINTS_HPP_

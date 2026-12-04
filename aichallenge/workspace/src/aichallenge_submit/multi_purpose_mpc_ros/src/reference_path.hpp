#ifndef REFERENCE_PATH_HPP_
#define REFERENCE_PATH_HPP_

// Reference path (core): waypoints with the drivable width and the reference velocity, and the
// waypoint nearest to the vehicle.

#include "geometry.hpp"
#include "occupancy_grid_map.hpp"

#include <optional>
#include <vector>

namespace multi_purpose_mpc_ros
{

struct ReferencePathParams
{
  double resolution{1.0};     // target spacing of the waypoints [m] (see the config)
  int smoothing_distance{2};  // half window of the moving average [waypoints]
  double max_width{6.0};      // maximum search distance to each side [m]
  bool circular{true};        // closed loop: the last waypoint is followed by the first one
};

struct Waypoint
{
  double x{0.0};
  double y{0.0};
  double psi{0.0};
  double kappa{0.0};
  double v_ref{0.0};
  // Drivable area orthogonal to the path: ub (left, positive) and lb (right, negative) [m].
  double ub{0.0};
  double lb{0.0};
  // Cells on the left and right border of the drivable area (world coordinates).
  Point2d left_border_cell;
  Point2d right_border_cell;
};

// Waypoints along the trajectory with the drivable width and the reference velocity. They do not
// change after create().
class ReferencePath
{
public:
  // Builds the path from the trajectory points: resampling, smoothing, curvature, path width and
  // the reference velocity of the nearest trajectory point. Returns std::nullopt when the path is
  // too short (fewer than 3 waypoints).
  static std::optional<ReferencePath> create(
    const OccupancyGridMap & map, const std::vector<double> & x, const std::vector<double> & y,
    const std::vector<double> & v, const ReferencePathParams & params);

  // Circular indexing for circular paths; clamped to the last waypoint otherwise.
  const Waypoint & get_waypoint(int wp_id) const;

  const std::vector<Waypoint> & waypoints() const { return waypoints_; }
  int size() const { return static_cast<int>(waypoints_.size()); }
  bool circular() const { return params_.circular; }

private:
  ReferencePath(std::vector<Waypoint> waypoints, const ReferencePathParams & params);

  std::vector<Waypoint> waypoints_;
  ReferencePathParams params_;
};

// Index of the waypoint nearest to (x, y).
int find_closest_waypoint(const ReferencePath & path, double x, double y);

}  // namespace multi_purpose_mpc_ros

#endif  // REFERENCE_PATH_HPP_

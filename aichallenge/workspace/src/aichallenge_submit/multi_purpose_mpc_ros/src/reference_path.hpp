#ifndef REFERENCE_PATH_HPP_
#define REFERENCE_PATH_HPP_

#include "geometry.hpp"
#include "occupancy_grid_map.hpp"

#include <optional>
#include <vector>

namespace multi_purpose_mpc_ros
{

struct ReferencePathParams
{
  double resolution{0.6};     // waypoint spacing [m]
  int smoothing_distance{2};  // half window of the moving average [waypoints]
  double max_width{6.0};      // maximum search distance to each side [m]
  bool circular{true};        // the path is a closed loop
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

class ReferencePath
{
public:
  // Builds the path from the trajectory points: resampling, smoothing, curvature, path width and
  // the reference velocity of the nearest trajectory point. Returns std::nullopt when the path is
  // too short (fewer than 3 waypoints), as compute_speed_profile() fails in Python.
  static std::optional<ReferencePath> create(
    const OccupancyGridMap & map, const std::vector<double> & x, const std::vector<double> & y,
    const std::vector<double> & v, const ReferencePathParams & params);

  // Circular indexing for circular paths; clamped to the last waypoint otherwise.
  const Waypoint & get_waypoint(int wp_id) const;

  const std::vector<Waypoint> & waypoints() const { return waypoints_; }
  int size() const { return static_cast<int>(waypoints_.size()); }
  bool circular() const { return params_.circular; }
  // segment_lengths[i] is the distance from waypoint i-1 to i (segment_lengths[0] == 0).
  const std::vector<double> & segment_lengths() const { return segment_lengths_; }
  const std::vector<double> & cumulative_lengths() const { return cumulative_lengths_; }

private:
  ReferencePath(std::vector<Waypoint> waypoints, const ReferencePathParams & params);

  std::vector<Waypoint> waypoints_;
  ReferencePathParams params_;
  std::vector<double> segment_lengths_;
  std::vector<double> cumulative_lengths_;
};

}  // namespace multi_purpose_mpc_ros

#endif  // REFERENCE_PATH_HPP_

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
  // Bounds after subtracting the safety margin, updated by the obstacle avoidance.
  double ub_sm{0.0};
  double lb_sm{0.0};
  // Cells on the left and right border of the drivable area (world coordinates).
  Point2d left_border_cell;
  Point2d right_border_cell;
};

// Upper and lower bounds of e_y for each step of the horizon.
struct PathBounds
{
  std::vector<double> ub;
  std::vector<double> lb;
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
  Waypoint & get_waypoint(int wp_id);

  const std::vector<Waypoint> & waypoints() const { return waypoints_; }
  int size() const { return static_cast<int>(waypoints_.size()); }
  bool circular() const { return params_.circular; }
  // segment_lengths[i] is the distance from waypoint i-1 to i (segment_lengths[0] == 0).
  const std::vector<double> & segment_lengths() const { return segment_lengths_; }
  const std::vector<double> & cumulative_lengths() const { return cumulative_lengths_; }

  // Restores ub_sm / lb_sm to the static bounds.
  void reset_dynamic_constraints();

  // Precomputes the bounds without obstacles for every (waypoint, horizon step).
  void update_simple_path_constraints(int horizon, double safety_margin);
  // Row of the precomputed table.
  const PathBounds & simple_path_constraints(int row) const;
  // The MPC modifies the row in place when it relaxes the safety margin (known issue, same as the
  // numpy view in Python).
  PathBounds & simple_path_constraints(int row);
  int simple_path_constraints_rows() const
  {
    return static_cast<int>(simple_path_constraints_.size());
  }

private:
  ReferencePath(std::vector<Waypoint> waypoints, const ReferencePathParams & params);

  std::vector<Waypoint> waypoints_;
  ReferencePathParams params_;
  std::vector<double> segment_lengths_;
  std::vector<double> cumulative_lengths_;
  std::vector<PathBounds> simple_path_constraints_;
};

}  // namespace multi_purpose_mpc_ros

#endif  // REFERENCE_PATH_HPP_

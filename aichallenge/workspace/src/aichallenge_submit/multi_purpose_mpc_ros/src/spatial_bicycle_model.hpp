#ifndef SPATIAL_BICYCLE_MODEL_HPP_
#define SPATIAL_BICYCLE_MODEL_HPP_

// Spatial bicycle model (core, pure functions).
//
// The MPC does not describe the vehicle by its position on the map but relative to the reference
// path, at the waypoint nearest to it:
//   e_y    lateral deviation from the waypoint, positive to the left [m]
//   e_psi  difference of the heading from the direction of the path [rad]
//   t      time [s]
// The inputs are the velocity v [m/s] and the curvature kappa [1/m] of the path that the vehicle
// drives (kappa = tan(steering angle) / wheel base). "Spatial" means that one step of the model
// is a distance along the path (from one waypoint to the next one), not a time.
//
// This file converts between the pose on the map and this state, and linearizes the model.

#include "geometry.hpp"
#include "reference_path.hpp"

#include <array>

namespace multi_purpose_mpc_ros
{

constexpr int n_states = 3;  // e_y, e_psi, t
constexpr int n_inputs = 2;  // v, kappa

// State relative to the reference path.
struct SpatialState
{
  double e_y{0.0};    // lateral deviation [m]
  double e_psi{0.0};  // heading deviation [rad]
  double t{0.0};      // time [s]
};

// Linearized dynamics x_{n+1} = A x_n + B u_n + f - B u_ref (row-major matrices).
struct LinearizedModel
{
  std::array<double, n_states> f{};
  std::array<std::array<double, n_states>, n_states> a{};
  std::array<std::array<double, n_inputs>, n_states> b{};
};

// State of a vehicle at `pose` relative to the waypoint `reference`. t is 0.
SpatialState to_spatial_state(const Waypoint & reference, const Pose2d & pose);
// Pose on the map of the state (e_y, e_psi) relative to the waypoint `reference`: the reverse of
// to_spatial_state().
Pose2d spatial_state_to_pose(const Waypoint & reference, double e_y, double e_psi);

// Model of one step of delta_s [m] along the path, linearized at the reference velocity and
// curvature of the waypoint.
LinearizedModel linearize(double v_ref, double kappa_ref, double delta_s);

}  // namespace multi_purpose_mpc_ros

#endif  // SPATIAL_BICYCLE_MODEL_HPP_

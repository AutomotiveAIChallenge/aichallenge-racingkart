#ifndef SPATIAL_BICYCLE_MODEL_HPP_
#define SPATIAL_BICYCLE_MODEL_HPP_

// Spatial bicycle model (core, pure functions): conversion between the map pose and the state
// relative to the reference path, linearization and the safety margin.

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

// t2s in Python.
SpatialState to_spatial_state(const Waypoint & reference, const Pose2d & pose);
// s2t in Python (x and y only are used).
Pose2d to_pose(const Waypoint & reference, double e_y, double e_psi);

LinearizedModel linearize(double v_ref, double kappa_ref, double delta_s);

// Safety margin of the vehicle modeled by its center of gravity (width / sqrt(2)).
double safety_margin(double width);

}  // namespace multi_purpose_mpc_ros

#endif  // SPATIAL_BICYCLE_MODEL_HPP_

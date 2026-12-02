#include "spatial_bicycle_model.hpp"

#include <cmath>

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

}  // namespace multi_purpose_mpc_ros

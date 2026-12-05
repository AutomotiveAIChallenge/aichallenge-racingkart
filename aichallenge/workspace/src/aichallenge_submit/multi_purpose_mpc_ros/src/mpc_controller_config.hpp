#ifndef MPC_CONTROLLER_CONFIG_HPP_
#define MPC_CONTROLLER_CONFIG_HPP_

// Config of the controller (core): the values of config.yaml. The comments of config.yaml explain
// each key in more detail, with hints for tuning.

#include "reference_path.hpp"
#include "spatial_bicycle_model.hpp"

#include <array>

namespace multi_purpose_mpc_ros
{

// All the keys of config.yaml used by the controller. The name of the key is given where it
// differs from the name of the field.
struct MpcControllerConfig
{
  // reference_path: how the waypoints are made from the trajectory.
  ReferencePathParams reference_path;

  // bicycle_model.length: wheel base [m].
  double wheel_base{0.0};
  // bicycle_model.width: vehicle width [m]; width / sqrt(2) is the safety margin kept from the
  // edges of the road and from obstacles.
  double vehicle_width{0.0};

  // mpc.N: number of steps (waypoints) of the horizon.
  int horizon{20};
  // mpc.Q: weights of the states [e_y, e_psi, t].
  std::array<double, n_states> q{};
  // mpc.R: weights of the inputs [v, kappa] (of their difference from the reference).
  std::array<double, n_inputs> r{};
  // mpc.QN: weights of the states of the last step [e_y, e_psi, t].
  std::array<double, n_states> qn{};
  // mpc.v_max: upper limit of the velocity [km/h].
  double v_max_kmh{0.0};
  // Lower and upper limit of the acceleration command [m/s^2]. They are applied when the command
  // is made from the output of the MPC, not inside the MPC.
  double a_min{0.0};
  double a_max{0.0};
  // Limit of the lateral acceleration [m/s^2]; it limits the velocity in curves.
  double ay_max{0.0};
  // Limit of the steering tire angle used by the MPC [deg], before the steering gain.
  double delta_max_deg{0.0};
  // Limit of the steering rate [rad/s]; the MPC uses it divided by the steering gain.
  double steer_rate_max{0.0};
  // Control frequency [Hz].
  double control_rate{40.0};
  // Gain multiplied to the steering command that is published. Must be more than 0.
  double steering_tire_angle_gain_var{1.0};
  // Gains of the low-pass filters of the acceleration and the steering commands, from 0 to 1.
  // 1 does not filter.
  double accel_low_pass_gain{1.0};
  double steer_low_pass_gain{1.0};
  // Number of waypoints by which the start of the horizon is moved ahead for the control delay.
  int wp_id_offset{0};
  // true: the speed limit of each step uses the largest predicted curvature of this step and the
  // later ones.
  bool use_max_kappa_pred{true};
  // Target of the lateral position. false: the reference path. true: the center of the drivable
  // area.
  bool follow_center_of_drivable_area{false};

  // v2x_obstacle_avoidance.vehicle_radius: radius of the obstacle drawn for another vehicle [m].
  double vehicle_radius{0.5};
  // v2x_obstacle_avoidance.v_max_safety: an estimated velocity of another vehicle above this
  // [m/s] is taken as an outlier, and the vehicle is treated as standing still.
  double v_max_safety{30.0};
  // v2x_obstacle_avoidance.position_jump_threshold: when another vehicle moves more than this
  // [m] between two messages, its velocity is estimated again.
  double position_jump_threshold{5.0};

  // ROS parameter use_obstacle_avoidance (not a key of config.yaml): avoid the V2X vehicles.
  bool use_obstacle_avoidance{false};
};

}  // namespace multi_purpose_mpc_ros

#endif  // MPC_CONTROLLER_CONFIG_HPP_

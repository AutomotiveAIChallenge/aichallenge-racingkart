#ifndef MPC_QP_HPP_
#define MPC_QP_HPP_

#include "osqp_solver.hpp"
#include "path_constraints.hpp"
#include "reference_path.hpp"
#include "spatial_bicycle_model.hpp"

#include <array>
#include <vector>

namespace multi_purpose_mpc_ros
{

struct MpcSolverParams
{
  int horizon{20};                    // N [waypoints]
  std::array<double, n_states> q{};   // state weights [e_y, e_psi, t]
  std::array<double, n_inputs> r{};   // input weights [v, kappa]
  std::array<double, n_states> qn{};  // terminal state weights
  double v_max{0.0};                  // upper bound of v [m/s]
  double kappa_max{0.0};              // tan(delta_max) / wheel_base [1/m]
  double ay_max{0.0};                 // lateral acceleration limit [m/s^2]
  double max_steering_rate{0.0};      // [rad/s], already divided by the steering gain
  int wp_id_offset{0};                // waypoints skipped to compensate the delay
  bool use_obstacle_avoidance{false};
  bool use_max_kappa_pred{true};
  double wheel_base{0.0};     // [m]
  double vehicle_width{0.0};  // [m]
  double ts{0.0};             // control period [s]
};

// Inputs of the QP of one solve besides the parameters.
struct QpInputs
{
  // Number of steps; shorter than MpcSolverParams::horizon near the end of an open path.
  int horizon{0};
  // First waypoint of the horizon.
  int start_wp_id{0};
  // Vehicle state relative to the current waypoint.
  SpatialState initial_state;
  // Curvature predicted by the previous solution, shifted by one step (at least horizon values).
  std::vector<double> predicted_kappa;
  // Bounds of e_y for the horizon steps.
  PathBounds path_bounds;
};

// Builds the QP of the spatial LTV MPC from the arguments only. The horizon is inputs.horizon
// (params.horizon is not used). Throws std::logic_error when the path bounds do not have
// inputs.horizon steps.
QpProblem build_qp(
  const ReferencePath & path, const MpcSolverParams & params, const QpInputs & inputs);

}  // namespace multi_purpose_mpc_ros

#endif  // MPC_QP_HPP_

#ifndef MPC_QP_HPP_
#define MPC_QP_HPP_

// QP of the spatial LTV MPC built from its arguments only (core). MpcSolver calls build_qp()
// for each safety margin it tries and solves the QP with solve_qp() (osqp_solver.hpp).

#include "osqp_solver.hpp"
#include "path_constraints.hpp"
#include "reference_path.hpp"
#include "spatial_bicycle_model.hpp"

#include <array>
#include <vector>

namespace multi_purpose_mpc_ros
{

// Weights and limits of the QP.
struct QpParams
{
  std::array<double, n_states> q{};   // state weights [e_y, e_psi, t]
  std::array<double, n_inputs> r{};   // input weights [v, kappa]
  std::array<double, n_states> qn{};  // terminal state weights
  double v_max{0.0};                  // upper bound of v [m/s]
  double kappa_max{0.0};              // tan(delta_max) / wheel_base [1/m]
  double ay_max{0.0};                 // lateral acceleration limit [m/s^2]
  double max_steering_rate{0.0};      // [rad/s], already divided by the steering gain
  // Limit the speed of each step by the largest predicted curvature of the later steps.
  bool use_max_kappa_pred{true};
};

// Inputs of the QP of one solve besides the parameters.
struct QpInputs
{
  // Number of steps; shorter than the horizon of the MPC near the end of an open path.
  int horizon{0};
  // First waypoint of the horizon.
  int start_wp_id{0};
  // Vehicle state relative to the current waypoint.
  SpatialState initial_state;
  // Curvature predicted by the previous solution, shifted by one step (at least horizon values).
  std::vector<double> kappa_pred;
  // Bounds of e_y for the horizon steps.
  PathBounds path_bounds;
};

// Layout of the QP, with N = inputs.horizon:
//   min 1/2 z'Pz + q'z  s.t.  l <= Az <= u
//   z = [x_0, ..., x_N, u_0, ..., u_{N-1}],  x_n = [e_y, e_psi, t],  u_n = [v, kappa]
// The rows of A, l and u are, in this order:
//   dynamics         3 (N + 1)  -x_0 = -x0 and x_{n+1} = A_n x_n + B_n u_n - uq_n (l = u)
//   state bounds     3 (N + 1)  e_y_0 = initial e_y, path bounds for e_y_1 ... e_y_N
//   input bounds     2 N        0 <= v_n <= speed limit, -kappa_max <= kappa_n <= kappa_max
//   steering rate    N - 1      |kappa_{n+1} - kappa_n| <= max_steering_rate * (time of step n),
//                               the time to travel the step at the reference velocity
// Builds the QP of the spatial LTV MPC from the arguments only. Throws std::logic_error when the
// path bounds do not have inputs.horizon steps or kappa_pred has fewer values.
QpProblem build_qp(const ReferencePath & path, const QpParams & params, const QpInputs & inputs);

}  // namespace multi_purpose_mpc_ros

#endif  // MPC_QP_HPP_

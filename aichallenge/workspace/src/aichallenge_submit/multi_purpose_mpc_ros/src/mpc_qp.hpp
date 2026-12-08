#ifndef MPC_QP_HPP_
#define MPC_QP_HPP_

// QP of the spatial LTV MPC built from its arguments only (core). Mpc calls build_qp()
// for each safety margin it tries and solves the QP with solve_qp() (osqp_solver.hpp).
//
// Terms used here:
//   waypoint  a point of the reference path; neighbors are about reference_path.resolution apart
//   step      the move from one waypoint to the next one
//   horizon   the number of steps N that the MPC looks ahead (mpc.N in the config)
//   x_n       state at step n: [e_y, e_psi, t] (spatial_bicycle_model.hpp)
//   u_n       input of step n: [v, kappa]

#include "osqp_solver.hpp"
#include "path_constraints.hpp"
#include "reference_path.hpp"
#include "spatial_bicycle_model.hpp"

#include <array>
#include <cstddef>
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
  // Limit the speed of each step by the largest predicted curvature of this step and the later
  // ones.
  bool use_max_kappa_pred{true};
  // Target of the lateral position e_y. false: 0, the reference path itself. true: the middle of
  // the path bounds (the center of the drivable area, which moves away from obstacles).
  bool follow_center_of_drivable_area{false};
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
//   dynamics         3 (N + 1)  -x_0 = -x0 and x_{n+1} = A_n x_n + B_n u_n - c_n (l = u), with
//                               the constant term c_n = B_n u_ref,n - f_n of the linearized model
//   bounds           3 (N + 1)  states: e_y_0 = initial e_y, path bounds for e_y_1 ... e_y_N
//                    2 N        inputs: 0 <= v_n <= speed limit, |kappa_n| <= kappa_max
//   steering rate    N - 1      |kappa_{n+1} - kappa_n| <= max_steering_rate * (time of step n),
//                               the time to travel the step at the reference velocity
// QpLayout gives the positions in this layout.

// Positions of the states in x_n and of the inputs in u_n.
struct StateIndex
{
  static constexpr std::size_t e_y = 0;
  static constexpr std::size_t e_psi = 1;
  static constexpr std::size_t t = 2;
};
struct InputIndex
{
  static constexpr std::size_t v = 0;
  static constexpr std::size_t kappa = 1;
};

// Positions of the variables (the columns of P and A, and the entries of q and of the solution)
// and of the constraints (the rows of A, l and u) for a horizon of N steps.
struct QpLayout
{
  std::size_t horizon{0};  // N

  // Variables: state i of step n (n = 0 ... N) and input i of step n (n = 0 ... N - 1).
  std::size_t state(const std::size_t n, const std::size_t i) const { return n_states * n + i; }
  std::size_t input(const std::size_t n, const std::size_t i) const
  {
    return n_state_variables() + n_inputs * n + i;
  }
  std::size_t n_state_variables() const { return n_states * (horizon + 1); }
  std::size_t n_variables() const { return n_state_variables() + n_inputs * horizon; }

  // Dynamics of state i: the initial state for n = 0, the step from n - 1 to n for n = 1 ... N.
  std::size_t dynamics_row(const std::size_t n, const std::size_t i) const { return state(n, i); }
  // Bounds of a variable, given by state() or input().
  std::size_t bound_row(const std::size_t variable) const { return n_state_variables() + variable; }
  // Change of the curvature from step n to n + 1 (n = 0 ... N - 2).
  std::size_t rate_row(const std::size_t n) const
  {
    return n_state_variables() + n_variables() + n;
  }
  std::size_t n_constraints() const { return rate_row(horizon - 1); }
};

// Builds the QP of the spatial LTV MPC from the arguments only. Throws std::logic_error when the
// horizon is shorter than 1, the path bounds do not have inputs.horizon steps or kappa_pred has
// fewer values.
QpProblem build_qp(const ReferencePath & path, const QpParams & params, const QpInputs & inputs);

}  // namespace multi_purpose_mpc_ros

#endif  // MPC_QP_HPP_

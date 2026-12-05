#include "mpc_qp.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

// How to read this file: start at build_qp() at the end of the file. It calls the functions
// above it in this order.
//   check_input_sizes()         checks the sizes of the inputs
//   linearize_along_path()      the linearized model and the references of each step (Step)
//   make_cost()                 the cost: P and q (the target of e_y is chosen here)
//   constraint_matrix()         the constraint matrix A
//   set_dynamics_bounds()       l and u of the dynamics (equalities)
//   set_state_bounds()          l and u of the lateral position e_y (the path bounds)
//   set_input_bounds()          l and u of the velocity and the curvature (uses velocity_limits())
//   set_steering_rate_bounds()  l and u of the change of the curvature
// The positions of the variables and of the constraint rows are explained in mpc_qp.hpp.

namespace multi_purpose_mpc_ros
{
namespace
{
constexpr double inf = std::numeric_limits<double>::infinity();

MatrixEntry entry(const std::size_t row, const std::size_t col, const double value)
{
  return MatrixEntry{static_cast<int>(row), static_cast<int>(col), value};
}

// Throws std::logic_error when the horizon is shorter than one step, the path bounds do not have
// one value for each step, or kappa_pred has fewer values than the horizon.
void check_input_sizes(const QpInputs & inputs)
{
  if (inputs.horizon < 1) {
    throw std::logic_error("the horizon is shorter than one step");
  }
  const std::size_t horizon = static_cast<std::size_t>(inputs.horizon);
  if (inputs.path_bounds.ub.size() != horizon || inputs.path_bounds.lb.size() != horizon) {
    throw std::logic_error("the path constraints do not match the horizon");
  }
  if (inputs.kappa_pred.size() < horizon) {
    throw std::logic_error("the predicted curvature is shorter than the horizon");
  }
}

// One step of the horizon, from a waypoint to the next one: the model linearized at the reference
// of the waypoint, x_{n+1} = A x_n + B (u_n - u_ref) + f.
struct Step
{
  LinearizedModel model;
  double v_ref{0.0};      // [m/s], limited to v_max
  double kappa_ref{0.0};  // [1/m]
  // Time to travel the step at v_ref [s]; infinite where v_ref is 0.
  double time{0.0};
};

std::vector<Step> linearize_along_path(
  const ReferencePath & path, const QpParams & params, const QpInputs & inputs)
{
  std::vector<Step> steps;
  for (int n = 0; n < inputs.horizon; ++n) {
    const Waypoint & current = path.get_waypoint(inputs.start_wp_id + n);
    const Waypoint & next = path.get_waypoint(inputs.start_wp_id + n + 1);
    const double delta_s = std::hypot(next.x - current.x, next.y - current.y);
    Step step;
    step.kappa_ref = current.kappa;
    step.v_ref = std::clamp(current.v_ref, 0.0, params.v_max);
    step.model = linearize(step.v_ref, step.kappa_ref, delta_s);
    step.time = (step.v_ref == 0.0) ? inf : delta_s / step.v_ref;
    steps.push_back(step);
  }
  return steps;
}

// Upper bound of the velocity of each step: v_max lowered by the lateral acceleration limit for
// the predicted curvature.
std::vector<double> velocity_limits(const QpParams & params, const QpInputs & inputs)
{
  const std::vector<double> & kappa_pred = inputs.kappa_pred;
  std::vector<double> limits;
  for (std::size_t n = 0; n < static_cast<std::size_t>(inputs.horizon); ++n) {
    double kappa_abs = std::abs(kappa_pred[n]);
    if (params.use_max_kappa_pred) {
      for (std::size_t i = n; i < kappa_pred.size(); ++i) {
        kappa_abs = std::max(kappa_abs, std::abs(kappa_pred[i]));
      }
    }
    limits.push_back(std::min(std::sqrt(params.ay_max / (kappa_abs + 1e-12)), params.v_max));
  }
  return limits;
}

// Constraint matrix A.
CscMatrix constraint_matrix(const QpLayout & layout, const std::vector<Step> & steps)
{
  std::vector<MatrixEntry> entries;
  // Dynamics: -x_0 = -x0 and A_n x_n + B_n u_n - x_{n+1} = c_n (the constant term).
  for (std::size_t i = 0; i < layout.n_state_variables(); ++i) {
    entries.push_back(entry(i, i, -1.0));
  }
  for (std::size_t n = 0; n < layout.horizon; ++n) {
    const LinearizedModel & model = steps[n].model;
    for (std::size_t r = 0; r < n_states; ++r) {
      for (std::size_t c = 0; c < n_states; ++c) {
        entries.push_back(entry(layout.dynamics_row(n + 1, r), layout.state(n, c), model.a[r][c]));
      }
      for (std::size_t c = 0; c < n_inputs; ++c) {
        entries.push_back(entry(layout.dynamics_row(n + 1, r), layout.input(n, c), model.b[r][c]));
      }
    }
  }
  // Bounds: one row for each variable.
  for (std::size_t i = 0; i < layout.n_variables(); ++i) {
    entries.push_back(entry(layout.bound_row(i), i, 1.0));
  }
  // Steering rate: kappa_{n+1} - kappa_n.
  for (std::size_t n = 0; n + 1 < layout.horizon; ++n) {
    entries.push_back(entry(layout.rate_row(n), layout.input(n, InputIndex::kappa), -1.0));
    entries.push_back(entry(layout.rate_row(n), layout.input(n + 1, InputIndex::kappa), 1.0));
  }
  return make_csc_matrix(
    static_cast<int>(layout.n_constraints()), static_cast<int>(layout.n_variables()),
    std::move(entries));
}

// Lower and upper bounds of the constraints: l[row] <= (A z)[row] <= u[row]. Each function below
// sets the rows of one block of the constraints (the blocks are listed in mpc_qp.hpp).

// Dynamics (equalities, l = u): -x_0 = -x0 and A_n x_n + B_n u_n - x_{n+1} = B_n u_ref - f_n.
void set_dynamics_bounds(
  const QpInputs & inputs, const QpLayout & layout, const std::vector<Step> & steps,
  std::vector<double> & l, std::vector<double> & u)
{
  const std::array<double, n_states> x0{
    inputs.initial_state.e_y, inputs.initial_state.e_psi, inputs.initial_state.t};
  for (std::size_t i = 0; i < n_states; ++i) {
    const std::size_t row = layout.dynamics_row(0, i);
    l[row] = -x0[i];
    u[row] = -x0[i];
  }
  for (std::size_t n = 0; n < layout.horizon; ++n) {
    const Step & step = steps[n];
    for (std::size_t i = 0; i < n_states; ++i) {
      // The constant term of the linearized model: B u_ref - f.
      const double constant_term =
        (step.model.b[i][0] * step.v_ref + step.model.b[i][1] * step.kappa_ref) - step.model.f[i];
      const std::size_t row = layout.dynamics_row(n + 1, i);
      l[row] = constant_term;
      u[row] = constant_term;
    }
  }
}

// States: e_y_0 is the initial one and e_y_1 ... e_y_N stay within the path bounds. e_psi and t
// are not bounded.
void set_state_bounds(
  const QpInputs & inputs, const QpLayout & layout, std::vector<double> & l,
  std::vector<double> & u)
{
  const std::size_t initial_row = layout.bound_row(layout.state(0, StateIndex::e_y));
  l[initial_row] = inputs.initial_state.e_y;
  u[initial_row] = inputs.initial_state.e_y;
  for (std::size_t n = 0; n < layout.horizon; ++n) {
    const std::size_t row = layout.bound_row(layout.state(n + 1, StateIndex::e_y));
    l[row] = inputs.path_bounds.lb[n];
    u[row] = inputs.path_bounds.ub[n];
  }
}

// Inputs: the velocity is between 0 and its limit, the curvature within kappa_max.
void set_input_bounds(
  const QpParams & params, const QpInputs & inputs, const QpLayout & layout,
  std::vector<double> & l, std::vector<double> & u)
{
  const std::vector<double> v_limits = velocity_limits(params, inputs);
  for (std::size_t n = 0; n < layout.horizon; ++n) {
    const std::size_t v_row = layout.bound_row(layout.input(n, InputIndex::v));
    l[v_row] = 0.0;
    u[v_row] = v_limits[n];
    const std::size_t kappa_row = layout.bound_row(layout.input(n, InputIndex::kappa));
    l[kappa_row] = -params.kappa_max;
    u[kappa_row] = params.kappa_max;
  }
}

// Steering rate: between the steps n and n + 1 the curvature can change by the rate limit times
// the time of step n (the limit of the steering angle is applied to the curvature as it is).
// There is no limit where the step takes no finite time.
void set_steering_rate_bounds(
  const QpParams & params, const QpLayout & layout, const std::vector<Step> & steps,
  std::vector<double> & l, std::vector<double> & u)
{
  for (std::size_t n = 0; n + 1 < layout.horizon; ++n) {
    const double max_delta_change =
      std::isfinite(steps[n].time) ? params.max_steering_rate * steps[n].time : inf;
    const std::size_t row = layout.rate_row(n);
    l[row] = -max_delta_change;
    u[row] = max_delta_change;
  }
}

// Quadratic and linear terms of the cost.
struct Cost
{
  CscMatrix p;
  std::vector<double> q;
};

// P = diag(Q, ..., Q, QN, R, ..., R) and q = -P [xr; ur]. The reference xr of e_y_1 ... e_y_N is
// 0 (the reference path), or the middle of the path bounds when follow_center_of_drivable_area
// is true. It is 0 for the other states; ur is the reference of each step.
Cost make_cost(
  const QpParams & params, const QpInputs & inputs, const QpLayout & layout,
  const std::vector<Step> & steps)
{
  std::vector<MatrixEntry> p_entries;
  std::vector<double> q(layout.n_variables(), 0.0);
  for (std::size_t n = 0; n <= layout.horizon; ++n) {
    const std::array<double, n_states> & weights = (n == layout.horizon) ? params.qn : params.q;
    for (std::size_t i = 0; i < n_states; ++i) {
      p_entries.push_back(entry(layout.state(n, i), layout.state(n, i), weights[i]));
    }
    if (n >= 1 && params.follow_center_of_drivable_area) {
      const double e_y_ref = (inputs.path_bounds.lb[n - 1] + inputs.path_bounds.ub[n - 1]) / 2;
      q[layout.state(n, StateIndex::e_y)] = -weights[StateIndex::e_y] * e_y_ref;
    }
  }
  for (std::size_t n = 0; n < layout.horizon; ++n) {
    const std::array<double, n_inputs> u_ref{steps[n].v_ref, steps[n].kappa_ref};
    for (std::size_t i = 0; i < n_inputs; ++i) {
      p_entries.push_back(entry(layout.input(n, i), layout.input(n, i), params.r[i]));
      q[layout.input(n, i)] = -params.r[i] * u_ref[i];
    }
  }
  const int n_variables = static_cast<int>(layout.n_variables());
  return Cost{make_csc_matrix(n_variables, n_variables, std::move(p_entries)), std::move(q)};
}
}  // namespace

QpProblem build_qp(const ReferencePath & path, const QpParams & params, const QpInputs & inputs)
{
  check_input_sizes(inputs);
  const QpLayout layout{static_cast<std::size_t>(inputs.horizon)};
  const std::vector<Step> steps = linearize_along_path(path, params, inputs);
  Cost cost = make_cost(params, inputs, layout, steps);

  QpProblem problem;
  problem.p = std::move(cost.p);
  problem.q = std::move(cost.q);
  problem.a = constraint_matrix(layout, steps);
  // A row that is not set below does not bound anything.
  problem.l.assign(layout.n_constraints(), -inf);
  problem.u.assign(layout.n_constraints(), inf);
  set_dynamics_bounds(inputs, layout, steps, problem.l, problem.u);
  set_state_bounds(inputs, layout, problem.l, problem.u);
  set_input_bounds(params, inputs, layout, problem.l, problem.u);
  set_steering_rate_bounds(params, layout, steps, problem.l, problem.u);
  return problem;
}

}  // namespace multi_purpose_mpc_ros

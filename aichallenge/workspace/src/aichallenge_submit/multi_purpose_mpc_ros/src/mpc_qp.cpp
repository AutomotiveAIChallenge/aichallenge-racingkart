#include "mpc_qp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
constexpr double inf = std::numeric_limits<double>::infinity();

// Throws std::logic_error when the inputs are shorter or longer than the horizon.
void check_input_sizes(const QpInputs & inputs)
{
  const std::size_t horizon = static_cast<std::size_t>(inputs.horizon);
  if (inputs.path_bounds.ub.size() != horizon || inputs.path_bounds.lb.size() != horizon) {
    throw std::logic_error("the path constraints do not match the horizon");
  }
  if (inputs.kappa_pred.size() < horizon) {
    throw std::logic_error("the predicted curvature is shorter than the horizon");
  }
}

// Linearized dynamics along the path: the entries of A for x_{n+1} = A x_n + B u_n, the constant
// terms uq of the equality constraints, the reference inputs ur and the time to travel each step
// at the reference velocity (infinite where the reference velocity is 0).
struct Dynamics
{
  std::vector<MatrixEntry> a_entries;
  std::vector<double> uq;
  std::vector<double> ur;
  std::vector<double> step_time;  // [s]
};

Dynamics linearize_along_path(
  const ReferencePath & path, const QpParams & params, const QpInputs & inputs)
{
  const int horizon = inputs.horizon;
  const int nx_n = n_states * (horizon + 1);
  Dynamics dynamics;
  dynamics.uq.assign(static_cast<std::size_t>(n_states * horizon), 0.0);
  dynamics.ur.assign(static_cast<std::size_t>(n_inputs * horizon), 0.0);
  for (int n = 0; n < horizon; ++n) {
    const Waypoint & current = path.get_waypoint(inputs.start_wp_id + n);
    const Waypoint & next = path.get_waypoint(inputs.start_wp_id + n + 1);
    const double delta_s = std::hypot(next.x - current.x, next.y - current.y);
    const double kappa_ref = current.kappa;
    const double v_ref = std::clamp(current.v_ref, 0.0, params.v_max);

    const LinearizedModel lin = linearize(v_ref, kappa_ref, delta_s);
    for (int r = 0; r < n_states; ++r) {
      for (int c = 0; c < n_states; ++c) {
        dynamics.a_entries.push_back({(n + 1) * n_states + r, n * n_states + c, lin.a[r][c]});
      }
      for (int c = 0; c < n_inputs; ++c) {
        dynamics.a_entries.push_back(
          {(n + 1) * n_states + r, nx_n + n * n_inputs + c, lin.b[r][c]});
      }
      dynamics.uq[static_cast<std::size_t>(n * n_states + r)] =
        (lin.b[r][0] * v_ref + lin.b[r][1] * kappa_ref) - lin.f[r];
    }
    dynamics.ur[static_cast<std::size_t>(n * n_inputs)] = v_ref;
    dynamics.ur[static_cast<std::size_t>(n * n_inputs + 1)] = kappa_ref;
    dynamics.step_time.push_back(v_ref == 0.0 ? inf : delta_s / v_ref);
  }
  return dynamics;
}

// Upper bounds of the inputs [v_0, kappa_0, v_1, ...]: v_max lowered by the lateral acceleration
// limit for the predicted curvature, and kappa_max.
std::vector<double> input_upper_bounds(const QpParams & params, const QpInputs & inputs)
{
  const std::vector<double> & kappa_pred = inputs.kappa_pred;
  std::vector<double> umax_dyn(static_cast<std::size_t>(n_inputs * inputs.horizon));
  for (int n = 0; n < inputs.horizon; ++n) {
    double kappa_abs = std::abs(kappa_pred[static_cast<std::size_t>(n)]);
    if (params.use_max_kappa_pred) {
      for (std::size_t i = static_cast<std::size_t>(n); i < kappa_pred.size(); ++i) {
        kappa_abs = std::max(kappa_abs, std::abs(kappa_pred[i]));
      }
    }
    const double vmax_dyn = std::sqrt(params.ay_max / (std::abs(kappa_abs) + 1e-12));
    umax_dyn[static_cast<std::size_t>(n_inputs * n)] = std::min(vmax_dyn, params.v_max);
    umax_dyn[static_cast<std::size_t>(n_inputs * n + 1)] = params.kappa_max;
  }
  return umax_dyn;
}

// Bounds of the states [e_y, e_psi, t] x (N + 1) and the reference e_y (middle of the bounds).
struct StateBounds
{
  std::vector<double> xmin;
  std::vector<double> xmax;
  std::vector<double> xr;
};

StateBounds state_bounds(const QpInputs & inputs)
{
  const PathBounds & bounds = inputs.path_bounds;
  const std::size_t nx_n = static_cast<std::size_t>(n_states * (inputs.horizon + 1));
  StateBounds states{
    std::vector<double>(nx_n, -inf), std::vector<double>(nx_n, inf),
    std::vector<double>(nx_n, 0.0)};
  states.xmin[0] = inputs.initial_state.e_y;
  states.xmax[0] = inputs.initial_state.e_y;
  for (std::size_t n = 0; n < bounds.ub.size(); ++n) {
    const std::size_t i = n_states * (n + 1);
    states.xmin[i] = bounds.lb[n];
    states.xmax[i] = bounds.ub[n];
    states.xr[i] = (bounds.lb[n] + bounds.ub[n]) / 2;
  }
  return states;
}

// Constraint matrix A from the entries of the dynamics; the rows follow the layout in mpc_qp.hpp
// (dynamics, identity for the state and input bounds, steering rate).
CscMatrix constraint_matrix(std::vector<MatrixEntry> a_entries, const int horizon)
{
  const int nx_n = n_states * (horizon + 1);
  const int n_vars = nx_n + n_inputs * horizon;
  const int n_rate = horizon - 1;
  for (int i = 0; i < nx_n; ++i) {
    a_entries.push_back({i, i, -1.0});
  }
  for (int i = 0; i < n_vars; ++i) {
    a_entries.push_back({nx_n + i, i, 1.0});
  }
  for (int i = 0; i < n_rate; ++i) {
    a_entries.push_back({nx_n + n_vars + i, nx_n + n_inputs * i + 1, -1.0});
    a_entries.push_back({nx_n + n_vars + i, nx_n + n_inputs * (i + 1) + 1, 1.0});
  }
  return make_csc_matrix(nx_n + n_vars + n_rate, n_vars, std::move(a_entries));
}

// Lower and upper bounds l and u of the constraints.
struct ConstraintBounds
{
  std::vector<double> l;
  std::vector<double> u;
};

// l and u in the order of the rows of A (layout in mpc_qp.hpp): [-x0, uq] for the dynamics
// (equalities), the state and input bounds and the steering rate.
ConstraintBounds constraint_bounds(
  const QpParams & params, const QpInputs & inputs, const Dynamics & dynamics,
  const StateBounds & states)
{
  ConstraintBounds bounds;
  const std::vector<double> x0{
    inputs.initial_state.e_y, inputs.initial_state.e_psi, inputs.initial_state.t};
  for (const double v : x0) {
    bounds.l.push_back(-v);
  }
  bounds.l.insert(bounds.l.end(), dynamics.uq.begin(), dynamics.uq.end());
  bounds.u = bounds.l;
  bounds.l.insert(bounds.l.end(), states.xmin.begin(), states.xmin.end());
  bounds.u.insert(bounds.u.end(), states.xmax.begin(), states.xmax.end());
  for (int n = 0; n < inputs.horizon; ++n) {
    bounds.l.push_back(0.0);
    bounds.l.push_back(-params.kappa_max);
  }
  const std::vector<double> umax = input_upper_bounds(params, inputs);
  bounds.u.insert(bounds.u.end(), umax.begin(), umax.end());
  for (int i = 0; i < inputs.horizon - 1; ++i) {
    // The steering can change by the rate limit times the time of the step from i to i + 1.
    // There is no limit where the step takes no finite time.
    const double step_time = dynamics.step_time[static_cast<std::size_t>(i)];
    const double max_delta_change =
      std::isfinite(step_time) ? params.max_steering_rate * step_time : inf;
    bounds.l.push_back(-max_delta_change);
    bounds.u.push_back(max_delta_change);
  }
  return bounds;
}

// Quadratic and linear terms of the cost.
struct Cost
{
  CscMatrix p;
  std::vector<double> q;
};

// P = diag(Q, ..., Q, QN, R, ..., R) and q = -P [xr; ur].
Cost make_cost(
  const QpParams & params, const int horizon, const std::vector<double> & xr,
  const std::vector<double> & ur)
{
  const int nx_n = n_states * (horizon + 1);
  const int n_vars = nx_n + n_inputs * horizon;
  Cost cost;
  std::vector<MatrixEntry> p_entries;
  for (int n = 0; n < horizon; ++n) {
    for (int r = 0; r < n_states; ++r) {
      p_entries.push_back({n * n_states + r, n * n_states + r, params.q[r]});
      cost.q.push_back(-params.q[r] * xr[static_cast<std::size_t>(n * n_states + r)]);
    }
  }
  for (int r = 0; r < n_states; ++r) {
    const int i = horizon * n_states + r;
    p_entries.push_back({i, i, params.qn[r]});
    cost.q.push_back(-(params.qn[r] * xr[static_cast<std::size_t>(i)]));
  }
  for (int n = 0; n < horizon; ++n) {
    for (int r = 0; r < n_inputs; ++r) {
      const int i = nx_n + n * n_inputs + r;
      p_entries.push_back({i, i, params.r[r]});
      cost.q.push_back(-params.r[r] * ur[static_cast<std::size_t>(n * n_inputs + r)]);
    }
  }
  cost.p = make_csc_matrix(n_vars, n_vars, std::move(p_entries));
  return cost;
}
}  // namespace

QpProblem build_qp(
  const ReferencePath & path, const QpParams & params, const QpInputs & inputs)
{
  check_input_sizes(inputs);
  Dynamics dynamics = linearize_along_path(path, params, inputs);
  const StateBounds states = state_bounds(inputs);
  ConstraintBounds bounds = constraint_bounds(params, inputs, dynamics, states);
  Cost cost = make_cost(params, inputs.horizon, states.xr, dynamics.ur);

  QpProblem problem;
  problem.p = std::move(cost.p);
  problem.q = std::move(cost.q);
  problem.a = constraint_matrix(std::move(dynamics.a_entries), inputs.horizon);
  problem.l = std::move(bounds.l);
  problem.u = std::move(bounds.u);
  return problem;
}

}  // namespace multi_purpose_mpc_ros

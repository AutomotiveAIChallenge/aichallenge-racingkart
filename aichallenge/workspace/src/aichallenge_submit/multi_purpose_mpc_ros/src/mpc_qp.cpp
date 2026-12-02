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
}  // namespace

QpProblem build_qp(
  const ReferencePath & path, const MpcSolverParams & params, const QpInputs & inputs)
{
  const int horizon = inputs.horizon;
  const std::vector<double> & kappa_pred = inputs.predicted_kappa;
  const PathBounds & bounds = inputs.path_bounds;

  const int nx_n = n_states * (horizon + 1);
  const int nu_n = n_inputs * horizon;
  const int n_vars = nx_n + nu_n;
  const int n_rate = horizon - 1;

  std::vector<MatrixEntry> a_entries;
  std::vector<double> uq(static_cast<std::size_t>(n_states * horizon), 0.0);
  std::vector<double> ur(static_cast<std::size_t>(nu_n), 0.0);
  std::vector<double> umax_dyn(static_cast<std::size_t>(nu_n));
  for (int n = 0; n < horizon; ++n) {
    umax_dyn[static_cast<std::size_t>(n_inputs * n)] = params.v_max;
    umax_dyn[static_cast<std::size_t>(n_inputs * n + 1)] = params.kappa_max;
  }

  for (int n = 0; n < horizon; ++n) {
    const Waypoint & current = path.get_waypoint(inputs.start_wp_id + n);
    const Waypoint & next = path.get_waypoint(inputs.start_wp_id + n + 1);
    const double dx = next.x - current.x;
    const double dy = next.y - current.y;
    const double delta_s = std::pow(dx * dx + dy * dy, 0.5);
    const double kappa_ref = current.kappa;
    const double v_ref = std::clamp(current.v_ref, 0.0, params.v_max);

    const LinearizedModel lin = linearize(v_ref, kappa_ref, delta_s);
    for (int r = 0; r < n_states; ++r) {
      for (int c = 0; c < n_states; ++c) {
        a_entries.push_back({(n + 1) * n_states + r, n * n_states + c, lin.a[r][c]});
      }
      for (int c = 0; c < n_inputs; ++c) {
        a_entries.push_back({(n + 1) * n_states + r, nx_n + n * n_inputs + c, lin.b[r][c]});
      }
      uq[static_cast<std::size_t>(n * n_states + r)] =
        (lin.b[r][0] * v_ref + lin.b[r][1] * kappa_ref) - lin.f[r];
    }
    ur[static_cast<std::size_t>(n * n_inputs)] = v_ref;
    ur[static_cast<std::size_t>(n * n_inputs + 1)] = kappa_ref;

    // Speed limit from the predicted curvature.
    double kappa_abs = std::abs(kappa_pred[static_cast<std::size_t>(n)]);
    if (params.use_max_kappa_pred) {
      for (std::size_t i = static_cast<std::size_t>(n); i < kappa_pred.size(); ++i) {
        kappa_abs = std::max(kappa_abs, std::abs(kappa_pred[i]));
      }
    }
    const double vmax_dyn = std::sqrt(params.ay_max / (std::abs(kappa_abs) + 1e-12));
    double & umax_v = umax_dyn[static_cast<std::size_t>(n_inputs * n)];
    umax_v = std::min(vmax_dyn, umax_v);
  }

  if (static_cast<int>(bounds.ub.size()) != horizon) {
    throw std::logic_error("the path constraints do not match the horizon");
  }

  // State bounds and references.
  std::vector<double> xmin_dyn(static_cast<std::size_t>(nx_n), -inf);
  std::vector<double> xmax_dyn(static_cast<std::size_t>(nx_n), inf);
  std::vector<double> xr(static_cast<std::size_t>(nx_n), 0.0);
  xmin_dyn[0] = inputs.initial_state.e_y;
  xmax_dyn[0] = inputs.initial_state.e_y;
  for (int n = 0; n < horizon; ++n) {
    const std::size_t i = static_cast<std::size_t>(n_states * (n + 1));
    xmin_dyn[i] = bounds.lb[static_cast<std::size_t>(n)];
    xmax_dyn[i] = bounds.ub[static_cast<std::size_t>(n)];
    xr[i] = (bounds.lb[static_cast<std::size_t>(n)] + bounds.ub[static_cast<std::size_t>(n)]) / 2;
  }

  // Constraint matrix: [dynamics; identity; steering rate].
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

  QpProblem problem;
  problem.a = make_csc_matrix(nx_n + n_vars + n_rate, n_vars, std::move(a_entries));

  // Bounds: [-x0, uq] for the dynamics, state / input bounds and the steering rate.
  const double max_delta_change = params.max_steering_rate * params.ts;
  const std::vector<double> x0{
    inputs.initial_state.e_y, inputs.initial_state.e_psi, inputs.initial_state.t};
  for (const double v : x0) {
    problem.l.push_back(-v);
  }
  problem.l.insert(problem.l.end(), uq.begin(), uq.end());
  problem.u = problem.l;
  problem.l.insert(problem.l.end(), xmin_dyn.begin(), xmin_dyn.end());
  problem.u.insert(problem.u.end(), xmax_dyn.begin(), xmax_dyn.end());
  for (int n = 0; n < horizon; ++n) {
    problem.l.push_back(0.0);
    problem.l.push_back(-params.kappa_max);
  }
  problem.u.insert(problem.u.end(), umax_dyn.begin(), umax_dyn.end());
  for (int i = 0; i < n_rate; ++i) {
    problem.l.push_back(-max_delta_change);
    problem.u.push_back(max_delta_change);
  }

  // Cost: diag(Q, ..., Q, QN, R, ..., R).
  std::vector<MatrixEntry> p_entries;
  for (int n = 0; n < horizon; ++n) {
    for (int r = 0; r < n_states; ++r) {
      p_entries.push_back({n * n_states + r, n * n_states + r, params.q[r]});
      problem.q.push_back(-params.q[r] * xr[static_cast<std::size_t>(n * n_states + r)]);
    }
  }
  for (int r = 0; r < n_states; ++r) {
    const int i = horizon * n_states + r;
    p_entries.push_back({i, i, params.qn[r]});
    problem.q.push_back(-(params.qn[r] * xr[static_cast<std::size_t>(i)]));
  }
  for (int n = 0; n < horizon; ++n) {
    for (int r = 0; r < n_inputs; ++r) {
      const int i = nx_n + n * n_inputs + r;
      p_entries.push_back({i, i, params.r[r]});
      problem.q.push_back(-params.r[r] * ur[static_cast<std::size_t>(n * n_inputs + r)]);
    }
  }
  problem.p = make_csc_matrix(n_vars, n_vars, std::move(p_entries));
  return problem;
}

}  // namespace multi_purpose_mpc_ros

#include "mpc_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
constexpr double inf = std::numeric_limits<double>::infinity();
constexpr int n_relaxation_steps = 5;

std::string format_double(const double v)
{
  std::ostringstream ss;
  ss << v;
  return ss.str();
}
}  // namespace

MpcSolver::MpcSolver(const MpcSolverParams & params)
: params_(params), current_control_(static_cast<std::size_t>(n_inputs * params.horizon), 0.0)
{
}

void MpcSolver::update_simple_path_constraints(const ReferencePath & path)
{
  simple_path_constraints_ =
    create_simple_path_constraints(path, params_.horizon, safety_margin(params_.vehicle_width));
}

const PathBounds & MpcSolver::simple_path_constraints(const int row) const
{
  if (simple_path_constraints_.empty()) {
    throw std::logic_error("simple path constraints are not computed");
  }
  return simple_path_constraints_.at(static_cast<std::size_t>(row));
}

PathConstraintsResult MpcSolver::compute_path_bounds(
  const ReferencePath & path, const OccupancyGridMap & map, const HorizonStart & start,
  const int horizon, const double margin)
{
  if (params_.use_obstacle_avoidance) {
    return update_path_constraints(
      path, map, start.wp_id + 1, start.pose, horizon, params_.vehicle_width, margin);
  }

  // The row of the waypoint after the first one of the horizon. An open path stays at its last
  // row instead of going back to the start.
  const int rows = simple_path_constraints_rows();
  if (rows == 0) {
    throw std::logic_error("simple path constraints are not computed");
  }
  const int ref_wp_id =
    path.circular() ? positive_mod(start.wp_id + 1, rows) : std::min(start.wp_id + 1, rows - 1);
  // Known issue (same as Python): the row of the table is relaxed in place, so the relaxed bounds
  // stay in the table and add up while the same row is used. Kept for now because the driving
  // on kashiwanoha depends on it (see the known issues in docs/spec/mpc-controller.md).
  PathBounds & table_row = simple_path_constraints_[static_cast<std::size_t>(ref_wp_id)];
  const double model_margin = safety_margin(params_.vehicle_width);
  if (model_margin != margin) {
    const double diff = margin - model_margin;
    for (std::size_t i = 0; i < table_row.ub.size(); ++i) {
      table_row.ub[i] -= diff;
      table_row.lb[i] += diff;
    }
    for (std::size_t i = 0; i < table_row.ub.size(); ++i) {
      if (table_row.ub[i] < table_row.lb[i]) {
        table_row.ub[i] = 0.0;
        table_row.lb[i] = 0.0;
      }
    }
  }
  // The row has N steps; the horizon is shorter near the end of an open path.
  PathBounds row = table_row;
  row.ub.resize(static_cast<std::size_t>(horizon));
  row.lb.resize(static_cast<std::size_t>(horizon));
  return {std::move(row), {}};
}

std::vector<double> MpcSolver::predicted_curvature(const int horizon) const
{
  // The last one is repeated when the previous horizon was shorter (near the end of an open path).
  const int previous_steps = static_cast<int>(current_control_.size()) / n_inputs;
  std::vector<double> kappa_pred;
  for (int i = 0; i < std::max(previous_steps, horizon); ++i) {
    const int step = std::min(i + 1, previous_steps - 1);
    const double steering = current_control_[static_cast<std::size_t>(n_inputs * step + 1)];
    kappa_pred.push_back(std::tan(steering) / params_.wheel_base);
  }
  return kappa_pred;
}

QpProblem MpcSolver::build_problem(
  const ReferencePath & path, const HorizonStart & start, const int horizon,
  const std::vector<double> & kappa_pred, const PathBounds & bounds) const
{
  const int nx_n = n_states * (horizon + 1);
  const int nu_n = n_inputs * horizon;
  const int n_vars = nx_n + nu_n;
  const int n_rate = horizon - 1;

  std::vector<MatrixEntry> a_entries;
  std::vector<double> uq(static_cast<std::size_t>(n_states * horizon), 0.0);
  std::vector<double> ur(static_cast<std::size_t>(nu_n), 0.0);
  std::vector<double> umax_dyn(static_cast<std::size_t>(nu_n));
  for (int n = 0; n < horizon; ++n) {
    umax_dyn[static_cast<std::size_t>(n_inputs * n)] = params_.v_max;
    umax_dyn[static_cast<std::size_t>(n_inputs * n + 1)] = params_.kappa_max;
  }

  for (int n = 0; n < horizon; ++n) {
    const Waypoint & current = path.get_waypoint(start.wp_id + n);
    const Waypoint & next = path.get_waypoint(start.wp_id + n + 1);
    const double dx = next.x - current.x;
    const double dy = next.y - current.y;
    const double delta_s = std::pow(dx * dx + dy * dy, 0.5);
    const double kappa_ref = current.kappa;
    const double v_ref = std::clamp(current.v_ref, 0.0, params_.v_max);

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
    if (params_.use_max_kappa_pred) {
      for (std::size_t i = static_cast<std::size_t>(n); i < kappa_pred.size(); ++i) {
        kappa_abs = std::max(kappa_abs, std::abs(kappa_pred[i]));
      }
    }
    const double vmax_dyn = std::sqrt(params_.ay_max / (std::abs(kappa_abs) + 1e-12));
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
  xmin_dyn[0] = start.spatial_state.e_y;
  xmax_dyn[0] = start.spatial_state.e_y;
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
  const double max_delta_change = params_.max_steering_rate * params_.ts;
  const std::vector<double> x0{
    start.spatial_state.e_y, start.spatial_state.e_psi, start.spatial_state.t};
  for (const double v : x0) {
    problem.l.push_back(-v);
  }
  problem.l.insert(problem.l.end(), uq.begin(), uq.end());
  problem.u = problem.l;
  problem.l.insert(problem.l.end(), xmin_dyn.begin(), xmin_dyn.end());
  problem.u.insert(problem.u.end(), xmax_dyn.begin(), xmax_dyn.end());
  for (int n = 0; n < horizon; ++n) {
    problem.l.push_back(0.0);
    problem.l.push_back(-params_.kappa_max);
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
      p_entries.push_back({n * n_states + r, n * n_states + r, params_.q[r]});
      problem.q.push_back(-params_.q[r] * xr[static_cast<std::size_t>(n * n_states + r)]);
    }
  }
  for (int r = 0; r < n_states; ++r) {
    const int i = horizon * n_states + r;
    p_entries.push_back({i, i, params_.qn[r]});
    problem.q.push_back(-(params_.qn[r] * xr[static_cast<std::size_t>(i)]));
  }
  for (int n = 0; n < horizon; ++n) {
    for (int r = 0; r < n_inputs; ++r) {
      const int i = nx_n + n * n_inputs + r;
      p_entries.push_back({i, i, params_.r[r]});
      problem.q.push_back(-params_.r[r] * ur[static_cast<std::size_t>(n * n_inputs + r)]);
    }
  }
  problem.p = make_csc_matrix(n_vars, n_vars, std::move(p_entries));
  return problem;
}

MpcSolverResult MpcSolver::solve(
  const ReferencePath & path, const OccupancyGridMap & map, const VehicleState & state)
{
  MpcSolverResult result;

  const int current_wp_id = find_current_waypoint(path, state.s);
  const int horizon =
    path.circular() ? params_.horizon : std::min(params_.horizon, path.size() - current_wp_id);
  HorizonStart start;
  // Start the horizon wp_id_offset waypoints ahead to compensate the control delay.
  start.wp_id = current_wp_id + params_.wp_id_offset;
  start.pose = state.pose;
  start.spatial_state = to_spatial_state(path.get_waypoint(current_wp_id), state.pose);
  result.horizon_start_wp_id = start.wp_id;

  const std::vector<double> kappa_pred = predicted_curvature(horizon);
  // Builds the QP with the safety margin; the path bounds may relax the table (known issue).
  const auto build = [&](const double qp_margin) {
    PathConstraintsResult path_bounds = compute_path_bounds(path, map, start, horizon, qp_margin);
    result.log_messages.insert(
      result.log_messages.end(), path_bounds.log_messages.begin(), path_bounds.log_messages.end());
    return build_problem(path, start, horizon, kappa_pred, path_bounds.bounds);
  };

  const double margin = safety_margin(params_.vehicle_width);
  result.problem = build(margin);
  result.solution = solve_qp(result.problem);
  result.setup_count = 1;
  // Text of the first OSQP failure in this cycle, reported once.
  std::optional<std::string> solver_error;
  if (result.solution.failed) {
    solver_error = result.solution.status_text;
  }

  if (!result.solution.has_solution) {
    // Infeasible or failed: relax the safety margin step by step.
    for (int i = 1; i <= n_relaxation_steps; ++i) {
      const double relaxed = margin * ((n_relaxation_steps - i) / 5.0);
      result.problem = build(relaxed);
      result.solution = solve_qp(result.problem);
      ++result.setup_count;
      if (result.solution.failed && !solver_error) {
        solver_error = result.solution.status_text;
      }
      if (infeasibility_counter_ == 0 && result.solution.has_solution) {
        if (last_solved_wp_id_ != start.wp_id) {
          result.log_messages.push_back(
            {LogMessageKind::SafetyMarginRelaxed,
             "Relaxed safety margin by " + format_double(relaxed) + " (" +
               std::to_string(n_relaxation_steps - i) + "/5) to solve the problem"});
        }
        break;
      }
    }
  }

  if (solver_error) {
    result.log_messages.push_back(
      {LogMessageKind::QpSolverFailed, "QP solver failed: " + *solver_error});
  }

  SolverCommand command;
  if (result.solution.has_solution) {
    AppliedSolution applied = apply_solution(path, start, horizon, result.solution);
    command = applied.command;
    if (applied.recovery_message) {
      result.log_messages.push_back(std::move(*applied.recovery_message));
    }
    result.solved = true;
  } else {
    command = apply_previous_control();
    result.solved = false;
  }
  result.v = command.v;
  result.steering = command.steering;

  if (infeasibility_counter_ > horizon - 1 && infeasibility_counter_ % 100 == 0) {
    result.log_messages.push_back({LogMessageKind::NoControlSignal, "No control signal computed!"});
  }
  result.prediction = current_prediction_;
  return result;
}

AppliedSolution MpcSolver::apply_solution(
  const ReferencePath & path, const HorizonStart & start, const int horizon,
  const QpSolution & solution)
{
  const std::size_t offset = solution.x.size() - static_cast<std::size_t>(horizon * n_inputs);
  std::vector<double> control(
    solution.x.begin() + static_cast<std::ptrdiff_t>(offset), solution.x.end());
  for (std::size_t i = 1; i < control.size(); i += 2) {
    control[i] = std::atan(control[i] * params_.wheel_base);
  }

  const double max_delta_change = params_.max_steering_rate * params_.ts;
  AppliedSolution applied;
  applied.command.v = control[0];
  applied.command.steering = std::clamp(
    control[1], previous_steering_ - max_delta_change, previous_steering_ + max_delta_change);
  previous_steering_ = applied.command.steering;
  current_control_ = std::move(control);

  std::vector<Point2d> prediction;
  for (int n = 2; n < horizon; ++n) {
    const Pose2d p = to_pose(
      path.get_waypoint(start.wp_id + n), solution.x[static_cast<std::size_t>(n * n_states)],
      solution.x[static_cast<std::size_t>(n * n_states + 1)]);
    prediction.push_back(Point2d{p.x, p.y});
  }
  current_prediction_ = std::move(prediction);

  if (infeasibility_counter_ > horizon - 1) {
    applied.recovery_message = LogMessage{
      LogMessageKind::SolvedAfterInfeasible,
      "Problem solved after " + std::to_string(infeasibility_counter_) + " infeasible iterations"};
  }
  infeasibility_counter_ = 0;
  last_solved_wp_id_ = start.wp_id;
  return applied;
}

SolverCommand MpcSolver::apply_previous_control()
{
  // Use the input of the next step of the latest solution.
  const std::size_t id = static_cast<std::size_t>(n_inputs * (infeasibility_counter_ + 1));
  SolverCommand command;
  if (id + 2 < current_control_.size()) {
    command.v = current_control_[id];
    command.steering = current_control_[id + 1];
  }
  ++infeasibility_counter_;
  return command;
}

}  // namespace multi_purpose_mpc_ros

#include "mpc_solver.hpp"

#include <algorithm>
#include <cmath>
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

std::vector<double> MpcSolver::predict_kappa(const int horizon) const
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

  SolveAttempts attempts = solve_with_relaxation(path, map, start, horizon);
  result.problem = std::move(attempts.problem);
  result.solution = std::move(attempts.solution);
  result.setup_count = attempts.setup_count;
  result.log_messages = std::move(attempts.log_messages);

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

SolveAttempts MpcSolver::solve_with_relaxation(
  const ReferencePath & path, const OccupancyGridMap & map, const HorizonStart & start,
  const int horizon)
{
  const std::vector<double> kappa_pred = predict_kappa(horizon);
  SolveAttempts attempts;
  // Text of the first OSQP failure in this cycle, reported once.
  std::optional<std::string> solver_error;
  // Builds the QP with the safety margin and solves it; true when it has a solution. The path
  // bounds may relax the row of the table in place (known issue).
  const auto solve_with_margin = [&](const double qp_margin) {
    PathConstraintsResult path_bounds = compute_path_bounds(path, map, start, horizon, qp_margin);
    attempts.log_messages.insert(
      attempts.log_messages.end(), path_bounds.log_messages.begin(),
      path_bounds.log_messages.end());
    const QpInputs inputs{
      horizon, start.wp_id, start.spatial_state, kappa_pred, std::move(path_bounds.bounds)};
    attempts.problem = build_qp(path, params_.qp, inputs);
    attempts.solution = solve_qp(attempts.problem);
    ++attempts.setup_count;
    if (attempts.solution.failed && !solver_error) {
      solver_error = attempts.solution.status_text;
    }
    return attempts.solution.has_solution;
  };

  const double margin = safety_margin(params_.vehicle_width);
  if (!solve_with_margin(margin)) {
    // Infeasible or failed: relax the safety margin step by step (4/5, 3/5, ..., 0).
    for (int i = 1; i <= n_relaxation_steps; ++i) {
      const double relaxed = margin * ((n_relaxation_steps - i) / 5.0);
      // As in Python, a relaxed solution ends the relaxation only when the previous cycle was
      // solved; otherwise the margin is relaxed down to 0.
      if (solve_with_margin(relaxed) && infeasibility_counter_ == 0) {
        if (last_solved_wp_id_ != start.wp_id) {
          attempts.log_messages.push_back(
            {LogMessageKind::SafetyMarginRelaxed,
             "Relaxed safety margin by " + format_double(relaxed) + " (" +
               std::to_string(n_relaxation_steps - i) + "/5) to solve the problem"});
        }
        break;
      }
    }
  }
  if (solver_error) {
    attempts.log_messages.push_back(
      {LogMessageKind::QpSolverFailed, "QP solver failed: " + *solver_error});
  }
  return attempts;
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

  const double max_delta_change = params_.qp.max_steering_rate * params_.qp.ts;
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

#include "mpc.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <sstream>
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

// (x, y) of the predicted states of the steps 2 ... N - 1, shown as the prediction marker.
std::vector<Point2d> predicted_positions(
  const ReferencePath & path, const int start_wp_id, const int horizon, const QpSolution & solution)
{
  const QpLayout layout{static_cast<std::size_t>(horizon)};
  std::vector<Point2d> positions;
  for (int n = 2; n < horizon; ++n) {
    const auto step = static_cast<std::size_t>(n);
    const Pose2d pose = spatial_state_to_pose(
      path.get_waypoint(start_wp_id + n), solution.x[layout.state(step, StateIndex::e_y)],
      solution.x[layout.state(step, StateIndex::e_psi)]);
    positions.push_back(Point2d{pose.x, pose.y});
  }
  return positions;
}
}  // namespace

Mpc::Mpc(const MpcParams & params)
: params_(params), previous_inputs_(static_cast<std::size_t>(n_inputs * params.horizon), 0.0)
{
}

MpcResult Mpc::compute_control(
  const ReferencePath & path, const OccupancyGridMap & map, const VehicleState & state)
{
  // On an open path the horizon is shortened to the waypoints that are left.
  const int horizon =
    path.circular() ? params_.horizon : std::min(params_.horizon, path.size() - state.wp_id);
  const HorizonStart start = horizon_start(path, state);

  SolveAttempts attempts = solve_with_relaxation(path, map, start, horizon);
  MpcResult result;
  result.horizon_start_wp_id = start.wp_id;
  result.setup_count = attempts.setup_count;
  result.log_messages = collect_log_messages(attempts);
  result.problem = std::move(attempts.problem);
  result.solution = std::move(attempts.solution);
  result.solved = result.solution.has_solution;

  MpcCommand command;
  if (result.solved) {
    command = use_solution(result.solution, horizon);
    prediction_ = predicted_positions(path, start.wp_id, horizon, result.solution);
    if (unsolved_cycles_ > horizon - 1) {
      result.log_messages.push_back(
        {LogMessageKind::SolvedAfterInfeasible,
         "Problem solved after " + std::to_string(unsolved_cycles_) + " infeasible iterations"});
    }
    unsolved_cycles_ = 0;
    last_solved_wp_id_ = start.wp_id;
  } else {
    command = use_previous_solution();
    ++unsolved_cycles_;
    if (unsolved_cycles_ > horizon - 1 && unsolved_cycles_ % 100 == 0) {
      result.log_messages.push_back(
        {LogMessageKind::NoControlSignal, "No control signal computed!"});
    }
  }
  result.v = command.v;
  result.steering = command.steering;
  result.prediction = prediction_;
  return result;
}

Mpc::HorizonStart Mpc::horizon_start(const ReferencePath & path, const VehicleState & state) const
{
  HorizonStart start;
  // Start the horizon wp_id_offset waypoints ahead to compensate the control delay.
  start.wp_id = state.wp_id + params_.wp_id_offset;
  start.pose = state.pose;
  start.spatial_state = to_spatial_state(path.get_waypoint(state.wp_id), state.pose);
  return start;
}

double Mpc::to_steering(const double kappa) const
{
  return std::atan(kappa * params_.wheel_base);
}

std::vector<double> Mpc::predict_kappa(const int horizon) const
{
  // The last one is repeated when the previous horizon was shorter (near the end of an open path).
  const int previous_steps = static_cast<int>(previous_inputs_.size()) / n_inputs;
  std::vector<double> kappa_pred;
  for (int i = 0; i < std::max(previous_steps, horizon); ++i) {
    const std::size_t step = static_cast<std::size_t>(std::min(i + 1, previous_steps - 1));
    kappa_pred.push_back(previous_inputs_[n_inputs * step + InputIndex::kappa]);
  }
  return kappa_pred;
}

PathBoundsResult Mpc::compute_path_bounds(
  const ReferencePath & path, const OccupancyGridMap & map, const HorizonStart & start,
  const int horizon, const double margin) const
{
  if (params_.use_obstacle_avoidance) {
    return obstacle_path_bounds(
      path, map, start.wp_id + 1, start.pose, horizon, params_.vehicle_width, margin);
  }
  return {simple_path_bounds(path, start.wp_id + 1, horizon, margin), {}};
}

Mpc::Attempt Mpc::solve_with_margin(
  const ReferencePath & path, const OccupancyGridMap & map, const HorizonStart & start,
  const int horizon, const std::vector<double> & kappa_pred, const double margin) const
{
  PathBoundsResult path_bounds = compute_path_bounds(path, map, start, horizon, margin);
  const QpInputs inputs{
    horizon, start.wp_id, start.spatial_state, kappa_pred, std::move(path_bounds.bounds)};
  Attempt attempt;
  attempt.problem = build_qp(path, params_.qp, inputs);
  attempt.solution = solve_qp(attempt.problem, params_.max_iterations);
  attempt.log_messages = std::move(path_bounds.log_messages);
  return attempt;
}

Mpc::SolveAttempts Mpc::solve_with_relaxation(
  const ReferencePath & path, const OccupancyGridMap & map, const HorizonStart & start,
  const int horizon) const
{
  const std::vector<double> kappa_pred = predict_kappa(horizon);
  const double full_margin = safety_margin(params_.vehicle_width);
  const bool previous_cycle_solved = (unsolved_cycles_ == 0);
  SolveAttempts attempts;
  // The full safety margin first; when the QP is infeasible or OSQP fails, 4/5, 3/5, ..., 0 of it.
  for (int i = 0; i <= n_relaxation_steps; ++i) {
    const double margin =
      full_margin * (static_cast<double>(n_relaxation_steps - i) / n_relaxation_steps);
    Attempt attempt = solve_with_margin(path, map, start, horizon, kappa_pred, margin);
    attempts.problem = std::move(attempt.problem);
    attempts.solution = std::move(attempt.solution);
    ++attempts.setup_count;
    attempts.log_messages.insert(
      attempts.log_messages.end(), attempt.log_messages.begin(), attempt.log_messages.end());
    if (attempts.solution.failed && !attempts.first_qp_solver_error) {
      attempts.first_qp_solver_error = attempts.solution.status_text;
    }

    const bool relaxed = (i > 0);
    // A solution with a relaxed margin ends the relaxation only when the previous cycle was
    // solved; otherwise the margin is relaxed down to 0 and the result of that last attempt is
    // used.
    if (!attempts.solution.has_solution || (relaxed && !previous_cycle_solved)) {
      continue;
    }
    if (relaxed && last_solved_wp_id_ != start.wp_id) {
      attempts.log_messages.push_back(
        {LogMessageKind::SafetyMarginRelaxed, "Relaxed safety margin by " + format_double(margin) +
                                                " (" + std::to_string(n_relaxation_steps - i) +
                                                "/" + std::to_string(n_relaxation_steps) +
                                                ") to solve the problem"});
    }
    break;
  }
  return attempts;
}

std::vector<LogMessage> Mpc::collect_log_messages(const SolveAttempts & attempts)
{
  std::vector<LogMessage> messages = attempts.log_messages;
  if (attempts.first_qp_solver_error) {
    messages.push_back(
      {LogMessageKind::QpSolverFailed, "QP solver failed: " + *attempts.first_qp_solver_error});
  }
  if (attempts.solution.inaccurate) {
    messages.push_back(
      {LogMessageKind::QpSolutionInaccurate,
       "QP solution is used without convergence: " + attempts.solution.status_text});
  }
  return messages;
}

Mpc::MpcCommand Mpc::use_solution(const QpSolution & solution, const int horizon)
{
  // Keep the inputs [v_0, kappa_0, v_1, kappa_1, ...] of the solution.
  const QpLayout layout{static_cast<std::size_t>(horizon)};
  const auto first_input = static_cast<std::ptrdiff_t>(layout.input(0, 0));
  previous_inputs_.assign(solution.x.begin() + first_input, solution.x.end());

  // The steering angle of the first input, limited to the change that is possible in one control
  // period from the steering of the latest solved cycle.
  const double steering = to_steering(previous_inputs_[InputIndex::kappa]);
  const double max_delta_change = params_.qp.max_steering_rate * params_.control_period;
  previous_steering_ = std::clamp(
    steering, previous_steering_ - max_delta_change, previous_steering_ + max_delta_change);
  return MpcCommand{previous_inputs_[InputIndex::v], previous_steering_};
}

Mpc::MpcCommand Mpc::use_previous_solution() const
{
  // The inputs of the next step of the latest solution: step 1 in the first unsolved cycle, step
  // 2 in the second one, ... The command is zero when the solution is used up. (The last step of
  // the solution is not used.)
  const std::size_t id = n_inputs * static_cast<std::size_t>(unsolved_cycles_ + 1);
  if (id + 2 >= previous_inputs_.size()) {
    return MpcCommand{};
  }
  return MpcCommand{
    previous_inputs_[id + InputIndex::v], to_steering(previous_inputs_[id + InputIndex::kappa])};
}

}  // namespace multi_purpose_mpc_ros

#ifndef MPC_SOLVER_HPP_
#define MPC_SOLVER_HPP_

#include "geometry.hpp"
#include "log_message.hpp"
#include "occupancy_grid_map.hpp"
#include "osqp_solver.hpp"
#include "path_constraints.hpp"
#include "reference_path.hpp"
#include "spatial_bicycle_model.hpp"

#include <array>
#include <optional>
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

struct MpcSolverResult
{
  double v{0.0};         // velocity command [m/s]
  double steering{0.0};  // steering tire angle [rad]
  bool solved{false};    // false when the previous solution is reused
  // Predicted (x, y) of the latest successful solve. Kept after a failure, as in Python.
  std::optional<std::vector<Point2d>> prediction;
  // Messages printed by the Python implementation.
  std::vector<LogMessage> log_messages;
  // First waypoint of the horizon (the current waypoint + wp_id_offset), the last QP set up in
  // this cycle and its solution (for diagnosis and the tests).
  int horizon_start_wp_id{0};
  int setup_count{0};
  QpProblem problem;
  QpSolution solution;
};

// Start of the horizon of one solve, computed from the vehicle state.
struct HorizonStart
{
  int wp_id{0};                // first waypoint of the horizon (current waypoint + wp_id_offset)
  Pose2d pose;                 // vehicle pose
  SpatialState spatial_state;  // vehicle state relative to the current waypoint
};

// Velocity and steering commands of the solver.
struct SolverCommand
{
  double v{0.0};         // [m/s]
  double steering{0.0};  // [rad]
};

// First command of a new solution, and the message when it is found after infeasible iterations.
struct AppliedSolution
{
  SolverCommand command;
  std::optional<LogMessage> recovery_message;
};

// Spatial LTV MPC (MPC class in Python).
class MpcSolver
{
public:
  explicit MpcSolver(const MpcSolverParams & params);

  // Precomputes the table of the bounds without obstacles for the path. Call it whenever the
  // reference path is built, before solve() (not used with obstacle avoidance).
  void update_simple_path_constraints(const ReferencePath & path);
  // Row of the table of the bounds without obstacles.
  const PathBounds & simple_path_constraints(int row) const;
  int simple_path_constraints_rows() const
  {
    return static_cast<int>(simple_path_constraints_.size());
  }

  // Computes the control for the current vehicle state. Relaxes the row of the simple bounds
  // table in place when the safety margin is relaxed (known issue, as the Python implementation
  // does).
  MpcSolverResult solve(
    const ReferencePath & path, const OccupancyGridMap & map, const VehicleState & state);

  const MpcSolverParams & params() const { return params_; }
  // Parameters that can be changed at run time (v_max, ay_max, max_steering_rate, wp_id_offset,
  // q, r, qn).
  void set_params(const MpcSolverParams & params) { params_ = params; }

private:
  // Curvature predicted by the previous solution, shifted by one step (at least horizon values).
  std::vector<double> predicted_curvature(int horizon) const;
  QpProblem build_problem(
    const ReferencePath & path, const HorizonStart & start, int horizon,
    const std::vector<double> & kappa_pred, const PathBounds & bounds) const;
  PathConstraintsResult compute_path_bounds(
    const ReferencePath & path, const OccupancyGridMap & map, const HorizonStart & start,
    int horizon, double safety_margin);
  // Updates the latest solution and returns its first command.
  AppliedSolution apply_solution(
    const ReferencePath & path, const HorizonStart & start, int horizon,
    const QpSolution & solution);
  // Returns the command of the next step of the latest solution.
  SolverCommand apply_previous_control();

  MpcSolverParams params_;
  std::vector<PathBounds> simple_path_constraints_;
  std::vector<double> current_control_;  // [v_0, delta_0, v_1, delta_1, ...]
  double previous_steering_{0.0};
  int infeasibility_counter_{0};
  int last_solved_wp_id_{0};
  std::optional<std::vector<Point2d>> current_prediction_;
};

}  // namespace multi_purpose_mpc_ros

#endif  // MPC_SOLVER_HPP_

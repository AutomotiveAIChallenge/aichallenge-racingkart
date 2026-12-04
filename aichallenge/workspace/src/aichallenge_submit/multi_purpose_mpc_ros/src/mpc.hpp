#ifndef MPC_HPP_
#define MPC_HPP_

// The spatial LTV MPC (core): Mpc predicts the curvature, computes the path bounds, builds and
// solves the QP with relaxation, and falls back to the previous solution.

#include "geometry.hpp"
#include "log_message.hpp"
#include "mpc_qp.hpp"
#include "occupancy_grid_map.hpp"
#include "osqp_solver.hpp"
#include "path_constraints.hpp"
#include "reference_path.hpp"
#include "spatial_bicycle_model.hpp"

#include <optional>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{

struct MpcParams
{
  int horizon{20};  // N [waypoints]
  QpParams qp;
  int wp_id_offset{0};  // waypoints skipped to compensate the delay
  bool use_obstacle_avoidance{false};
  double wheel_base{0.0};      // [m]
  double vehicle_width{0.0};   // [m]
  double control_period{0.0};  // [s]
  // Maximum number of iterations of OSQP; its default (4000) when not set.
  std::optional<int> max_iterations;
};

// Input of one solve: the pose of the vehicle and the index of its nearest waypoint
// (find_closest_waypoint()).
struct VehicleState
{
  Pose2d pose;
  int wp_id{0};
};

struct MpcResult
{
  double v{0.0};         // velocity command [m/s]
  double steering{0.0};  // steering tire angle [rad]
  bool solved{false};    // false when the previous solution is reused
  // Predicted (x, y) of the latest successful solve. Kept after a failure.
  std::optional<std::vector<Point2d>> prediction;
  // Log messages of this solve.
  std::vector<LogMessage> log_messages;
  // First waypoint of the horizon (the current waypoint + wp_id_offset), the last QP set up in
  // this cycle and its solution (for diagnosis and the tests).
  int horizon_start_wp_id{0};
  int setup_count{0};
  QpProblem problem;
  QpSolution solution;
};

// Spatial LTV MPC: every cycle it builds a QP around the reference path from the vehicle state,
// solves it and returns the first input as the command.
class Mpc
{
public:
  explicit Mpc(const MpcParams & params);

  // Computes the control for the current vehicle state.
  MpcResult compute_control(
    const ReferencePath & path, const OccupancyGridMap & map, const VehicleState & state);

  const MpcParams & params() const { return params_; }
  // Parameters that can be changed at run time (v_max, ay_max, max_steering_rate, wp_id_offset,
  // q, r, qn).
  void set_params(const MpcParams & params) { params_ = params; }

private:
  // Start of the horizon of one solve, computed from the vehicle state.
  struct HorizonStart
  {
    int wp_id{0};                // first waypoint of the horizon (current waypoint + wp_id_offset)
    Pose2d pose;                 // vehicle pose
    SpatialState spatial_state;  // vehicle state relative to the current waypoint
  };

  // One QP built with a safety margin and solved.
  struct Attempt
  {
    QpProblem problem;
    QpSolution solution;
    std::vector<LogMessage> log_messages;  // of the path bounds
  };

  // QPs solved in one cycle: the last QP, its solution, the number of setups and the log messages.
  struct SolveAttempts
  {
    QpProblem problem;
    QpSolution solution;
    int setup_count{0};
    std::vector<LogMessage> log_messages;
    // Text of the first failure of OSQP in the cycle (the failure is reported once).
    std::optional<std::string> first_qp_solver_error;
  };

  // Velocity and steering commands of the MPC.
  struct MpcCommand
  {
    double v{0.0};         // [m/s]
    double steering{0.0};  // [rad]
  };

  HorizonStart horizon_start(const ReferencePath & path, const VehicleState & state) const;
  // Steering tire angle of the bicycle model for the curvature: atan(kappa * wheel_base).
  double to_steering(double kappa) const;
  // Curvature predicted by the previous solution, shifted by one step (at least horizon values).
  std::vector<double> predict_kappa(int horizon) const;
  PathBoundsResult compute_path_bounds(
    const ReferencePath & path, const OccupancyGridMap & map, const HorizonStart & start,
    int horizon, double safety_margin) const;
  // Builds the QP with the path bounds for the safety margin and solves it.
  Attempt solve_with_margin(
    const ReferencePath & path, const OccupancyGridMap & map, const HorizonStart & start,
    int horizon, const std::vector<double> & kappa_pred, double safety_margin) const;
  // Solves the QP with the full safety margin and, while it is infeasible or OSQP fails, with
  // smaller margins. The state of the MPC is not changed.
  SolveAttempts solve_with_relaxation(
    const ReferencePath & path, const OccupancyGridMap & map, const HorizonStart & start,
    int horizon) const;
  // Messages of the cycle: those of the path bounds and the relaxation, a failure of OSQP and a
  // solution used without convergence.
  static std::vector<LogMessage> collect_log_messages(const SolveAttempts & attempts);
  // Keeps the inputs of the solution and returns its first command.
  MpcCommand use_solution(const QpSolution & solution, int horizon);
  // Returns the command of the next step of the latest solution, for a cycle without a solution.
  MpcCommand use_previous_solution() const;

  MpcParams params_;
  // Inputs of the latest solution, as in the QP: [v_0, kappa_0, v_1, kappa_1, ...].
  std::vector<double> previous_inputs_;
  // Steering command of the latest solved cycle.
  double previous_steering_{0.0};
  // Cycles without a solution since the latest solved one.
  int unsolved_cycles_{0};
  // First waypoint of the horizon of the latest solved cycle.
  int last_solved_wp_id_{0};
  // Predicted positions of the latest solved cycle.
  std::optional<std::vector<Point2d>> prediction_;
};

}  // namespace multi_purpose_mpc_ros

#endif  // MPC_HPP_

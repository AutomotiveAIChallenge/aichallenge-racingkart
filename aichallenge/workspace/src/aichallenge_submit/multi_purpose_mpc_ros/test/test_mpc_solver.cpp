#include "mpc_solver.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

namespace multi_purpose_mpc_ros
{
namespace
{
using test::make_band_map;
using test::make_straight_path;
using test::path_y;
using test::waypoint_x;

constexpr int horizon = 5;
constexpr double vehicle_width = 1.0;
constexpr double v_max = 5.555555555555555;                // 20 km/h
constexpr double max_steering_rate = 0.21354484441732763;  // 0.35 rad/s / 1.639
constexpr double ts = 0.025;                               // 40 Hz
constexpr int wp_id_offset = 2;

// Vehicle poses relative to the straight path in the band map (bounds at most 2.1 m).
constexpr int start_wp_id = 2;  // x = 4.0
const Pose2d pose_on_path{waypoint_x(start_wp_id), path_y, 0.0};
const Pose2d pose_left_of_path{waypoint_x(start_wp_id), path_y + 0.3, 0.0};
const Pose2d pose_outside_bounds{waypoint_x(start_wp_id), path_y + 5.0, 0.0};
// Near the left bound: infeasible with the full safety margin, solved with 3/5 of it (3 setups).
const Pose2d pose_near_left_bound{waypoint_x(start_wp_id), path_y + 1.65, 0.0};
// Outside the bounds farther along the path, for an infeasible cycle before the one under test.
const Pose2d pose_outside_bounds_ahead{waypoint_x(9), path_y + 5.0, 0.0};
// Near the end of the open straight path (20 waypoints): only 3 waypoints are left from 17.
constexpr int near_end_wp_id = 17;
constexpr int horizon_near_end = 3;
const Pose2d pose_near_end{waypoint_x(near_end_wp_id), path_y, 0.0};

MpcSolverParams make_params()
{
  MpcSolverParams p;
  p.horizon = horizon;
  p.qp.q = {3000000.0, 90000000.0, 100000.0};
  p.qp.r = {100000.0, 0.0};
  p.qp.qn = {1000000.0, 1000.0, 10000.0};
  p.qp.v_max = v_max;
  p.qp.kappa_max = std::tan(32.0 * pi / 180.0) / 1.087;
  p.qp.ay_max = 6.5;
  p.qp.max_steering_rate = max_steering_rate;
  p.wp_id_offset = wp_id_offset;
  p.use_obstacle_avoidance = false;
  p.qp.use_max_kappa_pred = true;
  p.wheel_base = 1.087;
  p.vehicle_width = vehicle_width;
  p.qp.ts = ts;
  return p;
}

// Straight path in the band map, and the vehicle at `pose`.
struct Fixture
{
  OccupancyGridMap map = make_band_map();
  ReferencePath path = *make_straight_path(map, 3.0, 3.0);
  VehicleState state;

  explicit Fixture(const Pose2d & pose)
  {
    state.pose = pose;
    state.wp_id = find_closest_waypoint(path, pose.x, pose.y);
  }
};

TEST(MpcSolver, ProblemSizeIsDeterminedByHorizon)
{
  // Variables: 3 states x (N + 1) + 2 inputs x N = 18 + 10.
  // Constraints: dynamics 18 + bounds of all the variables 28 + steering rate (N - 1) 4.
  Fixture f(pose_on_path);
  MpcSolver solver(make_params());
  const int expected_variables = 28;
  const int expected_constraints = 50;

  const MpcSolverResult actual = solver.solve(f.path, f.map, f.state);

  EXPECT_EQ(actual.problem.p.cols, expected_variables);
  EXPECT_EQ(actual.problem.a.rows, expected_constraints);
}

TEST(MpcSolver, HorizonIsShortenedNearEndOfOpenPath)
{
  // Variables: 3 states x (3 + 1) + 2 inputs x 3 = 12 + 6.
  // Constraints: dynamics 12 + bounds of all the variables 18 + steering rate (3 - 1) 2.
  Fixture f(pose_near_end);
  MpcSolver solver(make_params());
  const int expected_variables = n_states * (horizon_near_end + 1) + n_inputs * horizon_near_end;
  const int expected_constraints =
    n_states * (horizon_near_end + 1) + expected_variables + (horizon_near_end - 1);

  const MpcSolverResult actual = solver.solve(f.path, f.map, f.state);

  EXPECT_TRUE(actual.solved);
  EXPECT_EQ(actual.problem.p.cols, expected_variables);
  EXPECT_EQ(actual.problem.a.rows, expected_constraints);
}

TEST(MpcSolver, OpenPathNearEndUsesBoundsOfLastWaypoint)
{
  // The band is narrower around the first waypoints (x < 6). Near the end, the waypoint after the
  // first one of the horizon (17 + 2 + 1 = 20) is beyond the last waypoint (19) and must stay at
  // the last waypoint instead of going back to the start.
  const OccupancyGridMap map = test::make_map(
    test::large_map_cells, test::large_map_cells, [](const double x, const double y) {
      const double half_width = (x < 6.0) ? 1.05 : 2.05;
      return std::abs(y - path_y) <= half_width;
    });
  ReferencePath path = *make_straight_path(map);
  VehicleState state;
  state.pose = pose_near_end;
  state.wp_id = find_closest_waypoint(path, pose_near_end.x, pose_near_end.y);
  MpcSolver solver(make_params());
  // The last waypoint is wider than the narrow band at the start, so they can be told apart.
  const double expected_ub = path.waypoints().back().ub - safety_margin(vehicle_width);
  const double width_at_start = path.get_waypoint(1).ub;
  ASSERT_GT(expected_ub, width_at_start);
  // Upper bounds: [dynamics 3 x (3 + 1), e_y_0, e_psi_0, t_0, e_y_1, ...].
  const std::size_t index_of_e_y1_bound = n_states * (horizon_near_end + 1) + n_states;

  const MpcSolverResult actual = solver.solve(path, map, state);

  ASSERT_EQ(actual.setup_count, 1);
  EXPECT_DOUBLE_EQ(actual.problem.u[index_of_e_y1_bound], expected_ub);
}

TEST(MpcSolver, HorizonOnCircularPathContinuesAcrossSeam)
{
  // The vehicle is on the last waypoint, so the whole horizon is after the seam. Every step of
  // the prediction stays on the circle (its radius is 0.992 x 5 m after the smoothing).
  const OccupancyGridMap map = test::make_open_map();
  const ReferencePath path = *test::make_circle_path(map);
  const Waypoint & last = path.waypoints().back();
  VehicleState state;
  state.pose = Pose2d{last.x, last.y, last.psi};
  state.wp_id = path.size() - 1;
  MpcSolver solver(make_params());

  const MpcSolverResult actual = solver.solve(path, map, state);

  ASSERT_TRUE(actual.solved);
  ASSERT_TRUE(actual.prediction.has_value());
  for (const Point2d & p : *actual.prediction) {
    EXPECT_NEAR(std::hypot(p.x - 10.0, p.y - 10.0), 0.992 * test::circle_radius, 0.05);
  }
}

TEST(MpcSolver, FullHorizonAfterShortHorizonIsSolved)
{
  // The previous solution has only 3 steps; the curvature of its last step is used for the
  // speed limits of the remaining steps.
  Fixture near_end(pose_near_end);
  Fixture on_path(pose_on_path);
  MpcSolver solver(make_params());
  solver.solve(near_end.path, near_end.map, near_end.state);
  const int expected_variables = 28;

  const MpcSolverResult actual = solver.solve(on_path.path, on_path.map, on_path.state);

  EXPECT_TRUE(actual.solved);
  EXPECT_EQ(actual.problem.p.cols, expected_variables);
}

TEST(MpcSolver, SolutionWithZeroCurvatureIsNotSolvedAgain)
{
  // Near the end of the open straight path the curvature of the solution is exactly zero. This is
  // a valid solution, so the problem is not solved again with a smaller safety margin.
  Fixture f(pose_near_end);
  MpcSolver solver(make_params());
  const int expected_setup_count = 1;

  const MpcSolverResult actual = solver.solve(f.path, f.map, f.state);

  ASSERT_TRUE(actual.solved);
  const std::size_t first_input = actual.solution.x.size() - n_inputs * horizon_near_end;
  bool has_zero_curvature = false;
  for (int n = 0; n < horizon_near_end; ++n) {
    has_zero_curvature |= actual.solution.x[first_input + n_inputs * n + 1] == 0.0;
  }
  ASSERT_TRUE(has_zero_curvature);
  EXPECT_EQ(actual.setup_count, expected_setup_count);
}

TEST(MpcSolver, SteeringChangeIsLimitedByRateFromPreviousSteering)
{
  // The vehicle steers right toward the path; the first change from 0 is limited to
  // max_steering_rate * ts = 0.21354484441732763 * 0.025.
  Fixture f(pose_left_of_path);
  MpcSolver solver(make_params());
  const double expected_steering = -0.005338621110433191;

  const MpcSolverResult actual = solver.solve(f.path, f.map, f.state);

  ASSERT_TRUE(actual.solved);
  EXPECT_NEAR(actual.steering, expected_steering, 1e-12);
}

TEST(MpcSolver, SpeedUpperBoundIsVMaxWithoutPreviousCurvature)
{
  // The previous solution is all zero on the first call, so sqrt(ay_max / 1e-12) >> v_max.
  // Upper bounds are [dynamics (18), states (18), v_0, kappa_0, v_1, ...].
  Fixture f(pose_on_path);
  MpcSolver solver(make_params());
  const std::size_t index_of_v0_bound = 36;
  const double expected_bound = v_max;

  const MpcSolverResult actual = solver.solve(f.path, f.map, f.state);

  EXPECT_DOUBLE_EQ(actual.problem.u[index_of_v0_bound], expected_bound);
}

TEST(MpcSolver, InfeasibleProblemUsesPreviousControl)
{
  // 5 m from the path is outside the bounds whatever the input: the first solve and the 5
  // relaxed ones are infeasible, and the previous control (all zero on the first call) is used.
  Fixture f(pose_outside_bounds);
  MpcSolver solver(make_params());
  const int expected_setup_count = 6;
  const double expected_v = 0.0;
  const double expected_steering = 0.0;

  const MpcSolverResult actual = solver.solve(f.path, f.map, f.state);

  EXPECT_FALSE(actual.solved);
  EXPECT_EQ(actual.setup_count, expected_setup_count);
  EXPECT_DOUBLE_EQ(actual.v, expected_v);
  EXPECT_DOUBLE_EQ(actual.steering, expected_steering);
}

TEST(MpcSolver, SolverFailureUsesPreviousControlWithoutThrowing)
{
  // A negative kappa_max gives the curvature the bounds l = 1 > u = -1, which OSQP rejects in the
  // setup. The failure is handled like an infeasible problem: it is solved again 5 times with a
  // smaller safety margin, then the previous control (zero before any solution) is used. The
  // failure is reported once.
  Fixture f(pose_on_path);
  MpcSolverParams params = make_params();
  params.qp.kappa_max = -1.0;
  MpcSolver solver(params);
  const std::size_t expected_failure_messages = 1;

  const MpcSolverResult actual = solver.solve(f.path, f.map, f.state);

  EXPECT_FALSE(actual.solved);
  EXPECT_EQ(actual.setup_count, 6);
  EXPECT_DOUBLE_EQ(actual.v, 0.0);
  EXPECT_DOUBLE_EQ(actual.steering, 0.0);
  const auto failure_messages = std::count_if(
    actual.log_messages.begin(), actual.log_messages.end(),
    [](const LogMessage & m) { return m.kind == LogMessageKind::QpSolverFailed; });
  EXPECT_EQ(static_cast<std::size_t>(failure_messages), expected_failure_messages);
}

TEST(MpcSolver, RelaxedPathBoundsAreDrivableWidthMinusRelaxedMargin)
{
  // The last QP of the cycle uses the margin 0, so its e_y bounds are the drivable width of the
  // waypoint after the first one of the horizon. The e_y_1 bounds are at the state bounds of l
  // and u (layout in mpc_qp.hpp).
  Fixture f(pose_outside_bounds);
  MpcSolver solver(make_params());
  const Waypoint & wp = f.path.get_waypoint(start_wp_id + wp_id_offset + 1);
  const std::size_t e_y_1_row = static_cast<std::size_t>(n_states * (horizon + 1) + n_states);

  const MpcSolverResult result = solver.solve(f.path, f.map, f.state);

  ASSERT_EQ(result.setup_count, 6);
  EXPECT_NEAR(result.problem.u[e_y_1_row], wp.ub, 1e-12);
  EXPECT_NEAR(result.problem.l[e_y_1_row], wp.lb, 1e-12);
}

TEST(MpcSolver, RelaxedPathBoundsStayInsideDrivableWidthOfNarrowPath)
{
  // The vehicle is wider than the path, so the bounds with the full margin are (0, 0). The
  // relaxed bounds must not be wider than the drivable width (2.1 m on each side).
  Fixture f(pose_outside_bounds);
  MpcSolverParams params = make_params();
  params.vehicle_width = 4.0;  // margin 2.83 m > 2.1 m
  MpcSolver solver(params);
  const Waypoint & wp = f.path.get_waypoint(start_wp_id + wp_id_offset + 1);
  const std::size_t e_y_1_row = static_cast<std::size_t>(n_states * (horizon + 1) + n_states);

  const MpcSolverResult result = solver.solve(f.path, f.map, f.state);

  ASSERT_EQ(result.setup_count, 6);
  EXPECT_LE(result.problem.u[e_y_1_row], wp.ub);
  EXPECT_GE(result.problem.l[e_y_1_row], wp.lb);
}

std::size_t count_messages(const MpcSolverResult & result, const LogMessageKind kind)
{
  return static_cast<std::size_t>(std::count_if(
    result.log_messages.begin(), result.log_messages.end(),
    [kind](const LogMessage & m) { return m.kind == kind; }));
}

TEST(MpcSolver, RelaxationStopsAtFirstSolutionAfterSolvedCycle)
{
  // The problem is infeasible with the full margin and 4/5 of it, and solved with 3/5.
  Fixture f(pose_near_left_bound);
  MpcSolver solver(make_params());
  const int expected_setup_count = 3;

  const MpcSolverResult actual = solver.solve(f.path, f.map, f.state);

  ASSERT_TRUE(actual.solved);
  EXPECT_EQ(actual.setup_count, expected_setup_count);
  EXPECT_EQ(count_messages(actual, LogMessageKind::SafetyMarginRelaxed), 1U);
}

TEST(MpcSolver, RelaxationGoesOnToZeroMarginAfterInfeasibleCycle)
{
  // As in Python, after an infeasible cycle a relaxed solution does not stop the relaxation: the
  // same problem as above is solved with every margin down to 0 (6 setups), and the solution
  // with the margin 0 is used without the message of the relaxation.
  Fixture f(pose_near_left_bound);
  MpcSolver solver(make_params());
  Fixture outside(pose_outside_bounds_ahead);
  ASSERT_FALSE(solver.solve(outside.path, outside.map, outside.state).solved);
  const int expected_setup_count = 6;

  const MpcSolverResult actual = solver.solve(f.path, f.map, f.state);

  ASSERT_TRUE(actual.solved);
  EXPECT_EQ(actual.setup_count, expected_setup_count);
  EXPECT_EQ(count_messages(actual, LogMessageKind::SafetyMarginRelaxed), 0U);
}

TEST(MpcSolver, WpIdOffsetIsAppliedOncePerCycle)
{
  // The problem is built 6 times (the first solve and 5 relaxed ones), but the horizon starts
  // wp_id_offset waypoints ahead only once: 2 + 2.
  Fixture f(pose_outside_bounds);
  MpcSolver solver(make_params());
  const int expected_wp_id = start_wp_id + wp_id_offset;

  const MpcSolverResult actual = solver.solve(f.path, f.map, f.state);

  EXPECT_EQ(actual.horizon_start_wp_id, expected_wp_id);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros

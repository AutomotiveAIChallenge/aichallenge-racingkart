#include "mpc.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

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
constexpr double control_period = 0.025;                   // 40 Hz
constexpr int wp_id_offset = 2;
constexpr double r_v = 100000.0;  // weight of the velocity, R[0]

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
// Positions of the variables and the constraint rows of the QP (layout in mpc_qp.hpp).
const QpLayout layout{horizon};
const QpLayout layout_near_end{horizon_near_end};
// Row of the path bounds of e_y_1, the first step of the horizon.
const std::size_t e_y_1_bound_row = layout.bound_row(layout.state(1, StateIndex::e_y));
const Pose2d pose_near_end{waypoint_x(near_end_wp_id), path_y, 0.0};

MpcParams make_params()
{
  MpcParams p;
  p.horizon = horizon;
  p.qp.q = {3000000.0, 90000000.0, 100000.0};
  p.qp.r = {r_v, 100000000.0};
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
  p.control_period = control_period;
  return p;
}

// Map whose band is narrow (1.05 m on each side of the path) up to x = 6 m and wide (2.05 m)
// after it. The straight path has the waypoints 0 ... 5 (x = 3.0 ... 5.5) in the narrow part.
OccupancyGridMap make_map_narrow_at_start()
{
  return test::make_map(
    test::large_map_cells, test::large_map_cells, [](const double x, const double y) {
      const double half_width = (x < 6.0) ? 1.05 : 2.05;
      return std::abs(y - path_y) <= half_width;
    });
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

TEST(Mpc, ProblemSizeIsDeterminedByHorizon)
{
  // Variables: 3 states x (N + 1) + 2 inputs x N = 18 + 10.
  // Constraints: dynamics 18 + bounds of all the variables 28 + steering rate (N - 1) 4.
  Fixture f(pose_on_path);
  Mpc mpc(make_params());
  const int expected_variables = 28;
  const int expected_constraints = 50;

  const MpcResult actual = mpc.compute_control(f.path, f.map, f.state);

  EXPECT_EQ(actual.problem.p.cols, expected_variables);
  EXPECT_EQ(actual.problem.a.rows, expected_constraints);
}

TEST(Mpc, HorizonIsShortenedNearEndOfOpenPath)
{
  // Variables: 3 states x (3 + 1) + 2 inputs x 3 = 12 + 6.
  // Constraints: dynamics 12 + bounds of all the variables 18 + steering rate (3 - 1) 2.
  Fixture f(pose_near_end);
  Mpc mpc(make_params());
  const int expected_variables = 18;
  const int expected_constraints = 32;

  const MpcResult actual = mpc.compute_control(f.path, f.map, f.state);

  EXPECT_TRUE(actual.solved);
  EXPECT_EQ(actual.problem.p.cols, expected_variables);
  EXPECT_EQ(actual.problem.a.rows, expected_constraints);
}

TEST(Mpc, OpenPathNearEndUsesBoundsOfLastWaypoint)
{
  // The band is narrower around the first waypoints (x < 6). Near the end, the waypoint after the
  // first one of the horizon (17 + 2 + 1 = 20) is beyond the last waypoint (19) and must stay at
  // the last waypoint instead of going back to the start.
  const OccupancyGridMap map = make_map_narrow_at_start();
  ReferencePath path = *make_straight_path(map);
  VehicleState state;
  state.pose = pose_near_end;
  state.wp_id = find_closest_waypoint(path, pose_near_end.x, pose_near_end.y);
  Mpc mpc(make_params());
  // The last waypoint is wider than the narrow band at the start, so they can be told apart.
  const double expected_ub = path.waypoints().back().ub - safety_margin(vehicle_width);
  const double width_at_start = path.get_waypoint(1).ub;
  ASSERT_GT(expected_ub, width_at_start);
  const std::size_t index_of_e_y1_bound =
    layout_near_end.bound_row(layout_near_end.state(1, StateIndex::e_y));

  const MpcResult actual = mpc.compute_control(path, map, state);

  ASSERT_EQ(actual.setup_count, 1);
  EXPECT_DOUBLE_EQ(actual.problem.u[index_of_e_y1_bound], expected_ub);
}

TEST(Mpc, HorizonOnCircularPathContinuesAcrossSeam)
{
  // The vehicle is on the last waypoint, so the whole horizon is after the seam. The waypoints
  // are 5 degrees apart on the circle (72 waypoints, radius 0.992 x 5 m after the smoothing), and
  // the horizon starts wp_id_offset = 2 waypoints ahead of the vehicle. The prediction has the
  // steps 2, 3 and 4, so it goes on along the circle 20, 25 and 30 degrees ahead of the vehicle.
  const OccupancyGridMap map = test::make_open_map();
  const ReferencePath path = *test::make_circle_path(map);
  const Waypoint & last = path.waypoints().back();
  VehicleState state;
  state.pose = Pose2d{last.x, last.y, last.psi};
  state.wp_id = path.size() - 1;
  Mpc mpc(make_params());
  const double circle_center = 10.0;  // x and y
  const double radius = 0.992 * test::circle_radius;
  const double angle_of_vehicle = std::atan2(last.y - circle_center, last.x - circle_center);
  const double angle_between_waypoints = 2.0 * pi / test::circle_points;
  const std::vector<int> predicted_steps{2, 3, 4};
  const double max_distance = 0.1;  // the waypoints are 0.44 m apart

  const MpcResult actual = mpc.compute_control(path, map, state);

  ASSERT_TRUE(actual.solved);
  ASSERT_TRUE(actual.prediction.has_value());
  ASSERT_EQ(actual.prediction->size(), predicted_steps.size());
  for (std::size_t i = 0; i < predicted_steps.size(); ++i) {
    const double angle =
      angle_of_vehicle + (wp_id_offset + predicted_steps[i]) * angle_between_waypoints;
    const double expected_x = circle_center + radius * std::cos(angle);
    const double expected_y = circle_center + radius * std::sin(angle);
    const Point2d & p = (*actual.prediction)[i];
    EXPECT_LT(std::hypot(p.x - expected_x, p.y - expected_y), max_distance)
      << "step " << predicted_steps[i];
  }
}

TEST(Mpc, FullHorizonAfterShortHorizonIsSolved)
{
  // The previous solution has only 3 steps. The curvatures predicted from it are extended to
  // the full horizon, so that the QP of the full horizon can be built.
  Fixture near_end(pose_near_end);
  Fixture on_path(pose_on_path);
  Mpc mpc(make_params());
  mpc.compute_control(near_end.path, near_end.map, near_end.state);
  const int expected_variables = 28;

  const MpcResult actual = mpc.compute_control(on_path.path, on_path.map, on_path.state);

  EXPECT_TRUE(actual.solved);
  EXPECT_EQ(actual.problem.p.cols, expected_variables);
}

TEST(Mpc, SolutionWithZeroCurvatureIsNotSolvedAgain)
{
  // Near the end of the open straight path the curvature of the solution is exactly zero. This is
  // a valid solution, so the problem is not solved again with a smaller safety margin.
  Fixture f(pose_near_end);
  Mpc mpc(make_params());
  const int expected_setup_count = 1;

  const MpcResult actual = mpc.compute_control(f.path, f.map, f.state);

  ASSERT_TRUE(actual.solved);
  bool has_zero_curvature = false;
  for (std::size_t n = 0; n < layout_near_end.horizon; ++n) {
    has_zero_curvature |= actual.solution.x[layout_near_end.input(n, InputIndex::kappa)] == 0.0;
  }
  ASSERT_TRUE(has_zero_curvature);
  EXPECT_EQ(actual.setup_count, expected_setup_count);
}

TEST(Mpc, SteeringChangeIsLimitedByRateFromPreviousSteering)
{
  // The vehicle steers right toward the path; the first change from 0 is limited to
  // max_steering_rate * control_period = 0.21354484441732763 * 0.025.
  Fixture f(pose_left_of_path);
  Mpc mpc(make_params());
  const double expected_steering = -0.005338621110433191;

  const MpcResult actual = mpc.compute_control(f.path, f.map, f.state);

  ASSERT_TRUE(actual.solved);
  EXPECT_NEAR(actual.steering, expected_steering, 1e-12);
}

TEST(Mpc, SpeedUpperBoundIsVMaxWithoutPreviousCurvature)
{
  // The previous solution is all zero on the first call, so sqrt(ay_max / 1e-12) >> v_max.
  Fixture f(pose_on_path);
  Mpc mpc(make_params());
  const std::size_t index_of_v0_bound = layout.bound_row(layout.input(0, InputIndex::v));
  const double expected_bound = v_max;

  const MpcResult actual = mpc.compute_control(f.path, f.map, f.state);

  EXPECT_DOUBLE_EQ(actual.problem.u[index_of_v0_bound], expected_bound);
}

TEST(Mpc, InfeasibleProblemUsesPreviousControl)
{
  // 5 m from the path is outside the bounds whatever the input: the first solve and the 5
  // relaxed ones are infeasible, and the previous control (all zero on the first call) is used.
  Fixture f(pose_outside_bounds);
  Mpc mpc(make_params());
  const int expected_setup_count = 6;
  const double expected_v = 0.0;
  const double expected_steering = 0.0;

  const MpcResult actual = mpc.compute_control(f.path, f.map, f.state);

  EXPECT_FALSE(actual.solved);
  EXPECT_EQ(actual.setup_count, expected_setup_count);
  EXPECT_DOUBLE_EQ(actual.v, expected_v);
  EXPECT_DOUBLE_EQ(actual.steering, expected_steering);
}

TEST(Mpc, QpSolverFailureUsesPreviousControlWithoutThrowing)
{
  // A negative kappa_max gives the curvature the bounds l = 1 > u = -1, which OSQP rejects in the
  // setup. The failure is handled like an infeasible problem: it is solved again 5 times with a
  // smaller safety margin, then the previous control (zero before any solution) is used. The
  // failure is reported once.
  Fixture f(pose_on_path);
  MpcParams params = make_params();
  params.qp.kappa_max = -1.0;
  Mpc mpc(params);
  const std::size_t expected_failure_messages = 1;

  const MpcResult actual = mpc.compute_control(f.path, f.map, f.state);

  EXPECT_FALSE(actual.solved);
  EXPECT_EQ(actual.setup_count, 6);
  EXPECT_DOUBLE_EQ(actual.v, 0.0);
  EXPECT_DOUBLE_EQ(actual.steering, 0.0);
  const auto failure_messages = std::count_if(
    actual.log_messages.begin(), actual.log_messages.end(),
    [](const LogMessage & m) { return m.kind == LogMessageKind::QpSolverFailed; });
  EXPECT_EQ(static_cast<std::size_t>(failure_messages), expected_failure_messages);
}

TEST(Mpc, RelaxedPathBoundsAreDrivableWidthMinusRelaxedMargin)
{
  // The last QP of the cycle uses the margin 0, so its e_y bounds are the drivable width of the
  // waypoint after the first one of the horizon.
  Fixture f(pose_outside_bounds);
  Mpc mpc(make_params());
  const Waypoint & wp = f.path.get_waypoint(start_wp_id + wp_id_offset + 1);

  const MpcResult result = mpc.compute_control(f.path, f.map, f.state);

  ASSERT_EQ(result.setup_count, 6);
  EXPECT_NEAR(result.problem.u[e_y_1_bound_row], wp.ub, 1e-12);
  EXPECT_NEAR(result.problem.l[e_y_1_bound_row], wp.lb, 1e-12);
}

TEST(Mpc, RelaxedPathBoundsStayInsideDrivableWidthOfNarrowPath)
{
  // The vehicle is wider than the path, so the bounds with the full margin are (0, 0). The
  // relaxed bounds must not be wider than the drivable width (2.1 m on each side).
  Fixture f(pose_outside_bounds);
  MpcParams params = make_params();
  params.vehicle_width = 4.0;  // margin 2.83 m > 2.1 m
  Mpc mpc(params);
  const Waypoint & wp = f.path.get_waypoint(start_wp_id + wp_id_offset + 1);

  const MpcResult result = mpc.compute_control(f.path, f.map, f.state);

  ASSERT_EQ(result.setup_count, 6);
  EXPECT_LE(result.problem.u[e_y_1_bound_row], wp.ub);
  EXPECT_GE(result.problem.l[e_y_1_bound_row], wp.lb);
}

std::size_t count_messages(const MpcResult & result, const LogMessageKind kind)
{
  return static_cast<std::size_t>(std::count_if(
    result.log_messages.begin(), result.log_messages.end(),
    [kind](const LogMessage & m) { return m.kind == kind; }));
}

TEST(Mpc, RelaxationStopsAtFirstSolutionAfterSolvedCycle)
{
  // The problem is infeasible with the full margin and 4/5 of it, and solved with 3/5.
  Fixture f(pose_near_left_bound);
  Mpc mpc(make_params());
  const int expected_setup_count = 3;

  const MpcResult actual = mpc.compute_control(f.path, f.map, f.state);

  ASSERT_TRUE(actual.solved);
  EXPECT_EQ(actual.setup_count, expected_setup_count);
  EXPECT_EQ(count_messages(actual, LogMessageKind::SafetyMarginRelaxed), 1U);
}

TEST(Mpc, RelaxationGoesOnToZeroMarginAfterInfeasibleCycle)
{
  // As in Python, after an infeasible cycle a relaxed solution does not stop the relaxation: the
  // same problem as above is solved with every margin down to 0 (6 setups), and the solution
  // with the margin 0 is used without the message of the relaxation.
  Fixture f(pose_near_left_bound);
  Mpc mpc(make_params());
  Fixture outside(pose_outside_bounds_ahead);
  ASSERT_FALSE(mpc.compute_control(outside.path, outside.map, outside.state).solved);
  const int expected_setup_count = 6;

  const MpcResult actual = mpc.compute_control(f.path, f.map, f.state);

  ASSERT_TRUE(actual.solved);
  EXPECT_EQ(actual.setup_count, expected_setup_count);
  EXPECT_EQ(count_messages(actual, LogMessageKind::SafetyMarginRelaxed), 0U);
}

TEST(Mpc, UnsolvedCyclesUseNextStepsOfPreviousSolution)
{
  // After a solved cycle, the n-th unsolved cycle uses the inputs of step n of that solution
  // (the curvature converted to the steering angle). As in Python, the last step (4 of the
  // horizon 5) is not used: the commands are zero from the 4th unsolved cycle.
  Fixture solvable(pose_left_of_path);
  Fixture unsolvable(pose_outside_bounds);
  Mpc mpc(make_params());
  const MpcResult solved = mpc.compute_control(solvable.path, solvable.map, solvable.state);
  ASSERT_TRUE(solved.solved);
  const double wheel_base = make_params().wheel_base;

  for (std::size_t n = 1; n <= 3; ++n) {
    const double expected_v = solved.solution.x[layout.input(n, InputIndex::v)];
    const double expected_steering =
      std::atan(solved.solution.x[layout.input(n, InputIndex::kappa)] * wheel_base);

    const MpcResult actual = mpc.compute_control(unsolvable.path, unsolvable.map, unsolvable.state);

    ASSERT_FALSE(actual.solved) << "unsolved cycle " << n;
    EXPECT_NEAR(actual.v, expected_v, 1e-12) << "unsolved cycle " << n;
    EXPECT_NEAR(actual.steering, expected_steering, 1e-12) << "unsolved cycle " << n;
  }
  const MpcResult after_last_used_step =
    mpc.compute_control(unsolvable.path, unsolvable.map, unsolvable.state);
  EXPECT_DOUBLE_EQ(after_last_used_step.v, 0.0);
  EXPECT_DOUBLE_EQ(after_last_used_step.steering, 0.0);
}

TEST(Mpc, SolutionAfterHorizonOfUnsolvedCyclesIsReported)
{
  // After 5 unsolved cycles (the horizon), the next solution is reported once.
  Fixture solvable(pose_on_path);
  Fixture unsolvable(pose_outside_bounds);
  Mpc mpc(make_params());
  for (int cycle = 0; cycle < horizon; ++cycle) {
    ASSERT_FALSE(mpc.compute_control(unsolvable.path, unsolvable.map, unsolvable.state).solved);
  }

  const MpcResult actual = mpc.compute_control(solvable.path, solvable.map, solvable.state);
  const MpcResult next = mpc.compute_control(solvable.path, solvable.map, solvable.state);

  ASSERT_TRUE(actual.solved);
  EXPECT_EQ(count_messages(actual, LogMessageKind::SolvedAfterInfeasible), 1U);
  EXPECT_EQ(count_messages(next, LogMessageKind::SolvedAfterInfeasible), 0U);
}

TEST(Mpc, NoControlSignalIsReportedEveryHundredUnsolvedCycles)
{
  Fixture unsolvable(pose_outside_bounds);
  Mpc mpc(make_params());
  const int report_interval = 100;

  for (int cycle = 1; cycle <= report_interval; ++cycle) {
    const MpcResult actual = mpc.compute_control(unsolvable.path, unsolvable.map, unsolvable.state);

    const std::size_t expected_messages = (cycle == report_interval) ? 1U : 0U;
    EXPECT_EQ(count_messages(actual, LogMessageKind::NoControlSignal), expected_messages)
      << "cycle " << cycle;
  }
}

TEST(Mpc, SolutionWithoutConvergenceIsUsedAndReported)
{
  // With one iteration OSQP does not converge. Its iterate is used as the solution, and the cycle
  // is reported.
  Fixture f(pose_left_of_path);
  MpcParams params = make_params();
  params.max_iterations = 1;
  Mpc mpc(params);

  const MpcResult actual = mpc.compute_control(f.path, f.map, f.state);

  ASSERT_TRUE(actual.solved);
  EXPECT_TRUE(actual.solution.inaccurate);
  EXPECT_EQ(count_messages(actual, LogMessageKind::QpSolutionInaccurate), 1U);
}

TEST(Mpc, WpIdOffsetIsAppliedOncePerCycle)
{
  // The problem is built 6 times (the first solve and 5 relaxed ones), and every time the horizon
  // starts wp_id_offset waypoints ahead of the vehicle: at 2 + 2 = 4, not farther with each solve.
  // The last QP shows it: the bounds of e_y_1 are those of the waypoint 5 (the one after the start
  // of the horizon), which is in the narrow part of the map. With the offset added twice they
  // would be those of the waypoint 7 in the wide part.
  const OccupancyGridMap map = make_map_narrow_at_start();
  const ReferencePath path = *make_straight_path(map, 3.0, 3.0);
  VehicleState state;
  state.pose = pose_outside_bounds;
  state.wp_id = find_closest_waypoint(path, state.pose.x, state.pose.y);
  Mpc mpc(make_params());
  const int expected_wp_id = start_wp_id + wp_id_offset;
  const Waypoint & narrow_wp = path.get_waypoint(expected_wp_id + 1);
  const Waypoint & wide_wp = path.get_waypoint(expected_wp_id + wp_id_offset + 1);
  ASSERT_LT(narrow_wp.ub, wide_wp.ub);

  const MpcResult actual = mpc.compute_control(path, map, state);

  ASSERT_EQ(actual.setup_count, 6);
  EXPECT_EQ(actual.horizon_start_wp_id, expected_wp_id);
  EXPECT_NEAR(actual.problem.u[e_y_1_bound_row], narrow_wp.ub, 1e-12);
  EXPECT_NEAR(actual.problem.l[e_y_1_bound_row], narrow_wp.lb, 1e-12);
}

TEST(Mpc, ReferenceOfHorizonStartsWpIdOffsetAheadOfVehicle)
{
  // The reference velocity of the path changes from 1 m/s to 3 m/s in the middle (x = 8 m). The
  // vehicle is at waypoint 8 (x = 7.0), where it is still 1 m/s. The horizon starts wp_id_offset
  // waypoints ahead, so its step 1 is made for waypoint 11 (3 m/s), not for waypoint 9 (1 m/s):
  // the linear cost of v_1 is -R[0] * 3.
  const OccupancyGridMap map = make_band_map();
  const ReferencePath path = *make_straight_path(map, 1.0, 3.0);
  VehicleState state;
  state.pose = Pose2d{waypoint_x(8), path_y, 0.0};
  state.wp_id = find_closest_waypoint(path, state.pose.x, state.pose.y);
  ASSERT_EQ(state.wp_id, 8);
  ASSERT_DOUBLE_EQ(path.get_waypoint(state.wp_id + 1).v_ref, 1.0);
  ASSERT_DOUBLE_EQ(path.get_waypoint(state.wp_id + wp_id_offset + 1).v_ref, 3.0);
  Mpc mpc(make_params());
  const double expected_cost = -r_v * 3.0;

  const MpcResult actual = mpc.compute_control(path, map, state);

  EXPECT_DOUBLE_EQ(actual.problem.q[layout.input(1, InputIndex::v)], expected_cost);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros

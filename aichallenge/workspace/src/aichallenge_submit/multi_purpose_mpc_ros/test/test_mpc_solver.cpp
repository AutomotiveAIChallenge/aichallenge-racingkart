#include "mpc_solver.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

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

MpcSolverParams make_params()
{
  MpcSolverParams p;
  p.horizon = horizon;
  p.q = {3000000.0, 90000000.0, 100000.0};
  p.r = {100000.0, 0.0};
  p.qn = {1000000.0, 1000.0, 10000.0};
  p.v_max = v_max;
  p.kappa_max = std::tan(32.0 * pi / 180.0) / 1.087;
  p.ay_max = 6.5;
  p.max_steering_rate = max_steering_rate;
  p.wp_id_offset = wp_id_offset;
  p.use_obstacle_avoidance = false;
  p.use_max_kappa_pred = true;
  p.wheel_base = 1.087;
  p.vehicle_width = vehicle_width;
  p.ts = ts;
  return p;
}

// Straight path in the band map with the simple path constraints, and the vehicle at `pose`.
struct Fixture
{
  OccupancyGridMap map = make_band_map();
  ReferencePath path = *make_straight_path(map, 3.0, 3.0);
  VehicleState state;

  explicit Fixture(const Pose2d & pose)
  {
    path.update_simple_path_constraints(horizon, safety_margin(vehicle_width));
    const PathPosition position = locate_on_path(path, pose);
    state.pose = pose;
    state.wp_id = position.wp_id;
    state.s = position.s;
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

TEST(MpcSolver, KnownIssue_WpIdOffsetAccumulatesOnEveryRelaxation)
{
  // Known issue (same as Python): wp_id_offset is added each time the problem is built.
  // 6 builds from waypoint 2: 2 + 2 x 6.
  Fixture f(pose_outside_bounds);
  MpcSolver solver(make_params());
  const int expected_wp_id = start_wp_id + wp_id_offset * 6;

  solver.solve(f.path, f.map, f.state);

  EXPECT_EQ(f.state.wp_id, expected_wp_id);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros

#include "mpc_qp.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
using test::make_band_map;
using test::make_straight_path;

constexpr int horizon = 5;
constexpr double v_max = 10.0;
constexpr double ay_max = 6.5;
constexpr double max_steering_rate = 0.2;
constexpr double q_e_y = 3000000.0;
constexpr double qn_e_y = 1000000.0;
constexpr double r_v = 100000.0;
constexpr double r_kappa = 100000000.0;
// Path bounds of e_y for every step.
constexpr double bound_ub = 1.0;
constexpr double bound_lb = -0.5;

// Positions of the variables and the constraint rows (layout in mpc_qp.hpp).
const QpLayout layout{horizon};

// Rows of the bounds of the inputs and of e_y of step n.
std::size_t v_bound_row(const std::size_t n)
{
  return layout.bound_row(layout.input(n, InputIndex::v));
}
std::size_t kappa_bound_row(const std::size_t n)
{
  return layout.bound_row(layout.input(n, InputIndex::kappa));
}
std::size_t e_y_bound_row(const std::size_t n)
{
  return layout.bound_row(layout.state(n, StateIndex::e_y));
}

QpParams make_params()
{
  QpParams p;
  p.q = {q_e_y, 90000000.0, 100000.0};
  p.r = {r_v, r_kappa};
  p.qn = {qn_e_y, 1000.0, 10000.0};
  p.v_max = v_max;
  p.kappa_max = std::tan(32.0 * pi / 180.0) / 1.087;
  p.ay_max = ay_max;
  p.max_steering_rate = max_steering_rate;
  p.use_max_kappa_pred = false;
  return p;
}

QpInputs make_inputs()
{
  QpInputs inputs;
  inputs.horizon = horizon;
  inputs.start_wp_id = 2;
  inputs.kappa_pred.assign(horizon, 0.0);
  inputs.path_bounds.ub.assign(horizon, bound_ub);
  inputs.path_bounds.lb.assign(horizon, bound_lb);
  return inputs;
}

// Diagonal of a square CSC matrix (0 where there is no entry).
std::vector<double> diagonal(const CscMatrix & m)
{
  std::vector<double> d(static_cast<std::size_t>(m.cols), 0.0);
  for (int c = 0; c < m.cols; ++c) {
    for (int k = m.col_pointers[c]; k < m.col_pointers[c + 1]; ++k) {
      if (m.row_indices[k] == c) {
        d[static_cast<std::size_t>(c)] = m.values[k];
      }
    }
  }
  return d;
}

// Entry (row, col) of a CSC matrix (0 where there is no entry).
double entry(const CscMatrix & m, const std::size_t row, const std::size_t col)
{
  for (int k = m.col_pointers[col]; k < m.col_pointers[col + 1]; ++k) {
    if (m.row_indices[static_cast<std::size_t>(k)] == static_cast<int>(row)) {
      return m.values[static_cast<std::size_t>(k)];
    }
  }
  return 0.0;
}

// Expects that the dynamics rows of step n are A x_n + B u_n - x_{n+1} = B u_ref - f for the
// model linearized at (v_ref, kappa_ref, delta_s).
void expect_dynamics_of_step(
  const QpProblem & actual, const std::size_t n, const double v_ref, const double kappa_ref,
  const double delta_s)
{
  const LinearizedModel expected = linearize(v_ref, kappa_ref, delta_s);
  for (std::size_t r = 0; r < n_states; ++r) {
    const std::size_t row = layout.dynamics_row(n + 1, r);
    for (std::size_t c = 0; c < n_states; ++c) {
      EXPECT_NEAR(entry(actual.a, row, layout.state(n, c)), expected.a[r][c], 1e-12)
        << "step " << n << " A[" << r << "][" << c << "]";
    }
    for (std::size_t c = 0; c < n_inputs; ++c) {
      EXPECT_NEAR(entry(actual.a, row, layout.input(n, c)), expected.b[r][c], 1e-12)
        << "step " << n << " B[" << r << "][" << c << "]";
    }
    EXPECT_DOUBLE_EQ(entry(actual.a, row, layout.state(n + 1, r)), -1.0)
      << "step " << n << " state " << r;
    const double expected_constant =
      expected.b[r][0] * v_ref + expected.b[r][1] * kappa_ref - expected.f[r];
    EXPECT_NEAR(actual.l[row], expected_constant, 1e-12) << "step " << n << " state " << r;
  }
}

class BuildQpTest : public ::testing::Test
{
protected:
  void SetUp() override { ASSERT_TRUE(path_.has_value()); }

  OccupancyGridMap map_ = make_band_map();
  std::optional<ReferencePath> path_ = make_straight_path(map_);
};

TEST_F(BuildQpTest, ProblemSizeIsDeterminedByHorizon)
{
  // Variables: 3 states x (N + 1) + 2 inputs x N = 18 + 10.
  // Constraints: dynamics 18 + bounds of all the variables 28 + steering rate (N - 1) 4.
  const int expected_variables = 28;
  const int expected_constraints = 50;

  const QpProblem actual = build_qp(*path_, make_params(), make_inputs());

  EXPECT_EQ(actual.p.cols, expected_variables);
  EXPECT_EQ(actual.a.rows, expected_constraints);
  EXPECT_EQ(actual.u.size(), static_cast<std::size_t>(expected_constraints));
}

TEST_F(BuildQpTest, SpeedUpperBoundIsLoweredByPredictedCurvature)
{
  // sqrt(ay_max / |kappa|) = sqrt(6.5 / 0.1) = 8.06 m/s < v_max for the step of the curvature.
  QpInputs inputs = make_inputs();
  inputs.kappa_pred[1] = -0.1;
  const double expected_v1_bound = std::sqrt(ay_max / 0.1);

  const QpProblem actual = build_qp(*path_, make_params(), inputs);

  EXPECT_DOUBLE_EQ(actual.u[v_bound_row(0)], v_max);
  EXPECT_NEAR(actual.u[v_bound_row(1)], expected_v1_bound, 1e-9);
  EXPECT_DOUBLE_EQ(actual.u[v_bound_row(2)], v_max);
}

TEST_F(BuildQpTest, MaxKappaPredUsesLargestCurvatureOfLaterSteps)
{
  // With use_max_kappa_pred, the steps up to the curvature at step 3 are limited by it.
  QpParams params = make_params();
  params.use_max_kappa_pred = true;
  QpInputs inputs = make_inputs();
  inputs.kappa_pred[3] = 0.2;
  const double expected_bound = std::sqrt(ay_max / 0.2);

  const QpProblem actual = build_qp(*path_, params, inputs);

  for (std::size_t n = 0; n <= 3; ++n) {
    EXPECT_NEAR(actual.u[v_bound_row(n)], expected_bound, 1e-9) << "step " << n;
  }
  EXPECT_DOUBLE_EQ(actual.u[v_bound_row(4)], v_max);
}

TEST_F(BuildQpTest, SteeringRateIsNotLimitedWhereReferenceVelocityIsZero)
{
  // A step takes no finite time at the reference velocity 0.
  const ReferencePath stopped_path = *make_straight_path(map_, 0.0, 0.0);

  const QpProblem actual = build_qp(stopped_path, make_params(), make_inputs());

  for (std::size_t n = 0; n + 1 < layout.horizon; ++n) {
    EXPECT_EQ(actual.l[layout.rate_row(n)], -std::numeric_limits<double>::infinity());
    EXPECT_EQ(actual.u[layout.rate_row(n)], std::numeric_limits<double>::infinity());
  }
}

TEST_F(BuildQpTest, SteeringRateBoundsAreMaxSteeringRateTimesStepTime)
{
  // The waypoints are 0.5 m apart and the reference velocity is 1 m/s: 0.5 s for each step.
  const double expected = max_steering_rate * 0.5;

  const QpProblem actual = build_qp(*path_, make_params(), make_inputs());

  for (std::size_t n = 0; n + 1 < layout.horizon; ++n) {
    EXPECT_DOUBLE_EQ(actual.l[layout.rate_row(n)], -expected);
    EXPECT_DOUBLE_EQ(actual.u[layout.rate_row(n)], expected);
  }
}

TEST_F(BuildQpTest, ReferenceVelocityAboveVMaxIsLimitedToVMax)
{
  // The reference velocity of the path (3 m/s) is above v_max (2 m/s), so the steps are made for
  // 2 m/s: 0.5 m / 2 m/s = 0.25 s for each step, and the linear cost of v_n is -R[0] * 2.
  const ReferencePath fast_path = *make_straight_path(map_, 3.0, 3.0);
  QpParams params = make_params();
  params.v_max = 2.0;
  const double expected_rate_bound = max_steering_rate * 0.25;
  const double expected_cost = -r_v * 2.0;

  const QpProblem actual = build_qp(fast_path, params, make_inputs());

  for (std::size_t n = 0; n + 1 < layout.horizon; ++n) {
    EXPECT_DOUBLE_EQ(actual.u[layout.rate_row(n)], expected_rate_bound) << "step " << n;
  }
  for (std::size_t n = 0; n < layout.horizon; ++n) {
    EXPECT_DOUBLE_EQ(actual.q[layout.input(n, InputIndex::v)], expected_cost) << "step " << n;
  }
}

TEST_F(BuildQpTest, EachStepUsesReferenceVelocityOfItsWaypoint)
{
  // The reference velocity of the path changes from 1 m/s to 2 m/s in the middle (x = 8 m). The
  // horizon starts at waypoint 8 (x = 7.0), so its first steps are made for 1 m/s and its last
  // ones for 2 m/s: step n uses the waypoint start_wp_id + n.
  const ReferencePath path = *make_straight_path(map_, 1.0, 2.0);
  QpInputs inputs = make_inputs();
  inputs.start_wp_id = 8;
  const double delta_s = 0.5;
  ASSERT_DOUBLE_EQ(path.get_waypoint(inputs.start_wp_id).v_ref, 1.0);
  ASSERT_DOUBLE_EQ(path.get_waypoint(inputs.start_wp_id + horizon - 1).v_ref, 2.0);

  const QpProblem actual = build_qp(path, make_params(), inputs);

  for (int n = 0; n < horizon; ++n) {
    const double v_ref = path.get_waypoint(inputs.start_wp_id + n).v_ref;
    const auto step = static_cast<std::size_t>(n);
    EXPECT_DOUBLE_EQ(actual.q[layout.input(step, InputIndex::v)], -r_v * v_ref) << "step " << n;
    if (n + 1 < horizon) {
      EXPECT_DOUBLE_EQ(actual.u[layout.rate_row(step)], max_steering_rate * (delta_s / v_ref))
        << "step " << n;
    }
  }
}

TEST_F(BuildQpTest, LateralBoundsAreThePathBoundsAndReferenceIsThePath)
{
  // e_y_0 is fixed to the initial state; e_y_1 ... e_y_N are bounded by the path bounds. The
  // target of e_y is 0 (the reference path), so the linear cost of e_y_n is 0 for every step,
  // although the middle of the bounds is not 0.
  QpInputs inputs = make_inputs();
  inputs.initial_state.e_y = 0.3;
  ASSERT_NE(bound_ub + bound_lb, 0.0);

  const QpProblem actual = build_qp(*path_, make_params(), inputs);

  EXPECT_DOUBLE_EQ(actual.l[e_y_bound_row(0)], 0.3);
  EXPECT_DOUBLE_EQ(actual.u[e_y_bound_row(0)], 0.3);
  for (std::size_t n = 1; n <= layout.horizon; ++n) {
    EXPECT_DOUBLE_EQ(actual.l[e_y_bound_row(n)], bound_lb) << "step " << n;
    EXPECT_DOUBLE_EQ(actual.u[e_y_bound_row(n)], bound_ub) << "step " << n;
    EXPECT_DOUBLE_EQ(actual.q[layout.state(n, StateIndex::e_y)], 0.0) << "step " << n;
  }
}

TEST_F(BuildQpTest, ReferenceIsTheMiddleOfTheBoundsWhenFollowingCenterOfDrivableArea)
{
  // The linear cost of e_y_n is -Q[0] * (middle of the bounds) for n = 1 ... N - 1.
  QpParams params = make_params();
  params.follow_center_of_drivable_area = true;
  const double expected_cost = -q_e_y * (bound_ub + bound_lb) / 2;

  const QpProblem actual = build_qp(*path_, params, make_inputs());

  for (std::size_t n = 1; n < layout.horizon; ++n) {
    EXPECT_DOUBLE_EQ(actual.q[layout.state(n, StateIndex::e_y)], expected_cost) << "step " << n;
  }
}

TEST_F(BuildQpTest, MaxKappaPredLooksBeyondHorizon)
{
  // Mpc passes more predicted values than the horizon after a longer horizon; with
  // use_max_kappa_pred, a curvature after the horizon limits every step.
  QpParams params = make_params();
  params.use_max_kappa_pred = true;
  QpInputs inputs = make_inputs();
  inputs.kappa_pred.push_back(0.0);
  inputs.kappa_pred.push_back(0.2);
  const double expected_bound = std::sqrt(ay_max / 0.2);

  const QpProblem actual = build_qp(*path_, params, inputs);

  for (std::size_t n = 0; n < layout.horizon; ++n) {
    EXPECT_NEAR(actual.u[v_bound_row(n)], expected_bound, 1e-9) << "step " << n;
  }
}

TEST_F(BuildQpTest, InputLowerBoundsAreZeroSpeedAndMinusKappaMax)
{
  const QpParams params = make_params();

  const QpProblem actual = build_qp(*path_, params, make_inputs());

  for (std::size_t n = 0; n < layout.horizon; ++n) {
    EXPECT_DOUBLE_EQ(actual.l[v_bound_row(n)], 0.0) << "step " << n;
    EXPECT_DOUBLE_EQ(actual.l[kappa_bound_row(n)], -params.kappa_max) << "step " << n;
    EXPECT_DOUBLE_EQ(actual.u[kappa_bound_row(n)], params.kappa_max) << "step " << n;
  }
}

TEST_F(BuildQpTest, DynamicsRowsAreEqualitiesStartingFromInitialState)
{
  // l = u for the dynamics rows, and the first 3 rows fix the initial state: -x_0 = -x0.
  QpInputs inputs = make_inputs();
  inputs.initial_state = {0.3, -0.1, 0.5};

  const QpProblem actual = build_qp(*path_, make_params(), inputs);

  for (std::size_t i = 0; i < layout.n_state_variables(); ++i) {
    EXPECT_DOUBLE_EQ(actual.l[i], actual.u[i]) << "row " << i;
  }
  EXPECT_DOUBLE_EQ(actual.l[0], -0.3);
  EXPECT_DOUBLE_EQ(actual.l[1], 0.1);
  EXPECT_DOUBLE_EQ(actual.l[2], -0.5);
}

TEST_F(BuildQpTest, DynamicsRowsHoldModelLinearizedOnStraightPath)
{
  // The waypoints of the straight path are 0.5 m apart, with the reference velocity 1 m/s and
  // zero curvature.
  const double v_ref = 1.0;
  const double kappa_ref = 0.0;
  const double delta_s = 0.5;

  const QpProblem actual = build_qp(*path_, make_params(), make_inputs());

  for (std::size_t n = 0; n < layout.horizon; ++n) {
    expect_dynamics_of_step(actual, n, v_ref, kappa_ref, delta_s);
  }
}

TEST_F(BuildQpTest, DynamicsRowsHoldModelLinearizedAtCurvatureOfEachWaypoint)
{
  // On the circle, each step is linearized at the curvature of its waypoint and the distance to
  // the next waypoint; the terms with the curvature are not zero.
  const OccupancyGridMap map = test::make_open_map();
  const ReferencePath circle = *test::make_circle_path(map);
  const QpInputs inputs = make_inputs();
  const double v_ref = 1.0;

  const QpProblem actual = build_qp(circle, make_params(), inputs);

  for (int n = 0; n < horizon; ++n) {
    const Waypoint & wp = circle.get_waypoint(inputs.start_wp_id + n);
    const Waypoint & next = circle.get_waypoint(inputs.start_wp_id + n + 1);
    ASSERT_GT(std::abs(wp.kappa), 0.1);
    expect_dynamics_of_step(
      actual, static_cast<std::size_t>(n), v_ref, wp.kappa,
      std::hypot(next.x - wp.x, next.y - wp.y));
  }
}

TEST_F(BuildQpTest, InitialStateRowsAreMinusIdentity)
{
  const QpProblem actual = build_qp(*path_, make_params(), make_inputs());

  for (std::size_t i = 0; i < n_states; ++i) {
    EXPECT_DOUBLE_EQ(entry(actual.a, layout.dynamics_row(0, i), layout.state(0, i)), -1.0)
      << "state " << i;
  }
}

TEST_F(BuildQpTest, BoundRowsAreIdentityOfAllVariables)
{
  // The rows of the state and input bounds select one variable each.
  const QpProblem actual = build_qp(*path_, make_params(), make_inputs());

  for (std::size_t i = 0; i < layout.n_variables(); ++i) {
    EXPECT_DOUBLE_EQ(entry(actual.a, layout.bound_row(i), i), 1.0) << "variable " << i;
  }
}

TEST_F(BuildQpTest, SteeringRateRowsAreDifferencesOfConsecutiveCurvatures)
{
  // Row n is kappa_{n+1} - kappa_n.
  const QpProblem actual = build_qp(*path_, make_params(), make_inputs());

  for (std::size_t n = 0; n + 1 < layout.horizon; ++n) {
    const std::size_t row = layout.rate_row(n);
    EXPECT_DOUBLE_EQ(entry(actual.a, row, layout.input(n, InputIndex::kappa)), -1.0);
    EXPECT_DOUBLE_EQ(entry(actual.a, row, layout.input(n + 1, InputIndex::kappa)), 1.0);
  }
}

TEST_F(BuildQpTest, ConstraintMatrixHasNoOtherEntries)
{
  // Dynamics: 9 A + 6 B entries per step, of which the zeros are not stored, and -1 for each
  // state; bounds: 1 per variable; steering rate: 2 per row. On the straight path (kappa_ref = 0)
  // the stored entries of a step are a[0][0], a[0][1], a[1][1], a[2][2], b[1][1], b[2][0].
  const std::size_t expected_entries = 6 * layout.horizon + layout.n_state_variables() +
                                       layout.n_variables() + 2 * (layout.horizon - 1);

  const QpProblem actual = build_qp(*path_, make_params(), make_inputs());

  EXPECT_EQ(actual.a.values.size(), expected_entries);
}

TEST_F(BuildQpTest, CostWeightsAreStateTerminalAndInputWeights)
{
  // P = diag(Q x N, QN, R x N). With the center of the drivable area as the target, the linear
  // cost of the terminal e_y is -QN[0] * (middle of the last bounds).
  QpParams params = make_params();
  params.follow_center_of_drivable_area = true;
  std::vector<double> expected_diagonal;
  for (int n = 0; n < horizon; ++n) {
    expected_diagonal.insert(expected_diagonal.end(), params.q.begin(), params.q.end());
  }
  expected_diagonal.insert(expected_diagonal.end(), params.qn.begin(), params.qn.end());
  for (int n = 0; n < horizon; ++n) {
    expected_diagonal.insert(expected_diagonal.end(), params.r.begin(), params.r.end());
  }
  const double expected_terminal_cost = -qn_e_y * (bound_ub + bound_lb) / 2;

  const QpProblem actual = build_qp(*path_, params, make_inputs());

  EXPECT_EQ(diagonal(actual.p), expected_diagonal);
  EXPECT_DOUBLE_EQ(actual.q[layout.state(layout.horizon, StateIndex::e_y)], expected_terminal_cost);
}

TEST_F(BuildQpTest, LinearCostOfInputsIsMinusWeightTimesReference)
{
  // The references of the inputs of step n are the velocity and the curvature of its waypoint.
  // On the circle the reference curvature is not zero.
  const OccupancyGridMap map = test::make_open_map();
  const ReferencePath circle = *test::make_circle_path(map);
  const QpInputs inputs = make_inputs();

  const QpProblem actual = build_qp(circle, make_params(), inputs);

  for (int n = 0; n < horizon; ++n) {
    const Waypoint & wp = circle.get_waypoint(inputs.start_wp_id + n);
    const auto step = static_cast<std::size_t>(n);
    ASSERT_GT(std::abs(wp.kappa), 0.1);
    EXPECT_DOUBLE_EQ(actual.q[layout.input(step, InputIndex::v)], -r_v * wp.v_ref) << "step " << n;
    EXPECT_DOUBLE_EQ(actual.q[layout.input(step, InputIndex::kappa)], -r_kappa * wp.kappa)
      << "step " << n;
  }
}

TEST_F(BuildQpTest, PathBoundsOfOtherLengthThrow)
{
  QpInputs inputs = make_inputs();
  inputs.path_bounds.ub.pop_back();
  inputs.path_bounds.lb.pop_back();

  EXPECT_THROW(build_qp(*path_, make_params(), inputs), std::logic_error);
}

TEST_F(BuildQpTest, LowerPathBoundsOfOtherLengthThrow)
{
  QpInputs inputs = make_inputs();
  inputs.path_bounds.lb.pop_back();

  EXPECT_THROW(build_qp(*path_, make_params(), inputs), std::logic_error);
}

TEST_F(BuildQpTest, PredictedCurvatureShorterThanHorizonThrows)
{
  QpInputs inputs = make_inputs();
  inputs.kappa_pred.pop_back();

  EXPECT_THROW(build_qp(*path_, make_params(), inputs), std::logic_error);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros

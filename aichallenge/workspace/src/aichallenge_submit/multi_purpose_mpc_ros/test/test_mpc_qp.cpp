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
// Path bounds of e_y for every step.
constexpr double bound_ub = 1.0;
constexpr double bound_lb = -0.5;

// First rows of the blocks of l and u (layout in mpc_qp.hpp): dynamics 3 (N + 1), state bounds
// 3 (N + 1), input bounds 2 N and steering rate N - 1.
constexpr std::size_t state_bounds_begin = n_states * (horizon + 1);
constexpr std::size_t input_bounds_begin = 2 * n_states * (horizon + 1);
constexpr std::size_t rate_bounds_begin = input_bounds_begin + n_inputs * horizon;

QpParams make_params()
{
  QpParams p;
  p.q = {q_e_y, 90000000.0, 100000.0};
  p.r = {100000.0, 0.0};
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

  EXPECT_DOUBLE_EQ(actual.u[input_bounds_begin], v_max);
  EXPECT_NEAR(actual.u[input_bounds_begin + n_inputs * 1], expected_v1_bound, 1e-9);
  EXPECT_DOUBLE_EQ(actual.u[input_bounds_begin + n_inputs * 2], v_max);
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

  for (int n = 0; n <= 3; ++n) {
    EXPECT_NEAR(actual.u[input_bounds_begin + n_inputs * n], expected_bound, 1e-9) << "step " << n;
  }
  EXPECT_DOUBLE_EQ(actual.u[input_bounds_begin + n_inputs * 4], v_max);
}

TEST_F(BuildQpTest, SteeringRateIsNotLimitedWhereReferenceVelocityIsZero)
{
  // A step takes no finite time at the reference velocity 0.
  const ReferencePath stopped_path = *make_straight_path(map_, 0.0, 0.0);

  const QpProblem actual = build_qp(stopped_path, make_params(), make_inputs());

  for (int i = 0; i < horizon - 1; ++i) {
    EXPECT_EQ(actual.l[rate_bounds_begin + i], -std::numeric_limits<double>::infinity());
    EXPECT_EQ(actual.u[rate_bounds_begin + i], std::numeric_limits<double>::infinity());
  }
}

TEST_F(BuildQpTest, SteeringRateBoundsAreMaxSteeringRateTimesStepTime)
{
  // The waypoints are 0.5 m apart and the reference velocity is 1 m/s: 0.5 s for each step.
  const double expected = max_steering_rate * 0.5;

  const QpProblem actual = build_qp(*path_, make_params(), make_inputs());

  for (int i = 0; i < horizon - 1; ++i) {
    EXPECT_DOUBLE_EQ(actual.l[rate_bounds_begin + i], -expected);
    EXPECT_DOUBLE_EQ(actual.u[rate_bounds_begin + i], expected);
  }
}

TEST_F(BuildQpTest, LateralBoundsAreThePathBoundsAndReferenceIsTheirMiddle)
{
  // e_y_0 is fixed to the initial state; e_y_1 ... e_y_N are bounded by the path bounds, and the
  // linear cost of e_y_n is -Q[0] * (middle of the bounds) for n = 1 ... N - 1.
  QpInputs inputs = make_inputs();
  inputs.initial_state.e_y = 0.3;
  const double expected_cost = -q_e_y * (bound_ub + bound_lb) / 2;

  const QpProblem actual = build_qp(*path_, make_params(), inputs);

  EXPECT_DOUBLE_EQ(actual.l[state_bounds_begin], 0.3);
  EXPECT_DOUBLE_EQ(actual.u[state_bounds_begin], 0.3);
  for (int n = 1; n <= horizon; ++n) {
    EXPECT_DOUBLE_EQ(actual.l[state_bounds_begin + n_states * n], bound_lb) << "step " << n;
    EXPECT_DOUBLE_EQ(actual.u[state_bounds_begin + n_states * n], bound_ub) << "step " << n;
  }
  for (int n = 1; n < horizon; ++n) {
    EXPECT_DOUBLE_EQ(actual.q[n_states * n], expected_cost) << "step " << n;
  }
}

TEST_F(BuildQpTest, MaxKappaPredLooksBeyondHorizon)
{
  // MpcSolver passes more predicted values than the horizon after a longer horizon; with
  // use_max_kappa_pred, a curvature after the horizon limits every step.
  QpParams params = make_params();
  params.use_max_kappa_pred = true;
  QpInputs inputs = make_inputs();
  inputs.kappa_pred.push_back(0.0);
  inputs.kappa_pred.push_back(0.2);
  const double expected_bound = std::sqrt(ay_max / 0.2);

  const QpProblem actual = build_qp(*path_, params, inputs);

  for (int n = 0; n < horizon; ++n) {
    EXPECT_NEAR(actual.u[input_bounds_begin + n_inputs * n], expected_bound, 1e-9) << "step " << n;
  }
}

TEST_F(BuildQpTest, InputLowerBoundsAreZeroSpeedAndMinusKappaMax)
{
  const QpParams params = make_params();

  const QpProblem actual = build_qp(*path_, params, make_inputs());

  for (int n = 0; n < horizon; ++n) {
    EXPECT_DOUBLE_EQ(actual.l[input_bounds_begin + n_inputs * n], 0.0) << "step " << n;
    EXPECT_DOUBLE_EQ(actual.l[input_bounds_begin + n_inputs * n + 1], -params.kappa_max)
      << "step " << n;
    EXPECT_DOUBLE_EQ(actual.u[input_bounds_begin + n_inputs * n + 1], params.kappa_max)
      << "step " << n;
  }
}

TEST_F(BuildQpTest, DynamicsRowsAreEqualitiesStartingFromInitialState)
{
  // l = u for the dynamics rows, and the first 3 rows fix the initial state: -x_0 = -x0.
  QpInputs inputs = make_inputs();
  inputs.initial_state = {0.3, -0.1, 0.5};

  const QpProblem actual = build_qp(*path_, make_params(), inputs);

  for (std::size_t i = 0; i < state_bounds_begin; ++i) {
    EXPECT_DOUBLE_EQ(actual.l[i], actual.u[i]) << "row " << i;
  }
  EXPECT_DOUBLE_EQ(actual.l[0], -0.3);
  EXPECT_DOUBLE_EQ(actual.l[1], 0.1);
  EXPECT_DOUBLE_EQ(actual.l[2], -0.5);
}

TEST_F(BuildQpTest, CostWeightsAreStateTerminalAndInputWeights)
{
  // P = diag(Q x N, QN, R x N); R[1] = 0 is not stored, so its diagonal is 0. The linear cost of
  // the terminal e_y is -QN[0] * (middle of the last bounds).
  const QpParams params = make_params();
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
  EXPECT_DOUBLE_EQ(actual.q[n_states * horizon], expected_terminal_cost);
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

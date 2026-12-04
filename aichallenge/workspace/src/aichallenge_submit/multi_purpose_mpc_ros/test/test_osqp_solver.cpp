#include "osqp_solver.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
constexpr double inf = std::numeric_limits<double>::infinity();

// One-variable problem min x^2 - 2x = (x - 1)^2 - 1 (P = 2, q = -2) with the constraint
// l <= x <= u given by each test.
QpProblem make_one_variable_problem(
  const std::vector<MatrixEntry> & constraint_rows, const std::vector<double> & l,
  const std::vector<double> & u)
{
  QpProblem problem;
  problem.p = make_csc_matrix(1, 1, {{0, 0, 2.0}});
  problem.q = {-2.0};
  problem.a = make_csc_matrix(static_cast<int>(l.size()), 1, constraint_rows);
  problem.l = l;
  problem.u = u;
  return problem;
}

const std::vector<MatrixEntry> single_constraint_on_x{{0, 0, 1.0}};
const std::vector<MatrixEntry> two_constraints_on_x{{0, 0, 1.0}, {1, 0, 1.0}};

TEST(OsqpSolver, CscMatrixDropsZerosSortsRowsAndSumsDuplicates)
{
  // [[1, 0], [2, 3 + 1]] in arbitrary order, with an explicit zero and a duplicate entry.
  const std::vector<MatrixEntry> unordered_entries{
    {1, 0, 2.0}, {0, 0, 1.0}, {0, 1, 0.0}, {1, 1, 3.0}, {1, 1, 1.0}};
  const std::vector<double> expected_values{1.0, 2.0, 4.0};
  const std::vector<int> expected_rows{0, 1, 1};
  const std::vector<int> expected_col_pointers{0, 2, 3};

  const CscMatrix actual = make_csc_matrix(2, 2, unordered_entries);

  EXPECT_EQ(actual.values, expected_values);
  EXPECT_EQ(actual.row_indices, expected_rows);
  EXPECT_EQ(actual.col_pointers, expected_col_pointers);
}

TEST(OsqpSolver, CscMatrixRejectsEntryOutOfRange)
{
  const std::vector<MatrixEntry> entry_in_third_row{{2, 0, 1.0}};

  EXPECT_THROW(make_csc_matrix(2, 2, entry_in_third_row), std::out_of_range);
}

TEST(OsqpSolver, SolvesBoxConstrainedQuadratic)
{
  // The unconstrained minimum x = 1 is outside 0 <= x <= 0.5, so x = 0.5.
  const QpProblem problem = make_one_variable_problem(single_constraint_on_x, {0.0}, {0.5});
  const double expected_x = 0.5;

  const QpSolution actual = solve_qp(problem);

  ASSERT_TRUE(actual.has_solution);
  EXPECT_FALSE(actual.inaccurate);
  ASSERT_EQ(actual.x.size(), 1U);
  EXPECT_NEAR(actual.x[0], expected_x, 1e-3);
}

TEST(OsqpSolver, SolutionWithoutConvergenceIsReturnedAsInaccurate)
{
  // One iteration is not enough to converge; the iterate is returned as the solution.
  const QpProblem problem = make_one_variable_problem(single_constraint_on_x, {0.0}, {0.5});
  const int max_iterations = 1;

  const QpSolution actual = solve_qp(problem, max_iterations);

  ASSERT_TRUE(actual.has_solution);
  EXPECT_TRUE(actual.inaccurate);
  EXPECT_EQ(actual.x.size(), 1U);
}

TEST(OsqpSolver, PrimalInfeasibleProblemHasNoSolution)
{
  // x >= 1 and x <= 0 cannot hold at the same time.
  const QpProblem problem =
    make_one_variable_problem(two_constraints_on_x, {1.0, -inf}, {inf, 0.0});

  const QpSolution actual = solve_qp(problem);

  EXPECT_FALSE(actual.has_solution);
  EXPECT_TRUE(actual.x.empty());
}

TEST(OsqpSolver, LowerBoundAboveUpperBoundIsReturnedAsFailure)
{
  // OSQP rejects l > u in the setup; the failure is returned instead of being thrown.
  const QpProblem problem = make_one_variable_problem(single_constraint_on_x, {1.0}, {0.0});

  const QpSolution actual = solve_qp(problem);

  EXPECT_TRUE(actual.failed);
  EXPECT_FALSE(actual.has_solution);
  EXPECT_TRUE(actual.x.empty());
  EXPECT_NE(actual.status_text.find("setup"), std::string::npos);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros

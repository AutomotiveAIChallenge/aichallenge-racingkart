#ifndef OSQP_SOLVER_HPP_
#define OSQP_SOLVER_HPP_

// Thin wrapper of the OSQP C API (core, independent of the MPC): CSC matrices and solve_qp(),
// which solves a QP with the same settings as the Python implementation.

#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{

struct MatrixEntry
{
  int row{0};
  int col{0};
  double value{0.0};
};

// Compressed sparse column matrix with sorted row indices and without explicit zeros
// (the form scipy passes to OSQP).
struct CscMatrix
{
  int rows{0};
  int cols{0};
  std::vector<double> values;
  std::vector<int> row_indices;
  std::vector<int> col_pointers;
};

// Builds a CSC matrix from the entries. Zero entries are dropped, as scipy does when it converts
// a dense matrix or adds sparse matrices.
CscMatrix make_csc_matrix(int rows, int cols, std::vector<MatrixEntry> entries);

// min 1/2 x'Px + q'x  s.t.  l <= Ax <= u  (P is upper triangular)
struct QpProblem
{
  CscMatrix p;
  std::vector<double> q;
  CscMatrix a;
  std::vector<double> l;
  std::vector<double> u;
};

struct QpSolution
{
  int status{0};
  std::string status_text;
  // false when the problem is primal or dual infeasible, or when OSQP failed. In that case the
  // Python binding returns None for x.
  bool has_solution{false};
  // true when x is used although OSQP did not converge to its tolerances (e.g. "solved
  // inaccurate" after the maximum number of iterations).
  bool inaccurate{false};
  // true when OSQP failed to set up or to run (e.g. NaN in the problem or l > u). status_text
  // tells which.
  bool failed{false};
  std::vector<double> x;
};

// Sets up a new OSQP workspace with the default settings (verbose off) and solves the problem,
// like osqp.OSQP().setup(...).solve() in Python. Infinite bounds are clipped to OSQP_INFTY.
// A failure of OSQP is returned in the solution (failed) instead of being thrown.
QpSolution solve_qp(const QpProblem & problem);

}  // namespace multi_purpose_mpc_ros

#endif  // OSQP_SOLVER_HPP_

#include "osqp_solver.hpp"

#include <osqp.h>

#include <algorithm>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace multi_purpose_mpc_ros
{
namespace
{
// A CscMatrix converted to the types of OSQP (c_float, c_int). `matrix` points to the vectors of
// this object. OSQP copies the data in osqp_setup.
struct CscView
{
  explicit CscView(const CscMatrix & m)
  : values(m.values.begin(), m.values.end()),
    row_indices(m.row_indices.begin(), m.row_indices.end()),
    col_pointers(m.col_pointers.begin(), m.col_pointers.end())
  {
    matrix.nzmax = static_cast<c_int>(values.size());
    matrix.m = m.rows;
    matrix.n = m.cols;
    matrix.p = col_pointers.data();
    matrix.i = row_indices.data();
    matrix.x = values.data();
    matrix.nz = -1;
  }
  std::vector<c_float> values;
  std::vector<c_int> row_indices;
  std::vector<c_int> col_pointers;
  csc matrix{};
};

bool has_solution(const c_int status)
{
  return status != OSQP_PRIMAL_INFEASIBLE && status != OSQP_PRIMAL_INFEASIBLE_INACCURATE &&
         status != OSQP_DUAL_INFEASIBLE && status != OSQP_DUAL_INFEASIBLE_INACCURATE;
}
}  // namespace

CscMatrix make_csc_matrix(const int rows, const int cols, std::vector<MatrixEntry> entries)
{
  entries.erase(
    std::remove_if(
      entries.begin(), entries.end(), [](const MatrixEntry & e) { return e.value == 0.0; }),
    entries.end());
  std::sort(entries.begin(), entries.end(), [](const MatrixEntry & a, const MatrixEntry & b) {
    return a.col != b.col ? a.col < b.col : a.row < b.row;
  });

  CscMatrix m;
  m.rows = rows;
  m.cols = cols;
  m.col_pointers.assign(static_cast<std::size_t>(cols) + 1, 0);
  for (std::size_t k = 0; k < entries.size(); ++k) {
    const MatrixEntry & e = entries[k];
    if (e.row < 0 || e.row >= rows || e.col < 0 || e.col >= cols) {
      throw std::out_of_range("matrix entry is out of range");
    }
    if (k > 0 && entries[k - 1].row == e.row && entries[k - 1].col == e.col) {
      // Another entry at the same row and column: add it to the value.
      m.values.back() += e.value;
      continue;
    }
    m.values.push_back(e.value);
    m.row_indices.push_back(e.row);
    ++m.col_pointers[static_cast<std::size_t>(e.col) + 1];
  }
  for (std::size_t c = 0; c < static_cast<std::size_t>(cols); ++c) {
    m.col_pointers[c + 1] += m.col_pointers[c];
  }
  return m;
}

QpSolution solve_qp(const QpProblem & problem, const std::optional<int> & max_iterations)
{
  CscView p(problem.p);
  CscView a(problem.a);
  std::vector<c_float> q(problem.q.begin(), problem.q.end());
  std::vector<c_float> l(problem.l.size());
  std::vector<c_float> u(problem.u.size());
  std::transform(problem.l.begin(), problem.l.end(), l.begin(), [](double v) {
    return std::max(v, -OSQP_INFTY);
  });
  std::transform(problem.u.begin(), problem.u.end(), u.begin(), [](double v) {
    return std::min(v, OSQP_INFTY);
  });

  OSQPData data{};
  data.n = problem.p.cols;
  data.m = problem.a.rows;
  data.P = &p.matrix;
  data.A = &a.matrix;
  data.q = q.data();
  data.l = l.data();
  data.u = u.data();

  OSQPSettings settings{};
  osqp_set_default_settings(&settings);
  settings.verbose = 0;
  if (max_iterations) {
    settings.max_iter = *max_iterations;
  }

  QpSolution solution;
  // osqp_setup() allocates the workspace of OSQP. It is freed with osqp_cleanup() before each
  // return below.
  OSQPWorkspace * work = nullptr;
  const c_int setup_error = osqp_setup(&work, &data, &settings);
  if (setup_error != 0) {
    solution.failed = true;
    solution.status_text = "OSQP setup error " + std::to_string(setup_error);
    if (work != nullptr) {
      osqp_cleanup(work);
    }
    return solution;
  }
  const c_int solve_error = osqp_solve(work);
  if (solve_error != 0) {
    solution.failed = true;
    solution.status_text = "OSQP solve error " + std::to_string(solve_error);
    osqp_cleanup(work);
    return solution;
  }

  solution.status = static_cast<int>(work->info->status_val);
  solution.status_text = work->info->status;
  solution.has_solution = has_solution(work->info->status_val);
  solution.inaccurate = solution.has_solution && work->info->status_val != OSQP_SOLVED;
  if (solution.has_solution) {
    solution.x.assign(work->solution->x, work->solution->x + data.n);
  }
  osqp_cleanup(work);
  return solution;
}

}  // namespace multi_purpose_mpc_ros

import numpy as np
import osqp

# Statuses for which OSQP has no primal solution.
_INFEASIBLE_STATUSES = {
    osqp.SolverStatus.OSQP_PRIMAL_INFEASIBLE,
    osqp.SolverStatus.OSQP_PRIMAL_INFEASIBLE_INACCURATE,
    osqp.SolverStatus.OSQP_DUAL_INFEASIBLE,
    osqp.SolverStatus.OSQP_DUAL_INFEASIBLE_INACCURATE,
}


def kmh_to_m_per_sec(kmh: float) -> float:
    return kmh / 3.6


def solve_osqp(problem: osqp.OSQP) -> np.ndarray:
    """Solve the problem and return the primal solution x, filled with None if infeasible.

    OSQP fills x with OSQP_NAN when there is no solution, but OSQP_NAN is defined as
    ((OSQPFloat)0x7fc00000UL), which is 2143289344.0 rather than NaN
    (https://github.com/osqp/osqp/issues/242). osqp 0.6 hid it by returning None for each
    element for the infeasible statuses, while osqp 1.x returns x as it is. The callers
    detect a failure by the None elements, so keep that convention here.
    """
    result = problem.solve()
    if result.info.status_val in _INFEASIBLE_STATUSES:
        return np.full(len(result.x), None)
    return result.x

"""Controller Lab U6 (advanced/controllers/qp.py; DESIGN §2): the own dense ADMM QP solver in the OSQP form.

Checked against independent references: scipy.optimize.minimize(SLSQP) on random QPs, scipy.optimize.lsq_linear on box-constrained
least squares, the three-step OSQP iteration written out here (the solver runs a fused form), and the infeasibility certificates on
problems whose infeasibility is known by construction."""
import math

import numpy as np
import pytest
from scipy.optimize import lsq_linear, minimize

from marine_sat_sim.advanced.controllers import qp as QP

TIGHT = QP.QPSettings(eps_abs=1e-10, eps_rel=1e-10, max_iter=200000)
OBJ_REL = 1e-6
VIOLATION = 1e-6


def _random_qp(rng, n, m, semidefinite=False, equality=True):
    M = rng.standard_normal((n, n))
    P = M[:, :n-1]@M[:, :n-1].T if semidefinite else M@M.T+.1*np.eye(n)
    q = rng.standard_normal(n)
    A = rng.standard_normal((m, n))
    x0 = rng.standard_normal(n)                                  # a feasible point by construction
    Ax0 = A@x0
    l, u = Ax0-rng.uniform(.05, 1., m), Ax0+rng.uniform(.05, 1., m)
    l[rng.random(m) < .2] = -np.inf
    u[rng.random(m) < .2] = np.inf
    if equality:
        eq = rng.random(m) < .15
        l[eq] = u[eq] = Ax0[eq]
    return P, q, A, l, u, x0


def _slsqp(P, q, A, l, u, x0):
    cons = []
    for i in range(A.shape[0]):
        a = A[i]
        if l[i] == u[i]:
            cons.append(dict(type='eq', fun=lambda x, a=a, b=l[i]: a@x-b, jac=lambda x, a=a: a))
            continue
        if np.isfinite(l[i]):
            cons.append(dict(type='ineq', fun=lambda x, a=a, b=l[i]: a@x-b, jac=lambda x, a=a: a))
        if np.isfinite(u[i]):
            cons.append(dict(type='ineq', fun=lambda x, a=a, b=u[i]: b-a@x, jac=lambda x, a=a: -a))
    res = minimize(lambda x: .5*x@P@x+q@x, x0, jac=lambda x: P@x+q, constraints=cons, method='SLSQP',
                   options=dict(ftol=1e-15, maxiter=2000))
    return res


def _violation(A, l, u, x):
    Ax = A@x
    return float(max(np.max(np.maximum(l-Ax, 0.), initial=0.), np.max(np.maximum(Ax-u, 0.), initial=0.)))


@pytest.mark.parametrize('seed', range(6))
def test_random_qps_match_slsqp_objective_within_1e_6(seed, record_property):
    rng = np.random.default_rng(1000+seed)
    worst, compared = 0., 0
    for trial in range(8):
        n, m = int(rng.integers(2, 12)), int(rng.integers(1, 16))
        P, q, A, l, u, x0 = _random_qp(rng, n, m, semidefinite=(trial % 3 == 0))
        res = QP.solve_qp(P, q, A, l, u, TIGHT)
        assert res.status == QP.SOLVED and res.solved
        assert _violation(A, l, u, res.x) <= VIOLATION
        assert res.objective == pytest.approx(.5*res.x@P@res.x+q@res.x, rel=1e-15, abs=1e-15)
        ref = _slsqp(P, q, A, l, u, x0)
        if _violation(A, l, u, ref.x) > 1e-8:                   # SLSQP did not reach a feasible point: not a reference
            continue
        rel = abs(res.objective-ref.fun)/max(1., abs(ref.fun))
        assert rel <= OBJ_REL, (seed, trial, res.objective, ref.fun)
        worst, compared = max(worst, rel), compared+1
    assert compared >= 4
    record_property('worst_rel_objective_vs_slsqp', worst)


@pytest.mark.parametrize('seed', range(4))
def test_box_least_squares_match_lsq_linear(seed):
    """min 1/2 |C x - d|^2, lb <= x <= ub  ==  QP with P = C'C, q = -C'd, A = I (objective offset 1/2 |d|^2)."""
    rng = np.random.default_rng(2000+seed)
    for _ in range(5):
        k, n = int(rng.integers(3, 15)), int(rng.integers(2, 10))
        C, d = rng.standard_normal((k, n)), 3*rng.standard_normal(k)
        lb, ub = -rng.uniform(.1, 1., n), rng.uniform(.1, 1., n)
        lb[rng.random(n) < .2] = -np.inf
        ref = lsq_linear(C, d, bounds=(lb, ub), method='bvls', tol=1e-14)
        res = QP.solve_qp(C.T@C, -C.T@d, np.eye(n), lb, ub, TIGHT)
        assert res.solved and _violation(np.eye(n), lb, ub, res.x) <= VIOLATION
        cost = res.objective+.5*d@d
        assert abs(cost-ref.cost)/max(1., ref.cost) <= OBJ_REL
        assert cost <= ref.cost+1e-8*max(1., ref.cost)


def _three_step(P, q, A, l, u, s, iters, rho):
    """OSQP Algorithm 1 written out (no scaling, fixed rho, inequality rows only): the reference for the fused recursion."""
    n, m = P.shape[0], A.shape[0]
    K = P+s.sigma*np.eye(n)+rho*A.T@A
    x, z, y = np.zeros(n), np.clip(np.zeros(m), l, u), np.zeros(m)
    for _ in range(iters):
        xt = np.linalg.solve(K, s.sigma*x-q+A.T@(rho*z-y))
        zt = A@xt
        xn = s.alpha*xt+(1-s.alpha)*x
        zn = np.clip(s.alpha*zt+(1-s.alpha)*z+y/rho, l, u)
        y = y+rho*(s.alpha*zt+(1-s.alpha)*z-zn)
        x, z = xn, zn
    return x, z, y


def test_fused_iteration_equals_the_three_step_osqp_iteration():
    rng = np.random.default_rng(7)
    P, q, A, l, u, _ = _random_qp(rng, 6, 9, equality=False)
    l[~np.isfinite(l)] = -5.; u[~np.isfinite(u)] = 5.                     # all rows inequality: one rho
    s = QP.QPSettings(scaling=0, adaptive_rho=False, eps_abs=1e-14, eps_rel=1e-14, check_every=1, adaptive_interval=1)
    for iters in (1, 7, 40):
        res = QP.ADMMSolver(P, A, s).solve(q, l, u, max_iter=iters)
        x, z, y = _three_step(P, q, A, l, u, s, iters, s.rho)
        assert res.iterations == iters
        assert np.allclose(res.x, x, rtol=0, atol=1e-10*max(1., np.abs(x).max()))
        assert np.allclose(res.z, z, rtol=0, atol=1e-10*max(1., np.abs(z).max()))
        assert np.allclose(res.y, y, rtol=0, atol=1e-10*max(1., np.abs(y).max()))


def test_primal_infeasible_certificate():
    P = np.eye(2); q = np.zeros(2)
    A = np.array([[1., 0.], [1., 0.], [0., 1.]])
    l = np.array([1., -np.inf, -1.]); u = np.array([np.inf, 0., 1.])     # x0 >= 1 and x0 <= 0
    res = QP.solve_qp(P, q, A, l, u)
    assert res.status == QP.PRIMAL_INFEASIBLE and not res.solved


def test_dual_infeasible_certificate():
    P = np.zeros((2, 2)); q = np.array([-1., 0.])
    A = np.array([[1., 0.], [0., 1.]]); l = np.array([0., -1.]); u = np.array([np.inf, 1.])   # x0 unbounded above, cost -x0
    res = QP.solve_qp(P, q, A, l, u)
    assert res.status == QP.DUAL_INFEASIBLE and not res.solved


def test_iteration_cap_is_reported_not_solved():
    rng = np.random.default_rng(3)
    P, q, A, l, u, _ = _random_qp(rng, 8, 10)
    res = QP.solve_qp(P, q, A, l, u, max_iter=1)
    assert res.status == QP.MAX_ITER and not res.solved and res.iterations == 1
    assert res.residual_ratio > 1.


def test_one_factorisation_set_reused_and_warm_start():
    rng = np.random.default_rng(11)
    P, q, A, l, u, _ = _random_qp(rng, 10, 14, equality=False)
    S = QP.ADMMSolver(P, A, QP.QPSettings(eps_abs=1e-8, eps_rel=1e-8, max_iter=50000))
    S.prepare(l, u)
    n_fact = S.factorizations
    assert n_fact == S.ladder_size and S.ladder_size > 1

    for k in range(6):                                                  # q, l, u change; the row-type pattern does not
        dq = .1*rng.standard_normal(10); shift = .05*rng.standard_normal(14)
        res = S.solve(q+dq, l+shift, u+shift)
        assert res.solved

    assert S.factorizations == n_fact                                     # no factorisation inside solve
    cold = S.solve(q, l, u)
    S.reset_rho()
    warm = S.solve(q, l, u, x=cold.x, z=cold.z, y=cold.y)
    assert warm.solved and warm.iterations <= S.settings.check_every
    assert np.allclose(warm.x, cold.x, rtol=0, atol=1e-6)
    fixed = QP.ADMMSolver(P, A, QP.QPSettings(adaptive_rho=False))
    fixed.solve(q, l, u); fixed.solve(q+.1, l, u)
    assert fixed.factorizations == 1
    l2 = l.copy(); l2[0] = u[0]                                           # an equality row: a new pattern refactorises
    S.solve(q, l2, u)
    assert S.factorizations == 2*n_fact


def test_deterministic_and_inputs_untouched():
    rng = np.random.default_rng(5)
    P, q, A, l, u, _ = _random_qp(rng, 7, 9)
    copies = [a.copy() for a in (P, q, A, l, u)]
    a, b = QP.solve_qp(P, q, A, l, u), QP.solve_qp(P, q, A, l, u)
    assert np.array_equal(a.x, b.x) and np.array_equal(a.y, b.y) and a.iterations == b.iterations
    assert all(np.array_equal(c, o) for c, o in zip(copies, (P, q, A, l, u)))


@pytest.mark.parametrize('bad', [dict(rho=0.), dict(rho=1e9), dict(sigma=-1.), dict(alpha=2.), dict(max_iter=0), dict(check_every=0),
                                 dict(eps_abs=0., eps_rel=0.), dict(eps_abs=math.nan), dict(adaptive_interval=7, check_every=5),
                                 dict(adaptive_tolerance=1.)])
def test_settings_validation(bad):
    with pytest.raises(ValueError):
        QP.QPSettings(**bad)


def test_input_validation():
    P = np.eye(2); A = np.eye(2)
    with pytest.raises(ValueError, match='symmetric'):
        QP.ADMMSolver(np.array([[1., 1.], [0., 1.]]), A)
    with pytest.raises(ValueError, match='l > u'):
        QP.solve_qp(P, np.zeros(2), A, np.array([1., 0.]), np.array([0., 1.]))
    with pytest.raises(ValueError, match='finite'):
        QP.solve_qp(P, np.array([math.nan, 0.]), A, -np.ones(2), np.ones(2))

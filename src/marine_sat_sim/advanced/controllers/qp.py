"""Controller Lab U6 — dense convex QP solver: ADMM in the OSQP form (Stellato, Banjac, Goulart, Bemporad, Boyd, "OSQP: an operator
splitting solver for quadratic programs", Math. Prog. Comp. 2020; algorithm as published, own implementation, no OSQP code).

    minimise  1/2 x'P x + q'x   subject to   l <= A x <= u
    P (n x n) symmetric positive semidefinite, A (m x n) dense; l_i = -inf and / or u_i = +inf allowed (l_i = u_i: equality row).

Scaling (OSQP §5.1, modified Ruiz equilibration of the KKT matrix [[P, A'], [A, 0]], `scaling` passes, column inf-norms clipped to
[SCALE_MIN, SCALE_MAX]); cost scale c = 1 / mean column inf-norm of D P D (clipped) from P ONLY: q changes between solves and the
factorisations must not. Scaled problem: x^ = D^-1 x, z^ = E z, y^ = c E^-1 y, P^ = c D P D, q^ = c D q, A^ = E A D.

Iteration (OSQP Algorithm 1, reduced linear system, rho a vector over the rows):
    K x~ = sigma x - q^ + A^'(rho z - y),   K = P^ + sigma I + A^' diag(rho) A^    (K Cholesky-factorised, see below)
    z~ = A^ x~
    x+ = alpha x~ + (1 - alpha) x
    z+ = Proj_[l^, u^](alpha z~ + (1 - alpha) z + y / rho)
    y+ = y + rho (alpha z~ + (1 - alpha) z - z+)
    rho_i = rho (inequality row), RHO_EQ_FACTOR rho (equality row), RHO_MIN (both bounds infinite).
  Executed in a fused form with the same iterates: v = alpha z~ + (1 - alpha) z + y/rho, z = Proj(v), y = rho (v - z), and
  [x; v]+ = T1 [x; v] + T2 Proj(v) + t, where T1, T2 are built once per rho from K^-1 (= cho_solve of the Cholesky factor, I) and
  t = -alpha [K^-1 q^; A^ K^-1 q^] once per solve (two matrix-vector products per iteration instead of a dozen small operations).
Step size rho (OSQP §5.2 adaptive rule, restricted to a fixed ladder): rho takes values on the ladder rho0 10^(j / LADDER_PER_DECADE)
within [RHO_LADDER_MIN, RHO_LADDER_MAX]; ALL ladder matrices K are Cholesky-factorised once in prepare() (design time for a fixed
row-type pattern). Every `adaptive_interval` iterations rho_new = rho sqrt((r_prim / tol_prim) / (r_dual / tol_dual)) (each
residual relative to its own termination tolerance: a variant of the OSQP estimate that stays defined when |Ax|, |z| -> 0); the
solver moves to the ladder value nearest rho_new when rho_new / rho > adaptive_tolerance or < 1 / adaptive_tolerance (x, z, y are
kept; v is re-expressed for the new rho). No factorisation happens inside solve() while the row-type pattern (free / inequality /
equality) of l, u stays the one prepared; a changed pattern refactorises the ladder (counted in .factorizations). The current rho
level is kept between solves (part of the warm start; reset_rho() returns to rho0). adaptive_rho = False: one factorisation at rho0.

Termination (unscaled, inf-norm), checked every `check_every` iterations and at the cap:
    r_prim = |A x - z|          <= eps_abs + eps_rel max(|A x|, |z|)
    r_dual = |P x + q + A' y|   <= eps_abs + eps_rel max(|P x|, |A' y|, |q|)
Infeasibility certificates (OSQP §3.4) on the last iteration's dy = y+ - y, dx = x+ - x (unscaled), at the check iterations:
    primal:  |A' dy| <= eps_pinf |dy|  and  u' max(dy, 0) + l' min(dy, 0) < -eps_pinf |dy|            (no x satisfies l <= Ax <= u)
    dual:    |P dx| <= eps_dinf |dx|,  q' dx < -eps_dinf |dx|,  (A dx)_i >= -eps (u_i = inf), <= eps (l_i = -inf),
             |(A dx)_i| <= eps (both finite), eps = eps_dinf |dx|                                          (objective unbounded below)
Status: SOLVED | MAX_ITER (cap reached: NOT solved, the iterate is returned for inspection only) | PRIMAL_INFEASIBLE |
DUAL_INFEASIBLE | NON_FINITE.
Warm start: x, z, y in unscaled units (any may be None: x = 0, z = Proj(A x), y = 0). Deterministic: no randomness, no timing.

CONSTANTS
  | SCALING_ITER        | 10        | OSQP default number of Ruiz passes                                              |
  | SCALE_MIN / MAX     | 1e-4 / 1e4| OSQP default clip of the equilibration factors                                  |
  | RHO_EQ_FACTOR       | 1e3       | OSQP default: rho of an equality row                                            |
  | RHO_MIN             | 1e-6      | OSQP default: rho of a row with both bounds infinite                            |
  | RHO_LADDER_MIN/MAX  | 1e-6/1e6  | OSQP default rho bounds                                                         |
  | LADDER_PER_DECADE   | 2         | ASSUMED ladder density (factor sqrt(10) < the OSQP switching tolerance 5)       |
  | INF_BOUND           | 1e20      | a bound beyond this magnitude counts as infinite                                |
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Optional

import numpy as np
from scipy.linalg import cho_factor, cho_solve

SCALING_ITER = 10
SCALE_MIN, SCALE_MAX = 1e-4, 1e4
RHO_EQ_FACTOR = 1e3
RHO_MIN = 1e-6
RHO_LADDER_MIN, RHO_LADDER_MAX = 1e-6, 1e6
LADDER_PER_DECADE = 2
INF_BOUND = 1e20
_TINY = 1e-30

SOLVED, MAX_ITER, PRIMAL_INFEASIBLE, DUAL_INFEASIBLE, NON_FINITE = 'SOLVED', 'MAX_ITER', 'PRIMAL_INFEASIBLE', 'DUAL_INFEASIBLE', 'NON_FINITE'
STATUS_CODE = {SOLVED: 0, MAX_ITER: 1, PRIMAL_INFEASIBLE: 2, DUAL_INFEASIBLE: 3, NON_FINITE: 4}


@dataclass(frozen=True)
class QPSettings:
    rho: float = .1
    sigma: float = 1e-6
    alpha: float = 1.6
    eps_abs: float = 1e-5
    eps_rel: float = 1e-5
    eps_pinf: float = 1e-6
    eps_dinf: float = 1e-6
    max_iter: int = 4000
    check_every: int = 5
    scaling: int = SCALING_ITER
    adaptive_rho: bool = True
    adaptive_interval: int = 25
    adaptive_tolerance: float = 5.

    def __post_init__(self):
        for name in ('rho', 'sigma', 'eps_pinf', 'eps_dinf'):
            v = getattr(self, name)
            if isinstance(v, bool) or not (math.isfinite(v) and v > 0):
                raise ValueError(f'QPSettings.{name} must be finite and > 0, got {v!r}')
        if not RHO_LADDER_MIN <= self.rho <= RHO_LADDER_MAX:
            raise ValueError(f'QPSettings.rho must lie in [{RHO_LADDER_MIN:g}, {RHO_LADDER_MAX:g}], got {self.rho!r}')
        for name in ('eps_abs', 'eps_rel'):
            v = getattr(self, name)
            if isinstance(v, bool) or not (math.isfinite(v) and v >= 0):
                raise ValueError(f'QPSettings.{name} must be finite and >= 0, got {v!r}')
        if self.eps_abs == 0 and self.eps_rel == 0:
            raise ValueError('QPSettings: eps_abs and eps_rel cannot both be 0')
        if not 0 < self.alpha < 2:
            raise ValueError(f'QPSettings.alpha must lie in (0, 2), got {self.alpha!r}')
        for name, lo in (('max_iter', 1), ('check_every', 1), ('scaling', 0), ('adaptive_interval', 1)):
            v = getattr(self, name)
            if isinstance(v, bool) or int(v) != v or v < lo:
                raise ValueError(f'QPSettings.{name} must be an integer >= {lo}, got {v!r}')
        if self.adaptive_interval % self.check_every:
            raise ValueError('QPSettings.adaptive_interval must be a multiple of check_every')
        if not self.adaptive_tolerance > 1:
            raise ValueError(f'QPSettings.adaptive_tolerance must be > 1, got {self.adaptive_tolerance!r}')

    def record(self) -> dict:
        return dict(method='ADMM, OSQP form (reduced KKT system), Ruiz scaling; rho adaptive on a ladder factorised once at design'
                           if self.adaptive_rho else 'ADMM, OSQP form (reduced KKT system), Ruiz scaling; fixed rho, one factorisation',
                    rho0=self.rho, sigma=self.sigma, alpha=self.alpha, eps_abs=self.eps_abs, eps_rel=self.eps_rel,
                    eps_pinf=self.eps_pinf, eps_dinf=self.eps_dinf, max_iter=int(self.max_iter), check_every=int(self.check_every),
                    scaling_passes=int(self.scaling), adaptive_rho=bool(self.adaptive_rho),
                    adaptive_interval=int(self.adaptive_interval), adaptive_tolerance=self.adaptive_tolerance,
                    rho_ladder=dict(min=RHO_LADDER_MIN, max=RHO_LADDER_MAX, per_decade=LADDER_PER_DECADE) if self.adaptive_rho else None,
                    rho_eq_factor=RHO_EQ_FACTOR, rho_min=RHO_MIN,
                    termination='unscaled inf-norm residuals: r_prim <= eps_abs + eps_rel max(|Ax|, |z|), '
                                'r_dual <= eps_abs + eps_rel max(|Px|, |A\'y|, |q|)')


@dataclass
class QPResult:
    status: str
    x: np.ndarray
    z: np.ndarray
    y: np.ndarray
    iterations: int
    primal_residual: float
    dual_residual: float
    primal_tolerance: float
    dual_tolerance: float
    objective: float
    rho: float
    info: dict = field(default_factory=dict)

    @property
    def solved(self) -> bool:
        return self.status == SOLVED

    @property
    def residual_ratio(self) -> float:
        """max(r_prim / tol_prim, r_dual / tol_dual): <= 1 when the termination test holds (inf before any check)."""
        return float(max(self.primal_residual/self.primal_tolerance, self.dual_residual/self.dual_tolerance))


def _inf_norm(v) -> float:
    return float(max(v.max(), -v.min())) if v.size else 0.


def _ruiz(P, A, passes):
    """(D, E, c) of the modified Ruiz equilibration of [[P, A'], [A, 0]] (OSQP §5.1), cost scale from P only."""
    n, m = P.shape[0], A.shape[0]
    D, E = np.ones(n), np.ones(m)
    Ps, As = P.copy(), A.copy()
    for _ in range(int(passes)):
        col = np.max(np.abs(Ps), axis=0)
        if m:
            col = np.maximum(col, np.max(np.abs(As), axis=0))
        row = np.max(np.abs(As), axis=1) if m else np.zeros(0)
        dD = 1./np.sqrt(np.clip(np.where(col > 0, col, 1.), SCALE_MIN, SCALE_MAX))
        dE = 1./np.sqrt(np.clip(np.where(row > 0, row, 1.), SCALE_MIN, SCALE_MAX))
        Ps = dD[:, None]*Ps*dD[None, :]
        As = dE[:, None]*As*dD[None, :]
        D, E = D*dD, E*dE
    if not passes:
        return D, E, 1.
    col_mean = float(np.mean(np.max(np.abs(Ps), axis=0)))
    return D, E, 1./min(max(col_mean, SCALE_MIN), SCALE_MAX)


class ADMMSolver:
    """Dense OSQP-form ADMM for a fixed (P, A); solve(q, l, u, warm start) for any q, l, u (see module docstring)."""

    def __init__(self, P, A, settings: Optional[QPSettings] = None):
        P = np.atleast_2d(np.asarray(P, float)); A = np.asarray(A, float)
        n = P.shape[0]
        A = A.reshape(-1, n) if A.size else np.zeros((0, n))
        if P.shape != (n, n):
            raise ValueError(f'ADMMSolver: P must be square (P {P.shape})')
        if not (np.all(np.isfinite(P)) and np.all(np.isfinite(A))):
            raise ValueError('ADMMSolver: P and A must be finite')
        if np.max(np.abs(P-P.T), initial=0.) > 1e-12*max(1., float(np.max(np.abs(P), initial=0.))):
            raise ValueError('ADMMSolver: P must be symmetric')
        self.settings = s = settings or QPSettings()
        self.P, self.A = .5*(P+P.T), A
        self.n, self.m = n, A.shape[0]
        self.D, self.E, self.c = _ruiz(self.P, self.A, s.scaling)
        self.Ps = self.c*self.D[:, None]*self.P*self.D[None, :]
        self.As = np.ascontiguousarray(self.E[:, None]*self.A*self.D[None, :])
        self.AsT = np.ascontiguousarray(self.As.T)
        if s.adaptive_rho:
            lo = math.floor(LADDER_PER_DECADE*math.log10(RHO_LADDER_MIN/s.rho)+1e-9)
            hi = math.ceil(LADDER_PER_DECADE*math.log10(RHO_LADDER_MAX/s.rho)-1e-9)
            js = [j for j in range(lo, hi+1) if RHO_LADDER_MIN*(1-1e-12) <= s.rho*10**(j/LADDER_PER_DECADE) <= RHO_LADDER_MAX*(1+1e-12)]
            self.ladder = np.array([s.rho*10**(j/LADDER_PER_DECADE) for j in js])
            self.level0 = js.index(0)
        else:
            self.ladder, self.level0 = np.array([s.rho]), 0
        self.level = self.level0
        self.factorizations = 0
        self._pattern = None
        self._factors = None

    # ---- factorisation
    @staticmethod
    def _row_types(l, u):
        """0 free (both infinite), 1 inequality, 2 equality."""
        lf, uf = np.isfinite(l), np.isfinite(u)
        t = np.where(lf | uf, 1, 0)
        t[lf & uf & (np.abs(u-l) <= 1e-12*np.maximum(1., np.abs(l)))] = 2
        return t

    def _bounds(self, l, u):
        l = np.asarray(l, float).reshape(self.m); u = np.asarray(u, float).reshape(self.m)
        return np.where(l < -INF_BOUND, -np.inf, l), np.where(u > INF_BOUND, np.inf, u)

    def prepare(self, l, u):
        """Cholesky-factorise every ladder matrix for the row-type pattern of (l, u) now (design time); a solve with the same
        pattern reuses them (no factorisation inside solve)."""
        l, u = self._bounds(l, u)
        pattern = self._row_types(l, u)
        if self._pattern is not None and np.array_equal(pattern, self._pattern):
            return
        s = self.settings
        mult = np.where(pattern == 2, RHO_EQ_FACTOR, np.where(pattern == 1, 1., 0.))
        factors = []
        eye = np.eye(self.n)
        for rho0 in self.ladder:
            rho = np.where(pattern == 0, RHO_MIN, rho0*mult)
            Kmat = self.Ps+s.sigma*eye+self.AsT@(rho[:, None]*self.As)
            try:
                chol = cho_factor(Kmat, lower=True, check_finite=False)
            except np.linalg.LinAlgError as exc:        # cannot happen for sigma > 0 and PSD P; kept as a guard
                raise ValueError(f'ADMMSolver: KKT matrix not positive definite ({exc})') from exc
            factors.append(dict(chol=chol, rho=rho, rinv=1./rho))
            self.factorizations += 1
        self._factors, self._pattern = factors, pattern.copy()

    def _level(self, j):
        """Fused iteration matrices of ladder level j (computed from its Cholesky factor on first use, then cached)."""
        f = self._factors[j]
        if 'T1' not in f:
            s, n, m = self.settings, self.n, self.m
            a, b = s.alpha, 1.-s.alpha
            Kinv = cho_solve(f['chol'], np.eye(n), check_finite=False)
            M1 = s.sigma*Kinv
            M2 = Kinv@(self.AsT*f['rho'][None, :])                       # Kinv A^' diag(rho)
            AM1, AM2 = self.As@M1, self.As@M2
            T1 = np.empty((n+m, n+m)); T2 = np.empty((n+m, m))
            T1[:n, :n] = a*M1+b*np.eye(n); T1[:n, n:] = -a*M2
            T1[n:, :n] = a*AM1; T1[n:, n:] = np.eye(m)-a*AM2
            T2[:n] = 2*a*M2; T2[n:] = 2*a*AM2-a*np.eye(m)
            f.update(Kinv=Kinv, T1=T1, T2=T2)
        return f

    @property
    def kkt_dimension(self) -> int:
        return self.n

    @property
    def ladder_size(self) -> int:
        return len(self.ladder)

    def reset_rho(self):
        self.level = self.level0

    # ---- solve
    def solve(self, q, l, u, x=None, z=None, y=None, max_iter=None) -> QPResult:
        """Run the ADMM iteration (module docstring) in the fused form: with v = alpha z~ + (1 - alpha) z + y/rho the state is
        (x, v), z = Proj(v), y = rho (v - z), and one iteration is  [x; v]+ = T1 [x; v] + T2 Proj(v) + t  (T1, T2 from the
        Cholesky factor of the current rho level, t = -alpha [k; A^ k], k = (P^ + sigma I + A^' diag(rho) A^)^-1 q^): the same
        iterates as the three-step form, fewer array operations."""
        s = self.settings
        q = np.asarray(q, float).reshape(self.n)
        l, u = self._bounds(l, u)
        if not np.all(np.isfinite(q)) or np.any(np.isnan(l)) or np.any(np.isnan(u)):
            raise ValueError('ADMMSolver.solve: q must be finite and l, u not NaN')
        if np.any(l > u):
            bad = int(np.argmax(l > u))
            raise ValueError(f'ADMMSolver.solve: l > u on row {bad} ({l[bad]!r} > {u[bad]!r})')
        self.prepare(l, u)
        n, alpha = self.n, s.alpha
        D, E, c = self.D, self.E, self.c
        As, AsT, Ps = self.As, self.AsT, self.Ps
        Dinv, Einv = 1./D, 1./E
        qs = c*D*q; ls, us = E*l, E*u
        f = self._level(self.level)
        xs = np.zeros(n) if x is None else np.asarray(x, float).reshape(n)*Dinv
        zs = np.minimum(np.maximum(As@xs if z is None else E*np.asarray(z, float).reshape(self.m), ls), us)
        ys = np.zeros(self.m) if y is None else c*np.asarray(y, float).reshape(self.m)*Einv
        xv = np.concatenate([xs, zs+ys*f['rinv']])

        def offset(f):
            k = f['Kinv']@qs
            return -alpha*np.concatenate([k, As@k])

        T1, T2, t = f['T1'], f['T2'], offset(f)
        cap = int(s.max_iter if max_iter is None else max_iter)
        status = MAX_ITER
        it = 0
        rp = rd = tp = td = math.inf
        check, adapt = s.check_every, (s.adaptive_interval if s.adaptive_rho and len(self.ladder) > 1 else 0)
        for it in range(1, cap+1):
            p = np.minimum(np.maximum(xv[n:], ls), us)
            if it % check and it != cap:
                xv = T1@xv+T2@p+t
                continue
            prev, p_prev, rho_prev = xv, p, f['rho']
            xv = T1@xv+T2@p+t
            if not np.isfinite(xv.sum()):
                status = NON_FINITE
                break
            xs, v = xv[:n], xv[n:]
            zs = np.minimum(np.maximum(v, ls), us)
            ys = f['rho']*(v-zs)
            dx, dy = xs-prev[:n], ys-rho_prev*(prev[n:]-p_prev)
            Ax = As@xs; Px = Ps@xs; ATy = AsT@ys
            rp = _inf_norm(Einv*(Ax-zs)); rd = _inf_norm(Dinv*(Px+qs+ATy))/c
            tp = s.eps_abs+s.eps_rel*max(_inf_norm(Einv*Ax), _inf_norm(Einv*zs))
            td = s.eps_abs+s.eps_rel*max(_inf_norm(Dinv*Px), _inf_norm(Dinv*ATy), _inf_norm(Dinv*qs))/c
            if rp <= tp and rd <= td:
                status = SOLVED
                break
            if self._primal_infeasible(dy, l, u):
                status = PRIMAL_INFEASIBLE
                break
            if self._dual_infeasible(dx, q, l, u):
                status = DUAL_INFEASIBLE
                break
            if adapt and it % adapt == 0:
                num, den = rp/tp, rd/td                     # each residual relative to its own termination tolerance
                if num > 0 and den > 0:
                    target = self.ladder[self.level]*math.sqrt(num/den)
                    if not 1./s.adaptive_tolerance <= target/self.ladder[self.level] <= s.adaptive_tolerance:
                        self.level = int(np.argmin(np.abs(np.log(self.ladder/target))))
                        f = self._level(self.level)
                        T1, T2, t = f['T1'], f['T2'], offset(f)
                        xv = np.concatenate([xs, zs+ys*f['rinv']])     # same (x, z, y) under the new rho
        xs, v = xv[:n], xv[n:]
        zs = np.minimum(np.maximum(v, ls), us)
        ys = f['rho']*(v-zs)
        x_out, z_out, y_out = D*xs, Einv*zs, E*ys/c
        obj = float(.5*x_out@self.P@x_out+q@x_out) if np.all(np.isfinite(x_out)) else math.nan
        return QPResult(status=status, x=x_out, z=z_out, y=y_out, iterations=int(it), primal_residual=float(rp), dual_residual=float(rd),
                        primal_tolerance=float(tp), dual_tolerance=float(td), objective=obj, rho=float(self.ladder[self.level]),
                        info=dict(factorizations=self.factorizations, rho_level=self.level))

    # ---- certificates (unscaled)
    def _primal_infeasible(self, dys, l, u):
        dy = self.E*dys/self.c
        ndy = _inf_norm(dy)
        if not ndy > 0:
            return False
        eps = self.settings.eps_pinf*ndy
        if _inf_norm(self.A.T@dy) > eps:
            return False
        pos, neg = np.maximum(dy, 0.), np.minimum(dy, 0.)
        if np.any((pos > eps) & ~np.isfinite(u)) or np.any((neg < -eps) & ~np.isfinite(l)):
            return False
        support = float(np.sum(np.where(np.isfinite(u), u, 0.)*pos)+np.sum(np.where(np.isfinite(l), l, 0.)*neg))
        return support < -eps

    def _dual_infeasible(self, dxs, q, l, u):
        dx = self.D*dxs
        ndx = _inf_norm(dx)
        if not ndx > 0:
            return False
        eps = self.settings.eps_dinf*ndx
        if _inf_norm(self.P@dx) > eps or not float(q@dx) < -eps:
            return False
        Adx = self.A@dx
        lf, uf = np.isfinite(l), np.isfinite(u)
        ok = np.where(lf & uf, np.abs(Adx) <= eps, np.where(uf, Adx <= eps, np.where(lf, Adx >= -eps, True)))
        return bool(np.all(ok))


def solve_qp(P, q, A, l, u, settings: Optional[QPSettings] = None, **overrides) -> QPResult:
    """One-shot convenience: ADMMSolver(P, A, settings).solve(q, l, u)."""
    s = settings or QPSettings()
    if overrides:
        s = replace(s, **overrides)
    return ADMMSolver(P, A, s).solve(q, l, u)

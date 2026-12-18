"""Controller Lab U6 — linear constrained MPC per axis with the own ADMM QP solver (controllers/qp.py; DESIGN §2).

Per axis (AZ and EL independent), the ZOH design model of controllers/model.py at q0, Ts = the control period (as LQR, lq.py):
    x+ = Ad x + Bd u + Ed d        A: x = [theta, w, i] (u V)   A-QS: x = [theta, w] (u V)   B: x = [theta, w] (u motor-shaft N m)

Finite-horizon problem solved EVERY control tick (Np = horizon, default HORIZON = 20), e_k = x_k - x_ref,k, d_k = u_k - u_ref,k:
    min  sum_{k=0}^{Np-1} (|e_k|^2_Q + |d_k|^2_R) + |e_Np|^2_P  + slack penalty          (the k = 0 state term is a constant)
    s.t. x_{k+1} = Ad x_k + Bd u_k + Ed d_hat,   x_0 = x_hat,   d_hat constant over the horizon
         |u_k| <= u_max                              HARD   k = 0..Np-1   (V_bus at A / A-QS, T_peak at B)
         |i_k| <= I_lim                              SOFT   A: state i, k = 1..Np;  A-QS: i_k = (u_k - K N w_k)/R, k = 0..Np-1,
                                                            w_0 = w_hat;  B or I_lim UNKNOWN: none
         |w_k| <= w_max / N                          SOFT   k = 1..Np   (speed limiter UNKNOWN: none)
         lower <= theta_k <= upper                   SOFT   k = 1..Np   (plant travel; infinite travel: none)
    Q, Rw = the Bryson weights of lq.bryson (same rule and DesignTargets as LQR); P = DARE(Ad, Bd, Q, Rw) and K from lq.dlqr.

Reference preview: the design model run from the LQR reference (model-generated, so e_k obeys e+ = Ad e + Bd d exactly):
    w_ref   = clip(r_dot, +-w_max/N),  tau_ref = clip(J r_ddot + b w_ref - d_hat, +-tau_max)      (projection, see below)
    x_ref,0 = [r, w_ref (, tau_ref/(K N))],  u_ref,0 = actuator(tau_ref, w_ref)
             (lq.LQR._reference with the disturbance estimate compensated: offset-free target)
    u_ref,k = u_c = actuator(b w_ref,1 - d_hat, w_ref,1)  for k >= 1  (the input that holds the speed reached after one step)
    X_ref   = Phi x_ref,0 + Gam U_ref + Psi d_hat
  With r_ddot = 0 this is exactly the DESIGN preview x_ref,k = [r + k Ts r_dot, r_dot (, i_ref)]. DEVIATION (recorded): the DESIGN
  text keeps r_ddot out of the preview; a constant-velocity preview with the LQR acceleration feed-forward in u_ref is not a model
  trajectory, its unconstrained first move is not the LQR move and it doubled the sine-tracking error of the LQR on the design model
  (and extrapolating r_ddot over 0.2 s of a 13 ms command-filter transient overshot steps by 40-50 %); the model-generated preview
  keeps r_ddot for one step only.
  Projection onto the axis authority (ref_limited column): tau_max = K N I_lim (A, A-QS; K N V_bus/R when I_lim is UNKNOWN) or
  N T_peak (B), w_max/N when the speed limiter is known. A 0.5 rad command step gives r_ddot ~ 3000 rad/s^2 through the command
  filter, i.e. a 1200 A current reference: no limited axis follows it, the QP multipliers exceed any exact-penalty weight and the
  ADMM stalls. Inside the authority the projection is inactive and the law is the unprojected one (LQR equivalence holds).
Disturbance (DESIGN "from the DOB state"): the DOB observer of observers.py (augmented [x, d], d' = 0, ZOH, current form, poles
exp(-w_o (1 + DOB_POLE_STEP j) Ts) by scipy place_poles, w_o by observers.observer_bandwidth), fed the APPLIED u; it gives x_hat, d_hat.
ELECTRICAL_POLE_RULE (form A only): the open-loop electrical pole exp(-Ts R/L) is kept when it is faster than the fastest DOB pole
(RE40 at 48 V: L/R = 0.29 ms, pole 1.3e-15; the DOB rule gives |M| = 4.9e19 there and the estimate diverged on a 0.02 V command
mismatch; kept: |M| = 1.95e3). The historical binding (L/R = 2 Ts) is unaffected. Recorded in inputs_record.

CONDENSED form (documented choice; open loop): decision ub = U/u_max (Np moves, |ub| <= 1 is the hard box) and one slack per soft
type (ns); X = Phi x_0 + Gam U + Psi d_hat (condensed(), rows k = 1..Np). Half the tracking cost:
    1/2 ub' H ub + q' ub,   H = u_max^2 (Gam' Qbar Gam + Rw I),   Qbar = blkdiag(Q, .., Q, P),
    q = u_max Gam' Qbar Phi e_0 - (H/u_max) U_ref                  (the preview is a model trajectory: X_ref = Phi x_ref,0 + Gam U_ref + Psi d_hat)
  Unconstrained optimum ub* = U_ref/u_max - H^-1 u_max Gam'Qbar Phi e_0; P = DARE makes its first move the LQR move u_ref,0 - K e_0
  (test against lq.LQR). The rows and H are constant over the run: qp.ADMMSolver factorises at design (its rho ladder), never per
  tick; per tick only q (from e_0, U_ref) and the bounds (free response Phi x_0 + Psi d_hat) change. A pre-stabilised variant
  (u = u_ref - K e + v, diagonal Hessian) was measured and rejected: equal on unconstrained ticks, 2-9x more iterations on
  saturated ones (v has to cancel an LQR move of hundreds of volts).
Slack (exact-penalty ECR form, one per soft TYPE over the horizon), s in units of the constraint scale (travel theta_max of the
Bryson rule, speed w_max/N, current I_lim), penalty SLACK_L1 s + SLACK_L2 s^2/2, solved as s_v = sqrt(SLACK_L2) s:
    g_k/scale - s_v/sqrt(L2) <= upper/scale,   g_k/scale + s_v/sqrt(L2) >= lower/scale,   s_v >= 0;   cost (L1/sqrt(L2)) s_v + s_v^2/2
  The penalty is exact for multipliers below L1 (the quadratic term does not change that); L2 gives the slack the curvature of a
  move (a nearly linear slack stalled the ADMM on infeasible-travel ticks). Feasibility: the only hard constraint is the input box
  (it contains u = 0), every state constraint has a slack: the QP is always feasible. A primal / dual infeasibility certificate
  therefore cannot occur on a valid model and would count as unsolved. Slack recorded per tick (columns).
Start of each solve (mpc_start column): when the unconstrained optimum meets every row it IS the QP solution: start there with zero
duals and the slack duals at -L1/sqrt(L2) (their value while every soft constraint is inactive), an exact fixed point solved at the
first termination check; otherwise the previous solution and duals shifted one step (last move repeated, zero dual appended);
without one (first tick, after a fallback) the unconstrained optimum clipped to the box with the same duals.
LIMITATION (measured): ticks whose whole horizon is current- or torque-saturated (a step far outside the linear range, or a
disturbance beyond the axis authority) take the ADMM hundreds to thousands of iterations; ticks beyond max_iter fall back and are
labelled. Unconstrained tracking ticks take 5.

Per tick: solved -> u = clip(u_max ub_0, model.window(w_hat)) (the bus and current window every Lab law clips to; `clipped`).
NOT solved (iteration cap, certificate, non-finite) -> FALLBACK = clipped LQR on the same estimate and reference:
    u = clip(u_ref,0 - K (x_hat - x_ref,0), model.window(w_hat)),  mpc_unsolved = 1 that tick.
A run with n > 0 such ticks is labelled 'MPC NOT CONVERGED ON n TICKS': run_label(rows, axis) reads n from the cumulative column
{a}_lab_mpc_unsolved_ticks of the last row (the advanced runner writes metadata['advanced']['controller_lab'] BEFORE the run, so
outputs_record carries design outputs only), with ' (m BEFORE SETTLE_S = 0.3 s, OUTSIDE THE CLASSIFICATION WINDOW)' when m of the n
ticks have t < drive_design.demand.SETTLE_S; failure_class reads {a}_lab_mpc_unsolved > 0 IN ITS WINDOW as NUMERICALLY LIMITED.
Solve time is NOT recorded (rows, identity, metadata): no real-time claim. hold (satellite not visible): the plant receives u = 0,
the observer corrects with y and predicts with u = 0.

Columns {a}_lab_*: theta_hat, w_hat, (i_hat at form A), d_hat (joint N m), innovation (rad), u_ref (u_ref,0), u_lqr (u_ref,0 - K e_0,
unclipped), u_mpc (the QP first move before the rail clip; the fallback value on an unsolved tick), clipped (0/1), ref_limited
(0/1, reference projected onto the authority), mpc_iter, mpc_residual (max(r_prim/tol_prim, r_dual/tol_dual) at the last check:
<= 1 = converged; -1 = not computed), mpc_unsolved (0/1 this tick), mpc_unsolved_ticks (unsolved ticks so far), mpc_status
(qp.STATUS_CODE), mpc_start (0 shifted warm start, 1 the unconstrained optimum meets every row, 2 clipped unconstrained
optimum without a warm start), slack_<type> per soft type present (travel rad, speed rad/s, current A: the accepted violation).

params  horizon (int, 1..MAX_HORIZON) · design {DesignTargets} · w_o_rad_s · max_iter (int >= 1) · eps_abs · eps_rel · rho
Refused: no plant model, missing motor constants of the form, DARE failure / rho(Ad - Bd K) >= 1, observer poles not placed.

CONSTANTS
  | HORIZON         | 20     | DESIGN §2 prediction horizon Np                                                                    |
  | MAX_HORIZON     | 200    | ASSUMED guard on the condensed problem size                                                        |
  | SLACK_L1        | 1e3    | ASSUMED exact-penalty weight per constraint-scale unit (cost units: Bryson-normalised, half the     |
  |                 |        | tracking cost); above the multipliers met in the tests, so a feasible soft constraint is met;      |
  |                 |        | a larger multiplier trades violation for cost, recorded as slack                                   |
  | SLACK_L2        | 1e3    | ASSUMED quadratic slack weight (curvature for the solver; exactness is set by SLACK_L1)            |
  | SLACK_COUNT_TOL | 1e-6   | ASSUMED: a slack above 1e-6 constraint scales counts as a tick with slack (law.stats)              |
  | QP defaults     | rho0 .1 (adaptive ladder), sigma 1e-6, alpha 1.6, eps_abs = eps_rel = 1e-6, max_iter 4000, check every |
  |                 | 5 iterations, 10 Ruiz passes: ASSUMED numerical settings (OSQP-like), recorded in inputs_record     |
"""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
from scipy.signal import place_poles

from marine_sat_sim.advanced.control import DesignTargets
from marine_sat_sim.drive_design.demand import SETTLE_S
from . import qp as QP
from .base import LawBase
from .lq import bryson, dlqr, spectral_radius
from .model import zoh
from .observers import DOB_POLE_STEP, POLE_TOLERANCE, observer_bandwidth, observer_sanity, pole_error

HORIZON = 20
MAX_HORIZON = 200
SLACK_L1 = 1e3
SLACK_L2 = 1e3
SLACK_VAR_SCALE = math.sqrt(SLACK_L2)
SLACK_COUNT_TOL = 1e-6
SOLVER_DEFAULTS = QP.QPSettings(rho=.1, sigma=1e-6, alpha=1.6, eps_abs=1e-6, eps_rel=1e-6, max_iter=4000, check_every=5,
                                adaptive_rho=True, adaptive_interval=25, adaptive_tolerance=5.)
PARAM_KEYS = frozenset({'horizon', 'design', 'w_o_rad_s', 'max_iter', 'eps_abs', 'eps_rel', 'rho'})
NOT_CONVERGED_LABEL = 'MPC NOT CONVERGED ON {n} TICKS'
BEFORE_SETTLE_SUFFIX = ' ({m} BEFORE SETTLE_S = {settle:g} s, OUTSIDE THE CLASSIFICATION WINDOW)'
ELECTRICAL_POLE_RULE = ('form A: when the open-loop electrical pole exp(-Ts R/L) is faster than the fastest DOB-rule pole it is kept '
                        'and replaces that pole (moving a mode the control rate cannot see needs M = Phi^-1 L ~ 1e19 for L/R = 0.29 ms, '
                        'Ts = 10 ms; the estimate then diverges on a 0.02 V command mismatch). Otherwise the DOB rule unchanged')
SOFT_TYPES = ('current', 'speed', 'travel')
STATE_ROW = dict(travel=0, speed=1, current=2)


# ------------------------------------------------------------------------------------------------ condensed prediction
def condensed(Ad, Bd, Ed, Np):
    """(Phi, Gam, Psi) with X = [x_1; ..; x_Np] = Phi x0 + Gam U + Psi d (stacked rows k = 1..Np, n rows per step)."""
    Ad = np.asarray(Ad, float); n = Ad.shape[0]
    Bd = np.asarray(Bd, float).reshape(n); Ed = np.asarray(Ed, float).reshape(n)
    Phi = np.zeros((Np*n, n)); Gam = np.zeros((Np*n, Np)); Psi = np.zeros(Np*n)
    Ak = np.eye(n)
    powers = []                                      # Ad^j Bd, j = 0..Np-1
    sumE = np.zeros(n)
    for k in range(1, Np+1):
        powers.append(Ak@Bd)
        sumE = sumE+Ak@Ed
        Ak = Ad@Ak
        Phi[(k-1)*n:k*n] = Ak
        Psi[(k-1)*n:k*n] = sumE
        for j in range(k):
            Gam[(k-1)*n:k*n, j] = powers[k-1-j]
    return Phi, Gam, Psi


def _int_param(params, name, default, lo, hi):
    if name not in params:
        return default
    v = params[name]
    if isinstance(v, bool) or not isinstance(v, int) or not lo <= v <= hi:
        raise ValueError(f'MPC: params.{name} must be an integer in [{lo}, {hi}], got {v!r}')
    return int(v)


def _float_param(params, name, default, allow_zero=False):
    if name not in params:
        return default
    v = params[name]
    ok = (not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(float(v))
          and (float(v) >= 0. if allow_zero else float(v) > 0.))
    if not ok:
        raise ValueError(f'MPC: params.{name} must be a finite number {">= 0" if allow_zero else "> 0"}, got {v!r}')
    return float(v)


# ------------------------------------------------------------------------------------------------ law
class MPC(LawBase):
    family = 'MPC'
    method_id = ('linear MPC per axis: condensed open-loop finite-horizon QP in u/u_max (Hessian u_max^2 (Gam^T Qbar Gam + Rw I)) '
                 'on the ZOH axis design model at q0, Np steps, Bryson Q, Rw (lq.bryson), terminal P = DARE; |u| <= u_max hard; current, '
                 'speed, travel soft (one exact-penalty slack per type); model-generated preview from the LQR reference (= r + k Ts r_dot '
                 'when r_ddot = 0), u_ref with -d_hat; x_hat, d_hat from the DOB observer (observers.py rule) fed the applied u; own ADMM '
                 '(qp.py, OSQP form, Cholesky ladder at design, warm start, iteration cap); unsolved tick -> clipped LQR on the same estimate')

    def __init__(self, spec, ctx):
        params = dict(spec.params)
        extra = set(params) - PARAM_KEYS
        if extra:
            raise ValueError(f'MPC: unknown params {sorted(extra)} (allowed {sorted(PARAM_KEYS)})')
        m = ctx.model
        if m is None:
            raise ValueError(f'MPC: needs the per-axis design model (no plant model bound at level {ctx.level}): not supported')
        need = dict(A=('K', 'R', 'L', 'V_bus'), B=('T_peak',)).get(m.form, ('K', 'R', 'V_bus'))
        missing = [n for n in need if getattr(m, n) is None]
        if missing:
            raise ValueError(f'MPC: form {m.form} model lacks {missing}: not supported at level {m.level}')
        self.model, self.Ts, self.axis, self.level = m, float(ctx.Ts), ctx.axis, ctx.level
        if abs(self.Ts-m.Ts) > 1e-12:
            raise ValueError(f'MPC: law period {self.Ts} s differs from the design-model period {m.Ts} s')
        self.targets = DesignTargets.model_validate(params.get('design') or {})
        self.Np = _int_param(params, 'horizon', HORIZON, 1, MAX_HORIZON)
        try:
            self.settings = replace(SOLVER_DEFAULTS, rho=_float_param(params, 'rho', SOLVER_DEFAULTS.rho),
                                    eps_abs=_float_param(params, 'eps_abs', SOLVER_DEFAULTS.eps_abs, allow_zero=True),
                                    eps_rel=_float_param(params, 'eps_rel', SOLVER_DEFAULTS.eps_rel, allow_zero=True),
                                    max_iter=_int_param(params, 'max_iter', SOLVER_DEFAULTS.max_iter, 1, 10**7))
        except ValueError as exc:
            raise ValueError(f'MPC: solver parameters refused ({exc})') from exc
        self.user = sorted(set(params) & PARAM_KEYS)
        self._design_lqr()
        self._design_observer(params)
        self._design_qp()
        self.reset(None)

    # ---- design: LQR (weights, terminal cost, pre-stabilising and fallback gain)
    def _design_lqr(self):
        m = self.model
        Ad, Bd, Ed, C = m.discrete()
        self.Ad, self.Bd, self.Ed, self.C = Ad, Bd.reshape(-1), Ed.reshape(-1), C.reshape(-1)
        self.n = n = Ad.shape[0]
        self.weights = w = bryson(m, self.targets)
        self.Q = np.diag(w['Q_diag'][:n]); self.Rw = float(w['R'])
        try:
            K, P, res = dlqr(Ad, Bd, self.Q, [[self.Rw]])
        except (np.linalg.LinAlgError, ValueError) as exc:
            raise ValueError(f'{self.axis}: MPC terminal-cost DARE failed on the design model ({exc})') from exc
        self.K, self.P, self.riccati_residual = K.reshape(-1).copy(), P, float(res)
        self.F = Ad-np.outer(self.Bd, self.K)
        self.rho_lqr = spectral_radius(self.F)
        if not self.rho_lqr < 1.:
            raise ValueError(f'{self.axis}: MPC terminal LQR is not stabilising on the design model (rho {self.rho_lqr:.6f})')
        self.u_max = float(m.u_limit[1])
        self.J0 = float(m.J())
        # reference projection onto the axis authority (module docstring)
        if m.form == 'B':
            self.tau_max, self.tau_label = float(m.N*m.T_peak), 'DERIVED N T_peak'
        elif m.I_lim is not None:
            self.tau_max, self.tau_label = float(m.K*m.N*m.I_lim), 'DERIVED K N I_lim'
        else:
            self.tau_max, self.tau_label = float(m.K*m.N*m.V_bus/m.R), 'DERIVED stall torque K N V_bus/R (I_lim UNKNOWN)'
        self.w_ref_max = None if m.w_max is None else float(m.w_max)/m.N

    # ---- design: DOB observer (observers.DisturbanceObserverLaw rule)
    def _design_observer(self, params):
        m, Ts = self.model, self.Ts
        self.w_c_target = math.sqrt(self.targets.stiffness_Nm_rad/self.J0)
        self.w_o, self.w_o_label = observer_bandwidth('MPC', self.w_c_target, Ts, params)
        A, B, E, C = m.continuous()
        n = A.shape[0]; na = n+1
        Aa = np.zeros((na, na)); Aa[:n, :n] = A; Aa[:n, n:] = E
        Ba = np.vstack([B, [[0.]]]); Ca = np.hstack([C, [[0.]]])
        self.Phi_o, Gam = zoh(Aa, Ba, Ts)
        self.Gam_o = Gam.ravel(); self.Ca = Ca.ravel(); self.na = na
        self.pole_ratios = 1.+DOB_POLE_STEP*np.arange(na)
        self.requested = np.exp(-self.w_o*self.pole_ratios*Ts)
        self.electrical_pole_kept = None
        if m.form == 'A':
            a_e = math.exp(-Ts*m.R/m.L)
            if a_e < float(self.requested.min()):        # see ELECTRICAL_POLE_RULE
                self.requested[int(np.argmin(self.requested))] = a_e
                self.electrical_pole_kept = a_e
        res = place_poles(self.Phi_o.T, Ca.T, self.requested)
        self.L_o = np.asarray(res.gain_matrix, float).T.ravel()
        self.M_o = np.linalg.solve(self.Phi_o, self.L_o)
        self.achieved = np.linalg.eigvals(self.Phi_o-np.outer(self.L_o, self.Ca))
        self.pole_err = pole_error(self.requested, self.achieved)
        if not self.pole_err <= POLE_TOLERANCE:
            raise ValueError(f'{self.axis}: MPC (DOB) observer poles not placed (max error {self.pole_err:.3g} > {POLE_TOLERANCE:g}; '
                             f'w_o = {self.w_o:g} rad/s)')
        scales = [1., 1./Ts]+([self.J0/(m.K*m.N*Ts**2)] if m.form == 'A' else [])+[self.J0/Ts**2]      # observers.DOB scales
        self.gain_check = observer_sanity(self.family, self.axis, self.Phi_o, self.Ca, self.M_o, scales)

    # ---- design: condensed QP (constant over the run)
    def _soft_constraints(self):
        """[(name, quantity, lower, upper, scale, scale label)] of the soft constraints present at this form."""
        m, w = self.model, self.weights
        out = []
        if m.form in ('A', 'A-QS') and m.I_lim is not None:
            out.append(('current', 'motor current i (A)', -float(m.I_lim), float(m.I_lim), float(m.I_lim), 'I_lim'))
        if m.w_max is not None:
            wj = float(m.w_max)/m.N
            out.append(('speed', 'joint rate w (rad/s)', -wj, wj, wj, 'w_max/N'))
        lo, hi = m.travel
        if math.isfinite(lo) and math.isfinite(hi):
            out.append(('travel', 'joint angle theta (rad)', float(lo), float(hi), float(w['theta_max_rad']), 'theta_max (Bryson)'))
        return out

    def _design_qp(self):
        m, Np, n, um = self.model, self.Np, self.n, self.u_max
        self.Phi_c, self.Gam_c, self.Psi_c = condensed(self.Ad, self.Bd, self.Ed, Np)
        Qbar = np.zeros((Np*n, Np*n))
        for k in range(Np):
            Qbar[k*n:(k+1)*n, k*n:(k+1)*n] = self.P if k == Np-1 else self.Q
        G = self.Gam_c.T@Qbar
        Hu = um*um*(G@self.Gam_c+self.Rw*np.eye(Np))
        self.H_u = .5*(Hu+Hu.T)                                            # Hessian in ub = u/u_max (half the tracking cost)
        # q_u = um G Phi e0 - (H_u/um) U_ref  (X_ref = Phi x_ref,0 + Gam U_ref + Psi d_hat),  U_ref = [u_ref,0, u_c, .., u_c]
        self.q_e = um*(G@self.Phi_c)
        Hn = self.H_u/um
        self.q_h1, self.q_h0 = Hn@np.ones(Np), Hn[:, 0].copy()
        self.unc_e = np.linalg.solve(self.H_u, self.q_e)                   # unconstrained optimum ub = U_ref/um - unc_e e0
        soft = self._soft_constraints()
        self.soft, self.ns = soft, len(soft)
        ns, nz = self.ns, Np+self.ns
        rows = [np.hstack([np.eye(Np), np.zeros((Np, ns))])]               # box rows: ub_k = u_k/u_max (HARD)
        for j, (name, _, lo, hi, scale, _) in enumerate(soft):
            Gr = self._soft_rows(name, scale)
            e = np.zeros((Np, ns)); e[:, j] = 1./SLACK_VAR_SCALE
            rows.append(np.hstack([Gr, -e]))                               # g/scale - s_v/sqrt(L2) <= hi/scale
            rows.append(np.hstack([Gr, e]))                                # g/scale + s_v/sqrt(L2) >= lo/scale
        if ns:
            rows.append(np.hstack([np.zeros((ns, Np)), np.eye(ns)]))       # s_v >= 0
        self.A_qp = np.vstack(rows)
        self.m_qp = self.A_qp.shape[0]
        Pqp = np.zeros((nz, nz))
        Pqp[:Np, :Np] = self.H_u
        Pqp[Np:, Np:] = np.eye(ns)                                         # SLACK_L2 s^2/2 = s_v^2/2
        self.P_qp = Pqp
        self.q_slack = np.full(ns, SLACK_L1/SLACK_VAR_SCALE)
        # bound templates and the linear offset map: row offset = O @ [x0 (n), d_hat]
        l0 = [-np.ones(Np)]; u0 = [np.ones(Np)]
        for (_, _, lo, hi, scale, _) in soft:
            l0 += [np.full(Np, -np.inf), np.full(Np, lo/scale)]; u0 += [np.full(Np, hi/scale), np.full(Np, np.inf)]
        if ns:
            l0.append(np.zeros(ns)); u0.append(np.full(ns, np.inf))
        self._l0, self._u0 = np.concatenate(l0), np.concatenate(u0)
        self.O = np.column_stack([self.offsets(b[:n], b[n]) for b in np.eye(n+1)])
        self.solver = QP.ADMMSolver(self.P_qp, self.A_qp, self.settings)
        self.solver.prepare(self._l0, self._u0)                            # every factorisation happens here, at design
        self._blocks = [0]+[Np+2*j*Np+o for j in range(ns) for o in (0, Np)]   # warm-start shift: blocks of Np step-indexed rows

    def _soft_rows(self, name, scale):
        """ub coefficients (Np x Np) of a soft constraint quantity divided by its scale."""
        m, Np, n, um = self.model, self.Np, self.n, self.u_max
        if name == 'current' and m.form == 'A-QS':                        # i_k = (u_k - K N w_k)/R, k = 0..Np-1, w_0 = w_hat
            Gw = np.zeros((Np, Np)); Gw[1:] = self.Gam_c[1::n][:Np-1]
            return um*(np.eye(Np)-m.K*m.N*Gw)/(m.R*scale)
        return um*self.Gam_c[STATE_ROW[name]::n]/scale

    def offsets(self, x0, d_hat):
        """Row offsets (value of every constraint row at U = 0, in its row units) for the estimate x0, d_hat."""
        m, Np, n = self.model, self.Np, self.n
        x0 = np.asarray(x0, float)
        X0 = self.Phi_c@x0+self.Psi_c*d_hat                                 # free response x_1..x_Np
        out = [np.zeros(Np)]
        for (name, _, lo, hi, scale, _) in self.soft:
            if name == 'current' and m.form == 'A-QS':
                W = np.concatenate([[x0[1]], X0[1::n][:Np-1]])
                g = -m.K*m.N*W/(m.R*scale)
            else:
                g = X0[STATE_ROW[name]::n]/scale
            out += [g, g]
        if self.ns:
            out.append(np.zeros(self.ns))
        return np.concatenate(out)

    # ---- per tick pieces
    def reference(self, r, r_dot, r_ddot, d_hat):
        """(x_ref,0, u_ref,0, u_c) of the preview (module docstring); sets self.ref_limited (1 when the reference rate or
        feed-forward torque was projected onto the axis authority)."""
        m = self.model
        w_ref = r_dot if self.w_ref_max is None else min(max(r_dot, -self.w_ref_max), self.w_ref_max)
        tau_raw = self.J0*r_ddot+m.b*w_ref-d_hat
        tau = min(max(tau_raw, -self.tau_max), self.tau_max)
        self.ref_limited = 1.0 if (tau != tau_raw or w_ref != r_dot) else 0.0
        u_ref = float(m.actuator(tau, w_ref))
        x_ref0 = np.array([r, w_ref, tau/(m.K*m.N)] if self.n == 3 else [r, w_ref], float)
        w1 = float(self.Ad[1]@x_ref0+self.Bd[1]*u_ref+self.Ed[1]*d_hat)
        if self.w_ref_max is not None:
            w1 = min(max(w1, -self.w_ref_max), self.w_ref_max)
        u_c = float(m.actuator(min(max(m.b*w1-d_hat, -self.tau_max), self.tau_max), w1))
        return x_ref0, u_ref, u_c

    def _U_ref(self, u_ref, u_c):
        U = np.full(self.Np, u_c); U[0] = u_ref
        return U

    def preview(self, x_ref0, u_ref, u_c, d_hat):
        """(X_ref (Np x n), U_ref (Np)) of the model-generated preview (diagnostics and tests)."""
        U = self._U_ref(u_ref, u_c)
        return (self.Phi_c@np.asarray(x_ref0, float)+self.Gam_c@U+self.Psi_c*d_hat).reshape(self.Np, self.n), U

    def predict(self, x0, d_hat, ub):
        """(U (Np), X (Np x n)) of the plan for the normalised decision ub (tests and diagnostics)."""
        U = self.u_max*np.asarray(ub, float)
        return U, (self.Phi_c@np.asarray(x0, float)+self.Gam_c@U+self.Psi_c*d_hat).reshape(self.Np, self.n)

    def unconstrained(self, x0, x_ref0, u_ref, u_c):
        """Unconstrained optimum ub (its first entry is the LQR move (u_ref,0 - K e0)/u_max)."""
        return self._U_ref(u_ref, u_c)/self.u_max-self.unc_e@(np.asarray(x0, float)-np.asarray(x_ref0, float))

    def qp_data(self, x0, d_hat, x_ref0, u_ref, u_c):
        """(q, l, u) of the QP for this tick (ub = u/u_max, slacks s_v = sqrt(SLACK_L2) s)."""
        x0 = np.asarray(x0, float)
        qu = self.q_e@(x0-x_ref0)-self.q_h1*u_c-self.q_h0*(u_ref-u_c)
        off = self.O@np.append(x0, d_hat)
        return np.concatenate([qu, self.q_slack]), self._l0-off, self._u0-off

    def _warm(self, ub_unc, l, u):
        """(x, z, y) start of this tick's solve. When the unconstrained optimum meets every row (box and soft rows with zero
        slack) it is the QP solution: start there with zero duals and the slack duals at -L1/sqrt(L2) (their value while every
        soft constraint is inactive): an exact fixed point, solved at the first termination check. Otherwise the previous
        solution and duals shifted one step (last move repeated, zero dual appended); without one (first tick, after a fallback)
        the unconstrained optimum clipped to the box with the same duals."""
        x = np.zeros(self.Np+self.ns); x[:self.Np] = np.clip(ub_unc, -1., 1.)
        z = self.A_qp@x
        inside = bool(np.all(z >= l) and np.all(z <= u)) and np.array_equal(x[:self.Np], ub_unc)
        if inside or self._ws is None:
            y = np.zeros(self.m_qp)
            if self.ns:
                y[-self.ns:] = -SLACK_L1/SLACK_VAR_SCALE
            self.start = 1.0 if inside else 2.0
            return x, None, y
        self.start = 0.0
        x, y = self._ws
        Np = self.Np
        xs = x.copy(); xs[:Np-1] = x[1:Np]
        ys = y.copy()
        for s in self._blocks:
            ys[s:s+Np-1] = y[s+1:s+Np]; ys[s+Np-1] = 0.
        return xs, None, ys

    def _correct(self, y):
        if self.xbar is None:
            self.xbar = np.zeros(self.na); self.xbar[0] = float(y)
        self.innovation = float(y)-float(self.Ca@self.xbar)
        self.xhat = self.xbar+self.M_o*self.innovation
        return self.xhat

    def _predict(self, xh, u):
        self.xbar = self.Phi_o@xh+self.Gam_o*float(u)

    # ---- protocol
    def reset(self, sig):
        self.xbar = None; self.xhat = np.zeros(self.na); self.innovation = 0.
        self._ws = None
        self.solver.reset_rho()
        self.u_ref = self.u_lqr = self.u_mpc = 0.; self.clipped = 0.; self.ref_limited = 0.
        self.iter = 0; self.residual = 0.; self.unsolved = 0.; self.status = 0; self.start = 0.
        self.slack = np.zeros(self.ns)
        self.last = None
        self.stats = dict(ticks=0, solved=0, unsolved=0, unsolved_before_settle=0, hold=0, max_iterations=0, total_iterations=0,
                          status_counts={k: 0 for k in QP.STATUS_CODE}, max_slack={s[0]: 0. for s in self.soft},
                          ticks_with_slack={s[0]: 0 for s in self.soft}, max_residual_ratio_solved=0.)

    def step(self, sig):
        xh = self._correct(sig.y)
        x0, d_hat = xh[:self.n].copy(), float(xh[-1])
        x_ref0, u_ref, u_c = self.reference(float(sig.r), float(sig.r_dot), float(sig.r_ddot), d_hat)
        self.u_ref = u_ref
        self.u_lqr = float(u_ref-self.K@(x0-x_ref0))
        q, l, u = self.qp_data(x0, d_hat, x_ref0, u_ref, u_c)
        wx, wz, wy = self._warm(self.unconstrained(x0, x_ref0, u_ref, u_c), l, u)
        res = self.solver.solve(q, l, u, x=wx, z=wz, y=wy)
        self.last = res
        st = self.stats; st['ticks'] += 1; st['status_counts'][res.status] += 1
        st['max_iterations'] = max(st['max_iterations'], res.iterations); st['total_iterations'] += res.iterations
        ratio = res.residual_ratio
        self.iter, self.status = res.iterations, QP.STATUS_CODE[res.status]
        self.residual = ratio if math.isfinite(ratio) else -1.
        if res.solved:
            self.unsolved = 0.
            self.u_mpc = float(self.u_max*res.x[0])
            lo, hi = self.model.window(float(x0[1]))                    # the actuator window of every Lab law (bus AND current)
            uc = float(min(max(self.u_mpc, lo), hi))
            self.clipped = 1.0 if uc != self.u_mpc else 0.0
            self.slack = (np.maximum(res.x[self.Np:], 0.)/SLACK_VAR_SCALE*np.array([s[4] for s in self.soft]) if self.ns else np.zeros(0))
            for j, s in enumerate(self.soft):
                st['max_slack'][s[0]] = max(st['max_slack'][s[0]], float(self.slack[j]))
                st['ticks_with_slack'][s[0]] += int(self.slack[j] > SLACK_COUNT_TOL*s[4])
            st['solved'] += 1
            st['max_residual_ratio_solved'] = max(st['max_residual_ratio_solved'], ratio)
            self._ws = (res.x.copy(), res.y.copy())
        else:
            self.unsolved = 1.
            lo, hi = self.model.window(float(x0[1]))
            self.u_mpc = uc = float(min(max(self.u_lqr, lo), hi))
            self.clipped = 1.0 if uc != self.u_lqr else 0.0
            self.slack = np.zeros(self.ns)
            st['unsolved'] += 1
            st['unsolved_before_settle'] += int(float(sig.t) < SETTLE_S)
            self._ws = None                             # a failed iterate is not a warm start
            self.solver.reset_rho()
        self._predict(xh, uc)
        return uc

    def hold(self, sig):
        """Satellite not visible: the plant receives u = 0; the observer corrects with y and predicts with u = 0."""
        xh = self._correct(sig.y)
        self._predict(xh, 0.0)
        self.u_ref = self.u_lqr = self.u_mpc = 0.; self.clipped = 0.; self.ref_limited = 0.
        self.iter = 0; self.residual = 0.; self.unsolved = 0.; self.status = 0; self.start = 0.
        self.slack = np.zeros(self.ns)
        self.stats['hold'] += 1

    # ---- records
    def columns(self):
        xh = self.xhat
        out = dict(theta_hat=float(xh[0]), w_hat=float(xh[1]))
        if self.n == 3:
            out['i_hat'] = float(xh[2])
        out.update(d_hat=float(xh[-1]), innovation=float(self.innovation), u_ref=float(self.u_ref), u_lqr=float(self.u_lqr),
                   u_mpc=float(self.u_mpc), clipped=float(self.clipped), ref_limited=float(self.ref_limited),
                   mpc_iter=float(self.iter), mpc_residual=float(self.residual),
                   mpc_unsolved=float(self.unsolved), mpc_unsolved_ticks=float(self.stats["unsolved"]), mpc_status=float(self.status),
                   mpc_start=float(self.start))
        for j, s in enumerate(self.soft):
            out[f'slack_{s[0]}'] = float(self.slack[j])
        return out

    def constraint_set(self):
        m = self.model
        out = [dict(name='input', kind='HARD', quantity=f'command u ({m.output_unit})', lower=-self.u_max, upper=self.u_max,
                    steps='k = 0..Np-1', label='DERIVED ' + ('T_peak' if m.form == 'B' else 'V_bus'))]
        for (name, quantity, lo, hi, scale, scale_label) in self.soft:
            steps = 'k = 0..Np-1 (i_k = (u_k - K N w_k)/R, w_0 = w_hat)' if (name == 'current' and m.form == 'A-QS') else 'k = 1..Np'
            out.append(dict(name=name, kind='SOFT', quantity=quantity, lower=lo, upper=hi, steps=steps, slack_scale=scale,
                            slack_scale_label=scale_label, label=dict(current='DERIVED limiter I_lim', speed='DERIVED speed limiter / N',
                                                                      travel='DERIVED plant travel')[name]))
        absent = [t for t in SOFT_TYPES if t not in {s[0] for s in self.soft}]
        return out, dict(absent=absent, reason=dict(current='form B (torque source) or I_lim UNKNOWN', speed='speed limiter UNKNOWN',
                                                    travel='infinite travel'))

    def inputs_record(self):
        w = self.weights
        cons, absent = self.constraint_set()
        return dict(family=self.family, method_id=self.method_id, level=self.level, form=self.model.form,
                    parameters=dict(horizon_Np=self.Np, horizon_rule='USER INPUT' if 'horizon' in self.user else 'DESIGN Np = 20',
                                    Ts_s=self.Ts, design_targets=self.targets.model_dump(mode='json'),
                                    weights=dict(rule='Bryson from the resolved limits (lq.bryson, = LQR), fixed before the run',
                                                 states=list(self.model.states), Q_diag=list(w['Q_diag'][:self.n]), R=w['R'],
                                                 terminal='P = DARE(Ad, Bd, Q, Rw) (value in outputs_record)',
                                                 scales={k: v for k, v in w.items() if k not in ('Q_diag', 'R')}),
                                    constraints=cons, constraints_absent=absent,
                                    slack=dict(form='one slack per soft constraint type over the horizon (exact penalty, ECR form)',
                                               L1=SLACK_L1, L2=SLACK_L2, units="constraint scale; solved as s_v = sqrt(L2) s",
                                               label='ASSUMED exact-penalty weights'),
                                    reference=dict(preview='design model from x_ref,0 under U_ref = [u_ref,0, u_c, ..] (= r + k Ts r_dot '
                                                           'when r_ddot = 0; DESIGN text: r + k Ts r_dot)',
                                                   x_ref0='[r, w_ref(, tau_ref/(K N))], tau_ref = clip(J(q0) r_ddot + b w_ref - d_hat)',
                                                   u_ref0='actuator(tau_ref, w_ref)', u_c='actuator(b w_ref,1 - d_hat, w_ref,1)',
                                                   projection=dict(tau_max_Nm=self.tau_max, tau_max_label=self.tau_label,
                                                                   w_ref_max_rad_s=self.w_ref_max,
                                                                   w_ref_max_label=('DERIVED speed limiter / N' if self.w_ref_max is not None
                                                                                    else 'speed limiter UNKNOWN: rate not projected'))),
                                    observer=dict(kind='DOB augmented [x, d], d\' = 0, current form (observers.py rule), fed the applied u',
                                                  w_o_rad_s=self.w_o, w_o_rule=self.w_o_label, pole_ratios=self.pole_ratios.tolist(),
                                                  electrical_pole_kept=self.electrical_pole_kept,
                                                  electrical_pole_rule=ELECTRICAL_POLE_RULE, measurement='encoder only'),
                                    solver=dict(self.settings.record(), formulation='condensed, open loop, decision u/u_max',
                                                variables=self.Np+self.ns, rows=self.m_qp,
                                                warm_start='previous solution and duals shifted one step; cold: unconstrained optimum clipped'),
                                    fallback='clipped LQR on the same estimate: clip(u_ref - K(x_hat - x_ref,0), model.window(w_hat))',
                                    user_params=self.user))

    def run_label(self):
        """The label of the ticks run so far through this law object (run_label(rows, axis) is the record-side equivalent)."""
        return _label(int(self.stats['unsolved']), int(self.stats['unsolved_before_settle']), SETTLE_S)

    def outputs_record(self):
        """Design outputs (written by the advanced runner before the run: no per-run statistics here; see run_label(rows, axis))."""
        return dict(P=self.P, K_lqr=self.K, riccati_residual_rel=self.riccati_residual, lqr_closed_loop_spectral_radius=self.rho_lqr,
                    hessian_condition=float(np.linalg.cond(self.H_u)),
                    observer=dict(L=self.L_o.tolist(), M=self.M_o.tolist(), requested_poles=self.requested.tolist(),
                                  achieved_poles=[complex(p) for p in self.achieved], max_pole_error=self.pole_err,
                                  gain_check=self.gain_check),
                    factorisation=dict(kkt_dimension=self.solver.kkt_dimension, variables=self.Np+self.ns, rows=self.m_qp,
                                       rho_ladder_size=self.solver.ladder_size, factorizations=self.solver.factorizations,
                                       ruiz_cost_scale=self.solver.c,
                                       note='reduced KKT matrix P + sigma I + A\' diag(rho) A, Cholesky per rho-ladder level at design, '
                                            'none per tick'),
                    run_label_rule=(f"{NOT_CONVERGED_LABEL}{BEFORE_SETTLE_SUFFIX} with n = last row {{a}}_lab_mpc_unsolved_ticks and "
                                    "m = its value on the last row with time_s < SETTLE_S (mpc.run_label(rows, axis)); the m ticks lie "
                                    "outside the failure_class window, the n - m others make it NUMERICALLY LIMITED"),
                    solve_time='NOT RECORDED: solve time stays out of rows, identity and metadata (no real-time claim)',
                    sources=dict(note='P, K, L and residuals are design outputs (LAPACK bits platform dependent): outside the run identity'))


def make_mpc(spec, ctx):
    return MPC(spec, ctx)


def unsolved_ticks(rows, axis) -> int:
    """Unsolved MPC ticks of a run from its rows (last {axis}_lab_mpc_unsolved_ticks; 0 without the column)."""
    key = f'{axis}_lab_mpc_unsolved_ticks'
    if not rows or key not in rows[-1]:
        return 0
    return int(round(float(rows[-1][key])))


def unsolved_ticks_before_settle(rows, axis, settle_s=SETTLE_S) -> int:
    """Unsolved MPC ticks with t < settle_s (outside the failure_class / run_verdict window): the cumulative column on the last
    row with time_s < settle_s (0 without the column)."""
    key = f'{axis}_lab_mpc_unsolved_ticks'
    early = [r for r in rows or () if key in r and 'time_s' in r and float(r['time_s']) < settle_s]
    return int(round(float(early[-1][key]))) if early else 0


def _label(n, m, settle_s):
    if not n:
        return None
    return NOT_CONVERGED_LABEL.format(n=n)+(BEFORE_SETTLE_SUFFIX.format(m=m, settle=settle_s) if m else '')


def run_label(rows, axis, settle_s=SETTLE_S):
    """'MPC NOT CONVERGED ON n TICKS' (+ ' (m BEFORE SETTLE_S = .. s, OUTSIDE THE CLASSIFICATION WINDOW)' when m > 0) for an axis
    with n > 0 unsolved ticks, else None (pure, record side)."""
    return _label(unsolved_ticks(rows, axis), unsolved_ticks_before_settle(rows, axis, settle_s), settle_s)

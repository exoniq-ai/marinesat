"""Controller Lab — nonlinear model-based laws (DESIGN §2, §3, §4; U5): COMPUTED_TORQUE, SMC, SUPER_TWISTING and the diagnostic
IDEAL_UPPER_BOUND.

Notation (axis k, joint coordinates): y_all = encoder samples of both joints, w_hat_all = Signals.y_rate_all (filtered backward
difference, DERIVED), e = r - y, e_dot = r_dot - w_hat, M(q) = mechanism mass matrix, J0 = M(q0)[k,k] (model.J()).

Model terms (label MODEL-BASED — simulator's own mechanism parameters; s_m = model_scale, s_f = friction_scale for model-error
studies, both default 1; the law believes J_b = s_m J and b_b = s_f b):
  M_hat  = s_m M(y_all)[k,k]                  per-axis inverse: the cross term M[k,j] qdd_j is NOT COMPENSATED (no cross-axis
                                               acceleration in the signal set); model.coupling() is recorded (~0.2-0.3 % on the fixture)
  h_hat  = s_m h(y_all, w_hat_all, base_hat)[k]   (mechanism.terms: Coriolis, centripetal, gravity and base-rate terms)
  base_hat  gravity  P^T R(attitude_hat)^T [0, 0, G0]     P = model.mount_rotation (pedestal R_body_mount), as moving_base.mount_motion
            rate     P^T R_imu gyro                       R_imu = model.imu_to_body (InstalledIMU), identity without one
            linear and angular base accelerations = 0     NOT ESTIMATED (no estimate of them in the signal set)
  f_hat  = s_f (b w_hat + c tanh(w_hat / w_t))     (model.friction, CoupledAntennaPlant.friction form)
Actuator: u_raw = model.actuator(tau*, w_hat) (A, A-QS: R tau*/(K N) + K N w_hat; B: tau*/N), u = clip(u_raw, model.window(w_hat));
authority_lost = 1 when u_raw lies outside the window (the delivered torque is not tau*; every guarantee below is void then).
Disturbance bounds (SMC D, STA Ld) come from the ONE shared budget, controllers/budget.disturbance_budget, evaluated at the DECLARED
DESIGN POINT (20 m/s, sea MODERATE) for every run (params['disturbance'] overrides it, same key for every family).

COMPUTED_TORQUE  tau* = M_hat (r_ddot + 2 zeta w_c e_dot + w_c^2 e) + h_hat + f_hat,  w_c = sqrt(S / J_b(q0))
                 exact model and state, fixed base, no clip:  e'' + 2 zeta w_c e' + w_c^2 e = 0.
SMC              s = e_dot + lambda e,  tau* = M_hat (r_ddot + lambda e_dot) + h_hat + f_hat + k sat(s / phi),  k = D + eta
                 lambda = sqrt(S / J_b(q0)) by the design rule on the reference layer loop (slope k/phi = J_b lambda);
                 phi = lambda e_req (e_req = pointing requirement, default 0.25 deg: the run requirement is a project display setting
                 the law cannot see), then the layer loop with the actual slope k/phi must meet the rule of every law (continuous
                 zeta >= min_zeta AND sampled spectral radius < 1); otherwise phi is widened to the smallest such value (geometric
                 bisection towards the reference layer k/(J_b lambda)) and the record says BOUNDARY LAYER WIDENED; when even the
                 reference layer misses min_zeta (lambda at the stiffness floor) it is used and MIN ZETA NOT MET is recorded. phi/lambda >= D/S (the static error the budget produces under the design stiffness)
                 is labelled LAYER COVERS ENVELOPE — EFFECTIVELY LINEAR. k >= joint torque authority is labelled REACHING CONDITION
                 NOT ENFORCEABLE (not refused: an ACTUATOR AUTHORITY fact). Matched model: J s' = -k sat(s/phi) - d, hence
                 |s| <= phi is reached within J |s0| / eta while |d| <= D and kept, and |e| <= phi / lambda ultimately. The
                 equivalent control includes f_hat (the terms of COMPUTED_TORQUE), so D bounds what the model does not hold.
SUPER_TWISTING   tau* = M_hat (r_ddot + lambda e_dot + k1 |s|^0.5 sign(s) + v) + h_hat + f_hat,   v+ = v + Ts k2 sign(s)
                 k1 = 1.5 sqrt(Ld), k2 = 1.1 Ld (DESIGN §2, Levant's standard choice), Ld from the budget. LEVELS B and A-QS only: at
                 Level A the voltage acts through the current state, relative degree 2 from u to s. Anti-windup: v is not integrated
                 on freeze_integral, on a hold tick, or when the command is clipped and sign(s) pushes further into the clip.
                 Acceptance (nonlinear, sampled): the discrete closed loop of THIS law (k1, k2, lambda, Ts, the RateEstimator with the
                 resolved rate filter, the command CLIPPED to model.window with the law's anti-windup) on the believed design model,
                 from rest under a disturbance step D of the budget (limited to half the joint torque authority when D exceeds it:
                 REACHING CONDITION NOT ENFORCEABLE), must settle into a bounded |s| band (late band <= STA_BAND_FRACTION x peak, not
                 growing, no clipping in the last third: the settled set lies inside the actuator window); the design rule reduces
                 S until it does, else the law is refused. Absolute criterion: late band /
                 lambda <= e_req (default 0.25 deg), else STA LIMIT CYCLE EXCEEDS REQUIREMENT ON DESIGN MODEL is recorded. Accuracy: steady |s| = O(Ts^2) holds for an EXACT rate measurement (tests:
                 about 4x per halving of Ts); with the rate filter the measured order on the design model is recorded
                 (sampled_order_with_rate_filter, rate filter fixed in seconds while Ts halves).
IDEAL_UPPER_BOUND  DIAGNOSTIC ONLY — NOT DEPLOYABLE. The COMPUTED_TORQUE law (same design rule and gains) on plant truth
                 (Signals.truth, given only to DIAGNOSTIC_FAMILIES; fails closed without it): true q, q' of both joints in e,
                 e_dot and M, true base motion (scenario.base_motion: gravity, rates AND accelerations) in h, true friction, true wind
                 torque subtracted, exact M; at Level A the true current i through the exact mean-current inverse of the lag
                   i* = tau*/(K N),  beta = (tau_e/Ts)(1 - exp(-Ts/tau_e)),  tau_e = L/R,  u = R (i* - beta i)/(1 - beta) + K N q'
                 (mean current over the tick = i* at constant speed), clipped to the bus; at A-QS / B the exact actuator map at q'.
                 Rail, current, speed and travel constraints are unchanged in the plant. Refused when the run's estimator is visible
                 (LawContext.run) and is not GROUND_TRUTH_DIAGNOSTIC; otherwise the per-tick column estimator_ground_truth records it.
                 It is the full-information bound for this inverse-dynamics law, not an optimality proof.

Design rule (DESIGN §3, the DesignTargets semantics of advanced/control.design_axis and U2; no closed-loop search): starting at
S = DesignTargets.stiffness_Nm_rad, w = sqrt(S / J_b(q0)), the law's regulation loop on the believed design model (form A, A-QS
or B; rate estimator as the first-order lag tau_f of the resolved rate filter) must have least-damped zeta >= min_zeta AND the
SAMPLED loop (ZOH plant + RateEstimator exactly as implemented) spectral radius < 1; else S <- 0.7 S down to the floor. A design
whose sampled loop is unstable at the end is refused; a floor design below min_zeta records min_zeta_met = False and a
MIN ZETA NOT MET warning. USER lambda (SMC, STA) skips the iteration but not the checks.
Columns {a}_lab_*: tau_star, h_hat, e, e_dot, authority_lost (0/1), du_reversals_per_s (chattering: sign reversals of the command
increment du per second over the last CHATTER_WINDOW_S), plus s (SMC, STA), v_int (STA), wind_torque, diagnostic_only,
estimator_ground_truth (IDEAL).

CONSTANTS
  | G0                 | 9.80665 m/s^2 | antenna.moving_base.mount_motion / BaseMotion.fixed standard gravity                 |
  | ETA_OVER_D         | 0.5           | ASSUMED reaching margin eta = 0.5 D                                                   |
  | E_REQ_DEG          | 0.25 deg      | DEFAULT pointing requirement (SMC phi, STA band; the run requirement is not visible)  |
  | STA_STEP_FRACTION  | 0.5           | ASSUMED check step = half the joint torque authority when the budget D exceeds it     |
  | STA_K1, STA_K2     | 1.5, 1.1      | DESIGN §2 (Levant's standard super-twisting gains)                                     |
  | STA_CHECK_S        | 3.0 s         | ASSUMED horizon of the STA sampled acceptance simulation                              |
  | STA_BAND_FRACTION  | 0.9           | ASSUMED: the settled band lies clearly below the step transient peak (a saturated or   |
  |                    |               | growing oscillation stays at the peak); accuracy is judged by the absolute criterion   |
  | CHATTER_WINDOW_S   | 1.0 s         | ASSUMED window of the chattering metric                                               |
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np

from marine_sat_sim.antenna.moving_base import BaseMotion
from marine_sat_sim.math.rotations import euler_rotation

from . import DIAGNOSTIC_LABEL
from .base import LawBase
from .budget import GROUND_TRUTH, disturbance_budget
from .model import zoh

G0 = 9.80665
ETA_OVER_D = 0.5
E_REQ_DEG = 0.25
STA_STEP_FRACTION = 0.5
STA_K1, STA_K2 = 1.5, 1.1
STA_CHECK_S = 3.0
STA_BAND_FRACTION = 0.9
CHATTER_WINDOW_S = 1.0
MODEL_LABEL = "MODEL-BASED — simulator's own mechanism parameters"
BASE_HAT_LABEL = ('gravity from attitude_hat (mount frame), base rate from the gyro, linear and angular base accelerations '
                  'NOT ESTIMATED (0)')
INVERSE_LABEL = ('per-axis inverse M(q)[k,k]: the cross-axis term M[k,j] qdd_j is NOT COMPENSATED (no cross-axis acceleration '
                 'in the signal set)')
STA_LEVEL_A_REASON = ('SUPER_TWISTING is UNAVAILABLE at LEVEL A: the voltage command acts through the current state, so the '
                      'relative degree from the command to s is 2 (the super-twisting algorithm needs relative degree 1: '
                      'LEVELS B and A-QS only)')
IDEAL_ROLE = ("full-information bound for the COMPUTED_TORQUE inverse-dynamics law (true q, q', i, base motion, wind torque; "
              'pair with the GROUND_TRUTH_DIAGNOSTIC estimator); not an optimality proof')
WIDENED = 'BOUNDARY LAYER WIDENED'
EFFECTIVELY_LINEAR = 'LAYER COVERS ENVELOPE — EFFECTIVELY LINEAR'
NOT_ENFORCEABLE = 'REACHING CONDITION NOT ENFORCEABLE'
MIN_ZETA_NOT_MET = 'MIN ZETA NOT MET'
STA_LIMIT_CYCLE = 'STA LIMIT CYCLE EXCEEDS REQUIREMENT ON DESIGN MODEL'


def _sign(x):
    return 1.0 if x > 0. else -1.0 if x < 0. else 0.0


# ------------------------------------------------------------------------------------------------ design checks
def plant_matrices(m, J, b):
    """Continuous (A, B) of the per-axis design model (form of m) with inertia J and viscous b: model.continuous with J, b given
    (the believed model of a model-error study)."""
    if m.form == 'A':
        KN = m.K*m.N
        return (np.array([[0., 1., 0.], [0., -b/J, KN/J], [0., -KN/m.L, -m.R/m.L]]), np.array([[0.], [0.], [1./m.L]]))
    if m.form == 'A-QS':
        KN = m.K*m.N
        return np.array([[0., 1.], [0., -(b+KN*KN/m.R)/J]]), np.array([[0.], [KN/(m.R*J)]])
    return np.array([[0., 1.], [0., -b/J]]), np.array([[0.], [m.N/J]])


def _actuator_gains(m):
    """u = a tau* + emf w_hat (model.actuator): a = R/(K N), emf = K N at A / A-QS; a = 1/N, emf = 0 at B."""
    return (1./m.N, 0.) if m.form == 'B' else (m.R/(m.K*m.N), m.K*m.N)


def linear_loop(m, J, b, Kp, Kd, b_hat, tau_f, Ts):
    """Regulation loop of tau* = -Kp y - Kd w_hat + b_hat w_hat, u = a tau* + emf w_hat on the design model (J, b). Returns (least-
    damped zeta and stability of the continuous loop with the rate estimator as the lag 1/(1 + tau_f s), spectral radius of the
    sampled loop: ZOH plant + RateEstimator rate_k = (1 - alpha) rate_k-1 + (alpha/Ts)(y_k - y_k-1), alpha = Ts/(tau_f + Ts))."""
    A, B = plant_matrices(m, J, b); n = A.shape[0]
    a, emf = _actuator_gains(m)
    gy, gr = -Kp*a, (-Kd + b_hat)*a + emf
    c = np.zeros(n); c[0] = 1.
    tf = tau_f if tau_f > 0 else Ts
    Acl = np.zeros((n+1, n+1))
    Acl[:n, :n] = A + B@(gy*c).reshape(1, -1); Acl[:n, n] = B[:, 0]*gr
    Acl[n, 1] = 1./tf; Acl[n, n] = -1./tf
    p = np.linalg.eigvals(Acl)
    cplx = [x for x in p if abs(x.imag) > 1e-9]
    zeta = float(min(-x.real/abs(x) for x in cplx)) if cplx else 1.
    Ad, Bd = zoh(A, B, Ts)
    alpha = Ts/(tau_f+Ts)
    dr = np.zeros(n+2); dr[:n] = alpha/Ts*c; dr[n] = 1.-alpha; dr[n+1] = -alpha/Ts
    vr = np.zeros(n+2); vr[:n] = gy*c; vr = vr + gr*dr
    F = np.zeros((n+2, n+2)); F[:n, :n] = Ad; F[:n, :] += Bd@vr.reshape(1, -1); F[n, :] = dr; F[n+1, :n] = c
    return zeta, bool(np.all(p.real < 0)), float(np.max(np.abs(np.linalg.eigvals(F))))


def resolve_stiffness(targets, J_b, evaluate):
    """DesignTargets rule: S <- 0.7 S (floor) until evaluate(w)['accept'], w = sqrt(S / J_b). Returns (S, w, iterations)."""
    from marine_sat_sim.advanced.control import STIFFNESS_REDUCTION
    S, floor = float(targets.stiffness_Nm_rad), float(targets.stiffness_floor_Nm_rad)
    iterations = []
    while True:
        w = math.sqrt(S/J_b)
        rec = dict(evaluate(w), stiffness_Nm_rad=S, w_rad_s=w)
        iterations.append(rec)
        if rec['accept'] or S <= floor+1e-9:
            return S, w, iterations
        S = max(floor, STIFFNESS_REDUCTION*S)


def sta_sampled_check(m, J_b, b_b, lam, k1, k2, tau_f, Ts, d_step, duration=STA_CHECK_S):
    """Discrete closed loop of SUPER_TWISTING (regulation, r = 0) on the believed design model with the RateEstimator, the command
    clipped to model.window(w_hat) and the law's anti-windup (v frozen when clipped and sign(s) pushes further), from rest under a
    constant disturbance torque d_step. Returns peak / middle-third / last-third max |s|, the late |e| band and the verdict."""
    A, B = plant_matrices(m, J_b, b_b); n = A.shape[0]
    E = np.zeros((n, 1)); E[1, 0] = 1./J_b
    Ad, BE = zoh(A, np.hstack([B, E]), Ts)
    Bd, Ed = BE[:, 0], BE[:, 1]*float(d_step)
    a, emf = _actuator_gains(m)
    alpha = Ts/(tau_f+Ts)
    x = np.zeros(n); prev = rate = v = 0.
    N = int(round(duration/Ts)); s_abs = np.empty(N); e_abs = np.empty(N); finite = True; clipped = 0
    third = N//3; clipped_late = 0
    for i in range(N):
        y = x[0]
        rate += alpha*((y-prev)/Ts - rate); prev = y
        s = -rate - lam*y
        sg = _sign(s)
        u_raw = a*(J_b*(-lam*rate + k1*math.sqrt(abs(s))*sg + v) + b_b*rate) + emf*rate
        lo, hi = m.window(rate)
        direction = 1 if u_raw > hi else -1 if u_raw < lo else 0
        u = min(max(u_raw, lo), hi); clipped += direction != 0; clipped_late += direction != 0 and i >= 2*third
        if not (direction != 0 and direction*sg > 0):
            v += Ts*k2*sg
        x = Ad@x + Bd*u + Ed
        s_abs[i], e_abs[i] = abs(s), abs(y)
        if not (math.isfinite(s) and np.all(np.isfinite(x))):
            finite = False; s_abs[i:] = e_abs[i:] = np.inf
            break
    peak, mid, late = float(np.max(s_abs)), float(np.max(s_abs[third:2*third])), float(np.max(s_abs[2*third:]))
    ok = bool(finite and late <= 1.05*mid + 1e-12*peak and late <= STA_BAND_FRACTION*peak and clipped_late == 0)
    return dict(accept=ok, finite=finite, peak_s=peak, band_mid_s=mid, band_late_s=late, band_late_over_lambda_rad=late/lam,
                e_late_rad=float(np.max(e_abs[2*third:])), clipped_ticks=int(clipped), clipped_late_ticks=int(clipped_late),
                clipped_to_window=True,
                d_step_Nm=float(d_step), duration_s=duration, Ts_s=Ts, rate_filter_s=tau_f)


# ------------------------------------------------------------------------------------------------ helpers
class _Params:
    """Resolved parameters with provenance labels (USER INPUT when given, else the default's label)."""
    def __init__(self, family, given, allowed):
        extra = set(given) - set(allowed)
        if extra:
            raise ValueError(f'{family}: unknown params {sorted(extra)} (allowed: {sorted(allowed)})')
        self.family, self.given, self.record = family, dict(given), {}

    def get(self, name, default, label, low=None, strict=True):
        if name in self.given:
            v = self.given[name]
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
                raise ValueError(f'{self.family}: params.{name} must be a finite number, got {v!r}')
            v, label = float(v), 'USER INPUT'
        else:
            v = float(default)
        if low is not None and (v <= low if strict else v < low):
            raise ValueError(f'{self.family}: params.{name} = {v!r} must be {">" if strict else ">="} {low:g}')
        self.record[name] = dict(value=v, label=label)
        return v

    def targets(self):
        from marine_sat_sim.advanced.control import DesignTargets
        if 'design' in self.given:
            if not isinstance(self.given['design'], dict):
                raise ValueError(f'{self.family}: params.design must be a dict of DesignTargets fields')
            t, label = DesignTargets.model_validate(self.given['design']), 'USER INPUT'
        else:
            t, label = DesignTargets(), 'ASSUMED DesignTargets defaults (drive_design/sizing constants)'
        self.record['design'] = dict(value=t.model_dump(), label=label)
        return t


class _Reversals:
    """Chattering metric: sign reversals of the command increment du per second over the last CHATTER_WINDOW_S (stepped ticks).
    A smooth command gives about 0; a two-tick limit cycle gives 1/Ts."""
    def __init__(self, Ts, window_s=CHATTER_WINDOW_S):
        self.Ts = float(Ts)
        self.events = deque(maxlen=max(1, int(round(window_s/self.Ts))))
        self.prev_u, self.prev_du = None, 0.

    def update(self, u):
        event = 0
        if self.prev_u is not None:
            du = u - self.prev_u
            if du != 0.:
                if self.prev_du != 0. and (du > 0.) != (self.prev_du > 0.):
                    event = 1
                self.prev_du = du
        self.prev_u = u
        self.events.append(event)
        return sum(self.events)/(len(self.events)*self.Ts)

    def gap(self):
        """Hold tick: the plant received 0, so the next increment is not a reversal of the law's command."""
        self.prev_u, self.prev_du = None, 0.


# ------------------------------------------------------------------------------------------------ common machinery
class _ModelLaw(LawBase):
    allowed = ()
    label = MODEL_LABEL
    scaled = True                       # model_scale / friction_scale accepted

    def __init__(self, spec, ctx):
        m = ctx.model
        if m is None:
            raise ValueError(f'{self.family}: needs the per-axis plant model (a scenario with a mechanism); none at {ctx.level}')
        if getattr(m, 'mount_rotation', None) is None:
            raise ValueError(f'{self.family}: the plant model carries no mount rotation (gravity of h_hat cannot be placed)')
        if not hasattr(m, 'imu_to_body'):
            raise ValueError(f'{self.family}: the plant model carries no IMU frame field (controllers/model.py imu_to_body)')
        self.ctx = ctx
        self.m, self.k, self.Ts, self.level, self.form, self.axis = m, ctx.k, float(ctx.Ts), ctx.level, m.form, ctx.axis
        self.P = np.array(m.mount_rotation, float)
        self.R_imu = np.eye(3) if m.imu_to_body is None else np.array(m.imu_to_body, float)
        self.par = _Params(self.family, spec.params, self.allowed)
        self.targets = self.par.targets()
        if self.scaled:
            self.sm = self.par.get('model_scale', 1., "DEFAULT 1 = simulator's own mechanism parameters (M and h scaled together)", low=0.)
            self.sf = self.par.get('friction_scale', 1., 'DEFAULT 1 = bound friction parameters (b, Coulomb)', low=0., strict=False)
        else:
            self.sm = self.sf = 1.
        self.J0 = float(m.J())
        self.J_b, self.b_b = self.sm*self.J0, self.sf*m.b
        self.tau_f = float((ctx.reference or {}).get('rate_filter_s', 0.02))
        self.tau_auth, self.tau_auth_label = self._authority()
        self.rev = _Reversals(self.Ts)
        self.cols = dict(tau_star=0., h_hat=0., e=0., e_dot=0., authority_lost=0., du_reversals_per_s=0.)
        self.design_out, self.warnings = {}, []

    # ---- design
    def _authority(self):
        m = self.m
        if m.form == 'B':
            return m.N*m.T_peak, 'DERIVED N T_peak (joint)'
        if m.I_lim is not None:
            return m.K*m.N*m.I_lim, 'DERIVED K N I_lim (joint)'
        return m.K*m.N*m.V_bus/m.R, 'DERIVED K N V_bus / R (joint stall torque; current limit UNKNOWN)'

    def _linear_eval(self, gains_of_w):
        def evaluate(w):
            Kp, Kd = gains_of_w(w)
            z, st, rho = linear_loop(self.m, self.J_b, self.b_b, Kp, Kd, self.b_b, self.tau_f, self.Ts)
            return dict(continuous_zeta=z, continuous_stable=st, sampled_spectral_radius=rho,
                        accept=bool(z >= self.targets.min_zeta and rho < 1.))
        return evaluate

    def _design(self, gains_of_w, user_w=None):
        """Resolve w by the design rule on the linear loop (or take the USER value), check the sampled loop, record. Returns w."""
        evaluate = self._linear_eval(gains_of_w)
        if user_w is None:
            S, w, its = resolve_stiffness(self.targets, self.J_b, evaluate)
            method = 'DesignTargets rule: S <- 0.7 S until continuous zeta >= min_zeta and sampled rho < 1 (floor)'
        else:
            w = user_w; S = self.J_b*w*w
            its = [dict(evaluate(w), stiffness_Nm_rad=S, w_rad_s=w)]
            method = 'USER rate: no iteration, sampled loop checked'
        rho, zeta = its[-1]['sampled_spectral_radius'], its[-1]['continuous_zeta']
        if not rho < 1.:
            raise ValueError(f'{self.family} ({self.axis}, level {self.level}): the linear loop of the law is unstable in the sampled '
                             f'loop (spectral radius {rho:.4f} >= 1 at S = {S:.4g} N m/rad, w = {w:.4g} rad/s, rate filter '
                             f'{self.tau_f:g} s, Ts {self.Ts:g} s)')
        met = bool(zeta >= self.targets.min_zeta)
        if not met:
            where = 'stiffness floor' if S <= self.targets.stiffness_floor_Nm_rad+1e-9 else 'USER rate'
            self.warnings.append(f'{MIN_ZETA_NOT_MET}: continuous zeta {zeta:.3f} < min_zeta {self.targets.min_zeta:g} at '
                                 f'S = {S:.4g} N m/rad ({where})')
        Kp, Kd = gains_of_w(w)
        true = linear_loop(self.m, self.J0, self.m.b, Kp, Kd, self.b_b, self.tau_f, self.Ts)
        self.design_out.update(design_method=method, stiffness_Nm_rad=S, iterations=its, sampled_spectral_radius=rho,
                               continuous_zeta=zeta, min_zeta_met=met, achieved_continuous_zeta=zeta,
                               true_model_sampled_spectral_radius=true[2], true_model_continuous_zeta=true[0],
                               true_model_note=('equal to the design values (s_m = s_f = 1)' if self.sm == 1. and self.sf == 1. else
                                                'model-error study: the scaled law on the simulator\'s own model (not refused)'))
        return w

    # ---- model pieces
    def base_hat(self, sig):
        """BaseMotion estimate in the mount frame (see module docstring)."""
        if sig.attitude_hat is None or len(sig.attitude_hat) != 3:
            raise RuntimeError(f'{self.family}: Signals.attitude_hat is required for the gravity term of h_hat')
        if sig.gyro is None or len(sig.gyro) != 3:
            raise RuntimeError(f'{self.family}: Signals.gyro is required for the base-rate term of h_hat')
        g = self.P.T@euler_rotation(*sig.attitude_hat).T@np.array([0., 0., G0])
        w = self.P.T@(self.R_imu@np.asarray(sig.gyro, float))
        z = np.zeros(3)
        return BaseMotion(z, z, w, z, g)

    def inverse_terms(self, q_all, qd_all, base):
        """(M[k,k], h[k]) of the bound mechanism at (q, qd, base)."""
        M, h = self.m.terms(np.asarray(q_all, float), np.asarray(qd_all, float), base)
        return float(M[self.k, self.k]), float(h[self.k])

    def model_terms(self, sig):
        """(M_hat, h_hat, f_hat) from the signals."""
        Mkk, h = self.inverse_terms(sig.y_all, sig.y_rate_all, self.base_hat(sig))
        return self.sm*Mkk, self.sm*h, self.sf*self.m.friction(sig.y_rate)

    def actuate(self, tau, w):
        """(u, direction): direction +1 / -1 when u_raw lies above / below the window, else 0."""
        u_raw = float(self.m.actuator(tau, w))
        lo, hi = self.m.window(w)
        tol = 1e-9*max(1., abs(u_raw))
        direction = 1 if u_raw > hi+tol else -1 if u_raw < lo-tol else 0
        return float(min(max(u_raw, lo), hi)), direction

    # ---- bookkeeping
    def _record(self, u, tau, h, e, e_dot, lost):
        self.cols.update(tau_star=float(tau), h_hat=float(h), e=float(e), e_dot=float(e_dot), authority_lost=1.0 if lost else 0.0,
                         du_reversals_per_s=float(self.rev.update(u)))
        return u

    def hold(self, sig):
        self.rev.gap()
        self.cols.update(tau_star=0., authority_lost=0., e=float(sig.r - sig.y), e_dot=float(sig.r_dot - sig.y_rate))

    def columns(self):
        return dict(self.cols)

    def _parameters(self, derived):
        """par.record split (RT6-08): USER / DEFAULT / ASSUMED entries are identity inputs; DERIVED entries (lambda, phi resolved by the
        eigenvalue / sampled-loop design rule) are design outputs."""
        return {k: v for k, v in self.par.record.items() if str((v or {}).get('label', '')).startswith('DERIVED') is derived}

    def inputs_record(self):
        """Identity inputs only (DESIGN §6): the design warnings (zeta / spectral-radius text) and the DERIVED parameters come from LAPACK
        eigenvalues (platform-dependent last bits) and live in outputs_record (RT6-08)."""
        return dict(family=self.family, method_id=self.method_id, label=self.label, parameters=self._parameters(False),
                    base_hat=BASE_HAT_LABEL, inverse=INVERSE_LABEL, rate_filter_s=self.tau_f,
                    mount_rotation=[list(r) for r in self.m.mount_rotation],
                    imu_frame='identity (no installed IMU)' if self.m.imu_to_body is None else [list(r) for r in self.m.imu_to_body],
                    chattering_metric=f'sign reversals of du per second over the last {CHATTER_WINDOW_S:g} s (ASSUMED window)')

    def outputs_record(self):
        return dict(label=self.label, warnings=list(self.warnings), derived_parameters=self._parameters(True), J_q0_kg_m2=self.J0, J_believed_q0_kg_m2=self.J_b,
                    torque_authority_Nm=self.tau_auth, torque_authority_label=self.tau_auth_label, coupling_q0=self.m.coupling(),
                    level=self.level, form=self.form, Ts_s=self.Ts, output_unit=self.m.output_unit, **self.design_out,
                    note='authority_lost = command outside the actuator window: the guarantees of the law do not hold on those ticks')


# ------------------------------------------------------------------------------------------------ COMPUTED_TORQUE
class ComputedTorque(_ModelLaw):
    family = 'COMPUTED_TORQUE'
    method_id = ('tau* = s_m [M(q)[k,k] (r_ddot + 2 zeta w_c e_dot + w_c^2 e) + h(q, w_hat, base_hat)[k]] + s_f friction(w_hat); '
                 'u = clip(actuator(tau*, w_hat), window(w_hat)); w_c by the DesignTargets rule on the sampled loop')
    allowed = ('design', 'model_scale', 'friction_scale')

    def __init__(self, spec, ctx):
        super().__init__(spec, ctx)
        self.zeta = float(self.targets.zeta)
        J = self.J_b
        self.w_c = self._design(lambda w: (J*w*w, 2*self.zeta*w*J))
        self.design_out.update(w_c_rad_s=self.w_c, zeta=self.zeta,
                               error_dynamics="e'' + 2 zeta w_c e' + w_c^2 e = 0 (exact model and state, no clip)")

    def demand(self, sig):
        """(tau*, h_hat, e, e_dot) of one tick."""
        e, e_dot = sig.r - sig.y, sig.r_dot - sig.y_rate
        M, h, f = self.model_terms(sig)
        tau = M*(sig.r_ddot + 2*self.zeta*self.w_c*e_dot + self.w_c*self.w_c*e) + h + f
        return tau, h, e, e_dot

    def step(self, sig):
        tau, h, e, e_dot = self.demand(sig)
        u, direction = self.actuate(tau, sig.y_rate)
        return self._record(u, tau, h, e, e_dot, direction != 0)


# ------------------------------------------------------------------------------------------------ sliding modes
class _Sliding(_ModelLaw):
    def __init__(self, spec, ctx):
        super().__init__(spec, ctx)
        given = self.par.given.get('disturbance')
        self.budget = disturbance_budget(self.m, ctx, {} if given is None else given)
        self.par.record['disturbance'] = dict(value=given or {}, label='USER INPUT' if given else 'DEFAULT shared budget (controllers/budget.py)')
        self.design_out['disturbance_budget'] = self.budget
        self.cols['s'] = 0.

    def _user_lambda(self):
        return self.par.get('lambda_rad_s', 1., 'USER INPUT', low=0.) if 'lambda_rad_s' in self.par.given else None

    def surface(self, sig):
        e, e_dot = sig.r - sig.y, sig.r_dot - sig.y_rate
        return e, e_dot, e_dot + self.lam*e

    def hold(self, sig):
        super().hold(sig)
        self.cols['s'] = float(self.surface(sig)[2])

    def inputs_record(self):
        b = self.budget
        return dict(super().inputs_record(), disturbance_budget=dict(D_Nm=b['D_Nm'], Ld_rad_s3=b['Ld'], provenance=b['provenance'],
                                                                     design_point=b['design_point']))


class SlidingMode(_Sliding):
    family = 'SMC'
    method_id = ('s = e_dot + lambda e; tau* = s_m [M(q)[k,k] (r_ddot + lambda e_dot) + h(q, w_hat, base_hat)[k]] + s_f friction(w_hat) '
                 '+ k sat(s / phi), k = D + eta (D: shared budget); phi = lambda e_req, widened until the sampled layer loop is stable; '
                 'u = clip(actuator(tau*, w_hat), window(w_hat))')
    allowed = ('design', 'lambda_rad_s', 'disturbance', 'eta_Nm', 'e_req_deg', 'phi_rad_s', 'model_scale', 'friction_scale')

    def __init__(self, spec, ctx):
        super().__init__(spec, ctx)
        self.D = float(self.budget['D_Nm'])
        self.eta = self.par.get('eta_Nm', ETA_OVER_D*self.D, f'ASSUMED {ETA_OVER_D:g} D (reaching margin)', low=0.)
        self.k_sw = self.D + self.eta
        if self.k_sw >= self.tau_auth:
            self.warnings.append(f'{NOT_ENFORCEABLE}: k = D + eta = {self.k_sw:.4g} N m >= joint torque authority {self.tau_auth:.4g} N m '
                                 f'({self.tau_auth_label}; ACTUATOR AUTHORITY)')
        J = self.J_b
        self.lam = self._design(lambda w: (J*w*w, 2*J*w), user_w=self._user_lambda())      # reference layer slope J lambda
        if self._user_lambda() is None:
            self.par.record['lambda_rad_s'] = dict(value=self.lam, label='DERIVED sqrt(S / J_b(q0)), S by the DesignTargets rule on '
                                                                         'the reference layer loop (k/phi = J_b lambda)')
        self.e_req = math.radians(self.par.get('e_req_deg', E_REQ_DEG, f'DEFAULT {E_REQ_DEG:g} deg (the run pointing requirement is a '
                                                                       'project display setting not visible to the law)', low=0.))
        if 'phi_rad_s' in self.par.given:
            self.phi = self.par.get('phi_rad_s', 1., 'USER INPUT', low=0.)
            ev, widened = self._layer_eval(self.phi), False
        else:
            self.phi, ev, widened = self._layer(self.lam*self.e_req)
            self.par.record['phi_rad_s'] = dict(value=self.phi, label=('DERIVED lambda e_req' if not widened else
                                                                       'DERIVED: lambda e_req WIDENED to the smallest layer meeting '
                                                                       'zeta >= min_zeta and rho < 1'))
        self.layer_rho, self.layer_zeta = ev['sampled_spectral_radius'], ev['continuous_zeta']
        if not self.layer_rho < 1.:
            raise ValueError(f'SMC ({self.axis}): phi = {self.phi:g} rad/s gives a sampled boundary-layer loop with spectral radius '
                             f'{self.layer_rho:.4f} >= 1')
        layer_met = bool(self.layer_zeta >= self.targets.min_zeta)
        if not layer_met:
            self.warnings.append(f'{MIN_ZETA_NOT_MET} (boundary layer): continuous zeta {self.layer_zeta:.3f} < min_zeta '
                                 f'{self.targets.min_zeta:g} at phi = {self.phi:.4g} rad/s')
        e_layer, e_env = self.phi/self.lam, self.D/(self.J_b*self.lam*self.lam)
        if widened:
            self.warnings.append(f'{WIDENED}: phi/lambda = {e_layer:.4g} rad (requirement {self.e_req:.4g} rad not enforceable at '
                                 f'this Ts)')
        if e_layer >= e_env:
            self.warnings.append(f'{EFFECTIVELY_LINEAR}: phi/lambda = {e_layer:.4g} rad >= D/S = {e_env:.4g} rad (the budget never '
                                 f'drives |s| past phi in steady operation)')
        self.design_out.update(lambda_rad_s=self.lam, D_Nm=self.D, eta_Nm=self.eta, k_Nm=self.k_sw, phi_rad_s=self.phi,
                               e_req_rad=self.e_req, layer_half_width_rad=e_layer, operating_error_envelope_rad=e_env,
                               layer_widened=widened, layer_slope_Nm_s_rad=self.k_sw/self.phi, layer_spectral_radius=self.layer_rho,
                               layer_continuous_zeta=self.layer_zeta, layer_min_zeta_met=layer_met,
                               reaching_time_bound_s_per_unit_s0=self.J0/self.eta, steady_error_bound_rad=e_layer,
                               guarantees='matched model, |d| <= D, no clip: |s| <= phi within J|s0|/eta and kept; |e| <= phi/lambda')

    def _layer_eval(self, phi):
        """The boundary-layer loop (slope k/phi) under the rule of every law: continuous zeta >= min_zeta and sampled rho < 1."""
        slope = self.k_sw/phi
        z, st, rho = linear_loop(self.m, self.J_b, self.b_b, slope*self.lam, self.J_b*self.lam + slope, self.b_b, self.tau_f, self.Ts)
        return dict(continuous_zeta=z, continuous_stable=st, sampled_spectral_radius=rho, accept=bool(z >= self.targets.min_zeta and rho < 1.))

    def _layer(self, phi_req):
        """(phi, evaluation, widened): phi_req when its layer loop meets the rule; else the smallest phi between phi_req and the
        reference layer k/(J_b lambda) that does (geometric bisection); the reference layer itself (MIN ZETA NOT MET recorded by the
        caller) when it misses min_zeta too (lambda at the stiffness floor)."""
        ev = self._layer_eval(phi_req)
        ref = self.k_sw/(self.J_b*self.lam)
        if ev['accept'] or ref <= phi_req:
            return phi_req, ev, False
        ev_hi = self._layer_eval(ref)
        if not ev_hi['accept']:
            return ref, ev_hi, True
        lo, hi = phi_req, ref
        for _ in range(80):
            mid = math.sqrt(lo*hi)
            e = self._layer_eval(mid)
            if e['accept']:
                hi, ev_hi = mid, e
            else:
                lo = mid
            if hi/lo < 1+1e-6:
                break
        return hi, ev_hi, True

    def demand(self, sig):
        e, e_dot, s = self.surface(sig)
        M, h, f = self.model_terms(sig)
        tau = M*(sig.r_ddot + self.lam*e_dot) + h + f + self.k_sw*max(-1., min(1., s/self.phi))
        return tau, h, e, e_dot, s

    def step(self, sig):
        tau, h, e, e_dot, s = self.demand(sig)
        u, direction = self.actuate(tau, sig.y_rate)
        self.cols['s'] = float(s)
        return self._record(u, tau, h, e, e_dot, direction != 0)


class SuperTwisting(_Sliding):
    family = 'SUPER_TWISTING'
    method_id = ('s = e_dot + lambda e; tau* = s_m [M(q)[k,k] (r_ddot + lambda e_dot + k1 |s|^0.5 sign(s) + v) + h(q, w_hat, base_hat)[k]] '
                 '+ s_f friction(w_hat); v+ = v + Ts k2 sign(s) (frozen on freeze_integral, hold, clip pushing further); '
                 'k1 = 1.5 sqrt(Ld), k2 = 1.1 Ld (Ld: shared budget); lambda accepted by the sampled nonlinear STA check')
    allowed = ('design', 'lambda_rad_s', 'disturbance', 'e_req_deg', 'model_scale', 'friction_scale')

    def __init__(self, spec, ctx):
        if ctx.model is not None and ctx.model.form == 'A':
            raise ValueError(f'{STA_LEVEL_A_REASON} (axis {ctx.axis}, level {ctx.level})')
        super().__init__(spec, ctx)
        self.Ld = float(self.budget['Ld'])
        if not self.Ld > 0.:
            raise ValueError(f'SUPER_TWISTING ({self.axis}): the disturbance-derivative bound Ld must be > 0 (budget {self.Ld!r})')
        self.k1, self.k2 = STA_K1*math.sqrt(self.Ld), STA_K2*self.Ld
        self.e_req = math.radians(self.par.get('e_req_deg', E_REQ_DEG, f'DEFAULT {E_REQ_DEG:g} deg (the run pointing requirement is a '
                                                                       'project display setting not visible to the law)', low=0.))
        D = float(self.budget['D_Nm'])
        if D >= self.tau_auth:
            d_step = STA_STEP_FRACTION*self.tau_auth
            self.warnings.append(f'{NOT_ENFORCEABLE}: budget D = {D:.4g} N m >= joint torque authority {self.tau_auth:.4g} N m '
                                 f'({self.tau_auth_label}; ACTUATOR AUTHORITY); the acceptance step is limited to {d_step:.4g} N m')
        else:
            d_step = D

        def evaluate(w, Ts=self.Ts, tau_f=self.tau_f):
            return sta_sampled_check(self.m, self.J_b, self.b_b, w, self.k1, self.k2, tau_f, Ts, d_step)
        user = self._user_lambda()
        if user is None:
            S, lam, its = resolve_stiffness(self.targets, self.J_b, evaluate)
            method = 'DesignTargets rule: S <- 0.7 S until the sampled nonlinear STA check settles (floor)'
            self.par.record['lambda_rad_s'] = dict(value=lam, label='DERIVED sqrt(S / J_b(q0)), S by the DesignTargets rule with the '
                                                                    'sampled nonlinear STA check')
        else:
            lam = user; S = self.J_b*lam*lam
            its = [dict(evaluate(lam), stiffness_Nm_rad=S, w_rad_s=lam)]
            method = 'USER lambda: sampled nonlinear STA check only'
        check = its[-1]
        if not check['accept']:
            raise ValueError(f'SUPER_TWISTING ({self.axis}, level {self.level}): the sampled closed loop (k1 {self.k1:.4g}, k2 {self.k2:.4g}, '
                             f'lambda {lam:.4g} rad/s, Ts {self.Ts:g} s, rate filter {self.tau_f:g} s) does not settle into a bounded |s| '
                             f'band under the budget step D = {d_step:.4g} N m (late band {check["band_late_s"]:.4g} vs peak '
                             f'{check["peak_s"]:.4g} rad/s)')
        self.lam = lam
        if not check['band_late_over_lambda_rad'] <= self.e_req:
            self.warnings.append(f'{STA_LIMIT_CYCLE}: late |s| band / lambda = {check["band_late_over_lambda_rad"]:.4g} rad > e_req '
                                 f'{self.e_req:.4g} rad (clipped check, step {d_step:.4g} N m)')
        half = evaluate(lam, Ts=self.Ts/2)
        exact, exact_half = evaluate(lam, tau_f=0.), evaluate(lam, Ts=self.Ts/2, tau_f=0.)

        def order(a, b):
            return math.log2(a['band_late_s']/b['band_late_s']) if a['band_late_s'] > 0 and b['band_late_s'] > 0 else None
        p_filt, p_exact = order(check, half), order(exact, exact_half)
        self.v = 0.
        self.cols['v_int'] = 0.
        self.design_out.update(design_method=method, stiffness_Nm_rad=S, iterations=its, sta_check=check, e_req_rad=self.e_req,
                               requirement_met_on_design_model=bool(check['band_late_over_lambda_rad'] <= self.e_req),
                               min_zeta_met='not applicable (nonlinear sampled check)', lambda_rad_s=self.lam, Ld_rad_s3=self.Ld,
                               k1=self.k1, k2=self.k2, sampled_order_with_rate_filter=p_filt, sampled_order_exact_rate=p_exact,
                               relative_degree='1 from the command to s (LEVEL B torque, LEVEL A-QS algebraic current)',
                               sampled_accuracy=(f'steady |s| = O(Ts^2) for an EXACT rate (design model order {p_exact if p_exact is None else round(p_exact, 2)}); '
                                                 f'with the rate filter {self.tau_f:g} s ({self.tau_f/self.Ts:g} Ts) the measured order on the '
                                                 f'design model is {p_filt if p_filt is None else round(p_filt, 2)}'))

    def reset(self, sig):
        self.v = 0.

    def step(self, sig):
        e, e_dot, s = self.surface(sig)
        sg = _sign(s)
        M, h, f = self.model_terms(sig)
        tau = M*(sig.r_ddot + self.lam*e_dot + self.k1*math.sqrt(abs(s))*sg + self.v) + h + f
        u, direction = self.actuate(tau, sig.y_rate)
        if not (sig.freeze_integral or (direction != 0 and direction*sg > 0)):
            self.v += self.Ts*self.k2*sg
        self.cols.update(s=float(s), v_int=float(self.v))
        return self._record(u, tau, h, e, e_dot, direction != 0)


# ------------------------------------------------------------------------------------------------ IDEAL_UPPER_BOUND
class IdealUpperBound(_ModelLaw):
    family = 'IDEAL_UPPER_BOUND'
    method_id = ("COMPUTED_TORQUE (same design rule) on plant truth: tau* = M(q)[k,k] (r_ddot + 2 zeta w_c (r_dot - q') + "
                 "w_c^2 (r - q)) + h(q, q', base)[k] + friction(q') - wind[k]; LEVEL A: mean-current inverse with the true i; "
                 "A-QS / B: actuator(tau*, q')")
    allowed = ('design',)
    label = f'{DIAGNOSTIC_LABEL}: {IDEAL_ROLE}'
    scaled = False

    def __init__(self, spec, ctx):
        if not ctx.diagnostic:
            raise ValueError(f'IDEAL_UPPER_BOUND must be registered in DIAGNOSTIC_FAMILIES (plant truth is given only to them); '
                             f'{DIAGNOSTIC_LABEL}')
        run = dict(getattr(ctx, 'run', None) or {})
        if run.get('estimator_visible'):
            if run.get('estimator_kind') != GROUND_TRUTH:
                raise ValueError(f'IDEAL_UPPER_BOUND ({DIAGNOSTIC_LABEL}) is defined with the {GROUND_TRUTH} estimator; this run uses '
                                 f'{run.get("estimator_kind")} (set estimator kind {GROUND_TRUTH})')
            self.estimator_check = f'{GROUND_TRUTH} (visible to the law and checked)'
        else:
            self.estimator_check = 'NOT VISIBLE to the law (no resolved spec): recorded per tick in estimator_ground_truth'
        super().__init__(spec, ctx)
        self.zeta = float(self.targets.zeta)
        J = self.J_b
        self.w_c = self._design(lambda w: (J*w*w, 2*self.zeta*w*J))       # the COMPUTED_TORQUE gains (estimated-rate loop)
        m = self.m
        self.beta = None
        if m.form == 'A':
            tau_e = m.L/m.R
            self.beta = (tau_e/self.Ts)*(-math.expm1(-self.Ts/tau_e))
            self.design_out.update(electrical_tau_s=tau_e, mean_current_beta=self.beta,
                                   level_a_inverse="u = R (i* - beta i)/(1 - beta) + K N q', clipped to the bus; the plant current limit acts")
        self.design_out.update(w_c_rad_s=self.w_c, zeta=self.zeta, estimator_check=self.estimator_check,
                               design_note='gains of COMPUTED_TORQUE (same rule, same rate-filter loop) so the bound isolates information')
        self.cols.update(wind_torque=0., diagnostic_only=1.0, estimator_ground_truth=0.)

    def _truth(self, sig):
        tr = sig.truth
        if tr is None:
            raise RuntimeError(f'IDEAL_UPPER_BOUND ({DIAGNOSTIC_LABEL}): Signals.truth is None — refusing to run on estimates')
        if tr.base is None or tr.wind_torque is None:
            raise RuntimeError(f'IDEAL_UPPER_BOUND ({DIAGNOSTIC_LABEL}): truth without base motion or wind torque')
        return tr

    def reset(self, sig):
        self._truth(sig)

    def demand(self, sig):
        """(tau*, h, e, e_dot, wind) on truth."""
        tr = self._truth(sig)
        q, qd = np.asarray(tr.q, float), np.asarray(tr.qd, float)
        k = self.k
        e, e_dot = sig.r - q[k], sig.r_dot - qd[k]
        Mkk, h = self.inverse_terms(q, qd, tr.base)
        wind = float(tr.wind_torque[k])
        tau = Mkk*(sig.r_ddot + 2*self.zeta*self.w_c*e_dot + self.w_c*self.w_c*e) + h + self.m.friction(qd[k]) - wind
        return tau, h, e, e_dot, wind

    def step(self, sig):
        tau, h, e, e_dot, wind = self.demand(sig)
        tr = sig.truth; m = self.m; w = float(tr.qd[self.k])
        if m.form == 'A':
            KN = m.K*m.N
            i_star = tau/KN
            u_raw = m.R*(i_star - self.beta*float(tr.i[self.k]))/(1. - self.beta) + KN*w
            V = m.V_bus
            u = float(min(max(u_raw, -V), V))
            lost = abs(u_raw) > V*(1+1e-9) or (m.I_lim is not None and abs(i_star) > m.I_lim*(1+1e-9))
        else:
            u, direction = self.actuate(tau, w)
            lost = direction != 0
        gt = sig.attitude_hat is not None and all(abs(float(a)-float(b)) <= 1e-12 for a, b in zip(sig.attitude_hat[:2], tr.attitude[:2]))
        self.cols.update(wind_torque=wind, estimator_ground_truth=1.0 if gt else 0.0)
        return self._record(u, tau, h, e, e_dot, lost)

    def hold(self, sig):
        self.rev.gap()
        self.cols.update(tau_star=0., authority_lost=0.)

    def inputs_record(self):
        rec = super().inputs_record()
        rec.update(warning=DIAGNOSTIC_LABEL, diagnostic=True, deployable=False, role=IDEAL_ROLE, estimator_check=self.estimator_check,
                   base_hat='TRUE base motion (scenario.base_motion: gravity, rates and accelerations)',
                   truth_used="q, q' (both joints), i (LEVEL A), base motion, wind torque, friction at the true rate",
                   estimator_requirement='GROUND_TRUTH_DIAGNOSTIC (column estimator_ground_truth)')
        return rec

    def outputs_record(self):
        return dict(super().outputs_record(), warning=DIAGNOSTIC_LABEL, diagnostic=True, role=IDEAL_ROLE)


# ------------------------------------------------------------------------------------------------ factories
def make_computed_torque(spec, ctx):
    return ComputedTorque(spec, ctx)


def make_smc(spec, ctx):
    return SlidingMode(spec, ctx)


def make_super_twisting(spec, ctx):
    return SuperTwisting(spec, ctx)


def make_ideal_upper_bound(spec, ctx):
    return IdealUpperBound(spec, ctx)

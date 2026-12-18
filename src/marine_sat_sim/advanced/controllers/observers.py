"""Controller Lab U4 — observer-based laws: DOB (nominal law + disturbance observer) and ADRC (linear ADRC with a third-order
extended state observer). Separate laws (DESIGN §2); per axis, command unit u of the level (V at A / A-QS / historical binding,
motor-shaft N m at B); y = encoder joint angle; Ts = control period; the observers run on the encoder only (i_meas not used).

DOB  (levels A, A-QS, B and the historical binding = form A; refused without a plant model)
  observer   the axis design model (model.continuous at q0: A x = [theta, w, i], A-QS / B x = [theta, w]) augmented with the joint
             disturbance torque d (N m, the E column) and d' = 0:   x_a = [x, d],  A_a = [[A, E], [0, 0]],  B_a = [B; 0],  C_a = [C, 0];
             (Phi, Gam) = ZOH(A_a, B_a, Ts).  Requested poles p_j = exp(-w_o r_j Ts), r_j = 1 + DOB_POLE_STEP j (j = 0..n_a-1;
             form A: ELECTRICAL_POLE_RULE):
             distinct because scipy.signal.place_poles cannot place a repeated pole more often than rank(C_a) = 1 (one encoder).
             L = place_poles(Phi^T, C_a^T, p).gain_matrix^T  ->  eig(Phi - L C_a) = p.  Current form (the estimate uses y_k):
               x_hat = x_bar + M (y - C_a x_bar),  M = Phi^-1 L;    x_bar+ = Phi x_hat + Gam u      (u = the CLIPPED command)
             The prior error obeys e+ = (Phi - L C_a) e; the posterior error has the same eigenvalues ((I - M C_a) Phi).
  nominal    PD on the nominal model (+ reference feedforward), DesignTargets S, zeta (declared choice, see NOMINAL_CHOICE):
               tau_nom = J0 r_ddot + c (r_dot - w_hat) + S (r - theta_hat) + b w_hat,   c = 2 zeta sqrt(S J0),   J0 = M(q0)[k,k]
             (exact estimates, nominal model: J0 e'' + c e' + S e = 0). S <- 0.7 S down to the floor until the least-damped zeta
             of the SAMPLED nominal loop >= min_zeta (the design_axis rule; at the defaults no reduction happens).
  law        tau* = tau_nom - d_hat;  u_raw = act(tau*);  u = clip(u_raw, model.window(w_hat))   so  u_raw = u_nom - act'(d_hat):
               A-QS   act(tau) = R tau/(K N) + K N w_hat                       (model.actuator: back-EMF cancelled with w_hat)
               B      act(tau) = tau / N
               A      act(tau) = R (tau/(K N) - a i_hat)/(1 - a) + K N w_hat,  a = exp(-Ts R/L)   (nominal winding inverse: the
                      current at the end of the tick equals tau/(K N) at constant speed; the steady map alone leaves the sampled
                      nominal loop at zeta ~ 0.17 on the fixture, L/R = 2 Ts; the inverse multiplies the torque-to-voltage
                      gain by 1/(1 - a) = 2.5 there, so the encoder-noise command is about 2.5x that of A-QS: recorded)

ADRC  (levels A-QS and B only; refused at A / historical binding, see ADRC_LEVEL_A_REASON)
  model      y'' = f + b0 u, f = total disturbance (everything but b0 u: back-EMF and viscous damping, gravity, wind, Coulomb,
             coupling, b0 error).  Extended state z = [y, y', f], ZOH with f constant over the tick:
               Phi_e = [[1, Ts, Ts^2/2], [0, 1, Ts], [0, 0, 1]],  Gam_e = b0 [Ts^2/2, Ts, 0]^T,  C_e = [1, 0, 0]
  LESO       bandwidth parameterization: continuous gains [3 w_o, 3 w_o^2, w_o^3] = characteristic polynomial (s + w_o)^3; its ZOH
             counterpart puts the three observer poles at z = beta = exp(-w_o Ts). Current form (as DOB), closed form
               M_e = [1 - beta^3,  3 (1 - beta)^2 (1 + beta)/(2 Ts),  (1 - beta)^3 / Ts^2]
             (equal to Ackermann's formula for (z - beta)^3, test; the current discrete ESO form attributed to Miklosovic, Radke
             and Gao 2006: LITERATURE — UNVERIFIED against the paper text, the test is the evidence), and
             L_e = Phi_e M_e -> det(zI - Phi_e + L_e C_e) = (z - beta)^3.  Limit Ts -> 0: L_e/Ts -> [3 w_o, 3 w_o^2, w_o^3] (test).
               z_hat = z_bar + M_e (y - z_bar1);   z_bar+ = Phi_e z_hat + Gam_e u      (u = the CLIPPED command)
  law        u0 = (w_c^2 (r - z1) + 2 w_c (r_dot - z2) + r_ddot - z3)/b0,   u = clip(u0, model.window(z2))
  rules      w_c = sqrt(S/J0) (DesignTargets S; the DESIGN law fixes 2 w_c, i.e. zeta = 1); b0 = torque_gain/J0
             (A-QS: K N/(R J0) rad/s^2 per V, B: N/J0 rad/s^2 per motor-shaft N m), DERIVED; USER b0 for model-error studies.

Both laws: w_o = USER, else min(OBSERVER_FACTOR w_c, W_O_TS_MAX/Ts) with w_c = sqrt(S_target/J0). Guard: w_o Ts > W_O_TS_MAX is
refused (the observer time constant would be shorter than one control period: near-deadbeat, the estimate is the last samples'
noise; the recorded closed-loop noise gain grows steeply). Design checks recorded in outputs_record and refused when they fail:
observer poles (DOB: max |achieved - requested| <= POLE_TOLERANCE; ADRC: characteristic-polynomial coefficients within
POLE_TOLERANCE, the eigenvalues of a triple pole are determined only to ~eps^(1/3)), spectral radius of the sampled closed loop
(plant design model at q0 + observer + law, unsaturated) < 1. DOB also records the separation check (closed-loop eigenvalues =
nominal-loop eigenvalues + observer poles); ADRC records the closed-loop radius at b0 x (1 -/+ B0_ROBUSTNESS) (flag, not refusal).
freeze_integral is not used: the disturbance state is an observer state driven by the clipped command (no integrator windup).
hold (satellite not visible): the plant receives u = 0, so the observer is corrected with y and predicted with u = 0.

Columns {a}_lab_*: DOB d_hat (N m), theta_hat, w_hat, i_hat (form A only), u_nom, u_dob (= u_raw - u_nom, the compensation),
clipped (0/1), innovation (rad).  ADRC z1 (rad), z2 (rad/s), z3 (rad/s^2), u_unclipped, clipped (0/1), innovation (rad).

CONSTANTS
  | OBSERVER_FACTOR  | 3.0   | ASSUMED: w_o = 3 w_c (lower end of the usual 3-5 w_c ADRC rule; encoder noise, gain recorded) |
  | W_O_TS_MAX       | 1.0   | ASSUMED guard: observer time constant 1/w_o not shorter than one control period                |
  | DOB_POLE_STEP    | 0.25  | ASSUMED spread of the distinct DOB poles r_j = 1 + 0.25 j (closest well-conditioned set to the |
  |                  |       | single location exp(-w_o Ts); closed-loop noise gain about that of ADRC at A-QS, B)          |
  | B0_ROBUSTNESS    | 0.30  | DESIGN §2: ADRC closed-loop radius checked for a b0 error of +-30 %                            |
  | POLE_TOLERANCE   | 1e-8  | DESIGN §2 test tolerance for the placed observer poles                                         |
  | GAIN_SANITY_MAX  | 1e3   | ASSUMED guard: normalized observer gain max |M_j|/scale_j (observer_sanity; fixtures ~1.0)     |
  | STIFFNESS_REDUCTION | 0.7 | advanced/control.STIFFNESS_REDUCTION (design_axis rule)                                      |
"""
from __future__ import annotations

import math

import numpy as np
from scipy.signal import place_poles

from marine_sat_sim.advanced.control import DesignTargets, STIFFNESS_REDUCTION
from .base import LawBase
from .model import zoh

OBSERVER_FACTOR = 3.0
W_O_TS_MAX = 1.0
DOB_POLE_STEP = 0.25
B0_ROBUSTNESS = 0.30
POLE_TOLERANCE = 1e-8
GAIN_SANITY_MAX = 1e3
ELECTRICAL_POLE_RULE = ('form A: when the open-loop electrical pole exp(-Ts R/L) is faster than the fastest DOB-rule pole it is kept '
                        'and replaces that pole (the mode settles within the tick and is not seen at the control rate; moving it '
                        'needs |M| ~ 1e19 for the RE40, L/R = 0.29 ms); otherwise the DOB rule unchanged (= mpc.py)')
PARAM_KEYS = {'DOB': {'w_o_rad_s', 'design'}, 'ADRC': {'w_o_rad_s', 'w_c_rad_s', 'b0', 'design'}}
NOMINAL_CHOICE = ('PD on the nominal model with reference feedforward (not PID_IMPROVED): the d\' = 0 observer state already gives '
                  'the integral action against a constant disturbance, a PID integrator would be a second integrator on the same '
                  'disturbance; the PD on the observer state keeps the separation property (closed-loop poles = nominal PD poles + '
                  'observer poles, recorded) and uses the same DesignTargets S, zeta as the PID family')
ADRC_LEVEL_A_REASON = ('ADRC is UNAVAILABLE at LEVEL A and the historical binding: the voltage acts through the winding current '
                       '(L/R = {tau_e:.4g} s), the relative degree from u to y is 3 and the ESO model y\'\' = f + b0 u (relative '
                       'degree 2) does not apply. LEVELS A-QS and B only')
ROBUSTNESS_FLAG = 'B0 ROBUSTNESS NOT MET'
NOISE_GAIN_DEFINITION = ('RMS of u (command unit) per unit-RMS white encoder noise (rad) in the sampled closed loop on the design '
                         'model (H2 norm, unsaturated); multiply by the encoder noise + quantization RMS for the command noise')


# ------------------------------------------------------------------------------------------------ shared helpers
def _check_params(family, params):
    extra = set(params) - PARAM_KEYS[family]
    if extra:
        raise ValueError(f'{family}: unknown params {sorted(extra)} (allowed: {sorted(PARAM_KEYS[family])})')


def _positive(family, params, name):
    v = params[name]
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) or not float(v) > 0.:
        raise ValueError(f'{family}: params.{name} must be a finite number > 0, got {v!r}')
    return float(v)


def observer_bandwidth(family, w_c, Ts, params):
    """(w_o, label): USER params.w_o_rad_s (refused when w_o Ts > W_O_TS_MAX), else min(OBSERVER_FACTOR w_c, W_O_TS_MAX/Ts)."""
    cap = W_O_TS_MAX/Ts
    if 'w_o_rad_s' in params:
        w_o = _positive(family, params, 'w_o_rad_s')
        if w_o*Ts > W_O_TS_MAX:
            raise ValueError(f'{family}: observer bandwidth w_o = {w_o:g} rad/s is too high for Ts = {Ts:g} s (w_o Ts = {w_o*Ts:.4g} '
                             f'> {W_O_TS_MAX:g}: observer time constant shorter than one control period); use w_o <= {cap:.6g} rad/s')
        return w_o, 'USER INPUT'
    if OBSERVER_FACTOR*w_c <= cap:
        return OBSERVER_FACTOR*w_c, f'DERIVED {OBSERVER_FACTOR:g} w_c (ASSUMED factor)'
    return cap, f'DERIVED W_O_TS_MAX/Ts = {W_O_TS_MAX:g}/Ts (cap; {OBSERVER_FACTOR:g} w_c = {OBSERVER_FACTOR*w_c:.6g} rad/s exceeds it)'


def pole_error(requested, achieved):
    """Symmetric max distance between two pole sets (order-free)."""
    req, ach = np.asarray(requested, complex).ravel(), np.asarray(achieved, complex).ravel()
    if req.size != ach.size:
        return math.inf
    return float(max(max(np.min(np.abs(ach-p)) for p in req), max(np.min(np.abs(req-p)) for p in ach)))


def sampled_zeta(z, Ts):
    """Least-damped zeta of discrete poles (continuous equivalent ln(z)/Ts; real positive poles count as zeta = 1)."""
    z = np.asarray(z, complex).ravel()
    s = np.log(z[np.abs(z) > 1e-12])/Ts
    cplx = [p for p in s if abs(p.imag) > 1e-9]
    return float(min(-p.real/abs(p) for p in cplx)) if cplx else 1.


def _loop(Ad, Bd, Cp, Phi, Gam, Co, M, K):
    """(F, U, g, KM) of the sampled closed loop, state [x; x_bar]: plant x+ = Ad x + Bd u, y = Cp x + noise; current-form observer
    x_hat = x_bar + M (y - Co x_bar), x_bar+ = Phi x_hat + Gam u; law u = K x_hat (regulation r = 0, unsaturated).
    u = U [x; x_bar] + KM noise; [x; x_bar]+ = F [x; x_bar] + g noise."""
    n, m = Ad.shape[0], Phi.shape[0]
    Cp, Co = np.reshape(Cp, (1, n)), np.reshape(Co, (1, m))
    M, K, Bd, Gam = np.reshape(M, (m, 1)), np.reshape(K, (1, m)), np.reshape(Bd, (n, 1)), np.reshape(Gam, (m, 1))
    H = np.hstack([M@Cp, np.eye(m)-M@Co])                  # x_hat = H [x; x_bar] + M noise
    U = K@H; KM = float((K@M)[0, 0])
    F = np.vstack([np.hstack([Ad, np.zeros((n, m))])+Bd@U, Phi@H+Gam@U])
    g = np.concatenate([Bd.ravel()*KM, (Phi@M).ravel()+Gam.ravel()*KM])
    return F, U.ravel(), g, KM


def closed_loop_matrix(Ad, Bd, Cp, Phi, Gam, Co, M, K):
    """Closed-loop matrix F of _loop (spectral radius = the sampled stability check)."""
    return _loop(Ad, Bd, Cp, Phi, Gam, Co, M, K)[0]


def closed_loop_noise_gain(Ad, Bd, Cp, Phi, Gam, Co, M, K):
    """RMS of u per unit-RMS white encoder noise (u unit per rad) in the stable sampled closed loop (H2 norm of noise -> u by the
    impulse-response sum; unsaturated). inf when the loop is not stable."""
    F, U, g, KM = _loop(Ad, Bd, Cp, Phi, Gam, Co, M, K)
    rho = float(np.max(np.abs(np.linalg.eigvals(F))))
    if not rho < 1.:
        return math.inf
    steps = min(100000, int(math.ceil(math.log(1e-14)/math.log(max(rho, 1e-3))))+50)
    h2 = KM*KM; x = g
    for _ in range(steps):
        v = float(U@x); h2 += v*v; x = F@x
    return math.sqrt(h2)


def observer_sanity(family, axis, Phi, C, M, scales):
    """Refuse an observer whose gain is not finite, whose normalized gain max |M_j| / scale_j exceeds GAIN_SANITY_MAX, or whose
    error matrix (I - M C) Phi has spectral radius >= 1 (computed from the matrices actually used). scale_j = the gain of a state
    that one tick of innovation (1 rad) moves by its natural unit: theta 1, w 1/Ts, i J0/(K N Ts^2), d and f J0/Ts^2 (1/Ts^2)."""
    M = np.asarray(M, float)
    norm = float(np.max(np.abs(M)/np.asarray(scales, float))) if np.all(np.isfinite(M)) else math.inf
    E = (np.eye(len(M))-np.outer(M, C))@Phi
    rho = float(np.max(np.abs(np.linalg.eigvals(E)))) if math.isfinite(norm) else math.inf
    if not norm <= GAIN_SANITY_MAX or not rho < 1.:
        raise ValueError(f'{axis}: {family} observer design is not sane (normalized gain {norm:.3g} > {GAIN_SANITY_MAX:g} or error '
                         f'radius {rho:.4g} >= 1; max |M| {float(np.max(np.abs(M))):.3g})')
    return dict(normalized_gain=norm, max_abs_gain=float(np.max(np.abs(M))), error_radius=rho, limit=GAIN_SANITY_MAX,
                scales=[float(s) for s in scales])


def eso_matrices(b0, Ts):
    """(Phi_e, Gam_e, C_e) of the extended state [y, y', f] of y'' = f + b0 u (ZOH, f constant over the tick)."""
    Phi = np.array([[1., Ts, Ts*Ts/2], [0., 1., Ts], [0., 0., 1.]])
    return Phi, float(b0)*np.array([Ts*Ts/2, Ts, 0.]), np.array([1., 0., 0.])


def eso_gains(w_o, Ts):
    """(M_e current-form gain, L_e = Phi_e M_e, beta): the three observer poles at beta = exp(-w_o Ts)."""
    beta = math.exp(-w_o*Ts)
    M = np.array([1.-beta**3, 1.5*(1.-beta)**2*(1.+beta)/Ts, (1.-beta)**3/(Ts*Ts)])
    Phi, _, _ = eso_matrices(1., Ts)
    return M, Phi@M, beta


def _clip(u, window):
    lo, hi = window
    return float(min(max(u, lo), hi))


def _require_model(family, ctx):
    if ctx.model is None:
        raise ValueError(f'{family} needs the plant design model (nominal model of the axis); none is bound (model = None)')
    return ctx.model


# ------------------------------------------------------------------------------------------------ DOB
class DisturbanceObserverLaw(LawBase):
    family = 'DOB'
    method_id = ('DOB: augmented ZOH design model [x, d], d\' = 0, current-form observer, L by scipy.signal.place_poles at '
                 'exp(-w_o r_j Ts), r_j = 1 + 0.25 j; tau* = J0 r_ddot + c(r_dot - w_hat) + S(r - theta_hat) + b w_hat - d_hat; '
                 'u = clip(act(tau*), window(w_hat)) (A: nominal winding inverse with i_hat); observer fed the clipped u')

    def __init__(self, spec, ctx):
        params = dict(spec.params)
        _check_params(self.family, params)
        m = _require_model(self.family, ctx)
        self.model, self.Ts, self.axis, self.level = m, float(ctx.Ts), ctx.axis, ctx.level
        self.targets = DesignTargets.model_validate(params.get('design') or {})
        self.J0, self.b = float(m.J()), float(m.b)
        self.w_c_target = math.sqrt(self.targets.stiffness_Nm_rad/self.J0)
        self.w_o, self.w_o_label = observer_bandwidth(self.family, self.w_c_target, self.Ts, params)
        self.user = 'w_o_rad_s' in params
        if m.form == 'A':
            self.a_e = math.exp(-self.Ts*m.R/m.L)
        else:
            self.a_e = None
        # augmented model and observer
        A, B, E, C = m.continuous()
        n = A.shape[0]; na = n+1
        Aa = np.zeros((na, na)); Aa[:n, :n] = A; Aa[:n, n:] = E
        Ba = np.vstack([B, [[0.]]]); Ca = np.hstack([C, [[0.]]])
        self.n, self.na = n, na
        self.Phi, Gam = zoh(Aa, Ba, self.Ts)
        self.Gam = Gam.ravel(); self.Ca = Ca.ravel()
        self.pole_ratios = 1.+DOB_POLE_STEP*np.arange(na)
        self.requested = np.exp(-self.w_o*self.pole_ratios*self.Ts)
        self.electrical_pole_kept = None
        if m.form == 'A' and self.a_e < float(self.requested.min()):         # ELECTRICAL_POLE_RULE (= mpc.py)
            self.requested[int(np.argmin(self.requested))] = self.a_e
            self.electrical_pole_kept = self.a_e
        res = place_poles(self.Phi.T, Ca.T, self.requested)
        self.L = np.asarray(res.gain_matrix, float).T.ravel()
        self.M = np.linalg.solve(self.Phi, self.L)
        self.achieved = np.linalg.eigvals(self.Phi-np.outer(self.L, self.Ca))
        self.pole_err = pole_error(self.requested, self.achieved)
        if not self.pole_err <= POLE_TOLERANCE:
            raise ValueError(f'{self.axis}: DOB observer poles not placed (max error {self.pole_err:.3g} > {POLE_TOLERANCE:g}; '
                             f'w_o = {self.w_o:g} rad/s)')
        scales = [1., 1./self.Ts]+([self.J0/(m.K*m.N*self.Ts**2)] if m.form == 'A' else [])+[self.J0/self.Ts**2]
        self.gain_check = observer_sanity(self.family, self.axis, self.Phi, self.Ca, self.M, scales)
        # nominal law (DesignTargets rule, sampled nominal loop)
        Ad, Bd, _, Cd = m.discrete(self.Ts)
        S = float(self.targets.stiffness_Nm_rad); iterations = []
        while True:
            c = 2*self.targets.zeta*math.sqrt(S*self.J0)
            K = self._gain_row(S, c)
            z_nom = np.linalg.eigvals(Ad+np.outer(Bd.ravel(), K[:n]))
            zeta = sampled_zeta(z_nom, self.Ts)
            iterations.append(dict(stiffness_Nm_rad=S, sampled_zeta=zeta, radius=float(np.max(np.abs(z_nom)))))
            if zeta >= self.targets.min_zeta or S <= self.targets.stiffness_floor_Nm_rad+1e-9:
                break
            S = max(self.targets.stiffness_floor_Nm_rad, STIFFNESS_REDUCTION*S)
        self.S, self.c, self.K, self.nominal_poles, self.nominal_zeta = S, c, K, z_nom, zeta
        # closed loop on the design model (unsaturated)
        F = closed_loop_matrix(Ad, Bd, Cd, self.Phi, self.Gam, self.Ca, self.M, K)
        ev = np.linalg.eigvals(F)
        self.rho = float(np.max(np.abs(ev)))
        self.separation_err = pole_error(ev, np.concatenate([z_nom, self.achieved]))
        self.noise_gain = closed_loop_noise_gain(Ad, Bd, Cd, self.Phi, self.Gam, self.Ca, self.M, K)
        self.iterations = iterations
        if not self.rho < 1.:
            raise ValueError(f'{self.axis}: DOB closed loop is unstable in the sampled design model (spectral radius {self.rho:.4f} '
                             f'>= 1; S {S:g} N m/rad, w_o {self.w_o:g} rad/s, Ts {self.Ts} s)')
        self.reset(None)

    # ---- law pieces
    def _actuator(self, tau, xh):
        m = self.model
        if m.form == 'A':
            KN = m.K*m.N
            return m.R*(tau/KN-self.a_e*xh[2])/(1.-self.a_e)+KN*xh[1]
        return float(m.actuator(tau, xh[1]))

    def _command(self, xh, r, r_dot, r_ddot, S=None, c=None):
        """(u_raw, u_nom) of an augmented estimate x_hat (u_raw = act(tau_nom - d_hat), u_nom = act(tau_nom))."""
        S = self.S if S is None else S; c = self.c if c is None else c
        th, w, d = xh[0], xh[1], xh[-1]
        tau_nom = self.J0*r_ddot+c*(r_dot-w)+S*(r-th)+self.b*w
        return self._actuator(tau_nom-d, xh), self._actuator(tau_nom, xh)

    def _gain_row(self, S, c):
        """u_raw = K x_hat at r = r_dot = r_ddot = 0 (the law is linear in x_hat there)."""
        return np.array([self._command(e, 0., 0., 0., S, c)[0] for e in np.eye(self.na)])

    def _correct(self, y):
        if self.xbar is None:
            self.xbar = np.zeros(self.na); self.xbar[0] = float(y)
        self.innovation = float(y)-float(self.Ca@self.xbar)
        self.xhat = self.xbar+self.M*self.innovation
        return self.xhat

    def _predict(self, xh, u):
        self.xbar = self.Phi@xh+self.Gam*float(u)

    # ---- protocol
    def reset(self, sig):
        self.xbar = None; self.xhat = np.zeros(self.na); self.innovation = 0.
        self.u_nom = 0.; self.u_dob = 0.; self.clipped = 0.

    def step(self, sig):
        xh = self._correct(sig.y)
        u_raw, self.u_nom = self._command(xh, sig.r, sig.r_dot, sig.r_ddot)
        self.u_dob = u_raw-self.u_nom
        u = _clip(u_raw, self.model.window(xh[1]))
        self.clipped = 1.0 if u != u_raw else 0.0
        self._predict(xh, u)
        return u

    def hold(self, sig):
        xh = self._correct(sig.y)
        self._predict(xh, 0.0)                              # the plant receives u = 0 on a hold tick
        self.u_nom = self.u_dob = 0.; self.clipped = 0.

    def columns(self):
        out = dict(d_hat=float(self.xhat[-1]), theta_hat=float(self.xhat[0]), w_hat=float(self.xhat[1]))
        if self.model.form == 'A':
            out['i_hat'] = float(self.xhat[2])
        out.update(u_nom=float(self.u_nom), u_dob=float(self.u_dob), clipped=float(self.clipped), innovation=float(self.innovation))
        return out

    def inputs_record(self):
        return dict(family=self.family, method_id=self.method_id, level=self.level,
                    parameters=dict(w_o_rad_s=self.w_o, w_o_rule=self.w_o_label, w_c_rad_s=self.w_c_target,
                                    w_c_rule='DERIVED sqrt(S_target/J(q0)) (DesignTargets, ASSUMED)',
                                    design_targets=self.targets.model_dump(mode='json'), observer_pole_ratios=self.pole_ratios.tolist(),
                                    observer_pole_rule=f'z_j = exp(-w_o (1 + {DOB_POLE_STEP:g} j) Ts) (ASSUMED spread, distinct)',
                                    electrical_pole_kept=self.electrical_pole_kept, electrical_pole_rule=ELECTRICAL_POLE_RULE,
                                    nominal_law='PD + reference feedforward on the nominal model', measurement='encoder only',
                                    Ts_s=self.Ts))

    def outputs_record(self):
        m = self.model
        return dict(nominal_choice=NOMINAL_CHOICE, stiffness_Nm_rad=self.S, damping_Nm_s_rad=self.c, J0_kg_m2=self.J0, b_Nm_s_rad=self.b,
                    winding_inverse_a=self.a_e, gain_row_u_per_state=self.K.tolist(), states=list(m.states)+['d'],
                    observer=dict(L=self.L.tolist(), M=self.M.tolist(), requested_poles=self.requested.tolist(),
                                  achieved_poles=[complex(p) for p in self.achieved], max_pole_error=self.pole_err,
                                  spectral_radius=float(np.max(np.abs(self.achieved))), stable=bool(np.max(np.abs(self.achieved)) < 1.),
                                  tolerance=POLE_TOLERANCE, sanity=self.gain_check),
                    nominal_loop=dict(poles=[complex(p) for p in self.nominal_poles], sampled_zeta=self.nominal_zeta,
                                      iterations=self.iterations),
                    closed_loop=dict(spectral_radius=self.rho, separation_error=self.separation_err,
                                     model='plant design model at q0 (ZOH) + observer + law, unsaturated'),
                    noise_gain_u_rms_per_rad_rms=self.noise_gain, noise_gain_definition=NOISE_GAIN_DEFINITION,
                    labels=dict(d='joint disturbance torque N m (gravity, base motion, wind, Coulomb, coupling, model error)',
                                targets='ASSUMED DesignTargets (drive_design/sizing)', w_o=self.w_o_label,
                                actuator=('A: nominal winding inverse with i_hat (end-of-tick current), window steady-electrical'
                                          if m.form == 'A' else 'A-QS: R tau/(K N) + K N w_hat' if m.form == 'A-QS' else 'B: tau/N')))


# ------------------------------------------------------------------------------------------------ ADRC
class ADRCLaw(LawBase):
    family = 'ADRC'
    method_id = ('ADRC: y\'\' = f + b0 u; current discrete LESO on the ZOH extended model, poles exp(-w_o Ts) (x3) = ZOH map of the '
                 'gains [3 w_o, 3 w_o^2, w_o^3]; u = clip((w_c^2 (r - z1) + 2 w_c (r_dot - z2) + r_ddot - z3)/b0, window(z2)); '
                 'ESO fed the clipped u')

    def __init__(self, spec, ctx):
        params = dict(spec.params)
        _check_params(self.family, params)
        m = _require_model(self.family, ctx)
        if m.form == 'A':
            raise ValueError(ADRC_LEVEL_A_REASON.format(tau_e=m.L/m.R))
        if 'zeta' in (params.get('design') or {}):
            raise ValueError('ADRC: the DESIGN law fixes 2 w_c (zeta = 1); design.zeta is not used')
        self.model, self.Ts, self.axis, self.level = m, float(ctx.Ts), ctx.axis, ctx.level
        self.targets = DesignTargets.model_validate(params.get('design') or {})
        self.J0 = float(m.J())
        self.b0_model = float(m.torque_gain())/self.J0
        if 'w_c_rad_s' in params:
            self.w_c, self.w_c_label = _positive(self.family, params, 'w_c_rad_s'), 'USER INPUT'
        else:
            self.w_c = math.sqrt(self.targets.stiffness_Nm_rad/self.J0)
            self.w_c_label = 'DERIVED sqrt(S/J(q0)) (DesignTargets S, ASSUMED)'
        if 'b0' in params:
            self.b0, self.b0_label = _positive(self.family, params, 'b0'), 'USER INPUT'
        else:
            self.b0 = self.b0_model
            self.b0_label = ('DERIVED K N/(R J(q0))' if m.form == 'A-QS' else 'DERIVED N/J(q0)')+' (torque gain / J0)'
        self.w_o, self.w_o_label = observer_bandwidth(self.family, self.w_c, self.Ts, params)
        self.Phi, self.Gam, self.C = eso_matrices(self.b0, self.Ts)
        self.M, self.L, self.beta = eso_gains(self.w_o, self.Ts)
        Fo = self.Phi-np.outer(self.L, self.C)
        self.charpoly = np.poly(Fo)
        self.charpoly_req = np.poly([self.beta]*3)
        self.charpoly_err = float(np.max(np.abs(self.charpoly-self.charpoly_req)))
        self.achieved = np.linalg.eigvals(Fo)
        if not self.charpoly_err <= POLE_TOLERANCE:
            raise ValueError(f'{self.axis}: ADRC observer poles not placed (characteristic polynomial error {self.charpoly_err:.3g})')
        self.gain_check = observer_sanity(self.family, self.axis, self.Phi, self.C, self.M, [1., 1./self.Ts, 1./self.Ts**2])
        self.K = self._gain_row(self.b0)
        self.rho = self.loop_radius(self.b0)
        self.robustness = {f'{s:.2f}': self.loop_radius(s*self.b0_model) for s in (1.-B0_ROBUSTNESS, 1., 1.+B0_ROBUSTNESS)}
        self.robust = all(v < 1. for v in self.robustness.values())
        Ad, Bd, _, Cd = m.discrete(self.Ts)
        self.noise_gain = closed_loop_noise_gain(Ad, Bd, Cd, self.Phi, self.Gam, self.C, self.M, self.K)
        if not self.rho < 1.:
            raise ValueError(f'{self.axis}: ADRC closed loop is unstable in the sampled design model (spectral radius {self.rho:.4f} >= 1; '
                             f'w_c {self.w_c:g}, w_o {self.w_o:g} rad/s, b0 {self.b0:.6g}, b0_model {self.b0_model:.6g}, Ts {self.Ts} s)')
        self.reset(None)

    # ---- design analysis
    def _u0(self, z, r, r_dot, r_ddot, b0=None):
        b0 = self.b0 if b0 is None else b0
        return (self.w_c**2*(r-z[0])+2*self.w_c*(r_dot-z[1])+r_ddot-z[2])/b0

    def _gain_row(self, b0):
        return np.array([self._u0(e, 0., 0., 0., b0) for e in np.eye(3)])

    def loop_radius(self, b0):
        """Spectral radius of the sampled closed loop: plant design model at q0 (true torque gain, damping, back-EMF) + the ESO and law
        built with b0 (unsaturated, regulation)."""
        Ad, Bd, _, Cd = self.model.discrete(self.Ts)
        Phi, Gam, C = eso_matrices(b0, self.Ts)
        F = closed_loop_matrix(Ad, Bd, Cd, Phi, Gam, C, self.M, self._gain_row(b0))
        return float(np.max(np.abs(np.linalg.eigvals(F))))

    # ---- protocol
    def reset(self, sig):
        self.zbar = None; self.zhat = np.zeros(3); self.innovation = 0.; self.u0 = 0.; self.clipped = 0.

    def _correct(self, y):
        if self.zbar is None:
            self.zbar = np.array([float(y), 0., 0.])
        self.innovation = float(y)-float(self.zbar[0])
        self.zhat = self.zbar+self.M*self.innovation
        return self.zhat

    def step(self, sig):
        z = self._correct(sig.y)
        self.u0 = float(self._u0(z, sig.r, sig.r_dot, sig.r_ddot))
        u = _clip(self.u0, self.model.window(z[1]))
        self.clipped = 1.0 if u != self.u0 else 0.0
        self.zbar = self.Phi@z+self.Gam*u                   # the ESO is fed the CLIPPED command
        return u

    def hold(self, sig):
        z = self._correct(sig.y)
        self.zbar = self.Phi@z                              # the plant receives u = 0 on a hold tick
        self.u0 = 0.; self.clipped = 0.

    def columns(self):
        return dict(z1=float(self.zhat[0]), z2=float(self.zhat[1]), z3=float(self.zhat[2]), u_unclipped=float(self.u0),
                    clipped=float(self.clipped), innovation=float(self.innovation))

    def inputs_record(self):
        return dict(family=self.family, method_id=self.method_id, level=self.level,
                    parameters=dict(w_o_rad_s=self.w_o, w_o_rule=self.w_o_label, w_c_rad_s=self.w_c, w_c_rule=self.w_c_label,
                                    b0=self.b0, b0_rule=self.b0_label, b0_unit=f'rad/s^2 per {self.model.output_unit}',
                                    design_targets=self.targets.model_dump(mode='json'), measurement='encoder only', Ts_s=self.Ts))

    def outputs_record(self):
        return dict(continuous_leso_gains=[3*self.w_o, 3*self.w_o**2, self.w_o**3],
                    discrete=dict(M=self.M.tolist(), L=self.L.tolist(), beta=self.beta,
                                  form='current discrete ESO (ZOH extended model), poles exp(-w_o Ts) x3'),
                    control_gains=dict(kp=self.w_c**2, kd=2*self.w_c, zeta=1.0, u_per_state=self.K.tolist()),
                    b0_model=self.b0_model, J0_kg_m2=self.J0,
                    observer=dict(requested_poles=[self.beta]*3, achieved_poles=[complex(p) for p in self.achieved],
                                  charpoly=self.charpoly.tolist(), charpoly_requested=self.charpoly_req.tolist(),
                                  charpoly_error=self.charpoly_err, spectral_radius=float(np.max(np.abs(self.achieved))),
                                  stable=bool(self.beta < 1.), tolerance=POLE_TOLERANCE, sanity=self.gain_check),
                    closed_loop=dict(spectral_radius=self.rho, model='plant design model at q0 (ZOH) + ESO + law, unsaturated'),
                    b0_robustness=dict(spectral_radius_by_b0_scale=self.robustness, met=self.robust,
                                       flag=None if self.robust else ROBUSTNESS_FLAG,
                                       definition=f'law b0 = b0_model x (1 -/+ {B0_ROBUSTNESS:g}) against the design model'),
                    noise_gain_u_rms_per_rad_rms=self.noise_gain, noise_gain_definition=NOISE_GAIN_DEFINITION,
                    labels=dict(f='total disturbance rad/s^2 (back-EMF and viscous damping, gravity, wind, Coulomb, coupling, b0 error)',
                                w_o=self.w_o_label, w_c=self.w_c_label, b0=self.b0_label))


def make_dob(spec, ctx):
    return DisturbanceObserverLaw(spec, ctx)


def make_adrc(spec, ctx):
    return ADRCLaw(spec, ctx)

"""Controller Lab U3 — LQR and LQI with a steady-state Kalman estimator (DESIGN §2; levels A, A-QS, B and the historical binding).

Per axis (AZ and EL independent), the ZOH design model of controllers/model.py at q0, Ts = the control period:
    x+ = Ad x + Bd u + Ed d,   y = C x            A: x = [theta, w, i] (u V)   A-QS: x = [theta, w] (u V)   B: x = [theta, w] (u = motor-shaft N m)

Controller (DARE):
    P = DARE(Ad, Bd, Q, Rw),   K = (Rw + Bd' P Bd)^-1 Bd' P Ad
    x_ref = [r, r_dot (, i_ref)],  tau_ref = J r_ddot + b r_dot,  i_ref = tau_ref/(K N),  u_eq = model.actuator(tau_ref, r_dot)
            (the design-model input that keeps x on the filtered reference; gravity, Coulomb, wind, coupling = disturbance d, no feedforward)
    v = u_eq - K (x_hat - x_ref) [- K_I x_I],   u = clip(v, model.window(w_hat))       (bus rails AND the current window, G-016)
LQI (integral augmentation):
    x_I+ = x_I + Ts (r - y)   (y = measured encoder)
    Aa = [[Ad, 0], [-Ts C, 1]], Ba = [Bd; 0], Qa = blkdiag(Q, 1/x_I_max^2):  Pa = DARE(Aa, Ba, Qa, Rw),  [K, K_I] = (Rw + Ba'Pa Ba)^-1 Ba'Pa Aa
    freeze (x_I not updated): Signals.freeze_integral, or u clipped and the integrator step would push v further beyond the clip
    (sign(-K_I Ts (r - y)) == sign(v - u)).
Estimator (steady-state Kalman, DARE on the dual; filter form, advanced with the CLIPPED u):
    Pe = DARE(Ad', Cm', Qp, Rm),  L = Pe Cm' (Cm Pe Cm' + Rm)^-1
    x_hat = x_pred + L (z - Cm x_pred);   x_pred+ = Ad x_hat + Bd u_applied     (u_applied = clipped u; 0 on a hold tick)
    prediction-error transition Ad - Ad L Cm (spectral radius < 1 required)
    z = encoder (all levels) + current sensor at form A (Cm = [[1,0,0],[0,0,1]]); a current sample at or beyond the sensor range
    is not used that tick (encoder-only steady-state gain L_enc).
    Rm: encoder noise^2 + step^2/12 (joint rad, DERIVED from scenario.encoders[k]); current noise^2 + bias^2 (bias not estimated),
        floored at (CURRENT_VAR_FLOOR_REL i_max)^2 when the sensor declares neither (ASSUMED numerical floor).
    Qp = sigma_d^2 Ed Ed'  (per-sample joint disturbance torque). sigma_d = D/BUDGET_SIGMAS, D = the ONE shared disturbance budget
        (controllers/budget.disturbance_budget at the DECLARED DESIGN POINT, identical for every law and run; params.disturbance =
        its shared USER override), D treated as a 3-sigma bound. params.disturbance_std_Nm = USER sigma_d directly.
        sigma_d = 0 is refused (no detectable process noise). (The Coulomb amplitude of design_lqr, 0.01 N m, biased the estimate under
        N m-scale disturbances: static stiffness with the estimator 96-105 vs nominal 350-487 N m/rad.)

Bryson weights (fixed from the resolved limits before the run; the same DesignTargets as every law, DESIGN §3):
    Q = diag(1/theta_max^2, 1/w_max^2 (, 1/i_max^2)),  Rw = 1/u_max^2
    u_max     = V_bus (A, A-QS) | T_peak (B)
    theta_max = tpv u_max / S_target,  tpv = K N / R (A, A-QS; steady electrical) | N (B).  For a state vector whose first column
                of A is zero the continuous ARE gives K_theta = sqrt(q_theta/r) = u_max/theta_max, i.e. the stiffness target
                tpv K_theta = S_target exactly (continuous, before the DARE sampling), and for the 2-state model zeta >= 1/sqrt(2).
    w_max     = speed limiter / N; else (A, A-QS) the no-load speed V_bus/(K N); else (B) not weighted (UNKNOWN)
    i_max     = the stall current V_bus/R (the current theta_max demands at u_max). NOT I_lim: a 1/I_lim^2 state weight made form A
                about 10x softer than A-QS for the same motor (RE40: 42 vs 478 N m/rad); I_lim is enforced by the actuator window at
                every form, so A and A-QS share one rule
    x_I_max   = theta_max T_I,  T_I = INTEGRATOR_DECADE / w_c,  w_c = sqrt(S_target / J(q0))   (the design_axis integrator decade)

params  design {DesignTargets fields} · disturbance {budget.OVERRIDE_KEYS} (shared budget override) · disturbance_std_Nm (USER
        process torque std, joint N m; takes precedence over the budget)
Refused: no plant model, no encoder description, missing motor constants of the form, sigma_d <= 0, DARE failure, rho >= 1.

CONSTANTS
  | CURRENT_VAR_FLOOR_REL | 1e-3 | ASSUMED: current-measurement std floor as a fraction of i_max when the sensor declares no noise/bias |
  | INTEGRATOR_DECADE     | 10   | advanced/control.INTEGRATOR_DECADE (integrator corner a decade below w_c)                          |
  | BUDGET_SIGMAS         | 3    | ASSUMED: the shared bound D is a 3-sigma bound of the per-sample process torque (sigma_d = D/3)    |
  | HEWER_STEPS           | 3    | numerical: at most 3 Newton (Hewer) refinements of the scipy DARE, each kept only if it lowers the residual |
"""
from __future__ import annotations

import math

import numpy as np
from scipy.linalg import solve_discrete_are, solve_discrete_lyapunov

from marine_sat_sim.advanced.control import DesignTargets, INTEGRATOR_DECADE
from .base import LawBase
from .budget import disturbance_budget

CURRENT_VAR_FLOOR_REL = 1e-3
HEWER_STEPS = 3
BUDGET_SIGMAS = 3.0
PARAM_KEYS = frozenset({'design', 'disturbance', 'disturbance_std_Nm'})


# ------------------------------------------------------------------------------------------------ numerics
def spectral_radius(M) -> float:
    return float(np.max(np.abs(np.linalg.eigvals(np.asarray(M, float)))))


def _dare_residual(A, B, Q, R, P):
    """Relative residual ||A'PA - P - A'PB (R + B'PB)^-1 B'PA + Q|| / ||P|| (Frobenius)."""
    res = A.T@P@A-P-A.T@P@B@np.linalg.solve(R+B.T@P@B, B.T@P@A)+Q
    return float(np.linalg.norm(res)/np.linalg.norm(P))


def dare(A, B, Q, R, refine=HEWER_STEPS):
    """(P, relative residual): scipy solve_discrete_are, then up to `refine` Hewer (Newton) steps
    P+ = (A - BK)' P+ (A - BK) + Q + K'RK, K = (R + B'PB)^-1 B'PA, each kept only when it lowers the residual."""
    A, B = np.asarray(A, float), np.atleast_2d(np.asarray(B, float))
    Q, R = np.atleast_2d(np.asarray(Q, float)), np.atleast_2d(np.asarray(R, float))
    P = solve_discrete_are(A, B, Q, R); P = .5*(P+P.T)
    res = _dare_residual(A, B, Q, R, P)
    for _ in range(int(refine)):
        K = np.linalg.solve(R+B.T@P@B, B.T@P@A)
        F = A-B@K
        Pn = solve_discrete_lyapunov(F.T, Q+K.T@R@K); Pn = .5*(Pn+Pn.T)
        rn = _dare_residual(A, B, Q, R, Pn)
        if not rn < res:
            break
        P, res = Pn, rn
    return P, res


def dlqr(Ad, Bd, Q, Rw):
    """(K, P, relative Riccati residual) of the discrete LQR: P = DARE(Ad, Bd, Q, Rw), K = (Rw + Bd'P Bd)^-1 Bd'P Ad."""
    Ad, Bd = np.asarray(Ad, float), np.asarray(Bd, float).reshape(np.asarray(Ad).shape[0], -1)
    Rw = np.atleast_2d(np.asarray(Rw, float))
    P, res = dare(Ad, Bd, Q, Rw)
    K = np.linalg.solve(Rw+Bd.T@P@Bd, Bd.T@P@Ad)
    return K, P, res


def kalman(Ad, Cm, Qp, Rm):
    """(L, Pe, relative Riccati residual, prediction-error transition Ad - Ad L Cm) of the steady-state Kalman filter:
    Pe = DARE(Ad', Cm', Qp, Rm) (a-priori covariance), L = Pe Cm' (Cm Pe Cm' + Rm)^-1 (filter-form gain)."""
    Ad, Cm = np.asarray(Ad, float), np.atleast_2d(np.asarray(Cm, float))
    Rm = np.atleast_2d(np.asarray(Rm, float))
    P, res = dare(Ad.T, Cm.T, Qp, Rm)
    L = np.linalg.solve(Cm@P@Cm.T+Rm, Cm@P).T
    return L, P, res, Ad-Ad@L@Cm


def augment_integral(Ad, Bd, C, Ts):
    """(Aa, Ba) of z = [x; x_I] with x_I+ = x_I + Ts (r - C x) (deviation form: r enters as x_ref)."""
    n = Ad.shape[0]
    Aa = np.zeros((n+1, n+1)); Aa[:n, :n] = Ad; Aa[n, :n] = -Ts*np.asarray(C, float).reshape(-1); Aa[n, n] = 1.
    Ba = np.vstack([np.asarray(Bd, float).reshape(n, -1), np.zeros((1, np.asarray(Bd).reshape(n, -1).shape[1]))])
    return Aa, Ba


def loop_with_estimator(Ad, Bd, Ed, C, K, K_I, G, Ts, integral):
    """(M, E) of the regulation loop (r = 0) with the filter-form estimator: state [x; x_pred (; x_I)], input d.
    x_hat = G x + (I - G) x_pred (G = L Cm, exact measurement), u = -K x_hat - K_I x_I,
    x+ = Ad x + Bd u + Ed d,  x_pred+ = Ad x_hat + Bd u,  x_I+ = x_I - Ts C x."""
    n = Ad.shape[0]; b = np.asarray(Bd, float).reshape(n, 1); k = np.asarray(K, float).reshape(1, n); I = np.eye(n)
    m = 2*n+(1 if integral else 0)
    M = np.zeros((m, m))
    M[:n, :n] = Ad-b@k@G; M[:n, n:2*n] = -b@k@(I-G)
    M[n:2*n, :n] = (Ad-b@k)@G; M[n:2*n, n:2*n] = (Ad-b@k)@(I-G)
    if integral:
        M[:n, 2*n] = -b[:, 0]*K_I; M[n:2*n, 2*n] = -b[:, 0]*K_I
        M[2*n, :n] = -Ts*np.asarray(C, float).reshape(-1); M[2*n, 2*n] = 1.
    E = np.zeros(m); E[:n] = np.asarray(Ed, float).reshape(-1)
    return M, E


def _poles(M, Ts):
    """Discrete eigenvalues, the least-damped zeta and the slowest |s| of their continuous images."""
    z = np.linalg.eigvals(M)
    s = np.log(z[np.abs(z) > 1e-12].astype(complex))/Ts
    cplx = [p for p in s if abs(p.imag) > 1e-9]
    zeta = float(min(-p.real/abs(p) for p in cplx)) if cplx else 1.
    return z, zeta, (float(min(abs(p) for p in s)) if len(s) else 0.)


# ------------------------------------------------------------------------------------------------ weights
def bryson(model, targets, integral=False):
    """Bryson scales and weights from the resolved limits and the stiffness target (see module docstring)."""
    m = model; S = float(targets.stiffness_Nm_rad)
    if m.form == 'B':
        tpv, u_max = m.N, float(m.T_peak); u_label = 'DERIVED T_peak (motor shaft N m)'
    else:
        tpv, u_max = m.K*m.N/m.R, float(m.V_bus); u_label = 'DERIVED V_bus (bus rails)'
    theta = tpv*u_max/S
    sc = dict(u_max=u_max, u_max_label=u_label, theta_max_rad=theta,
              theta_max_label=f'DERIVED tpv u_max / S_target (tpv = {tpv:.6g} N m per unit u, S_target = {S:g} N m/rad ASSUMED)')
    if m.w_max is not None:
        sc.update(w_max_rad_s=float(m.w_max)/m.N, w_max_label='DERIVED speed limiter / N (joint)')
    elif m.form != 'B':
        sc.update(w_max_rad_s=float(m.V_bus)/(m.K*m.N), w_max_label='DERIVED no-load speed V_bus/(K N) (speed limiter UNKNOWN)')
    else:
        sc.update(w_max_rad_s=None, w_max_label='UNKNOWN (no speed limit at LEVEL B): rate not weighted')
    q = [1./theta**2, 0. if sc['w_max_rad_s'] is None else 1./sc['w_max_rad_s']**2]
    if m.form == 'A':
        sc.update(i_max_A=float(m.V_bus)/m.R, i_max_label=('DERIVED stall current V_bus/R (the current theta_max demands at u_max); '
                                                           'I_lim is enforced by the actuator window, as at A-QS'))
        q.append(1./sc['i_max_A']**2)
    if integral:
        w_c = math.sqrt(S/m.J())
        T_I = INTEGRATOR_DECADE/w_c
        sc.update(x_I_max_rad_s=theta*T_I, T_I_s=T_I, w_c_rad_s=w_c,
                  x_I_max_label=f'DERIVED theta_max T_I, T_I = {INTEGRATOR_DECADE:g}/w_c, w_c = sqrt(S_target/J(q0)) (design_axis integrator decade)')
        q.append(1./sc['x_I_max_rad_s']**2)
    sc.update(Q_diag=q, R=1./u_max**2, tpv=tpv, S_target_Nm_rad=S)
    return sc


def _i_scale(m):
    return float(m.I_lim) if m.I_lim is not None else float(m.V_bus)/m.R


# ------------------------------------------------------------------------------------------------ laws
class LQR(LawBase):
    family = 'LQR'
    integral = False
    method_id = ('P = DARE(Ad, Bd, Q, Rw), K = (Rw + Bd\'P Bd)^-1 Bd\'P Ad on the ZOH axis design model at q0; Bryson weights from the '
                 'resolved limits, theta_max = tpv u_max / S_target; u = clip(u_eq - K(x_hat - x_ref), actuator window), '
                 'x_ref = [r, r_dot(, i_ref)], u_eq = actuator(J r_ddot + b r_dot, r_dot); steady-state Kalman (DARE on the dual; '
                 'encoder, + current sensor at form A), advanced with the clipped u')

    def __init__(self, spec, ctx):
        params = dict(spec.params)
        extra = set(params) - PARAM_KEYS
        if extra:
            raise ValueError(f'{self.family}: unknown params {sorted(extra)} (allowed {sorted(PARAM_KEYS)})')
        m = ctx.model
        if m is None:
            raise ValueError(f'{self.family}: needs the per-axis design model (no plant model bound at level {ctx.level}): not supported')
        if m.encoder is None:
            raise ValueError(f'{self.family}: the encoder noise and resolution are unknown (no scenario encoder): Kalman not designable')
        need = dict(A=('K', 'R', 'L', 'V_bus'), B=('T_peak',)).get(m.form, ('K', 'R', 'V_bus'))
        missing = [n for n in need if getattr(m, n) is None]
        if missing:
            raise ValueError(f'{self.family}: form {m.form} model lacks {missing}: not supported at level {m.level}')
        self.model, self.Ts, self.axis, self.level = m, float(ctx.Ts), ctx.axis, ctx.level
        if abs(self.Ts-m.Ts) > 1e-12:
            raise ValueError(f'{self.family}: law period {self.Ts} s differs from the design-model period {m.Ts} s')
        self.targets = DesignTargets.model_validate(params.get('design') or {})
        self.budget_given = params.get('disturbance')
        self.budget = disturbance_budget(m, ctx, {} if self.budget_given is None else self.budget_given)
        if 'disturbance_std_Nm' in params:
            v = params['disturbance_std_Nm']
            if isinstance(v, bool) or not isinstance(v, (int, float)):
                raise ValueError(f'{self.family}: params.disturbance_std_Nm must be a number')
            self.sigma_d = float(v); self.sigma_label = 'USER params.disturbance_std_Nm'
        else:
            self.sigma_d = float(self.budget['D_Nm'])/BUDGET_SIGMAS
            self.sigma_label = (f'DERIVED shared disturbance budget (controllers/budget.py, {self.budget["design_point"]["label"]} '
                                f'{self.budget["design_point"]["wind_m_s"]:g} m/s, sea {self.budget["design_point"]["sea"]}): '
                                f'sigma_d = D/{BUDGET_SIGMAS:g}, D = {self.budget["D_Nm"]:.6g} N m ({self.budget["provenance"]["D_Nm"]}) '
                                f'treated as a {BUDGET_SIGMAS:g}-sigma bound of the per-sample joint torque')
        if not self.sigma_d > 0.:
            raise ValueError(f'{self.family}: process disturbance std is {self.sigma_d} N m ({self.sigma_label}); the Kalman estimator '
                             f'needs > 0: give params.disturbance_std_Nm or params.disturbance')
        self._design()
        self.reset(None)

    # ---- design
    def _design(self):
        m, Ts = self.model, self.Ts
        Ad, Bd, Ed, C = m.discrete()
        self.Ad, self.Bd, self.Ed, self.C = Ad, Bd.reshape(-1), Ed.reshape(-1), C.reshape(-1)
        self.n = n = Ad.shape[0]
        self.weights = w = bryson(m, self.targets, self.integral)
        Q = np.diag(w['Q_diag'][:n]); Rw = np.array([[w['R']]])
        rec = {}
        try:
            K, P, res = dlqr(Ad, Bd, Q, Rw)
            if self.integral:
                Aa, Ba = augment_integral(Ad, Bd, C, Ts)
                Ka, Pa, res_a = dlqr(Aa, Ba, np.diag(w['Q_diag']), Rw)
        except (np.linalg.LinAlgError, ValueError) as exc:
            raise ValueError(f'{self.axis}: {self.family} DARE failed on the design model ({exc})') from exc
        cl = Ad-Bd@K
        z, zeta, _ = _poles(cl, Ts)
        rec.update(K_lqr=K.reshape(-1), riccati_residual_rel=res, P_norm=float(np.linalg.norm(P)), closed_loop_spectral_radius=spectral_radius(cl),
                   closed_loop_eigenvalues=z, closed_loop_least_zeta=zeta)
        if self.integral:
            cla = Aa-Ba@Ka
            za, zeta_a, _ = _poles(cla, Ts)
            self.K, self.K_I = Ka[0, :n].copy(), float(Ka[0, n])
            rec.update(K_augmented=Ka.reshape(-1), riccati_residual_rel_augmented=res_a, P_norm_augmented=float(np.linalg.norm(Pa)),
                       closed_loop_spectral_radius_augmented=spectral_radius(cla), closed_loop_eigenvalues_augmented=za,
                       closed_loop_least_zeta_augmented=zeta_a)
            rho = rec['closed_loop_spectral_radius_augmented']
        else:
            self.K, self.K_I = K.reshape(-1).copy(), 0.
            rho = rec['closed_loop_spectral_radius']
        if not rho < 1.:
            raise ValueError(f'{self.axis}: {self.family} closed loop on the design model is not asymptotically stable (rho {rho:.6f})')
        # ---- estimator
        noise, step = m.encoder
        self.var_enc = noise**2+step**2/12.
        self.Qp = self.sigma_d**2*np.outer(self.Ed, self.Ed)
        try:
            L1, Pe1, res_e1, F1 = kalman(Ad, C, self.Qp, [[self.var_enc]])
        except (np.linalg.LinAlgError, ValueError) as exc:
            raise ValueError(f'{self.axis}: {self.family} Kalman DARE failed ({exc})') from exc
        self.L_enc = L1.reshape(-1)
        rec.update(L_encoder=self.L_enc, kalman_residual_rel_encoder=res_e1, observer_spectral_radius_encoder=spectral_radius(F1),
                   observer_eigenvalues_encoder=np.linalg.eigvals(F1))
        self.L_full = None; self.cur_range = None; self.var_cur = None; self.cur_label = None
        if m.form == 'A' and m.current_sensor is not None:
            cn, cb, crange = m.current_sensor
            var = cn**2+cb**2
            self.cur_label = 'DERIVED current sensor noise^2 + bias^2 (bias not estimated)'
            if not var > 0.:
                var = (CURRENT_VAR_FLOOR_REL*_i_scale(m))**2
                self.cur_label = f'ASSUMED floor ({CURRENT_VAR_FLOOR_REL:g} i_max)^2: the sensor declares no noise or bias'
            self.var_cur, self.cur_range = float(var), float(crange)
            Cm = np.array([[1., 0., 0.], [0., 0., 1.]])
            try:
                L2, Pe2, res_e2, F2 = kalman(Ad, Cm, self.Qp, np.diag([self.var_enc, self.var_cur]))
            except (np.linalg.LinAlgError, ValueError) as exc:
                raise ValueError(f'{self.axis}: {self.family} Kalman DARE (encoder + current) failed ({exc})') from exc
            self.L_full = L2
            rec.update(L_encoder_current=L2, kalman_residual_rel_encoder_current=res_e2,
                       observer_spectral_radius_encoder_current=spectral_radius(F2), observer_eigenvalues_encoder_current=np.linalg.eigvals(F2))
        rho_o = max(rec['observer_spectral_radius_encoder'], rec.get('observer_spectral_radius_encoder_current', 0.))
        if not rho_o < 1.:
            raise ValueError(f'{self.axis}: {self.family} Kalman estimator is not asymptotically stable (rho {rho_o:.6f})')
        # loop with the estimator (measurement set of the level; separation: rho = max(controller, observer))
        G = self.L_full@np.array([[1., 0., 0.], [0., 0., 1.]]) if self.L_full is not None else np.outer(self.L_enc, self.C)
        M, E = loop_with_estimator(Ad, Bd, Ed, C, self.K, self.K_I, G, Ts, self.integral)
        rec.update(closed_loop_with_estimator_spectral_radius=spectral_radius(M))
        # static stiffness d/theta to a constant joint torque d: nominal (state feedback) and with the estimator (d unmodelled: the
        # estimate is biased). LQI: infinite (integral action); its proportional part is reported with x_I frozen.
        def stiffness(Mx, Ex):
            th = float(np.linalg.solve(np.eye(Mx.shape[0])-Mx, Ex)[0])
            return 1./th if th != 0. else None
        Mp, Ep = loop_with_estimator(Ad, Bd, Ed, C, self.K, 0., G, Ts, False)
        nominal, with_est = stiffness(Ad-np.outer(self.Bd, self.K), self.Ed), stiffness(Mp, Ep)
        if self.integral:
            rec.update(static_stiffness_Nm_rad=None, static_stiffness_with_estimator_Nm_rad=None,
                       frozen_integrator_static_stiffness_Nm_rad=nominal, frozen_integrator_static_stiffness_with_estimator_Nm_rad=with_est,
                       static_note='integral action: no static error to a constant d (infinite stiffness); frozen_integrator_*: '
                                   'K_x alone with x_I held')
        else:
            rec.update(static_stiffness_Nm_rad=nominal, static_stiffness_with_estimator_Nm_rad=with_est,
                       static_note='d/theta at steady state: nominal = x+ = (Ad - Bd K) x + Ed d (state feedback); with_estimator = the '
                                   'loop with the Kalman estimator (constant d unmodelled: estimate biased)')
        rec.update(estimator_stiffness_ratio=(with_est/nominal if (with_est is not None and nominal) else None),
                   disturbance_std_Nm=self.sigma_d)
        rec.update(coupling_q0=m.coupling(), J_q0_kg_m2=m.J())
        self.design_record = rec

    # ---- per tick
    def _reference(self, sig):
        m = self.model
        tau = m.J()*sig.r_ddot+m.b*sig.r_dot
        u_eq = m.actuator(tau, sig.r_dot)
        x_ref = np.array([sig.r, sig.r_dot, tau/(m.K*m.N)] if self.n == 3 else [sig.r, sig.r_dot])
        return x_ref, float(u_eq)

    def _correct(self, sig):
        x = self.x_pred
        self.innovation = float(sig.y-x[0])
        use_cur = (self.L_full is not None and sig.i_meas is not None and abs(float(sig.i_meas)) < self.cur_range)
        if use_cur:
            self.x_hat = x+self.L_full@np.array([self.innovation, float(sig.i_meas)-x[2]])
        else:
            self.x_hat = x+self.L_enc*self.innovation
        self.current_used = 1.0 if use_cur else 0.0

    def _predict(self, u):
        self.x_pred = self.Ad@self.x_hat+self.Bd*float(u)

    def reset(self, sig):
        m = self.model
        y0 = float(m.q0[m.k]) if sig is None else float(sig.y)
        x0 = [y0, 0.]
        if self.n == 3:
            x0.append(float(sig.i_meas) if (sig is not None and sig.i_meas is not None and self.L_full is not None
                                             and abs(float(sig.i_meas)) < self.cur_range) else 0.)
        self.x_pred = np.array(x0, float); self.x_hat = self.x_pred.copy()
        self.x_I = 0.0; self.frozen = 0.0; self.clipped = 0.0; self.u = 0.0; self.v = 0.0; self.u_eq = 0.0
        self.innovation = 0.0; self.current_used = 0.0

    def step(self, sig):
        self._correct(sig)
        x_ref, u_eq = self._reference(sig)
        v = u_eq-float(self.K@(self.x_hat-x_ref))-self.K_I*self.x_I
        lo, hi = self.model.window(self.x_hat[1])
        u = float(min(max(v, lo), hi))
        self.clipped = 1.0 if u != v else 0.0
        if self.integral:
            e = float(sig.r-sig.y)
            push = -self.K_I*self.Ts*e
            frozen = bool(sig.freeze_integral) or (u != v and push*(v-u) > 0.)
            if not frozen:
                self.x_I += self.Ts*e
            self.frozen = 1.0 if frozen else 0.0
        self.u, self.v, self.u_eq = u, float(v), u_eq
        self._predict(u)
        return u

    def hold(self, sig):
        """Satellite not visible: the plant receives u = 0; the estimator corrects and predicts with u = 0, x_I holds."""
        self._correct(sig)
        self.u = 0.0
        self._predict(0.0)

    # ---- records
    def columns(self):
        out = dict(theta_hat=float(self.x_hat[0]), w_hat=float(self.x_hat[1]))
        if self.n == 3:
            out.update(i_hat=float(self.x_hat[2]), current_used=float(self.current_used))
        out.update(innovation=float(self.innovation), u_eq=float(self.u_eq), v=float(self.v), clipped=float(self.clipped))
        if self.integral:
            out.update(x_I=float(self.x_I), x_I_frozen=float(self.frozen))
        return out

    def inputs_record(self):
        w = self.weights
        return dict(family=self.family, method_id=self.method_id, level=self.level, form=self.model.form,
                    parameters=dict(design_targets=self.targets.model_dump(mode='json'), Ts_s=self.Ts,
                                    weights=dict(rule='Bryson from the resolved limits, fixed before the run', states=list(self.model.states)+(['x_I'] if self.integral else []),
                                                 Q_diag=list(w['Q_diag']), R=w['R'], scales={k: v for k, v in w.items() if k not in ('Q_diag', 'R')}),
                                    process=dict(disturbance_std_Nm=self.sigma_d, label=self.sigma_label, Q_process='sigma_d^2 Ed Ed\''),
                                    disturbance_budget=dict(D_Nm=self.budget['D_Nm'], provenance=self.budget['provenance'],
                                                            design_point=self.budget['design_point'], sigmas=BUDGET_SIGMAS,
                                                            override=self.budget_given or {},
                                                            label=('USER INPUT params.disturbance' if self.budget_given else
                                                                   'DEFAULT shared budget (controllers/budget.py)')),
                                    measurement=dict(encoder_var_rad2=self.var_enc, encoder_label='DERIVED encoder noise^2 + step^2/12 (joint rad)',
                                                     current_var_A2=self.var_cur, current_label=self.cur_label, current_range_A=self.cur_range,
                                                     current_used=self.L_full is not None)))

    def outputs_record(self):
        rec = dict(self.design_record)
        rec.update(K=self.K, K_I=(self.K_I if self.integral else None), sources=dict(
            gains='DARE on the per-axis ZOH design model at q0 (coupling, gravity, Coulomb, wind outside the model: disturbance d)',
            estimator='steady-state Kalman, DARE on the dual; Q_process = sigma_d^2 Ed Ed\'',
            note='K, L and residuals are design outputs (LAPACK bits platform dependent): outside the run identity'))
        return rec


class LQI(LQR):
    family = 'LQI'
    integral = True
    method_id = ('LQR with integral augmentation x_I+ = x_I + Ts(r - y): [K, K_I] from DARE(Aa, Ba, blkdiag(Q, 1/x_I_max^2), Rw), '
                 'x_I_max = theta_max T_I, T_I = 10/w_c; u = clip(u_eq - K(x_hat - x_ref) - K_I x_I, actuator window); x_I frozen on '
                 'freeze_integral or on a clip whose sign the integrator step would deepen; steady-state Kalman as LQR')


def make_lqr(spec, ctx):
    return LQR(spec, ctx)


def make_lqi(spec, ctx):
    return LQI(spec, ctx)

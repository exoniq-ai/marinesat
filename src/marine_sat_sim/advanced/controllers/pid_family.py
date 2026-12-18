"""Controller Lab U2 — the PID family: PID_IMPROVED, GS_PID, FF_PID (DESIGN §2; levels A, A-QS, B and the historical binding).

Per axis (AZ and EL independent), one control tick, e = r - y (encoder joint angle), command unit u of the level (V at A and A-QS,
motor-shaft N m at B). The D filter is control/pid.PID's: alpha = Ts/(tau + Ts), D += alpha((y - y_prev)/Ts - D), D = 0 on the first
call, tau = the resolved rate filter (the installed PID derivative_filter_s).

  PID_IMPROVED   Ic = I + Ts ki e   (ki = 0 while Signals.freeze_integral)
                 v  = kp (beta r - y) + Ic - kd D
                 u  = clip(v, window(y_rate))                       model.window: bus rails AND the current clamp (G-016)
                 I+ = Ic + Ts (u - v)/Tt,   Tt = sqrt(kd/ki)       back-calculation (Tt = kp/ki when kd = 0; skipped when ki = 0)
                 beta = 1, u inside the window: identical to control/pid.PID (same expressions, same order)
  GS_PID         PID_IMPROVED with (kp, ki, kd)(q_el) linearly interpolated (clamped at the ends) on a grid of design() at the nodes
                 J_load(q_el) = M(q_az0, q_el)[k,k] - J_axial N^2; q_el = the measured EL encoder. Inertia variation
                 (max - min)/mean < 1 % -> SCHEDULE INACTIVE: the single design of PID_IMPROVED at q0 (bit-equal law).
  FF_PID         v += u_ff,  u_ff = actuator(tau_ff, r_dot) = R tau_ff/(K N) + K N r_dot   (B: tau_ff/N)
                 tau_ff = J(q) r_ddot + b r_dot + g_hat(q),  g_hat = mechanism.terms(q, 0, BaseMotion.fixed(g_mount_hat))[1][k],
                 g_mount_hat = R_mount^T R(attitude_hat)^T [0, 0, 9.80665]. No wind, Coulomb, Coriolis or coupling feedforward.

Design (the same DesignTargets for every law; no closed-loop search): kp = S/tpv, kd = max(0, 2 zeta sqrt(S J) - b_emf)/tpv,
ki = kp w_n/10, w_n = sqrt(S/J), S <- 0.7 S down to the floor until the least-damped zeta of the continuous loop is >= min_zeta.
  A      advanced/control.design_axis (5-state loop with the winding L)
  A-QS   the same formulas with tpv = K N/R, b_emf = (K N)^2/R and the 4-state loop [theta, w, xI, xD] (L UNKNOWN: design_axis refused)
  B      tpv = N, b_emf = 0 (motor-shaft torque command), same 4-state loop
Every design is then refused unless the SAMPLED loop (ZOH design model + PID states, regulation, unsaturated) has spectral radius < 1.

params  beta (set-point weight, DEFAULT 1.0) · gains {kp, ki, kd} (USER, PID_IMPROVED and FF_PID) · design {DesignTargets fields}
        · Tt_s (USER back-calculation time) · nodes (GS_PID, ASSUMED 9)

CONSTANTS
  | DEFAULT_BETA        | 1.0   | DEFAULT set-point weight (architect decision: tracking problem, classical PID)         |
  | GS_NODES            | 9     | ASSUMED number of schedule nodes over the EL travel                                    |
  | SCHEDULE_MIN_VARIATION | 0.01 | DESIGN §2: variation below 1 % records SCHEDULE INACTIVE                              |
  | STIFFNESS_REDUCTION | 0.7   | control.STIFFNESS_REDUCTION (same iteration as design_axis)                           |
"""
from __future__ import annotations

import math

import numpy as np

from marine_sat_sim.advanced.control import (DesignTargets, STIFFNESS_REDUCTION, INTEGRATOR_DECADE, design_axis)
from marine_sat_sim.antenna.moving_base import BaseMotion
from marine_sat_sim.math.rotations import euler_rotation
from .base import LawBase

DEFAULT_BETA = 1.0
GS_NODES = 9
SCHEDULE_MIN_VARIATION = 0.01
G_STANDARD = 9.80665
INACTIVE_LABEL = 'SCHEDULE INACTIVE'
PARAM_KEYS = {'PID_IMPROVED': {'beta', 'gains', 'design', 'Tt_s'}, 'FF_PID': {'beta', 'gains', 'design', 'Tt_s'},
              'GS_PID': {'beta', 'design', 'Tt_s', 'nodes'}}


# ------------------------------------------------------------------------------------------------ design
def _sampled_loop(model, q, kp, ki, kd, tau, Ts):
    """Spectral radius and least-damped zeta of the sampled regulation loop: ZOH design model + I, D and y_prev states, e = -y."""
    Ad, Bd, _, C = model.discrete(Ts, q)
    n = Ad.shape[0]; alpha = Ts/(tau+Ts); c = C.reshape(1, n)
    # states [x, I, D, y_prev]:  D_k = (1-alpha) D + (alpha/Ts)(y_k - y_prev) ; I+ = I - Ts ki y_k ; v = -(kp + Ts ki) y_k + I - kd D_k
    m = n+3
    F = np.zeros((m, m)); iI, iD, iP = n, n+1, n+2
    dr = np.zeros(m); dr[:n] = alpha/Ts*c; dr[iD] = 1.-alpha; dr[iP] = -alpha/Ts
    vr = np.zeros(m); vr[:n] = -(kp+Ts*ki)*c; vr[iI] = 1.; vr = vr - kd*dr
    F[:n, :n] = Ad; F[:n, :] += Bd@vr.reshape(1, -1)
    F[iI, :n] = -Ts*ki*c; F[iI, iI] = 1.
    F[iD, :] = dr
    F[iP, :n] = c
    z = np.linalg.eigvals(F)
    rho = float(np.max(np.abs(z)))
    s = np.log(z[np.abs(z) > 1e-12].astype(complex))/Ts
    cplx = [p for p in s if abs(p.imag) > 1e-9]
    zeta = float(min(-p.real/abs(p) for p in cplx)) if cplx else 1.
    return rho, zeta


def _loop_zeta_torque(tpv, b_emf, J, kp, ki, kd, tf):
    """Least-damped zeta of the continuous 4-state loop [theta, w, xI, xD] of the A-QS / B design model (design_axis' conventions)."""
    A = np.array([[0., 1., 0., 0.],
                  [-tpv*kp/J, -b_emf/J, tpv/J, -tpv*kd/J],
                  [-ki, 0., 0., 0.],
                  [0., 1./tf, 0., -1./tf]])
    p = np.linalg.eigvals(A)
    cplx = [x for x in p if abs(x.imag) > 1e-9]
    return (float(min(-x.real/abs(x) for x in cplx)) if cplx else 1.), bool(np.all(p.real < 0))


def design(model, q, targets, tau):
    """(kp, ki, kd, record) of the target design at pose q for the level of `model`; refused unless the sampled loop is stable."""
    Ts = model.Ts; tf = tau if tau > 0 else Ts
    if model.form == 'A':
        d = design_axis(model.J_load(q), model.J_axial, model.K, model.R, model.L, model.N, model.V_bus, sample_time_s=Ts,
                        derivative_filter_s=tf, targets=targets, J_gear_in=0.0, axis=model.axis)
        kp, ki, kd = float(d['kp']), float(d['ki']), float(d['kd'])
        rec = dict(method='advanced/control.design_axis', stiffness_Nm_rad=float(d['stiffness_Nm_rad']),
                   achieved_zeta=float(d['achieved_zeta']), continuous_stable=bool(d['stable']), J_kg_m2=float(d['effective_inertia_kg_m2']))
    else:
        J = model.J(q); tpv = model.torque_gain()
        b_emf = (model.K*model.N)**2/model.R if model.form == 'A-QS' else 0.
        S = float(targets.stiffness_Nm_rad)
        while True:
            kp = S/tpv; kd = max(0., 2*targets.zeta*math.sqrt(S*J)-b_emf)/tpv; ki = kp*math.sqrt(S/J)/INTEGRATOR_DECADE
            zeta, stable = _loop_zeta_torque(tpv, b_emf, J, kp, ki, kd, tf)
            if zeta >= targets.min_zeta or S <= targets.stiffness_floor_Nm_rad+1e-9:
                break
            S = max(targets.stiffness_floor_Nm_rad, STIFFNESS_REDUCTION*S)
        rec = dict(method=f'design_axis formulas, torque domain ({model.form}: tpv = {tpv:.6g} N m/u, b_emf = {b_emf:.6g} N m s/rad)',
                   stiffness_Nm_rad=S, achieved_zeta=zeta, continuous_stable=stable, J_kg_m2=J)
    rho, zeta_s = _sampled_loop(model, q, kp, ki, kd, tau, Ts)
    rec.update(min_zeta_met=bool(rec['achieved_zeta'] >= targets.min_zeta), sampled_spectral_radius=rho, sampled_zeta=zeta_s, J_load_kg_m2=float(model.J_load(q)))
    if not rho < 1.:
        raise ValueError(f'{model.axis}: PID design at q = {list(np.round(q, 4))} is unstable in the sampled loop '
                         f'(spectral radius {rho:.4f} >= 1; kp {kp:.4g}, ki {ki:.4g}, kd {kd:.4g}, Ts {Ts} s)')
    return kp, ki, kd, rec


# ------------------------------------------------------------------------------------------------ laws
class PIDImproved(LawBase):
    family = 'PID_IMPROVED'
    method_id = ('v = kp(beta r - y) + I - kd D; u = clip(v, actuator window); I+ = I + Ts(ki e + (u - v)/Tt), Tt = sqrt(kd/ki); '
                 'D filter of control/pid.PID; design: advanced/control.design_axis + sampled-loop spectral radius < 1')

    def __init__(self, spec, ctx):
        params = dict(spec.params)
        extra = set(params) - PARAM_KEYS[self.family]
        if extra:
            raise ValueError(f'{self.family}: unknown params {sorted(extra)} (allowed {sorted(PARAM_KEYS[self.family])})')
        self.model, self.Ts, self.axis = ctx.model, float(ctx.Ts), ctx.axis
        self.level = ctx.level
        self.tau = float(ctx.reference['rate_filter_s'])
        self.beta = float(params.get('beta', DEFAULT_BETA)); self.beta_label = 'USER' if 'beta' in params else 'DEFAULT'
        if not 0. <= self.beta <= 1.:
            raise ValueError(f'{self.family}: beta must be in [0, 1]')
        self.targets = DesignTargets.model_validate(params.get('design') or {})
        self.Tt_user = None if params.get('Tt_s') is None else float(params['Tt_s'])
        if self.Tt_user is not None and not self.Tt_user > 0:
            raise ValueError(f'{self.family}: Tt_s must be > 0')
        self.rails = None
        if self.model is None and self.family == 'PID_IMPROVED':
            p = getattr(ctx.existing_pid, 'parameters', None)
            if p is None or 'gains' not in params:
                raise ValueError(f'{self.family}: without a plant model the law needs params.gains and the installed PID rails')
            self.rails = (float(p.lower), float(p.upper))
        self._init_gains(params, ctx)
        self.reset(None)

    # ---- design
    def _init_gains(self, params, ctx):
        self.design_record = {}
        if 'gains' in params:
            g = params['gains']
            if set(g) != {'kp', 'ki', 'kd'} or min(g.values()) < 0:
                raise ValueError(f'{self.family}: params.gains must be {{kp, ki, kd}} >= 0')
            self.kp, self.ki, self.kd = float(g['kp']), float(g['ki']), float(g['kd'])
            self.source = 'USER params.gains'
            if self.model is not None:
                rho, zeta = _sampled_loop(self.model, self.model.q0, self.kp, self.ki, self.kd, self.tau, self.Ts)
                self.design_record = dict(method='USER gains', sampled_spectral_radius=rho, sampled_zeta=zeta)
                if not rho < 1.:
                    raise ValueError(f'{self.axis}: USER gains are unstable in the sampled loop (spectral radius {rho:.4f} >= 1)')
        else:
            self.kp, self.ki, self.kd, self.design_record = design(self.model, self.model.q0, self.targets, self.tau)
            self.source = 'DERIVED from DesignTargets (ASSUMED) by ' + self.design_record['method']

    # ---- helpers
    def _gains(self, sig):
        return self.kp, self.ki, self.kd

    def _window(self, sig):
        if self.model is None:
            return self.rails
        return self.model.window(sig.y_rate)

    def _tt(self, kp, ki, kd):
        if self.Tt_user is not None:
            return self.Tt_user
        if ki <= 0.:
            return None
        return math.sqrt(kd/ki) if kd > 0. else kp/ki if kp > 0. else None

    def _feedforward_term(self, sig):
        return 0.0

    # ---- protocol
    def reset(self, sig):
        self.I = 0.0; self.D = 0.0; self.prev = None; self.saturated = 0.0
        self._kp_now, self._ki_now, self._kd_now = self.kp, self.ki, self.kd

    def step(self, sig):
        kp, ki, kd = self._gains(sig)
        self._kp_now, self._ki_now, self._kd_now = kp, ki, kd
        Ts, y = self.Ts, sig.y
        e = sig.r-y
        diff = 0 if self.prev is None else y-self.prev
        alpha = Ts/(self.tau+Ts)
        self.D += alpha*(diff/Ts-self.D)
        Ic = self.I+(0.0 if sig.freeze_integral else ki)*e*Ts
        v = kp*(self.beta*sig.r-y)+Ic-kd*self.D
        v = v+self._feedforward_term(sig)
        lo, hi = self._window(sig)
        u = float(min(max(v, lo), hi))
        Tt = self._tt(kp, ki, kd)
        self.I = Ic if Tt is None else Ic+Ts*(u-v)/Tt
        self.saturated = 1.0 if u != v else 0.0
        self.prev = y
        return u

    def hold(self, sig):
        """Satellite not visible: I and D stay, the previous measurement follows y (no D-kick after the gap; control/pid.PID keeps
        its own behaviour and is not touched)."""
        self.prev = sig.y

    def zeta_status(self):
        """(min_zeta_met, least achieved continuous-loop zeta) of the design(s); (None, None) for USER gains."""
        recs = [d[3] for d in getattr(self, 'node_designs', [])] or [self.design_record]
        z = [r['achieved_zeta'] for r in recs if 'achieved_zeta' in r]
        return (None, None) if not z else (all(r['min_zeta_met'] for r in recs), float(min(z)))

    def columns(self):
        return dict(integral=float(self.I), derivative=float(self.D), saturated=float(self.saturated),
                    kp=float(self._kp_now), ki=float(self._ki_now), kd=float(self._kd_now))

    def inputs_record(self):
        """Identity inputs only (DESIGN §6): achieved_zeta / min_zeta_met come from LAPACK eigenvalues (platform-dependent last bits) and
        live in outputs_record (RT6-08)."""
        return dict(family=self.family, method_id=self.method_id, level=self.level,
                    parameters=dict(beta=self.beta, beta_label=self.beta_label, design_targets=self.targets.model_dump(mode='json'), Tt_s=self.Tt_user,
                                    gains=(dict(kp=self.kp, ki=self.ki, kd=self.kd) if self.source == 'USER params.gains' else None),
                                    derivative_filter_s=self.tau, Ts_s=self.Ts))

    def outputs_record(self):
        Tt = self._tt(self.kp, self.ki, self.kd)
        met, zeta = self.zeta_status()
        note = ('' if met is not False else f'MIN ZETA NOT MET: achieved zeta {zeta:.3f} < target {self.targets.min_zeta:g} at the '
                f'stiffness floor/backoff end (design S = {self.design_record.get("stiffness_Nm_rad")})')
        return dict(min_zeta_met=met, achieved_zeta=zeta, zeta_label=note or 'min zeta met', kp=self.kp, ki=self.ki, kd=self.kd, Tt_s=Tt, beta=self.beta, source=self.source, design=self.design_record,
                    labels=dict(beta=f'{self.beta_label} set-point weight', targets='ASSUMED DesignTargets (drive_design/sizing)',
                                antiwindup='back-calculation on the actuator window (bus rails and current clamp, G-016)'))


class GainScheduledPID(PIDImproved):
    family = 'GS_PID'
    method_id = ('PID_IMPROVED with gains interpolated linearly on the measured EL encoder over design() at J_load(q_el) nodes; '
                 'SCHEDULE INACTIVE below 1 % inertia variation (then the PID_IMPROVED design at q0)')

    def _init_gains(self, params, ctx):
        m = self.model
        if m is None or m.travel_all is None:
            raise ValueError('GS_PID needs the plant model with the EL travel')
        n = int(params.get('nodes', GS_NODES))
        if n < 2:
            raise ValueError('GS_PID: nodes must be >= 2')
        lo, hi = m.travel_all[1]
        self.nodes_q = np.linspace(lo, hi, n)
        q_az = m.q0[0]
        self.J_nodes = np.array([m.J_load((q_az, qe)) for qe in self.nodes_q])
        self.variation = float((self.J_nodes.max()-self.J_nodes.min())/self.J_nodes.mean())
        self.active = self.variation >= SCHEDULE_MIN_VARIATION
        self.kp, self.ki, self.kd, self.design_record = design(m, m.q0, self.targets, self.tau)      # the PID_IMPROVED design at q0
        self.source = 'DERIVED from DesignTargets (ASSUMED) by ' + self.design_record['method']
        self.node_designs = []
        if self.active:
            self.node_designs = [design(m, (q_az, qe), self.targets, self.tau) for qe in self.nodes_q]
            self.node_gains = np.array([[d[0], d[1], d[2]] for d in self.node_designs])
        self.sched_q = float(m.q0[1])

    def _gains(self, sig):
        if not self.active:
            return self.kp, self.ki, self.kd
        q = float(sig.y_all[1]); self.sched_q = q
        return tuple(float(np.interp(q, self.nodes_q, self.node_gains[:, c])) for c in range(3))

    def gains_at(self, q_el):
        """Interpolated (kp, ki, kd) at an EL angle (the whole schedule when active, else the constant design)."""
        if not self.active:
            return self.kp, self.ki, self.kd
        return tuple(float(np.interp(q_el, self.nodes_q, self.node_gains[:, c])) for c in range(3))

    def columns(self):
        out = super().columns()
        out.update(sched_el_rad=float(self.sched_q), schedule_active=1.0 if self.active else 0.0)
        return out

    def inputs_record(self):
        rec = super().inputs_record()
        rec['parameters'].update(nodes=int(len(self.nodes_q)), schedule_variable='EL encoder', min_variation=SCHEDULE_MIN_VARIATION)
        return rec

    def outputs_record(self):
        rec = super().outputs_record()
        rec.update(schedule_status=('ACTIVE' if self.active else INACTIVE_LABEL), inertia_variation=self.variation,
                   inertia_variation_definition='(max J_load - min J_load)/mean J_load over the EL nodes',
                   nodes_el_rad=self.nodes_q.tolist(), J_load_nodes_kg_m2=self.J_nodes.tolist())
        if self.active:
            rec.update(node_gains=self.node_gains.tolist(), node_zeta=[d[3]['achieved_zeta'] for d in self.node_designs],
                       node_spectral_radius=[d[3]['sampled_spectral_radius'] for d in self.node_designs],
                       node_stiffness_Nm_rad=[d[3]['stiffness_Nm_rad'] for d in self.node_designs])
        return rec


class FeedforwardPID(PIDImproved):
    family = 'FF_PID'
    method_id = ('u = clip(PID_IMPROVED v + actuator(tau_ff, r_dot)); tau_ff = J(q) r_ddot + b r_dot + g_hat(q, attitude_hat); '
                 'actuator: R tau/(K N) + K N r_dot (A, A-QS), tau/N (B); no wind feedforward')

    def __init__(self, spec, ctx):
        m = ctx.model
        if m is None or m.mount_rotation is None:
            raise ValueError('FF_PID needs the plant model with the mount rotation (gravity from attitude_hat)')
        self._R_mount = np.array(m.mount_rotation, float)
        self.tau_ff = 0.0; self.u_ff = 0.0
        super().__init__(spec, ctx)

    def gravity_mount(self, attitude_hat):
        return self._R_mount.T@euler_rotation(*attitude_hat).T@np.array([0., 0., G_STANDARD])

    def feedforward(self, sig):
        """(tau_ff joint N m, u_ff command units) of one tick."""
        m = sig.model if sig.model is not None else self.model
        if sig.attitude_hat is None:
            raise ValueError('FF_PID needs Signals.attitude_hat (gravity feedforward)')
        q = np.asarray(sig.y_all, float)
        _, h = m.terms(q, np.zeros(2), BaseMotion.fixed(self.gravity_mount(sig.attitude_hat)))
        tau = m.J(q)*sig.r_ddot+m.b*sig.r_dot+float(h[m.k])
        return float(tau), float(m.actuator(tau, sig.r_dot))

    def _feedforward_term(self, sig):
        self.tau_ff, self.u_ff = self.feedforward(sig)
        return self.u_ff

    def columns(self):
        out = super().columns()
        out.update(ff_tau_Nm=float(self.tau_ff), ff_u=float(self.u_ff))
        return out

    def outputs_record(self):
        rec = super().outputs_record()
        rec['labels']['feedforward'] = 'MODEL-BASED: r_dot, r_ddot, viscous b and gravity from attitude_hat; wind, Coulomb, Coriolis, coupling NOT fed forward'
        return rec


def make_pid_improved(spec, ctx):
    return PIDImproved(spec, ctx)


def make_gs_pid(spec, ctx):
    return GainScheduledPID(spec, ctx)


def make_ff_pid(spec, ctx):
    return FeedforwardPID(spec, ctx)

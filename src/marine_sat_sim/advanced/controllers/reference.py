"""Controller Lab — command filter and rate estimator, the signal conditioning shared by every law (DESIGN §1; U1).

CommandFilter (second-order state-variable filter of the shaped command r, DERIVED derivatives):
    r_f'' = w_f^2 (r - r_f) - 2 zeta_f w_f r_f'          x = [r_f, r_f']
    exact discretization for a command linear between samples (first-order hold, expm of [[A, B, 0], [0, 0, 1], [0, 0, 0]] Ts):
    x_k = Phi x_{k-1} + G1 r_{k-1} + G2 (r_k - r_{k-1}) / Ts
    r_dot_k = r_f'_k,   r_ddot_k = w_f^2 (r_k - r_f_k) - 2 zeta_f w_f r_f'_k
  Unit DC gain from r to r_f. A ramp gives r_dot = slope and r_ddot = 0 exactly in steady state; a parabola gives r_ddot = a
  with the chord bias w_f^2 a Ts^2 / 12. (A zero-order hold of the sampled command would put a ripple of about
  w_f^2 slope Ts / 2 on r_ddot: rejected.)
  periodic=True (AZ): a command step whose wrapped size differs from its raw size (2*pi branch switch of the travel-aware
  selector, or a +-pi wrap of an unshaped AZ target) shifts the filter state by the same multiple of 2*pi, so the derivative
  outputs see only the wrapped change. A genuine step (e.g. the unreachable-side change) passes through.
  hold(): outputs of the current state, nothing advances (satellite not visible: the law holds).

RateEstimator (filtered backward difference of the encoder, the form of control/pid.py:44-45):
    alpha = Ts / (tau + Ts),   rate_k = rate_{k-1} + alpha ((y_k - y_{k-1})/Ts - rate_{k-1});   rate_0 = 0

derive_reference(spec, model, Ts, existing_pid): resolved settings with labels (USER INPUT / DERIVED / ASSUMED):
    w_f   = USER, else min(REF_BANDWIDTH_FACTOR * w_c, pi / (4 Ts))   w_c = sqrt(S_target / J(q0)), S_target = 600 N m/rad
            (DesignTargets default, drive_design/sizing); without a model: pi / (4 Ts)
    tau   = USER, else the installed PID derivative_filter_s (the same filter the PID differentiates with), else 0.02 s

CONSTANTS
  | REF_BANDWIDTH_FACTOR | 4.0         | ASSUMED: command filter a factor 4 above the design bandwidth w_c          |
  | NYQUIST_FRACTION     | 1/4         | ASSUMED: w_f capped at pi/(4 Ts) (a quarter of the Nyquist rate)          |
  | DEFAULT_RATE_TAU_S   | 0.02        | control/pid.PIDParameters.derivative_filter_s default                      |
"""
from __future__ import annotations

import math

import numpy as np
from scipy.linalg import expm

REF_BANDWIDTH_FACTOR = 4.0
NYQUIST_FRACTION = .25
DEFAULT_RATE_TAU_S = .02
TWO_PI = 2*math.pi


class CommandFilter:
    def __init__(self, Ts, w_f, zeta=1.0, periodic=False):
        if not (Ts > 0 and w_f > 0 and zeta > 0):
            raise ValueError('command filter needs Ts, w_f, zeta > 0')
        self.Ts, self.w, self.zeta, self.periodic = float(Ts), float(w_f), float(zeta), bool(periodic)
        aug = np.zeros((4, 4))
        aug[:2, :2] = [[0., 1.], [-self.w**2, -2*self.zeta*self.w]]; aug[1, 2] = self.w**2; aug[2, 3] = 1.
        e = expm(aug*self.Ts)
        self.Phi, self.G1, self.G2 = e[:2, :2], e[:2, 2], e[:2, 3]
        self.x = np.zeros(2); self.r = 0.; self.started = False; self.wraps = 0

    def reset(self, r0):
        self.x = np.array([float(r0), 0.]); self.r = float(r0); self.started = True

    def _outputs(self):
        return float(self.x[1]), float(self.w**2*(self.r-self.x[0]) - 2*self.zeta*self.w*self.x[1])

    def update(self, r):
        r = float(r)
        if not self.started:
            self.reset(r)
        if self.periodic:
            step = r - self.r
            shift = step - math.remainder(step, TWO_PI)
            if shift != 0.:
                self.x[0] += shift; self.r += shift; self.wraps += 1
        self.x = self.Phi@self.x + self.G1*self.r + self.G2*((r - self.r)/self.Ts)
        self.r = r
        return self._outputs()

    def hold(self):
        return self._outputs() if self.started else (0., 0.)

    @property
    def filtered(self):
        return float(self.x[0])


class RateEstimator:
    def __init__(self, Ts, tau_s):
        if not (Ts > 0 and tau_s >= 0):
            raise ValueError('rate estimator needs Ts > 0, tau >= 0')
        self.Ts, self.tau = float(Ts), float(tau_s)
        self.alpha = self.Ts/(self.tau+self.Ts)
        self.prev = None; self.rate = 0.

    def reset(self, y0):
        self.prev = float(y0); self.rate = 0.

    def update(self, y):
        y = float(y)
        if self.prev is None:
            self.reset(y)
        self.rate += self.alpha*((y-self.prev)/self.Ts - self.rate)
        self.prev = y
        return float(self.rate)


def derive_reference(spec, model, Ts, existing_pid=None) -> dict:
    """Resolved command-filter / rate-estimator settings with labels (enters the identity through inputs_record)."""
    from marine_sat_sim.drive_design.sizing import STIFFNESS_TARGET_NM_RAD
    cap = math.pi/float(Ts)*NYQUIST_FRACTION
    out = dict(zeta_f=float(spec.zeta_f), zeta_f_label='USER INPUT' if 'zeta_f' in spec.model_fields_set else 'ASSUMED critically damped')
    if spec.w_f_rad_s is not None:
        out.update(w_f_rad_s=float(spec.w_f_rad_s), w_f_label='USER INPUT')
    elif model is not None:
        w_c = math.sqrt(STIFFNESS_TARGET_NM_RAD/model.J())
        out.update(w_f_rad_s=min(REF_BANDWIDTH_FACTOR*w_c, cap), w_c_rad_s=w_c,
                   w_f_label=f'DERIVED min({REF_BANDWIDTH_FACTOR:g} sqrt(S/J(q0)), pi/(4 Ts)), S = {STIFFNESS_TARGET_NM_RAD:g} N m/rad (ASSUMED target)')
    else:
        out.update(w_f_rad_s=cap, w_f_label='DERIVED pi/(4 Ts) (no plant model)')
    if spec.rate_filter_s is not None:
        out.update(rate_filter_s=float(spec.rate_filter_s), rate_filter_label='USER INPUT')
    else:
        tau = getattr(getattr(existing_pid, 'parameters', None), 'derivative_filter_s', None)
        out.update(rate_filter_s=float(DEFAULT_RATE_TAU_S if tau is None else tau),
                   rate_filter_label=('DERIVED installed PID derivative_filter_s' if tau is not None else 'ASSUMED control/pid default 0.02 s'))
    return out

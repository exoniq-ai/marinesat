"""ADVANCED ENGINEERING MODE — REALISTIC_AIDED_EKF: GNSS-velocity + heading aided error-state EKF.  RESEARCH / SYNTHETIC AID.

Why this estimator (MASTER COMPLETION G-007 / G-015)
----------------------------------------------------
SENSOR_AIDED_CF (sensor_aid.py) differentiates the GNSS velocity with an alpha-beta filter and subtracts that acceleration from the
accelerometer.  The alpha-beta group delay (~2/omega_a = 1 s at omega_a = 2 rad/s) is comparable with the wave period, so even the OPT
corner left 1.4 deg RMS (outputs/phase3_20261104/studies/aidcorners.md).  The loosely coupled INS used here never differentiates the
GNSS velocity: it integrates the accelerometer into a NED velocity and the GNSS velocity residual observes the tilt through the
g x phi coupling of the velocity error.  "REALISTIC" names the STRUCTURE of the aid measurement models (rate, white noise, constant +
random-walk bias, latency, dropout on every channel); every number is ASSUMED, USER or DERIVED and labelled; none is a product spec.

Pieces
------
  RealisticAidReceiver   THE ONLY class here that reads truth.  sample(t, state) -> RealisticAidSample.
      truth NED velocity at the IMU point -> AidChannel (velocity, m/s per NED axis)
      truth yaw state[5]                   -> AidChannel (heading, deg; wrapped)
  AidChannel             measurement model of one channel (below).  No state, no rhs: it is handed the truth value.
  AidedInsEkf            error-state EKF on the IMU sample + the RealisticAidSample.  No state, no rhs.

Measurement model (AidChannel, identical structure for velocity and heading)
  sample clock   absolute grid k / rate_hz, quantised to the control tick (first sample at t0)
  white noise    n_k ~ N(0, noise_std^2) per sample and axis
  bias           b_k = bias_const + w_k,  w_k = w_(k-1) + bias_rw sqrt(Ts) N(0, 1),  w_0 = 0      (per axis; bias_const on every axis)
  latency        z_k leaves the receiver at t_k + latency_s (FIFO; released on the first control tick at or after that time)
  dropout        i.i.d. Bernoulli(dropout) per sample; a lost sample is never released and the output HOLDS the last released value
                 with fresh = False (the EKF uses fresh samples only)
  first sample   released at t0 and never dropped: receiver locked before the run (PRESTART, ASSUMED, as sensor_aid.PRESTART_LABEL)
  streams        own numpy Generators [seed, channel, 1..3] (noise, walk, dropout): the scientific IMU/encoder RNGs are never touched

EKF (9 error states x = [phi, dv, db]; phi = small rotation in NED, R_true = (I + [phi x]) R_hat; dv = v_true - v_hat; db = b_true - b_hat)
  nominal     omega = (g_prev + g)/2 - b_hat;  q <- q (x) exp(omega dt);  v <- v + ((R0 f_prev + R1 f)/2 + g e3) dt
  error       phi_dot = -R db - R n_g;  dv_dot = -[f_n x] phi - R n_a;  db_dot = n_b        Phi = I + F dt,  Qd = diag(qg, qa, qb) dt
              qg = sigma_g^2 Ts_imu, qa = sigma_a^2 Ts_imu (per-sample IMU sigma -> PSD), qb = gyro_bias_rw^2
  velocity    z = v_gnss, H = [0 I 0], R = noise_std^2 I
  heading     z = psi_meas, psi = atan2(R10, R00), H = [0 0 1 | 0 | 0], R = noise_std^2.  The exact Euler-yaw sensitivity also has
              phi_x, phi_y terms (-R00 R20/n, -R10 R20/n, n = R00^2 + R10^2, ~ sin(pitch), sin(roll)); with the early tilt variance
              (2 deg) they let heading noise move the tilt by ~1 deg per update (seen in a replay), so they are dropped: second order
              for |tilt| << 1 rad.
  update      Joseph form; injection q <- exp(phi) (x) q, v += dv, b += db
  latency     NONE: the measurement is compared with the current estimate (the EKF is not told the latency, as SENSOR_AIDED_CF).
              STAMPED: compared with the estimate at the receiver's sample time (history of the nominal v and yaw, shifted by every
              later correction); the correction is applied to the current state.
  The EKF is told the white-noise sigma of each channel only: constant bias, bias walk, latency (NONE) and dropout are UNMODELLED errors.
  Constant heading bias is unobservable from these channels and passes 1:1 into the yaw.  No accelerometer-bias state: the project IMU
  has accelerometer_bias = 0 (sensors/imu.py, locked package), so an accelerometer bias would be UNTESTED here.

Truth use of REALISTIC_AIDED_EKF: velocity and heading through the measurement models above; LOS from the truth vessel position
(sensor_aid.LOS_LABEL, negligible for GEO); IMU and encoders are the project sensors (gyro bias 0, encoder without bias or latency:
G-015, locked packages).  The hook still reads truth for its DIAGNOSTIC columns (attitude error, truth command); nothing there feeds back.

CONSTANTS (every number used here)
  | name                         | value                 | tag                                                                        |
  | velocity rate_hz             | 10 Hz                 | ASSUMED — same as the MID corner of sensor_aid.AID_CORNERS; no rate data    |
  | velocity noise_std           | 0.05 m/s              | ASSUMED — same number as the MID corner (record value unverified); not a spec |
  | velocity bias_const          | 0 m/s                 | ASSUMED — no data; a constant velocity offset does not tilt the EKF         |
  | velocity bias_rw             | 0.002 m/s/sqrt(s)     | ASSUMED — no data; 0.009 m/s 1 sigma after 20 s                            |
  | velocity latency_s           | 0.05 s                | ASSUMED — same as the MID corner delay; no data                            |
  | velocity dropout             | 0.01                  | ASSUMED — no data; 1 % of samples lost, i.i.d.                            |
  | heading rate_hz              | 10 Hz                 | ASSUMED — same as the phase-3 M2 heading arm; no data                      |
  | heading noise_std            | 0.05 deg              | ASSUMED — same as the phase-3 M2 heading arm; no data                      |
  | heading bias_const           | 0.1 deg               | ASSUMED — residual alignment after installation; no data (swept 0.02-0.5)  |
  | heading bias_rw              | 0.005 deg/sqrt(s)     | ASSUMED — no data; 0.022 deg 1 sigma after 20 s                            |
  | heading latency_s            | 0.05 s                | ASSUMED — as velocity                                                      |
  | heading dropout              | 0.01                  | ASSUMED — as velocity                                                      |
  | latency_compensation         | NONE                  | ASSUMED — the estimator is not told the latency (as SENSOR_AIDED_CF)       |
  | IMU sigma (EKF Q)            | project IMU           | DERIVED — per-sample sigma of the project IMU (IMUParameters); USER override |
  | IMU_FALLBACK_*               | 2e-4 rad/s, 2e-3 m/s2 | ASSUMED — scenarios/scenario.py demo IMU, used only when no IMU is found   |
  | IMU_FLOOR_*                  | 1e-6 rad/s, 1e-5 m/s2 | numerical floor of Q when the IMU noise is off                             |
  | gyro_bias_rw_rad_s_sqrt_s    | 1e-5                  | ASSUMED tuning; the plant gyro has no bias (G-015)                          |
  | initial tilt / yaw std       | 2 deg / 1 deg         | ASSUMED — accelerometer levelling under waves / first heading sample       |
  | initial velocity std         | 0.2 m/s               | ASSUMED                                                                    |
  | initial gyro-bias std        | 1.75e-4 rad/s         | ASSUMED (0.01 deg/s)                                                       |
  | R_FLOOR_V / R_FLOOR_DEG      | 1e-3 m/s / 1e-3 deg   | numerical floor of R when a channel is noiseless                           |
  | HISTORY_S                    | 2 s                   | software: nominal-state history kept for STAMPED compensation              |
  | TIME_EPS_S                   | 1e-9 s                | numerical guard on tick times (sensor_aid.TIME_EPS_S)                      |
  | STANDARD_GRAVITY_M_S2        | 9.80665               | VERIFIED (ISO 80000-3), same constant as sensors/imu.py                    |
SOFTWARE-VERIFIED, NOT PHYSICALLY VALIDATED.
"""
from __future__ import annotations

import math
from collections import deque
from typing import ClassVar, Literal, NamedTuple, Optional

import numpy as np
from pydantic import BaseModel, ConfigDict, Field

from .sensor_aid import TIME_EPS_S, body_to_ned, wrap_angle

KIND = 'REALISTIC_AIDED_EKF'
STANDARD_GRAVITY_M_S2 = 9.80665
RESEARCH_LABEL = ('RESEARCH / SYNTHETIC AID — REALISTIC_AIDED_EKF: simulated GNSS velocity + heading measurement models (rate, white noise, '
                  'constant + random-walk bias, latency, dropout), parameters ASSUMED unless set; no product claim; '
                  'SOFTWARE-VERIFIED, NOT PHYSICALLY VALIDATED')
YAW_LABEL = ('simulated heading measurement (rate, white noise, constant + random-walk bias, latency, dropout; ASSUMED) fused in the EKF; '
             'estimated yaw enters the command; constant heading bias passes 1:1 into the yaw')
IMU_NOISE_LABEL = 'per-sample sigma of the project IMU (sensors IMUParameters gyro_noise_std / accelerometer_noise_std)'
IMU_FALLBACK_LABEL = 'no IMU found on the scenario: scenarios/scenario.py demo values (ASSUMED)'
UNMODELLED_LABEL = ('EKF knows the white-noise sigma of each channel only; constant bias, bias walk, latency (NONE) and dropout are '
                    'unmodelled errors; no accelerometer-bias state (plant accelerometer bias 0, untested)')
IMU_FALLBACK_GYRO, IMU_FALLBACK_ACCEL, IMU_FALLBACK_RATE_HZ = 2e-4, 2e-3, 100.
IMU_FLOOR_GYRO, IMU_FLOOR_ACCEL = 1e-6, 1e-5
R_FLOOR_V, R_FLOOR_DEG = 1e-3, 1e-3
HISTORY_S = 2.
_E3 = np.array([0., 0., 1.])
_I3 = np.eye(3)
VELOCITY_CHANNEL, HEADING_CHANNEL = 11, 12          # RNG stream ids (sensor_aid uses [seed, 1..3])


class _Spec(BaseModel):
    model_config = ConfigDict(extra='forbid', frozen=True, allow_inf_nan=False)


class _ChannelSpec(_Spec):
    """One aid channel: every field has an ASSUMED default with its reason in REASONS; a value different from the default reads USER."""
    REASONS: ClassVar[dict] = {}
    UNIT: ClassVar[str] = ''

    def provenance(self, prefix: str) -> dict:
        out = {}
        for name, field in type(self).model_fields.items():
            value = getattr(self, name)
            tag = ('ASSUMED', self.REASONS[name]) if value == field.default else ('USER', f'{value:g} set by the user or a sweep cell')
            out[f'{prefix}_{name}'] = tag
        return out

    def text(self, name: str) -> str:
        u = self.UNIT
        return (f'{name} {self.rate_hz:g} Hz, noise {self.noise_std:g} {u}, bias {self.bias_const:g} {u} + walk {self.bias_rw:g} {u}/sqrt(s), '
                f'latency {self.latency_s*1e3:g} ms, dropout {self.dropout:g}')


class VelocityChannelSpec(_ChannelSpec):
    """Simulated GNSS NED velocity at the IMU point (m/s, per NED axis)."""
    UNIT: ClassVar[str] = 'm/s'
    REASONS: ClassVar[dict] = dict(
        rate_hz='ASSUMED — same as the MID corner of sensor_aid.AID_CORNERS; no rate data',
        noise_std='ASSUMED — same number as the MID corner (record value unverified); not a product spec',
        bias_const='ASSUMED — no data; a constant velocity offset does not tilt the EKF',
        bias_rw='ASSUMED — no data; 0.009 m/s 1 sigma after 20 s',
        latency_s='ASSUMED — same as the MID corner delay; no data',
        dropout='ASSUMED — no data; 1 % of samples lost, i.i.d.')
    rate_hz: float = Field(default=10., gt=0)
    noise_std: float = Field(default=.05, ge=0)
    bias_const: float = 0.
    bias_rw: float = Field(default=.002, ge=0)
    latency_s: float = Field(default=.05, ge=0)
    dropout: float = Field(default=.01, ge=0, lt=1)


class HeadingChannelSpec(_ChannelSpec):
    """Simulated heading measurement (deg)."""
    UNIT: ClassVar[str] = 'deg'
    REASONS: ClassVar[dict] = dict(
        rate_hz='ASSUMED — same as the phase-3 M2 heading arm; no data',
        noise_std='ASSUMED — same as the phase-3 M2 heading arm; no data',
        bias_const='ASSUMED — residual alignment after installation; no data (swept 0.02-0.5 deg)',
        bias_rw='ASSUMED — no data; 0.022 deg 1 sigma after 20 s',
        latency_s='ASSUMED — as the velocity channel; no data',
        dropout='ASSUMED — as the velocity channel; no data')
    rate_hz: float = Field(default=10., gt=0)
    noise_std: float = Field(default=.05, ge=0)
    bias_const: float = .1
    bias_rw: float = Field(default=.005, ge=0)
    latency_s: float = Field(default=.05, ge=0)
    dropout: float = Field(default=.01, ge=0, lt=1)


TUNING_REASONS = dict(
    latency_compensation='ASSUMED — the estimator is not told the latency (as SENSOR_AIDED_CF)',
    gyro_bias_rw_rad_s_sqrt_s='ASSUMED tuning; the plant gyro has no bias (G-015)',
    initial_tilt_std_deg='ASSUMED — accelerometer levelling error under wave acceleration',
    initial_yaw_std_deg='ASSUMED — first heading sample',
    initial_velocity_std_m_s='ASSUMED',
    initial_gyro_bias_std_rad_s='ASSUMED (0.01 deg/s)')


class RealisticAidSpec(_Spec):
    """REALISTIC_AIDED_EKF configuration: the two channel models, the noise seed and the EKF tuning.  All defaults ASSUMED (labelled)."""
    velocity: VelocityChannelSpec = Field(default_factory=VelocityChannelSpec)
    heading: HeadingChannelSpec = Field(default_factory=HeadingChannelSpec)
    seed: int = Field(default=0, ge=0)
    latency_compensation: Literal['NONE', 'STAMPED'] = 'NONE'
    gyro_noise_std_rad_s: Optional[float] = Field(default=None, gt=0)      # None -> DERIVED from the project IMU
    accel_noise_std_m_s2: Optional[float] = Field(default=None, gt=0)      # None -> DERIVED from the project IMU
    gyro_bias_rw_rad_s_sqrt_s: float = Field(default=1e-5, ge=0)
    initial_tilt_std_deg: float = Field(default=2., gt=0)
    initial_yaw_std_deg: float = Field(default=1., gt=0)
    initial_velocity_std_m_s: float = Field(default=.2, gt=0)
    initial_gyro_bias_std_rad_s: float = Field(default=1.75e-4, gt=0)

    def text(self) -> str:
        return (f'{self.velocity.text("velocity")}; {self.heading.text("heading")}; latency compensation {self.latency_compensation}; '
                f'seed {self.seed}')

    def provenance(self) -> dict:
        out = dict(self.velocity.provenance('velocity'))
        out.update(self.heading.provenance('heading'))
        fields = type(self).model_fields
        for name, reason in TUNING_REASONS.items():
            value = getattr(self, name)
            out[f'ekf_{name}'] = ('ASSUMED', reason) if value == fields[name].default else ('USER', f'{value} set by the user or a sweep cell')
        for name in ('gyro_noise_std_rad_s', 'accel_noise_std_m_s2'):
            value = getattr(self, name)
            out[f'ekf_{name}'] = ('DERIVED', IMU_NOISE_LABEL) if value is None else ('USER', f'{value:g}')
        out['ekf_measurement_model'] = ('MODEL LIMIT', UNMODELLED_LABEL)
        out['aid_seed'] = ('SYNTHETIC', 'noise seed of the simulated aid channels')
        return out


# ---------------------------------------------------------------------------------------------- measurement model
class ChannelOutput(NamedTuple):
    """value = last released measurement (held), None before the first; fresh = released on this tick; stamp_s = its sample time;
    dropped = a sample due on this tick was lost."""
    value: Optional[np.ndarray]
    fresh: bool
    stamp_s: Optional[float]
    dropped: bool


class AidChannel:
    """Sample clock, white noise, constant + random-walk bias, latency FIFO, dropout with hold (module docstring)."""

    def __init__(self, spec: _ChannelSpec, dim: int, seed: int, channel: int, scale: float = 1., wrap: bool = False):
        self.spec, self.dim, self.scale, self.wrap = spec, int(dim), float(scale), bool(wrap)
        self.period = 1./float(spec.rate_hz)
        self._noise_rng = np.random.default_rng([seed, channel, 1])
        self._walk_rng = np.random.default_rng([seed, channel, 2])
        self._drop_rng = np.random.default_rng([seed, channel, 3])
        self.next_k = 0
        self.samples = 0
        self.walk = np.zeros(self.dim)
        self.fifo = deque()
        self.held = self.stamp = None

    def due(self, t: float) -> bool:
        return t >= self.next_k*self.period-TIME_EPS_S

    def step(self, t: float, truth) -> ChannelOutput:
        """truth: zero-argument callable returning the true value (evaluated only on a sampling tick)."""
        fresh = dropped = False
        if self.due(t):
            self.next_k = max(self.next_k+1, math.floor((t+TIME_EPS_S)/self.period)+1)
            first = self.samples == 0
            if not first:
                self.walk = self.walk+self.spec.bias_rw*math.sqrt(self.period)*self._walk_rng.normal(0., 1., self.dim)
            noise = self._noise_rng.normal(0., self.spec.noise_std, self.dim)
            lost = self._drop_rng.random() < self.spec.dropout and not first
            z = np.asarray(truth(), float)+self.scale*(self.spec.bias_const+self.walk+noise)
            if self.wrap:
                z = np.array([wrap_angle(float(x)) for x in z])
            self.samples += 1
            if lost:
                dropped = True
            elif first:
                self.held, self.stamp, fresh = z, t, True                        # PRESTART: released at t0
            else:
                self.fifo.append((t+self.spec.latency_s, t, z))
        while self.fifo and self.fifo[0][0] <= t+TIME_EPS_S:
            _, self.stamp, self.held = self.fifo.popleft()
            fresh = True
        return ChannelOutput(self.held, fresh, self.stamp, dropped)


class RealisticAidSample(NamedTuple):
    time_s: float
    velocity: ChannelOutput
    heading: ChannelOutput


class RealisticAidReceiver:
    """The ONLY truth reader of the REALISTIC_AIDED_EKF path."""

    def __init__(self, spec: RealisticAidSpec, lever_arm_body=(0., 0., 0.)):
        self.spec = spec
        self.lever_arm = np.asarray(lever_arm_body, float)
        self.velocity = AidChannel(spec.velocity, 3, spec.seed, VELOCITY_CHANNEL)
        self.heading = AidChannel(spec.heading, 1, spec.seed, HEADING_CHANNEL, scale=math.pi/180., wrap=True)
        self._time_s = None

    def _truth_velocity(self, state):
        body = np.asarray(state[6:9], float)
        if np.any(self.lever_arm):
            body = body+np.cross(state[9:12], self.lever_arm)
        return body_to_ned(state[3], state[4], state[5], body)

    def sample(self, t, state) -> RealisticAidSample:
        t = float(t)
        if self._time_s is not None and t < self._time_s-TIME_EPS_S:
            raise ValueError('time reversal in the realistic aid receiver')
        self._time_s = t
        return RealisticAidSample(t, self.velocity.step(t, lambda: self._truth_velocity(state)),
                                  self.heading.step(t, lambda: np.array([float(state[5])])))


# ---------------------------------------------------------------------------------------------- EKF
def _skew(v):
    return np.array([[0., -v[2], v[1]], [v[2], 0., -v[0]], [-v[1], v[0], 0.]])


def imu_noise(scenario, spec: RealisticAidSpec):
    """(gyro sigma, accel sigma, IMU period, provenance text) for the EKF process noise: USER override, else DERIVED from the
    project IMU of the scenario (installed IMU first), else the ASSUMED fallback.  Reads sensor parameters only, never the state."""
    params, source = None, IMU_FALLBACK_LABEL
    installed = getattr(scenario, 'installed_imu', None)
    for owner in (getattr(installed, 'sensor', None), getattr(scenario, 'imu', None)):
        p = getattr(owner, 'parameters', None)
        if p is not None and hasattr(p, 'gyro_noise_std'):
            params, source = p, IMU_NOISE_LABEL
            break
    g = IMU_FALLBACK_GYRO if params is None else float(params.gyro_noise_std)
    a = IMU_FALLBACK_ACCEL if params is None else float(params.accelerometer_noise_std)
    rate = IMU_FALLBACK_RATE_HZ if params is None else float(params.sample_rate_hz)
    if spec.gyro_noise_std_rad_s is not None:
        g, source = spec.gyro_noise_std_rad_s, 'USER override (gyro); ' + source
    if spec.accel_noise_std_m_s2 is not None:
        a, source = spec.accel_noise_std_m_s2, 'USER override (accel); ' + source
    return max(g, IMU_FLOOR_GYRO), max(a, IMU_FLOOR_ACCEL), 1./rate, source


class AidedInsEkf:
    """Loosely coupled error-state EKF (module docstring).  Truth-free: IMU sample + RealisticAidSample -> (roll, pitch, yaw)."""

    def __init__(self, spec: RealisticAidSpec, gyro_std: float, accel_std: float, imu_period_s: float):
        from . import estimator as _E                                       # quaternion helpers (estimator.py imports this module)
        self._E = _E
        self.spec = spec
        self.qg = gyro_std**2*imu_period_s
        self.qa = accel_std**2*imu_period_s
        self.qb = spec.gyro_bias_rw_rad_s_sqrt_s**2
        self.r_v = max(spec.velocity.noise_std, R_FLOOR_V)**2
        self.r_h = math.radians(max(spec.heading.noise_std, R_FLOOR_DEG))**2
        self.stamped = spec.latency_compensation == 'STAMPED'
        self.q = self.v = self.P = None
        self.b = np.zeros(3)
        self.time_s = self.gyro_prev = self.f_prev = None
        self.history = deque()                                              # (t, v_hat, yaw_hat) after each tick
        self.innovation_v = np.zeros(3)
        self.innovation_h = 0.
        self.updates_v = self.updates_h = 0

    # ---- helpers
    def R(self):
        return self._E.quat_to_matrix(self.q)

    @staticmethod
    def yaw_of(R) -> float:
        return math.atan2(R[1, 0], R[0, 0])

    def attitude(self):
        R = self.R()
        roll, pitch = self._E.tilt_from_down(R[2])
        return roll, pitch, self.yaw_of(R)

    def tilt_std_rad(self) -> float:
        return math.sqrt(max(0., .5*(self.P[0, 0]+self.P[1, 1])))

    # ---- filter
    def initialise(self, t, gyro, f, sample: RealisticAidSample):
        if sample.velocity.value is None or sample.heading.value is None:
            raise ValueError('no aid measurement to initialise from (the first sample is released at t0)')
        roll, pitch = self._E.tilt_from_specific_force(f)                  # accelerometer levelling: no truth
        self.q = self._E.quat_from_euler(roll, pitch, float(sample.heading.value[0]))
        self.v = np.array(sample.velocity.value, float)
        s = self.spec
        self.P = np.diag([math.radians(s.initial_tilt_std_deg)**2]*2+[math.radians(s.initial_yaw_std_deg)**2]
                         + [s.initial_velocity_std_m_s**2]*3+[s.initial_gyro_bias_std_rad_s**2]*3)
        self.time_s, self.gyro_prev, self.f_prev = t, gyro, f

    def propagate(self, dt, gyro, f):
        E = self._E
        R0 = self.R()
        omega = .5*(self.gyro_prev+gyro)-self.b
        q = E.quat_mul(self.q, E.quat_exp(omega*dt))
        self.q = q/np.linalg.norm(q)
        R1 = self.R()
        fn = .5*(R0@self.f_prev+R1@f)
        self.v = self.v+(fn+STANDARD_GRAVITY_M_S2*_E3)*dt
        Phi = np.eye(9)
        Phi[0:3, 6:9] = -R1*dt
        Phi[3:6, 0:3] = -_skew(fn)*dt
        Q = np.zeros((9, 9))
        Q[0:3, 0:3] = self.qg*dt*_I3
        Q[3:6, 3:6] = self.qa*dt*_I3
        Q[6:9, 6:9] = self.qb*dt*_I3
        self.P = Phi@self.P@Phi.T+Q
        self.gyro_prev, self.f_prev = gyro, f

    def _past(self, stamp, now):
        """(v_hat, yaw_hat) the measurement is compared with: current estimate (NONE, or stamp = now), else the history entry at the stamp."""
        if not self.stamped or stamp is None or stamp >= now-TIME_EPS_S or not self.history:
            return self.v, self.yaw_of(self.R())
        best = self.history[0]
        for entry in self.history:
            if entry[0] <= stamp+TIME_EPS_S:
                best = entry
            else:
                break
        return best[1], best[2]

    def _correct(self, H, residual, Rm):
        P = self.P
        S = H@P@H.T+Rm
        K = P@H.T@np.linalg.inv(S)
        dx = K@residual
        IKH = np.eye(9)-K@H
        self.P = IKH@P@IKH.T+K@Rm@K.T
        yaw0 = self.yaw_of(self.R())
        q = self._E.quat_mul(self._E.quat_exp(dx[0:3]), self.q)
        self.q = q/np.linalg.norm(q)
        self.v = self.v+dx[3:6]
        self.b = self.b+dx[6:9]
        dyaw = wrap_angle(self.yaw_of(self.R())-yaw0)
        if self.history:                                                    # keep the stored past consistent with the correction
            self.history = deque((t, v+dx[3:6], y+dyaw) for t, v, y in self.history)

    def update_velocity(self, z, stamp, now):
        v_ref, _ = self._past(stamp, now)
        r = np.asarray(z, float)-v_ref
        H = np.zeros((3, 9)); H[:, 3:6] = _I3
        self._correct(H, r, self.r_v*_I3)
        self.innovation_v = r
        self.updates_v += 1

    def update_heading(self, z, stamp, now):
        _, yaw_ref = self._past(stamp, now)
        H = np.zeros((1, 9))
        H[0, 2] = 1.                                                        # down-axis component only (module docstring)
        r = wrap_angle(float(z)-yaw_ref)
        self._correct(H, np.array([r]), np.array([[self.r_h]]))
        self.innovation_h = r
        self.updates_h += 1

    def step(self, imu_time_s: float, gyro, f, sample: RealisticAidSample):
        gyro, f = np.asarray(gyro, float), np.asarray(f, float)
        now = float(sample.time_s)
        if self.q is None:
            self.initialise(float(imu_time_s), gyro, f, sample)
        else:
            if imu_time_s != self.time_s:                                   # held IMU sample: no new inertial information
                dt = float(imu_time_s)-self.time_s
                if dt < 0:
                    raise ValueError('time reversal in the aided INS EKF')
                self.propagate(dt, gyro, f)
                self.time_s = float(imu_time_s)
            if sample.velocity.fresh:
                self.update_velocity(sample.velocity.value, sample.velocity.stamp_s, now)
            if sample.heading.fresh:
                self.update_heading(sample.heading.value[0], sample.heading.stamp_s, now)
        if self.stamped:
            self.history.append((now, self.v.copy(), self.yaw_of(self.R())))
            while self.history and self.history[0][0] < now-HISTORY_S:
                self.history.popleft()
        return self.attitude()

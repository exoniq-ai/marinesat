"""ADVANCED ENGINEERING MODE — simulated GNSS / heading aid for the attitude estimator.  RESEARCH / SYNTHETIC AID.

AIDED_CF subtracts an acceleration derived from the ideal simulated motion (IDEAL TRUTH-DERIVED AID, a diagnostic).  This module is
the sensor-shaped alternative behind EstimatorSpec(kind='SENSOR_AIDED_CF'):

  SimulatedGnssReceiver        THE ONLY class here that reads truth.  sample(t, state) -> AidSample.
      truth NED velocity -> 1st-order band (optional) -> fixed-rate sampling -> white noise + Gauss-Markov -> delay FIFO
      truth yaw          -> fixed-rate sampling -> constant bias + white noise -> delay FIFO  (heading arm)
      truth yaw          -> passed through, labelled EXACT YAW                               (exact-yaw arm, no heading spec)
  AlphaBetaFilter              NED velocity measurement only -> a_n.   No state, no rhs.
  HeadingComplementaryFilter   gyro propagation + simulated heading measurement -> yaw.   No state, no rhs.
  SensorAidedEstimator         f_comp = f - R_hat^T a_n, then the existing AidedComplementaryFilter.   No state, no rhs.

Everything after the receiver works from the AidSample and the IMU sample alone, so a recorded sensor stream replays to the same
estimate (tests/test_sensor_aid.py).  The estimator hook still reads truth for its DIAGNOSTIC columns (attitude error, truth
command); nothing there feeds back into the estimate.

Equations
---------
Band (only when band_hz is given)   y <- y + (1 - exp(-w_b dt)) (v - y),  w_b = 2 pi band_hz, evaluated every tick.
Gauss-Markov                        x <- phi x + s sqrt(1 - phi^2) n,  phi = exp(-Ts/T), x0 ~ N(0, s^2) (stationary start).
Alpha-beta (one per NED axis)       v- = v + a Ts;  r = z - v-;  v = v- + alpha r;  a = a + (beta/Ts) r
    with the critically damped double pole p = exp(-omega_a Ts): alpha = 1 - p^2, beta = (1 - p)^2 (from z^2 + (alpha+beta-2) z + 1 - alpha).
    Acceleration held between measurements.  Group delay at low frequency ~ 2/omega_a; no delay compensation (the estimator is not
    told the receiver delay).
Tilt                                f_comp = f_raw - R_hat^T a_n, R_hat = R(previous roll, previous pitch, current yaw source).
Heading                             yaw_dot = (w_y sin(roll) + w_z cos(roll))/cos(pitch)  (trapezoidal gyro rate)
                                    on a new measurement  yaw <- yaw + k wrap(z - yaw),  k = 1 - exp(-h/tau),  h = time since the last one.

Data status (parameter invention is refused)
--------------------------------------------
The Xsens MTi-680G REFERENCE_ONLY record holds velocity 0.05 m/s, heading 0.5 deg, roll/pitch 0.2 deg ("VERIFY AGAINST PDF").  There is
NO data for latency, GNSS rate, aid bandwidth or coloured noise.  So no sensor default exists: every rate, sigma, delay and omega_a
field is required, the three corners below are labelled synthetic bounds, and the band stays off unless given.

CONSTANTS (every number used here)
  | name               | value                                   | tag                                                    |
  | AID_CORNERS OPT    | 20 Hz, 0.01 m/s, 0 ms                   | ASSUMED — NO DATA; synthetic corner, swept             |
  | AID_CORNERS MID    | 10 Hz, 0.05 m/s, 50 ms                  | 0.05: MTi-680G record value, unverified; 1 sigma white ASSUMED. Rest ASSUMED |
  | AID_CORNERS PESS   | 5 Hz, 0.2 m/s, 200 ms + GM 0.02 m/s@60 s| ASSUMED — NO DATA; synthetic corner, swept             |
  | CORNER_TAU_S       | 5 s                                     | ASSUMED design choice (see estimator.py)               |
  | CORNER_OMEGA_A     | 2 rad/s                                 | ASSUMED — NO DATA; synthetic corner, swept             |
  | MTI_HEADING_DEG    | 0.5 deg                                 | MTi-680G record value, unverified (VERIFY AGAINST PDF) |
  | TIME_EPS_S         | 1e-9 s                                  | numerical guard on tick times, not a physical quantity |
SOFTWARE-VERIFIED, NOT PHYSICALLY VALIDATED.
"""
from __future__ import annotations

import math
from collections import deque
from typing import Literal, NamedTuple, Optional

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator

RESEARCH_LABEL = ('RESEARCH / SYNTHETIC AID — simulated GNSS/heading sensor; parameters swept; no product claim; '
                  'SOFTWARE-VERIFIED, NOT PHYSICALLY VALIDATED')
NO_DATA_LABEL = 'ASSUMED — NO DATA; synthetic corner, swept'
SIGMA_V_RECORD_LABEL = 'MTi-680G record value, unverified; 1σ white ASSUMED'
HEADING_RECORD_LABEL = 'MTi-680G record value, unverified (VERIFY AGAINST PDF); read as a constant bias, ASSUMED'
BAND_OFF_LABEL = '1st-order band NOT APPLIED: no bandwidth data'
EXACT_YAW_LABEL = 'EXACT YAW state[5] through the receiver: ideal heading, not a measurement (exact-yaw arm)'
HEADING_YAW_LABEL = 'simulated heading measurement + gyro-propagated complementary filter; estimated yaw enters the command'
LOS_LABEL = 'LOS from the TRUTH vessel position (scenario.geometry); negligible for GEO, not a sensor quantity'
PRESTART_LABEL = 'first sample released at t0: receiver assumed locked before the run (ASSUMED)'
VELOCITY_POINT_LABEL = 'velocity referenced to the IMU point: ideal lever-arm transfer (ASSUMED)'

SIGMA_V_RECORD_M_S = .05
MTI_HEADING_DEG = .5
CORNER_TAU_S = 5.
CORNER_OMEGA_A = 2.
TIME_EPS_S = 1e-9
AID_CORNERS = dict(OPT=dict(rate_hz=20., noise_std_m_s=.01, delay_s=0.),
                   MID=dict(rate_hz=10., noise_std_m_s=SIGMA_V_RECORD_M_S, delay_s=.05),
                   PESS=dict(rate_hz=5., noise_std_m_s=.2, delay_s=.2, gm_std_m_s=.02, gm_tau_s=60.))


class _Spec(BaseModel):
    model_config = ConfigDict(extra='forbid', frozen=True, allow_inf_nan=False)


class VelocityAidSpec(_Spec):
    """Simulated GNSS NED velocity channel + the alpha-beta bandwidth.  No default: there is no data for a 'good' value."""
    rate_hz: float = Field(gt=0)
    noise_std_m_s: float = Field(ge=0)
    delay_s: float = Field(ge=0)
    omega_a_rad_s: float = Field(gt=0)
    gm_std_m_s: float = Field(default=0., ge=0)                # 0 = Gauss-Markov off
    gm_tau_s: Optional[float] = Field(default=None, gt=0)
    band_hz: Optional[float] = Field(default=None, gt=0)       # None = band off (no data)

    @model_validator(mode='after')
    def _gm(self):
        if self.gm_std_m_s > 0 and self.gm_tau_s is None:
            raise ValueError('a Gauss-Markov sigma needs gm_tau_s')
        return self


class HeadingAidSpec(_Spec):
    """Simulated heading channel + the complementary-filter time constant.  No default, as above."""
    rate_hz: float = Field(gt=0)
    bias_deg: float
    noise_std_deg: float = Field(ge=0)
    tau_s: float = Field(gt=0)
    delay_s: float = Field(default=0., ge=0)


class SensorAidSpec(_Spec):
    """corner names the labelled synthetic bound the numbers come from; SWEEP = a sweep cell.  heading None = exact-yaw arm."""
    corner: Literal['OPT', 'MID', 'PESS', 'SWEEP']
    velocity: VelocityAidSpec
    heading: Optional[HeadingAidSpec] = None
    seed: int = Field(ge=0)

    def text(self) -> str:
        v = self.velocity
        gm = f', GM {v.gm_std_m_s:g} m/s@{v.gm_tau_s:g} s' if v.gm_std_m_s else ''
        band = f', band {v.band_hz:g} Hz' if v.band_hz is not None else ''
        h = self.heading
        yaw = ('yaw EXACT (ideal, labelled)' if h is None else
               f'heading {h.rate_hz:g} Hz bias {h.bias_deg:g} deg noise {h.noise_std_deg:g} deg tau {h.tau_s:g} s delay {h.delay_s*1e3:g} ms')
        return (f'aid {self.corner}: velocity {v.rate_hz:g} Hz sigma {v.noise_std_m_s:g} m/s delay {v.delay_s*1e3:g} ms{gm}{band}, '
                f'omega_a {v.omega_a_rad_s:g} rad/s, {yaw}, seed {self.seed}')

    def provenance(self) -> dict:
        """Tag per number, for EstimatorSpec.provenance()."""
        v, h = self.velocity, self.heading
        out = dict(aid_rate_hz=('ASSUMED', NO_DATA_LABEL),
                   aid_noise_std_m_s=('ASSUMED', SIGMA_V_RECORD_LABEL if v.noise_std_m_s == SIGMA_V_RECORD_M_S else NO_DATA_LABEL),
                   aid_delay_s=('ASSUMED', NO_DATA_LABEL), aid_omega_a_rad_s=('ASSUMED', NO_DATA_LABEL),
                   aid_gauss_markov=('ASSUMED', NO_DATA_LABEL if v.gm_std_m_s else 'off'),
                   aid_band_hz=('ASSUMED', NO_DATA_LABEL) if v.band_hz is not None else ('NOT MODELLED', BAND_OFF_LABEL),
                   aid_seed=('SYNTHETIC', 'noise seed of the simulated receiver'))
        if h is None:
            out['aid_yaw'] = ('DIAGNOSTIC', EXACT_YAW_LABEL)
        else:
            out.update(heading_rate_hz=('ASSUMED', NO_DATA_LABEL),
                       heading_bias_deg=('ASSUMED', HEADING_RECORD_LABEL if abs(h.bias_deg) == MTI_HEADING_DEG else NO_DATA_LABEL),
                       heading_noise_std_deg=('ASSUMED', NO_DATA_LABEL), heading_tau_s=('ASSUMED', NO_DATA_LABEL),
                       heading_delay_s=('ASSUMED', NO_DATA_LABEL))
        return out


def aid_corner(corner: str, seed: int = 0, heading: Optional[HeadingAidSpec] = None, omega_a_rad_s: float = CORNER_OMEGA_A) -> SensorAidSpec:
    """Labelled synthetic corner.  Selecting one is always explicit: no corner is a default."""
    return SensorAidSpec(corner=corner, velocity=VelocityAidSpec(omega_a_rad_s=omega_a_rad_s, **AID_CORNERS[corner]), heading=heading, seed=seed)


def wrap_angle(a: float) -> float:
    return (a+math.pi) % (2*math.pi)-math.pi


def body_to_ned(roll: float, pitch: float, yaw: float, v) -> np.ndarray:
    """R v, R = Rz(yaw) Ry(pitch) Rx(roll) (math/rotations.euler_rotation written out: this runs every tick of every sweep cell)."""
    cr, sr = math.cos(roll), math.sin(roll); cp, sp = math.cos(pitch), math.sin(pitch); cy, sy = math.cos(yaw), math.sin(yaw)
    x, y, z = float(v[0]), float(v[1]), float(v[2])
    y, z = cr*y-sr*z, sr*y+cr*z
    x, z = cp*x+sp*z, -sp*x+cp*z
    return np.array([cy*x-sy*y, sy*x+cy*y, z])


def ned_to_body(roll: float, pitch: float, yaw: float, v) -> np.ndarray:
    """R^T v, the inverse of body_to_ned."""
    cr, sr = math.cos(roll), math.sin(roll); cp, sp = math.cos(pitch), math.sin(pitch); cy, sy = math.cos(yaw), math.sin(yaw)
    x, y, z = float(v[0]), float(v[1]), float(v[2])
    x, y = cy*x+sy*y, -sy*x+cy*y
    x, z = cp*x-sp*z, sp*x+cp*z
    return np.array([x, cr*y+sr*z, -sr*y+cr*z])


class AidSample(NamedTuple):
    """What the sensors deliver at one control tick.  velocity_ned / heading_rad are None on a tick with no new measurement."""
    time_s: float
    velocity_ned: Optional[np.ndarray]
    heading_rad: Optional[float]
    exact_yaw_rad: Optional[float]


class _SampledDelayLine:
    """Absolute-grid sample clock + delay FIFO.  The first sample leaves at once (PRESTART_LABEL)."""

    def __init__(self, rate_hz, delay_s):
        self.period, self.delay = 1.0/float(rate_hz), float(delay_s)
        self.next_k = 0
        self.fifo = deque()
        self.started = False

    def due(self, t):
        return t >= self.next_k*self.period-TIME_EPS_S

    def push(self, t, value):
        self.next_k = max(self.next_k+1, math.floor((t+TIME_EPS_S)/self.period)+1)
        if self.started:
            self.fifo.append((t+self.delay, value))
            return None
        self.started = True
        return value

    def pop(self, t):
        out = None
        while self.fifo and self.fifo[0][0] <= t+TIME_EPS_S:
            out = self.fifo.popleft()[1]
        return out


class SimulatedGnssReceiver:
    """The ONLY truth reader of the sensor path.  Own RNG streams: the scientific IMU/encoder/current RNGs are never touched."""

    def __init__(self, aid: SensorAidSpec, lever_arm_body=(0., 0., 0.)):
        self.aid = aid
        self.lever_arm = np.asarray(lever_arm_body, float)
        v, h = aid.velocity, aid.heading
        self._white_rng = np.random.default_rng([aid.seed, 1])
        self._gm_rng = np.random.default_rng([aid.seed, 2])
        self._heading_rng = np.random.default_rng([aid.seed, 3])
        self._velocity_line = _SampledDelayLine(v.rate_hz, v.delay_s)
        self._heading_line = None if h is None else _SampledDelayLine(h.rate_hz, h.delay_s)
        self._band_w = None if v.band_hz is None else 2*math.pi*v.band_hz
        self._band = None
        self._gm = None
        self._gm_phi = None if not v.gm_std_m_s else math.exp(-self._velocity_line.period/v.gm_tau_s)
        self._time_s = None

    def _truth_velocity(self, state):
        body = np.asarray(state[6:9], float)
        if np.any(self.lever_arm):
            body = body+np.cross(state[9:12], self.lever_arm)
        return body_to_ned(state[3], state[4], state[5], body)

    def _noise(self):
        v = self.aid.velocity
        out = self._white_rng.normal(0., v.noise_std_m_s, 3)
        if self._gm_phi is not None:
            if self._gm is None:
                self._gm = self._gm_rng.normal(0., v.gm_std_m_s, 3)
            else:
                phi = self._gm_phi
                self._gm = phi*self._gm+v.gm_std_m_s*math.sqrt(1.-phi*phi)*self._gm_rng.normal(0., 1., 3)
            out = out+self._gm
        return out

    def sample(self, t, state) -> AidSample:
        t = float(t)
        if self._time_s is not None and t < self._time_s-TIME_EPS_S:
            raise ValueError('time reversal in simulated GNSS receiver')
        line, velocity = self._velocity_line, None
        if self._band_w is None:
            filtered = None
        else:
            truth = self._truth_velocity(state)
            if self._band is None:
                self._band = truth.copy()
            else:
                self._band = self._band+(1.-math.exp(-self._band_w*(t-self._time_s)))*(truth-self._band)
            filtered = self._band
        if line.due(t):
            measured = (self._truth_velocity(state) if filtered is None else filtered)+self._noise()
            velocity = line.push(t, measured)
        released = line.pop(t)
        velocity = released if released is not None else velocity
        heading = exact = None
        if self._heading_line is None:
            exact = float(state[5])
        else:
            h, hline = self.aid.heading, self._heading_line
            if hline.due(t):
                z = float(state[5])+math.radians(h.bias_deg+self._heading_rng.normal(0., h.noise_std_deg))
                heading = hline.push(t, wrap_angle(z))
            released = hline.pop(t)
            heading = released if released is not None else heading
        self._time_s = t
        return AidSample(t, velocity, heading, exact)


class AlphaBetaFilter:
    """NED acceleration from NED velocity measurements (critically damped double pole, see the module docstring)."""

    def __init__(self, omega_a_rad_s: float):
        self.omega = float(omega_a_rad_s)
        self.velocity = None
        self.accel = np.zeros(3)
        self.time_s = None

    def update(self, t: float, velocity_ned) -> np.ndarray:
        z = np.asarray(velocity_ned, float)
        if self.time_s is None:
            self.velocity, self.time_s = z.copy(), t
            return self.accel
        dt = t-self.time_s
        if dt < 0:
            raise ValueError('time reversal in alpha-beta filter')
        if dt == 0:
            return self.accel
        p = math.exp(-self.omega*dt)
        alpha, beta = 1.-p*p, (1.-p)*(1.-p)
        predicted = self.velocity+self.accel*dt
        residual = z-predicted
        self.velocity = predicted+alpha*residual
        self.accel = self.accel+beta/dt*residual
        self.time_s = t
        return self.accel


class HeadingComplementaryFilter:
    """Gyro-propagated yaw corrected by the simulated heading measurement (no gyro-bias state)."""

    def __init__(self, tau_s: float):
        self.tau = float(tau_s)
        self.yaw = None
        self.time_s = None
        self.correction_time_s = None
        self.gyro_prev = None

    def update(self, t: float, gyro, roll: Optional[float], pitch: Optional[float], heading_rad: Optional[float]) -> float:
        gyro = np.asarray(gyro, float)
        if self.yaw is None:
            if heading_rad is None:
                raise ValueError('no heading measurement to initialise from')
            self.yaw, self.time_s, self.correction_time_s, self.gyro_prev = float(heading_rad), t, t, gyro
            return self.yaw
        dt = t-self.time_s
        if dt < 0:
            raise ValueError('time reversal in heading filter')
        wy = .5*(self.gyro_prev[1]+gyro[1]); wz = .5*(self.gyro_prev[2]+gyro[2])
        yaw = self.yaw+dt*(wy*math.sin(roll)+wz*math.cos(roll))/math.cos(pitch)
        if heading_rad is not None:
            yaw += (1.-math.exp(-(t-self.correction_time_s)/self.tau))*wrap_angle(float(heading_rad)-yaw)
            self.correction_time_s = t
        self.yaw, self.time_s, self.gyro_prev = yaw, t, gyro
        return yaw


class SensorAidedEstimator:
    """Truth-free estimator core: AidSample + IMU sample -> (roll, pitch, yaw).  `tilt_filter` is the AidedComplementaryFilter
    (passed in: estimator.py imports this module)."""

    def __init__(self, aid: SensorAidSpec, tilt_filter):
        self.alpha_beta = AlphaBetaFilter(aid.velocity.omega_a_rad_s)
        self.heading = None if aid.heading is None else HeadingComplementaryFilter(aid.heading.tau_s)
        self.tilt_filter = tilt_filter
        self.roll = self.pitch = None

    def step(self, imu_time_s: float, gyro, f_raw, sample: AidSample):
        if sample.velocity_ned is not None:
            self.alpha_beta.update(sample.time_s, sample.velocity_ned)
        yaw = (sample.exact_yaw_rad if self.heading is None
               else self.heading.update(sample.time_s, gyro, self.roll, self.pitch, sample.heading_rad))
        f_raw = np.asarray(f_raw, float)
        if self.roll is None:
            f_comp = f_raw                                     # first sample: no attitude yet, a_n still zero
        else:
            f_comp = f_raw-ned_to_body(self.roll, self.pitch, yaw, self.alpha_beta.accel)
        self.roll, self.pitch = self.tilt_filter.update(imu_time_s, gyro, f_raw, f_comp, yaw)
        return self.roll, self.pitch, yaw

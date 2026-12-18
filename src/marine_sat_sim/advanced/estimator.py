"""ADVANCED ENGINEERING MODE — attitude (roll/pitch) estimation used ONLY to form the pointing command.

Hook contract (p2/CONTRACT.md): ``make_attitude_hook(spec, scenario, dt)`` returns an object with
``attitude(t, state, rhs, imu_sample) -> (roll, pitch, yaw)``, ``command`` (identity), ``after_tick`` (no-op) and
``columns(t)``.  The plant, gravity, wind and the logged true pointing error keep using truth; this module only
changes the attitude that the control tick feeds into ``az_el(P^T R^T los)``.

Telemetry: columns() is NUMERIC ONLY and always finite (0.0 sentinel + estimator_columns_valid 0/1 flag);
every text label (kind, aid-error label, "DIAGNOSTIC ONLY — NOT A SENSOR", yaw source) is in labels() for metadata.

Kinds
-----
HISTORICAL_CF             DELEGATES to the existing IMU object: returns ``imu_sample.roll``, ``imu_sample.pitch``
                          (sensors/imu.py complementary filter, tau = IMUParameters.tilt_filter_time_s) and the exact
                          yaw aid ``state[5]``.  Nothing is re-implemented, so it is bit-exact by construction.
AIDED_CF                  Quaternion explicit complementary filter (Mahony-type) driven by the SAME gyro and
                          accelerometer samples the historical IMU produced at this tick
                          (``imu_sample.measured_gyro`` / ``measured_specific_force``; no new noise stream), with
                          translational-acceleration compensation  f_comp = f - (1 + eps) * a_trans  where a_trans is the
                          simulated ship kinematics that the scenario feeds to the accelerometer model
                          (``rhs[6:9] + omega x v`` at the body origin; plus the rigid lever-arm terms
                          ``alpha x r + omega x (omega x r)`` when an InstalledIMU is present, exactly as
                          components/binding.InstalledIMU forms its input).
                          With accel_aid SIMULATED_SHIP_KINEMATICS this is an IDEAL TRUTH-DERIVED AID — DIAGNOSTIC / NOT A SENSOR:
                          a_trans is read from the simulated motion (state, rhs).  With accel_aid NONE and init ACCELEROMETER the
                          tilt reads no truth at all (the M0 baseline; only the unused internal yaw comes from state[5]).
SENSOR_AIDED_CF           The same filter fed by simulated sensors (advanced/sensor_aid.py): f_comp = f - R_hat^T a_n, a_n from an
                          alpha-beta filter on simulated GNSS NED velocity (M1).  aid.heading None = EXACT YAW arm (labelled);
                          aid.heading set = simulated heading + gyro-propagated filter, and that yaw enters the command (M2).
                          RESEARCH / SYNTHETIC AID: no default sensor exists; aid is required.
GROUND_TRUTH_DIAGNOSTIC   true roll/pitch (state[3], state[4]).  "DIAGNOSTIC ONLY — NOT A SENSOR"; never the default.
REALISTIC_AIDED_EKF       error-state EKF (attitude, NED velocity, gyro bias) on the IMU sample, aided by simulated GNSS velocity AND
                          simulated heading, each channel with rate, white noise, constant + random-walk bias, latency and dropout
                          (advanced/realistic_aid.py).  RESEARCH / SYNTHETIC AID; parameters ASSUMED (labelled) unless set.

Truth use (audit, MASTER COMPLETION G-015; TRUTH_USE below is the machine-readable form, EstimatorSpec.truth_use())
| kind                     | roll / pitch                                   | yaw (enters the command)                           | LOS            |
| HISTORICAL_CF            | sensors/imu.py filter (estimator.py:433)       | TRUTH state[5] (estimator.py:431)                  | TRUTH position |
| AIDED_CF ideal aid       | IMU + TRUTH-DERIVED accel aid state/rhs (:441) | TRUTH state[5] (:431; also filter init :444)       | TRUTH position |
| AIDED_CF accel_aid NONE  | IMU only                                       | TRUTH state[5] (:431)                              | TRUTH position |
| SENSOR_AIDED_CF exact yaw| IMU + simulated GNSS velocity (sensor_aid :257)| TRUTH state[5] via receiver (sensor_aid.py:263)    | TRUTH position |
| SENSOR_AIDED_CF heading  | as above                                       | simulated heading: const bias + white + delay (:267)| TRUTH position |
| GROUND_TRUTH_DIAGNOSTIC  | TRUTH state[3], state[4] (:435)                | TRUTH state[5] (:431)                              | TRUTH position |
| REALISTIC_AIDED_EKF      | IMU + sim. GNSS velocity (realistic_aid :292)  | simulated heading (realistic_aid :293), EKF-fused  | TRUTH position |
LOS = scenario.geometry(state, t) at advanced/drivetrain.py:451 (truth vessel position and attitude for the pedestal offset; negligible for
GEO).  Every kind: IMU and encoders are the project sensors (gyro bias 0 configured, encoder without bias or latency; locked packages).
The HISTORICAL default hook (drivetrain.py:160 HistoricalHooks.attitude) also returns state[5].  Labels live in truth_use() and in study
outputs; the run-identity labels (label(), labels()) of the existing kinds are unchanged so that stored fingerprints reproduce.

Yaw: HISTORICAL_CF, AIDED_CF and GROUND_TRUTH_DIAGNOSTIC keep the existing EXACT yaw aid ``state[5]`` (an ideal heading aid, as in
scenarios/scenario.py).  The AIDED_CF quaternion integrates yaw from the gyro internally but its yaw is never used: roll and
pitch are taken from the estimated gravity direction d = R^T e3, which is independent of yaw.  SENSOR_AIDED_CF returns the yaw of
its aid arm; drivetrain.py passes that yaw into the command and attitude_command_error_deg uses it too.
LOS: every kind forms the command from the LOS computed at the TRUTH vessel position (scenario.geometry), negligible for GEO.

Observability argument (why tau ~ 5 s and why compensation is needed)
---------------------------------------------------------------------
The accelerometer observes tilt only through the direction of specific force f = a - R^T g e3.  Any horizontal
translational acceleration a_h is indistinguishable from tilt (error ~ atan(a_h/g)), and |f| changes only to second
order (a_h = 1.2 m/s^2 changes |f| by 0.7 %), so norm gating cannot detect it (p2/root/ROOT_CAUSE.md §4, §6:
translational acceleration = 99.8-100 % of the historical estimator error).  Two complementary measures:
 (1) subtract the known translational acceleration (here: simulated ship kinematics, with an ASSUMED amplitude error
     eps that stands for GNSS/INS-derived acceleration quality); the residual tilt error is ~ eps*a_h/g;
 (2) make the accelerometer correction slower than the wave motion, so that at wave frequencies the attitude comes
     from gyro integration.  For the linearised observer the tilt error obeys  de/dt = -k_p e + k_p*(accel residual)
     + gyro error, i.e. a first-order low-pass with corner 1/(2*pi*tau).  With tau = 5 s the corner is 0.032 Hz,
     ~3x below the 0.1 Hz peak of a Tp = 10 s sea, so the residual eps*a_h/g is attenuated by ~omega_c/omega ~ 0.3 at
     the wave peak and more above it, while the gyro (2e-4 rad/s white noise, bias 0 configured) integrates over
     only ~tau.  Offline evidence on the identical motion and noise stream (ROOT_CAUSE §6): CF tau 5 s + 10 %
     compensation error -> 0.22 deg RMS command error (HIGHEST+20, 60 s) vs 7.21 deg historical.
 A long tau has an initialisation transient (raw accelerometer tilt at t = 0 decays slowly); init = AIDED_ALIGNMENT
 initialises from the COMPENSATED accelerometer tilt of the first sample and removes it.
 Integral (gyro-bias) gain k_i: closed loop of the error/bias pair has characteristic s^2 + k_p s + k_i; with
 k_i = k_p^2/10 the poles are real at s = -0.113 k_p and -0.887 k_p (zeta = 1.58), i.e. the bias estimate is ~9x slower
 than the tilt correction and cannot ring with it.

CONSTANTS (every number used here)
---------------------------------
| name                          | value     | tag                                                                 |
| STANDARD_GRAVITY_M_S2         | 9.80665   | VERIFIED (ISO 80000-3 standard gravity; same constant as sensors/imu.py) |
| DEFAULT_TAU_S                 | 5.0 s     | ASSUMED design choice (justified above; user-overridable)           |
| KI_OVER_KP_SQUARED            | 0.1       | DERIVED/ASSUMED: k_i = k_p^2 * 0.1 -> real poles, bias ~9x slower      |
| DEFAULT_ACCEL_AID_ERROR       | 0.10      | ASSUMED AID ERROR — represents GNSS/INS-derived acceleration quality; not a product spec |
| e3                            | (0,0,1)   | convention (NED, +down)                                             |
Presentation only: RAD2DEG for the *_deg diagnostic column.
"""
from __future__ import annotations

import math
from typing import Literal, Optional

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_serializer, model_validator

from marine_sat_sim.math.rotations import euler_rotation
from marine_sat_sim.satellite.geo import az_el

from . import realistic_aid as RA
from .sensor_aid import (EXACT_YAW_LABEL, HEADING_YAW_LABEL, LOS_LABEL, PRESTART_LABEL, RESEARCH_LABEL, VELOCITY_POINT_LABEL,
                         SensorAidedEstimator, SensorAidSpec, SimulatedGnssReceiver)

MODEL_MODE = 'ADVANCED ENGINEERING MODE'
STANDARD_GRAVITY_M_S2 = 9.80665
DEFAULT_TAU_S = 5.0
KI_OVER_KP_SQUARED = 0.1
DEFAULT_ACCEL_AID_ERROR = 0.10
DIAGNOSTIC_LABEL = 'DIAGNOSTIC ONLY — NOT A SENSOR'
AID_ERROR_LABEL = 'ASSUMED AID ERROR — represents GNSS/INS-derived acceleration quality; not a product spec'
IDEAL_AID_LABEL = 'IDEAL TRUTH-DERIVED AID — DIAGNOSTIC / NOT A SENSOR'
YAW_LABEL = 'exact yaw aid state[5] (ideal heading aid, unchanged from historical)'
_E3 = np.array([0.0, 0.0, 1.0])

# ---- truth-use labels (G-015).  Presentation / audit text: NOT part of label() or labels() of the existing kinds (run identity).
YAW_FROM_TRUTH = 'YAW FROM TRUTH state[5] (no heading sensor model)'
TILT_FROM_TRUTH = 'ROLL/PITCH FROM TRUTH state[3], state[4] — DIAGNOSTIC ONLY — NOT A SENSOR'
TILT_IMU_FILTER = 'roll/pitch from the project IMU (sensors/imu.py complementary filter)'
TILT_IDEAL_AID = 'roll/pitch from the IMU + translational acceleration read from the simulated motion (state, rhs) — ' + IDEAL_AID_LABEL
TILT_IMU_ONLY = 'roll/pitch from the project IMU only (no acceleration aid)'
TILT_GNSS_CF = 'roll/pitch from the IMU + simulated GNSS velocity (alpha-beta acceleration) — RESEARCH / SYNTHETIC AID'
TILT_GNSS_EKF = 'roll/pitch from the IMU + simulated GNSS velocity fused in the EKF — RESEARCH / SYNTHETIC AID'
YAW_SIM_HEADING_CF = 'simulated heading (constant bias + white noise + delay) + gyro complementary filter — RESEARCH / SYNTHETIC AID'
YAW_SIM_HEADING_EKF = 'simulated heading (rate, white noise, constant + random-walk bias, latency, dropout) fused in the EKF — RESEARCH / SYNTHETIC AID'
LOS_FROM_TRUTH = 'LOS FROM TRUTH vessel position (scenario.geometry; negligible for GEO; not a sensor quantity)'
SENSORS_AS_PROJECT = 'IMU and encoders = project sensors: gyro bias 0 configured, encoder without bias or latency (locked packages, G-015)'

EstimatorKind = Literal['HISTORICAL_CF', 'AIDED_CF', 'SENSOR_AIDED_CF', 'GROUND_TRUTH_DIAGNOSTIC', 'REALISTIC_AIDED_EKF']


class EstimatorSpec(BaseModel):
    """Attitude estimator selection for ADVANCED ENGINEERING MODE (default = HISTORICAL_CF)."""
    model_config = ConfigDict(extra='forbid', frozen=True, allow_inf_nan=False)
    kind: EstimatorKind = 'HISTORICAL_CF'
    tau_s: float = Field(default=DEFAULT_TAU_S, gt=0)                    # ASSUMED design choice
    ki: Optional[float] = Field(default=None, ge=0)                      # None -> DERIVED k_p^2 * KI_OVER_KP_SQUARED
    accel_aid: Literal['NONE', 'SIMULATED_SHIP_KINEMATICS'] = 'SIMULATED_SHIP_KINEMATICS'
    accel_aid_error_fraction: float = Field(default=DEFAULT_ACCEL_AID_ERROR, ge=-1)   # ASSUMED AID ERROR
    init: Literal['ACCELEROMETER', 'AIDED_ALIGNMENT'] = 'AIDED_ALIGNMENT'
    ideal_command_columns: bool = True                                   # diagnostic truth-command columns
    aid: Optional[SensorAidSpec] = None                                  # SENSOR_AIDED_CF only; dropped from dumps when None
    realistic: Optional[RA.RealisticAidSpec] = None                      # REALISTIC_AIDED_EKF only; dropped from dumps when None

    @model_validator(mode='after')
    def _consistent(self):
        if self.kind == 'AIDED_CF' and self.init == 'AIDED_ALIGNMENT' and self.accel_aid == 'NONE':
            raise ValueError('init AIDED_ALIGNMENT needs accel_aid SIMULATED_SHIP_KINEMATICS')
        if self.kind == 'REALISTIC_AIDED_EKF':
            if self.realistic is None:
                raise ValueError('REALISTIC_AIDED_EKF needs a realistic aid spec (realistic_aided_spec() gives the labelled ASSUMED defaults)')
            if self.accel_aid != 'NONE' or self.init != 'ACCELEROMETER':
                raise ValueError('REALISTIC_AIDED_EKF needs accel_aid NONE and init ACCELEROMETER: the truth-derived aid must stay out')
            if self.tau_s != DEFAULT_TAU_S or self.ki is not None:
                raise ValueError('tau_s / ki are complementary-filter settings: REALISTIC_AIDED_EKF does not use them')
        elif self.realistic is not None:
            raise ValueError('realistic applies to REALISTIC_AIDED_EKF only')
        if self.kind == 'SENSOR_AIDED_CF':
            if self.aid is None:
                raise ValueError('SENSOR_AIDED_CF needs an explicit aid spec: no sensor default exists (parameters have no data)')
            if self.accel_aid != 'NONE' or self.init != 'ACCELEROMETER':
                raise ValueError('SENSOR_AIDED_CF needs accel_aid NONE and init ACCELEROMETER: the truth-derived aid must stay out')
        elif self.aid is not None:
            raise ValueError('aid applies to SENSOR_AIDED_CF only')
        return self

    @model_serializer(mode='wrap')
    def _drop_unset_aid(self, handler):
        """A spec without an aid dumps byte-identically to the pre-aid schema (identity, stored projects)."""
        data = handler(self)
        if data.get('aid') is None:
            data.pop('aid', None)
        if data.get('realistic') is None:
            data.pop('realistic', None)
        return data

    @property
    def kp(self) -> float:
        return 1.0/self.tau_s

    @property
    def ki_effective(self) -> float:
        return self.kp**2*KI_OVER_KP_SQUARED if self.ki is None else float(self.ki)

    def label(self) -> str:
        if self.kind == 'GROUND_TRUTH_DIAGNOSTIC':
            return f'GROUND_TRUTH_DIAGNOSTIC — {DIAGNOSTIC_LABEL}'
        if self.kind == 'HISTORICAL_CF':
            return 'HISTORICAL_CF (sensors/imu.py complementary filter, delegated)'
        if self.kind == 'SENSOR_AIDED_CF':
            return (f'SENSOR_AIDED_CF (quaternion Mahony, tau={self.tau_s:g} s, ki={self.ki_effective:.4g} 1/s^2, {self.aid.text()}, '
                    f'init {self.init}) — {RESEARCH_LABEL}')
        if self.kind == 'REALISTIC_AIDED_EKF':
            return (f'REALISTIC_AIDED_EKF (error-state EKF: attitude, NED velocity, gyro bias; {self.realistic.text()}) — '
                    f'{RA.RESEARCH_LABEL}')
        aid = ('no acceleration aid' if self.accel_aid == 'NONE'
               else f'aid SIMULATED_SHIP_KINEMATICS eps={self.accel_aid_error_fraction:g}')
        return f'AIDED_CF (quaternion Mahony, tau={self.tau_s:g} s, ki={self.ki_effective:.4g} 1/s^2, {aid}, init {self.init})'

    def display_label(self) -> str:
        """Display / metadata text.  label() is inside the run identity, so a stored kind keeps it verbatim and any added wording lives here."""
        if self.kind == 'AIDED_CF' and self.accel_aid != 'NONE':
            return f'{self.label()} — {IDEAL_AID_LABEL}'
        return self.label()

    def aid_error_label(self) -> str:
        if self.kind == 'SENSOR_AIDED_CF':
            return RESEARCH_LABEL
        if self.kind == 'REALISTIC_AIDED_EKF':
            return RA.RESEARCH_LABEL
        if self.kind != 'AIDED_CF' or self.accel_aid == 'NONE':
            return 'not applicable'
        return f'{AID_ERROR_LABEL}; eps={self.accel_aid_error_fraction:g}'

    def yaw_source(self) -> str:
        if self.kind == 'REALISTIC_AIDED_EKF':
            return RA.YAW_LABEL
        if self.kind != 'SENSOR_AIDED_CF':
            return YAW_LABEL
        return EXACT_YAW_LABEL if self.aid.heading is None else HEADING_YAW_LABEL

    def truth_use(self) -> dict:
        """What this kind takes from the simulated truth (G-015 audit; module docstring table).  Presentation text, outside the identity."""
        k = self.kind
        if k == 'GROUND_TRUTH_DIAGNOSTIC':
            tilt, yaw = TILT_FROM_TRUTH, YAW_FROM_TRUTH
        elif k == 'HISTORICAL_CF':
            tilt, yaw = TILT_IMU_FILTER, YAW_FROM_TRUTH
        elif k == 'AIDED_CF':
            tilt, yaw = (TILT_IMU_ONLY if self.accel_aid == 'NONE' else TILT_IDEAL_AID), YAW_FROM_TRUTH
        elif k == 'SENSOR_AIDED_CF':
            tilt, yaw = TILT_GNSS_CF, (YAW_FROM_TRUTH if self.aid.heading is None else YAW_SIM_HEADING_CF)
        else:
            tilt, yaw = TILT_GNSS_EKF, YAW_SIM_HEADING_EKF
        diagnostic = k == 'GROUND_TRUTH_DIAGNOSTIC' or (k == 'AIDED_CF' and self.accel_aid != 'NONE')
        research = k in ('SENSOR_AIDED_CF', 'REALISTIC_AIDED_EKF')
        status = ('DIAGNOSTIC / NOT A SENSOR' if diagnostic else 'RESEARCH / SYNTHETIC AID' if research else 'project sensors')
        if yaw == YAW_FROM_TRUTH and not diagnostic:
            status += ' + YAW FROM TRUTH'
        return dict(tilt=tilt, yaw=yaw, los=LOS_FROM_TRUTH, sensors=SENSORS_AS_PROJECT, status=status)

    def provenance(self) -> dict:
        """Tag per number, for mode.resolve()."""
        out = dict(kind=('USER SELECTION', self.label()))
        if self.kind in ('AIDED_CF', 'SENSOR_AIDED_CF'):
            out['tau_s'] = ('ASSUMED', f'{self.tau_s:g} s design choice: accelerometer correction slower than wave periods (module docstring)')
            out['ki'] = (('DERIVED', f'k_i = k_p^2*{KI_OVER_KP_SQUARED:g}, k_p = 1/tau = {self.kp:.6g}') if self.ki is None
                         else ('USER OVERRIDE', f'{self.ki:g}'))
        if self.kind == 'AIDED_CF':
            out['accel_aid_error_fraction'] = ('ASSUMED', AID_ERROR_LABEL)
        if self.kind == 'SENSOR_AIDED_CF':
            out.update(self.aid.provenance())
        if self.kind == 'REALISTIC_AIDED_EKF':
            out.update(self.realistic.provenance())
        if self.kind == 'GROUND_TRUTH_DIAGNOSTIC':
            out['kind'] = ('DIAGNOSTIC', DIAGNOSTIC_LABEL)
        return out


def sensor_aided_spec(aid: SensorAidSpec, tau_s: float = DEFAULT_TAU_S, ki: Optional[float] = None,
                      ideal_command_columns: bool = True) -> EstimatorSpec:
    """SENSOR_AIDED_CF spec for an explicitly chosen aid (sensor_aid.aid_corner or a sweep cell)."""
    return EstimatorSpec(kind='SENSOR_AIDED_CF', tau_s=tau_s, ki=ki, accel_aid='NONE', init='ACCELEROMETER',
                         ideal_command_columns=ideal_command_columns, aid=aid)


def realistic_aided_spec(realistic: Optional[RA.RealisticAidSpec] = None, ideal_command_columns: bool = True) -> EstimatorSpec:
    """REALISTIC_AIDED_EKF spec; realistic None = every channel and tuning value at its labelled ASSUMED default."""
    return EstimatorSpec(kind='REALISTIC_AIDED_EKF', accel_aid='NONE', init='ACCELEROMETER', ideal_command_columns=ideal_command_columns,
                         realistic=realistic if realistic is not None else RA.RealisticAidSpec())


# ---------------------------------------------------------------- quaternion helpers (w, x, y, z), body -> NED
def quat_mul(a, b):
    aw, ax, ay, az_ = a; bw, bx, by, bz = b
    return np.array([aw*bw-ax*bx-ay*by-az_*bz, aw*bx+ax*bw+ay*bz-az_*by,
                     aw*by-ax*bz+ay*bw+az_*bx, aw*bz+ax*by-ay*bx+az_*bw])


def quat_from_euler(roll, pitch, yaw):
    """q for R_nb = Rz(yaw) Ry(pitch) Rx(roll) (same convention as math/rotations.euler_rotation)."""
    cr, sr = math.cos(roll/2), math.sin(roll/2); cp, sp = math.cos(pitch/2), math.sin(pitch/2); cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    return np.array([cy*cp*cr+sy*sp*sr, cy*cp*sr-sy*sp*cr, cy*sp*cr+sy*cp*sr, sy*cp*cr-cy*sp*sr])


def quat_to_matrix(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def quat_exp(rotvec):
    a = float(np.linalg.norm(rotvec))
    if a == 0.0:
        return np.array([1.0, 0.0, 0.0, 0.0])
    return np.r_[math.cos(a/2), math.sin(a/2)*np.asarray(rotvec)/a]


def down_in_body(q):
    """d = R_nb^T e3 (gravity direction in body axes) = third row of R_nb."""
    return quat_to_matrix(q)[2]


def tilt_from_down(d):
    """roll, pitch from d = R^T e3 = [-sin(th), sin(ph)cos(th), cos(ph)cos(th)] (yaw-independent)."""
    return math.atan2(d[1], d[2]), math.atan2(-d[0], math.hypot(d[1], d[2]))


def tilt_from_specific_force(f):
    """Same formula as sensors/imu.py: roll = atan2(-fy,-fz), pitch = atan2(fx, hypot(fy,fz))."""
    return math.atan2(-f[1], -f[2]), math.atan2(f[0], math.hypot(f[1], f[2]))


def _wrap(a):
    return (a+math.pi) % (2*math.pi)-math.pi


# ---------------------------------------------------------------- observer
class AidedComplementaryFilter:
    """Quaternion explicit complementary filter (Mahony et al. 2008, gravity vector only):
        e      = d_meas x d_hat,  d_meas = -f_comp/|f_comp|, d_hat = R(q)^T e3
        b_hat <- b_hat - k_i e dt
        omega  = (gyro_prev + gyro)/2 - b_hat + k_p e      (trapezoidal gyro rate over the sample interval)
        q     <- normalise(q (x) exp(omega dt))
    Pure numpy; one update per NEW sensor sample (sample-and-hold time detection)."""

    def __init__(self, kp: float, ki: float, init: str = 'AIDED_ALIGNMENT'):
        self.kp, self.ki, self.init = float(kp), float(ki), init
        self.q = None
        self.bias = np.zeros(3)
        self.time_s = None
        self.gyro_prev = None

    def initialise(self, f_raw, f_comp, yaw):
        roll, pitch = tilt_from_specific_force(f_comp if self.init == 'AIDED_ALIGNMENT' else f_raw)
        self.q = quat_from_euler(roll, pitch, yaw)

    def update(self, t, gyro, f_raw, f_comp, yaw):
        gyro = np.asarray(gyro, float); f_comp = np.asarray(f_comp, float)
        if self.q is None:
            self.initialise(np.asarray(f_raw, float), f_comp, yaw); self.time_s = t; self.gyro_prev = gyro
            return self.tilt()
        if t == self.time_s:                       # held sample: no new information
            return self.tilt()
        dt = t-self.time_s
        if dt < 0:
            raise ValueError('time reversal in attitude estimator')
        n = float(np.linalg.norm(f_comp))
        e = np.zeros(3) if n == 0.0 else np.cross(-f_comp/n, down_in_body(self.q))
        self.bias = self.bias-self.ki*e*dt
        omega = 0.5*(self.gyro_prev+gyro)-self.bias+self.kp*e     # trapezoidal rate over [t_prev, t]
        q = quat_mul(self.q, quat_exp(omega*dt))
        self.q = q/np.linalg.norm(q)
        self.time_s, self.gyro_prev = t, gyro
        return self.tilt()

    def tilt(self):
        return tilt_from_down(down_in_body(self.q))


class AttitudeHook:
    """Hook object installed by advanced/drivetrain.apply_advanced (M).  See module docstring."""

    def __init__(self, spec: EstimatorSpec, scenario, dt: float):
        self.spec, self.scenario, self.dt = spec, scenario, float(dt)
        self.label = spec.label()                       # read by drivetrain._label (estimator_label column)
        self.filter = (AidedComplementaryFilter(spec.kp, spec.ki_effective, spec.init)
                       if spec.kind in ('AIDED_CF', 'SENSOR_AIDED_CF') else None)
        installed = getattr(scenario, 'installed_imu', None)
        if installed is not None:
            self.sensor_to_body = np.asarray(installed.rotation, float)            # InstalledIMU passes r.T @ body
            self.lever_arm = np.asarray(installed.installation.position_m, float)
        else:
            self.sensor_to_body, self.lever_arm = np.eye(3), np.zeros(3)
        self.receiver = self.sensor_estimator = None
        self.ekf = self.ekf_receiver = self._aid = None
        if spec.kind == 'SENSOR_AIDED_CF':
            self._check_aid_rates()
            self.receiver = SimulatedGnssReceiver(spec.aid, self.lever_arm)
            self.sensor_estimator = SensorAidedEstimator(spec.aid, self.filter)
        if spec.kind == 'REALISTIC_AIDED_EKF':
            self._check_rates([spec.realistic.velocity.rate_hz, spec.realistic.heading.rate_hz])
            gyro_std, accel_std, imu_period, self.imu_noise_source = RA.imu_noise(scenario, spec.realistic)
            self.ekf_receiver = RA.RealisticAidReceiver(spec.realistic, self.lever_arm)
            self.ekf = RA.AidedInsEkf(spec.realistic, gyro_std, accel_std, imu_period)
            self.imu_noise_used = (gyro_std, accel_std, imu_period)
        self._last = {}

    def _check_rates(self, rates):
        ticks = getattr(self.scenario, 'sensor_ticks', None)
        if ticks is None:
            return
        fastest = 1.0/(ticks*self.dt)
        for rate in rates:
            if rate > fastest*(1+1e-9):
                raise ValueError(f'aid rate {rate:g} Hz above the {fastest:g} Hz control tick: it would silently run slower')

    def _check_aid_rates(self):
        ticks = getattr(self.scenario, 'sensor_ticks', None)
        if ticks is None:
            return
        fastest = 1.0/(ticks*self.dt)
        aid = self.spec.aid
        for rate in [aid.velocity.rate_hz]+([] if aid.heading is None else [aid.heading.rate_hz]):
            if rate > fastest*(1+1e-9):
                raise ValueError(f'aid rate {rate:g} Hz above the {fastest:g} Hz control tick: it would silently run slower')

    # ---- acceleration aid: the same kinematics the scenario feeds to the accelerometer model
    def translational_acceleration_body(self, state, rhs):
        omega = np.asarray(state[9:12], float)
        a = np.asarray(rhs[6:9], float)+np.cross(omega, state[6:9])
        if np.any(self.lever_arm):
            a = a+np.cross(rhs[9:12], self.lever_arm)+np.cross(omega, np.cross(omega, self.lever_arm))
        return a

    def attitude(self, t, state, rhs, imu_sample):
        kind = self.spec.kind
        if kind == 'SENSOR_AIDED_CF':
            r = self.sensor_to_body
            aid = self.receiver.sample(t, state)                                 # the only truth read of this path
            roll, pitch, yaw = self.sensor_estimator.step(float(imu_sample.time_s), r@np.asarray(imu_sample.measured_gyro, float),
                                                          r@np.asarray(imu_sample.measured_specific_force, float), aid)
            self._record(t, state, roll, pitch, yaw)
            return roll, pitch, yaw
        if kind == 'REALISTIC_AIDED_EKF':
            r = self.sensor_to_body
            aid = self.ekf_receiver.sample(t, state)                             # the only truth read of this path
            roll, pitch, yaw = self.ekf.step(float(imu_sample.time_s), r@np.asarray(imu_sample.measured_gyro, float),
                                             r@np.asarray(imu_sample.measured_specific_force, float), aid)
            self._aid = aid
            self._record(t, state, roll, pitch, yaw)
            return roll, pitch, yaw
        yaw = float(state[5])
        if kind == 'HISTORICAL_CF':
            roll, pitch = imu_sample.roll, imu_sample.pitch                      # delegation: bit-exact
        elif kind == 'GROUND_TRUTH_DIAGNOSTIC':
            roll, pitch = float(state[3]), float(state[4])
        else:
            r = self.sensor_to_body
            f_raw = r@np.asarray(imu_sample.measured_specific_force, float)
            gyro = r@np.asarray(imu_sample.measured_gyro, float)
            if self.spec.accel_aid == 'SIMULATED_SHIP_KINEMATICS':
                f_comp = f_raw-(1.0+self.spec.accel_aid_error_fraction)*self.translational_acceleration_body(state, rhs)
            else:
                f_comp = f_raw
            roll, pitch = self.filter.update(float(imu_sample.time_s), gyro, f_raw, f_comp, yaw)
        self._record(t, state, roll, pitch, state[5])
        return roll, pitch, yaw

    def _record(self, t, state, roll, pitch, yaw):
        """Diagnostic columns (truth comparison).  Nothing recorded here reaches the estimate."""
        last = dict(est_roll_rad=float(roll), est_pitch_rad=float(pitch),
                    attitude_error_roll_rad=_wrap(float(roll)-float(state[3])),
                    attitude_error_pitch_rad=_wrap(float(pitch)-float(state[4])))
        if self.spec.ideal_command_columns:
            s = self.scenario
            los = s.geometry(state, t)[0]
            P = s.pedestal.rotation
            ideal = az_el(P.T@euler_rotation(*state[3:6]).T@los)
            est = az_el(P.T@euler_rotation(roll, pitch, yaw).T@los)
            last.update(truth_command_azimuth_rad=float(ideal[0]), truth_command_elevation_rad=float(ideal[1]),
                        attitude_command_error_deg=float(np.degrees(_angle(_bore(*est), _bore(*ideal)))))
        if self.filter is not None:
            last.update({f'est_gyro_bias_{a}_rad_s': float(v) for a, v in zip('xyz', self.filter.bias)})
        if self.sensor_estimator is not None:
            last.update(est_yaw_rad=float(yaw), attitude_error_yaw_rad=_wrap(float(yaw)-float(state[5])))
            last.update({f'aid_accel_{a}_m_s2': float(v) for a, v in zip('ned', self.sensor_estimator.alpha_beta.accel)})
        if self.ekf is not None:
            ekf, aid = self.ekf, self._aid
            last.update(est_yaw_rad=float(yaw), attitude_error_yaw_rad=_wrap(float(yaw)-float(state[5])),
                        ekf_tilt_std_rad=ekf.tilt_std_rad(), ekf_heading_innovation_rad=float(ekf.innovation_h),
                        aid_velocity_fresh=float(aid.velocity.fresh), aid_velocity_dropped=float(aid.velocity.dropped),
                        aid_heading_fresh=float(aid.heading.fresh), aid_heading_dropped=float(aid.heading.dropped))
            last.update({f'est_gyro_bias_{a}_rad_s': float(v) for a, v in zip('xyz', ekf.b)})
            last.update({f'ekf_velocity_innovation_{a}_m_s': float(v) for a, v in zip('ned', ekf.innovation_v)})
        self._last = last

    # ---- default (no-op) members so M can treat every hook object uniformly
    def command(self, k, target_k, measured_k, t):
        return target_k

    def after_tick(self, t, scenario):
        return None

    def columns(self, t):
        """NUMERIC ONLY (float, always finite).  Before the first attitude() call every column is 0.0 with
        estimator_columns_valid = 0.0; afterwards estimator_columns_valid = 1.0.  Text goes to labels()."""
        out = {k: 0.0 for k in self._column_names()}
        out.update(self._last)
        out['estimator_columns_valid'] = 1.0 if self._last else 0.0
        out['estimator_is_ground_truth_diagnostic'] = 1.0 if self.spec.kind == 'GROUND_TRUTH_DIAGNOSTIC' else 0.0
        return {k: float(v) for k, v in out.items()}

    def _column_names(self):
        names = ['est_roll_rad', 'est_pitch_rad', 'attitude_error_roll_rad', 'attitude_error_pitch_rad']
        if self.spec.ideal_command_columns:
            names += ['truth_command_azimuth_rad', 'truth_command_elevation_rad', 'attitude_command_error_deg']
        if self.filter is not None:
            names += [f'est_gyro_bias_{a}_rad_s' for a in 'xyz']
        if self.sensor_estimator is not None:
            names += ['est_yaw_rad', 'attitude_error_yaw_rad']+[f'aid_accel_{a}_m_s2' for a in 'ned']
        if self.ekf is not None:
            names += (['est_yaw_rad', 'attitude_error_yaw_rad', 'ekf_tilt_std_rad', 'ekf_heading_innovation_rad', 'aid_velocity_fresh',
                       'aid_velocity_dropped', 'aid_heading_fresh', 'aid_heading_dropped'] + [f'est_gyro_bias_{a}_rad_s' for a in 'xyz']
                      + [f'ekf_velocity_innovation_{a}_m_s' for a in 'ned'])
        return names

    def labels(self):
        """Text labels for run METADATA (not telemetry rows)."""
        out = dict(estimator_kind=self.spec.label(), estimator_aid_error_label=self.spec.aid_error_label(),
                   estimator_yaw_source=self.spec.yaw_source(), model_mode=MODEL_MODE, estimator_provenance=self.spec.provenance())
        if self.spec.kind == 'GROUND_TRUTH_DIAGNOSTIC':
            out['estimator_warning'] = DIAGNOSTIC_LABEL
        elif self.spec.kind == 'AIDED_CF' and self.spec.accel_aid != 'NONE':
            out['estimator_display_label'] = self.spec.display_label()          # scrubbed from the identity (fingerprint.SCRUB_KEYS)
        elif self.spec.kind == 'SENSOR_AIDED_CF':
            out.update(estimator_warning=RESEARCH_LABEL, estimator_los_source=LOS_LABEL, estimator_aid_start=PRESTART_LABEL,
                       estimator_velocity_point=VELOCITY_POINT_LABEL)
        elif self.spec.kind == 'REALISTIC_AIDED_EKF':                    # new kind: its truth-use audit rides in the metadata
            g, a, ts = self.imu_noise_used
            out.update(estimator_warning=RA.RESEARCH_LABEL, estimator_los_source=LOS_LABEL, estimator_aid_start=PRESTART_LABEL,
                       estimator_velocity_point=VELOCITY_POINT_LABEL, estimator_truth_use=self.spec.truth_use(),
                       estimator_measurement_model=RA.UNMODELLED_LABEL,
                       estimator_imu_noise=dict(gyro_noise_std_rad_s=g, accel_noise_std_m_s2=a, imu_period_s=ts, source=self.imu_noise_source))
        return out


def _bore(az, el):
    return np.array([math.cos(el)*math.cos(az), math.cos(el)*math.sin(az), -math.sin(el)])


def _angle(a, b):
    return math.acos(max(-1.0, min(1.0, float(np.dot(a, b)/(np.linalg.norm(a)*np.linalg.norm(b))))))


def make_attitude_hook(spec, scenario, dt) -> AttitudeHook:
    """CONTRACT entry point.  `spec` may be an EstimatorSpec or its dict form."""
    if not isinstance(spec, EstimatorSpec):
        spec = EstimatorSpec.model_validate(spec or {})
    return AttitudeHook(spec, scenario, dt)

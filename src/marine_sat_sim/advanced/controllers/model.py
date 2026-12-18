"""Controller Lab — per-axis design model DERIVED from the bound plant objects (DESIGN §1; U1).

Joint coordinates (theta = joint angle rad, w = joint rate rad/s, i = motor current A, u = command), N = gear ratio,
K = Kt = Ke (SI), J = M(q)[k,k] (mechanism mass-matrix diagonal: load + rotor/gear-input axial inertia reflected by N^2;
J_load = J - J_axial N^2 exactly as drivetrain._design_axis), b = joint viscous friction as CoupledAntennaPlant.friction
(axis damping + motor damping N^2), d = joint disturbance torque (gravity, base motion, wind, Coulomb, the other axis).

  form A     x = [theta, w, i]   J w' = K N i - b w + d,   L i' = u - R i - K N w            (u in V)
  form A-QS  x = [theta, w]      J w' = (K N / R)(u - K N w) - b w + d                       (u in V, L UNKNOWN)
  form B     x = [theta, w]      J w' = N tau - b w + d                                       (u = tau, motor-shaft N m)
  y = theta (encoder).  ZOH at Ts (expm of the augmented matrix [A B E; 0 0 0]).

The model is linear in w with the VISCOUS b only: the Coulomb term coulomb*tanh(w/w_t) is part of d. continuous(w0=...) adds its
local slope coulomb/w_t * sech^2(w0/w_t) for comparisons with a finite-difference Jacobian of the executable plant (tests).
Coupling between the axes (off-diagonal M) is outside the per-axis model; coupling() reports its size.

Actuator map for torque-domain laws (joint torque demand tau*):
  A, A-QS   u = R tau* / (K N) + K N w_hat        window [K N w_hat - R I_lim, K N w_hat + R I_lim] ∩ [-V_bus, V_bus]
  B         u = tau* / N                          window [-T_peak, T_peak]
At A the window ignores the electrical lag (exact at A-QS). An empty intersection (back-EMF beyond the bus) collapses to the
rail nearest to the current window. I_lim UNKNOWN (limiter disabled) -> window = bus rails.

CONSTANTS: none (all values from the bound objects; labels in summary()).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np
from scipy.linalg import expm

FORMS = ('A', 'A-QS', 'B')
FORM_OF_LEVEL = {'HISTORICAL BINDING': 'A', 'A': 'A', 'A-QS': 'A-QS', 'B': 'B'}


def zoh(A, B, Ts):
    """Exact zero-order-hold discretization: (Ad, Bd) for x+ = Ad x + Bd u (B may hold several input columns)."""
    A = np.atleast_2d(np.asarray(A, float)); B = np.asarray(B, float).reshape(A.shape[0], -1)
    n, m = A.shape[0], B.shape[1]
    aug = np.zeros((n+m, n+m)); aug[:n, :n] = A; aug[:n, n:] = B
    e = expm(aug*float(Ts))
    return e[:n, :n], e[:n, n:]


class _ReadOnlyMechanism:
    """Only mass_matrix and terms of the bound mechanism; results are copies."""
    __slots__ = ('_m',)

    def __init__(self, mechanism):
        object.__setattr__(self, '_m', mechanism)

    def __setattr__(self, name, value):
        raise AttributeError('the Controller Lab model is read-only')

    def mass_matrix(self, q):
        return np.array(self._m.mass_matrix(np.asarray(q, float)), float)

    def terms(self, q, qd, base):
        mass, bias, _ = self._m.terms(np.asarray(q, float), np.asarray(qd, float), base)
        return np.array(mass, float), np.array(bias, float)


@dataclass(frozen=True)
class AxisPlantModel:
    axis: str
    k: int
    level: str                      # HISTORICAL BINDING | A | A-QS | B
    form: str                       # A | A-QS | B
    integrator: str
    Ts: float
    N: float
    K: Optional[float]              # Kt = Ke (None at B: UNKNOWN)
    R: Optional[float]
    L: Optional[float]              # None at A-QS and B
    b: float                        # joint viscous friction N m s/rad
    coulomb: float                  # joint Coulomb amplitude N m
    transition: float               # tanh transition rate rad/s
    V_bus: Optional[float]          # V (None at B)
    I_lim: Optional[float]          # A (None = UNKNOWN / limiter disabled / B)
    w_max: Optional[float]          # motor-shaft speed limit rad/s
    T_peak: Optional[float]         # motor-shaft N m (B)
    T_cont: Optional[float]
    travel: tuple                   # (lower, upper) joint rad
    J_axial: float                  # rotor + gear-input axial inertia (motor side) kg m^2
    q0: tuple                       # initial joint angles (both axes)
    output_unit: str                # 'V' | 'N m (motor shaft)'
    mechanism: _ReadOnlyMechanism = field(repr=False, compare=False, default=None)
    travel_all: Optional[tuple] = field(repr=False, compare=False, default=None)        # ((lo, hi) AZ, (lo, hi) EL) joint rad
    mount_rotation: Optional[tuple] = field(repr=False, compare=False, default=None)    # U2: pedestal.rotation (body -> mount) 3x3; None = none
    imu_to_body: Optional[tuple] = field(repr=False, compare=False, default=None)       # U5: InstalledIMU.rotation (gyro -> body) 3x3; None = no installed IMU (gyro in body axes)
    encoder: Optional[tuple] = field(repr=False, compare=False, default=None)           # U3: (noise std, quantization step) joint rad of scenario.encoders[k]
    current_sensor: Optional[tuple] = field(repr=False, compare=False, default=None)    # U3: (noise std A, bias A, range A) of scenario.current_sensors[k]

    # ------------------------------------------------------------------ mechanism reads
    def mass_matrix(self, q=None):
        return self.mechanism.mass_matrix(self.q0 if q is None else q)

    def terms(self, q, qd, base):
        """(M, h) with M qdd + h = applied joint torque (h: Coriolis, centripetal, gravity, base motion)."""
        return self.mechanism.terms(q, qd, base)

    def J(self, q=None) -> float:
        """Joint inertia of this axis: M(q)[k,k] (rotor reflected inertia included)."""
        return float(self.mass_matrix(q)[self.k, self.k])

    def J_load(self, q=None) -> float:
        return self.J(q) - self.J_axial*self.N*self.N

    def coupling(self, q=None) -> float:
        """|M12| / sqrt(M11 M22): size of the inter-axis inertia coupling left out of the per-axis model."""
        M = self.mass_matrix(q)
        return float(abs(M[0, 1])/math.sqrt(M[0, 0]*M[1, 1]))

    def friction(self, w) -> float:
        """Joint friction torque of this axis (CoupledAntennaPlant.friction)."""
        return float(self.b*w + self.coulomb*math.tanh(w/self.transition))

    def damping(self, w0=None) -> float:
        """Viscous b, plus the local Coulomb slope at w0 when w0 is given."""
        if w0 is None:
            return self.b
        return self.b + self.coulomb/self.transition/math.cosh(w0/self.transition)**2

    # ------------------------------------------------------------------ linear design model
    @property
    def states(self):
        return ('theta', 'w', 'i') if self.form == 'A' else ('theta', 'w')

    def torque_gain(self) -> float:
        """d(joint torque)/du at fixed w for A-QS and B (A acts through the current state)."""
        if self.form == 'A-QS':
            return self.K*self.N/self.R
        if self.form == 'B':
            return self.N
        raise ValueError('form A: the command acts through the current state')

    def continuous(self, q=None, w0=None):
        """(A, B, E, C) of the axis design model at pose q (default q0). E = disturbance torque input, C = encoder row."""
        J = self.J(q); b = self.damping(w0)
        if self.form == 'A':
            KN = self.K*self.N
            A = np.array([[0., 1., 0.], [0., -b/J, KN/J], [0., -KN/self.L, -self.R/self.L]])
            B = np.array([[0.], [0.], [1./self.L]]); E = np.array([[0.], [1./J], [0.]]); C = np.array([[1., 0., 0.]])
        elif self.form == 'A-QS':
            KN = self.K*self.N
            A = np.array([[0., 1.], [0., -(b+KN*KN/self.R)/J]])
            B = np.array([[0.], [KN/(self.R*J)]]); E = np.array([[0.], [1./J]]); C = np.array([[1., 0.]])
        else:
            A = np.array([[0., 1.], [0., -b/J]])
            B = np.array([[0.], [self.N/J]]); E = np.array([[0.], [1./J]]); C = np.array([[1., 0.]])
        return A, B, E, C

    def discrete(self, Ts=None, q=None, w0=None):
        """ZOH (Ad, Bd, Ed, C) at Ts (default the control period)."""
        A, B, E, C = self.continuous(q, w0)
        Ad, BE = zoh(A, np.hstack([B, E]), self.Ts if Ts is None else Ts)
        return Ad, BE[:, :1], BE[:, 1:], C

    # ------------------------------------------------------------------ actuator map and window
    def actuator(self, tau_star, w_hat) -> float:
        """Command that produces the joint torque demand tau* at joint rate w_hat (A, A-QS: steady electrical; B: tau*/N)."""
        if self.form == 'B':
            return float(tau_star)/self.N
        KN = self.K*self.N
        return self.R*float(tau_star)/KN + KN*float(w_hat)

    def window(self, w_hat):
        """(lower, upper) command window at joint rate w_hat (see module docstring)."""
        if self.form == 'B':
            return -self.T_peak, self.T_peak
        V = self.V_bus
        if self.I_lim is None:
            return -V, V
        emf = self.K*self.N*float(w_hat); RI = self.R*self.I_lim
        lo, hi = max(emf-RI, -V), min(emf+RI, V)
        if lo > hi:                                     # back-EMF beyond the bus: the rail nearest the current window
            lo = hi = (V if emf-RI > V else -V)
        return lo, hi

    @property
    def u_limit(self):
        return (-self.T_peak, self.T_peak) if self.form == 'B' else (-self.V_bus, self.V_bus)

    def summary(self) -> dict:
        """JSON record (identity-safe inputs: every value read from the bound objects)."""
        return dict(axis=self.axis, level=self.level, form=self.form, integrator=self.integrator, states=list(self.states),
                    Ts_s=self.Ts, N=self.N, K_Nm_A=self.K, R_ohm=self.R, L_H=self.L, b_Nm_s_rad=self.b, coulomb_Nm=self.coulomb,
                    friction_transition_rad_s=self.transition, V_bus_V=self.V_bus, I_lim_A=self.I_lim, w_max_motor_rad_s=self.w_max,
                    T_peak_Nm=self.T_peak, T_cont_Nm=self.T_cont, travel_rad=list(self.travel), J_axial_kg_m2=self.J_axial,
                    q0_rad=list(self.q0), J_q0_kg_m2=self.J(), J_load_q0_kg_m2=self.J_load(), coupling_q0=self.coupling(),
                    output_unit=self.output_unit,
                    labels=dict(source='DERIVED from the bound plant objects (motor, limiter, gearbox, mechanism, axis parameters)',
                                J='DERIVED M(q)[k,k]; J_load = M(q)[k,k] - J_axial N^2 (drivetrain._design_axis)',
                                friction='viscous b in the model; Coulomb, gravity, base motion, wind and axis coupling are disturbance d',
                                window=('A: steady-electrical approximation of the current window' if self.form == 'A' else
                                        'A-QS: exact current window' if self.form == 'A-QS' else 'B: torque clip ±T_peak')))


def _limit(motor, name):
    """Limiter value; None when the limiter is disabled, absent or the field is not a current/speed limit."""
    lim = getattr(motor, 'limiter', None)
    p = getattr(lim, 'parameters', None)
    if p is None or getattr(p, 'enabled', True) is False:
        return None
    v = getattr(p, name, None)
    return None if v is None else float(v)


def axis_model(scenario, k, resolved_axis=None, Ts=0.01) -> AxisPlantModel:
    """Per-axis model of a built (and ADVANCED-bound) scenario. resolved_axis = mode.ResolvedAxis (None = historical binding)."""
    from marine_sat_sim.advanced.drivetrain import ROTOR_BODY_INDEX, AXIAL_INDEX
    from marine_sat_sim.advanced.mode import AXES
    plant = scenario.plant
    level = (getattr(resolved_axis, 'level', None) or 'HISTORICAL BINDING') if resolved_axis is not None else 'HISTORICAL BINDING'
    integrator = getattr(resolved_axis, 'integrator', 'RK4') if resolved_axis is not None else 'RK4'
    form = FORM_OF_LEVEL[level]
    N = float(plant.ratios[k])
    motor = plant.motors[k]; p = motor.parameters; ax = plant.axes[k]
    body = scenario.mechanism.bodies[ROTOR_BODY_INDEX[k]]
    J_axial = float(np.asarray(body.inertia_com_kg_m2)[AXIAL_INDEX[k], AXIAL_INDEX[k]])
    ratios = [float(r) for r in plant.ratios]
    q0 = (float(scenario.initial_state[14])/ratios[0], float(scenario.initial_state[17])/ratios[1])
    b = float(ax.damping_Nm_s + p.damping_Nm_s*N*N)
    common = dict(axis=AXES[k], k=k, level=level, form=form, integrator=integrator, Ts=float(Ts), N=N, b=b,
                  coulomb=float(ax.coulomb_Nm), transition=float(ax.friction_transition_rad_s),
                  travel=(float(plant.lower[k]), float(plant.upper[k])), J_axial=J_axial, q0=q0,
                  mechanism=_ReadOnlyMechanism(scenario.mechanism),
                  travel_all=tuple((float(plant.lower[j]), float(plant.upper[j])) for j in range(2)))     # U2: EL schedule grid
    if hasattr(scenario, 'pedestal'):                                                                    # U2: gravity from attitude_hat
        common['mount_rotation'] = tuple(tuple(float(x) for x in row) for row in np.asarray(scenario.pedestal.rotation, float))
    if getattr(scenario, 'installed_imu', None) is not None:        # U5: gyro frame of an installed IMU (advanced/estimator.py convention)
        common['imu_to_body'] = tuple(tuple(float(x) for x in row) for row in np.asarray(scenario.installed_imu.rotation, float))
    encoders = getattr(scenario, 'encoders', None) or ()
    if len(encoders) > k:                                           # U3: Kalman measurement covariance (MotorShaftEncoder: joint = motor / N)
        enc = encoders[k]; ep = enc.parameters; scale = 1./float(getattr(enc, 'ratio', 1.))
        common['encoder'] = (float(ep.noise_std_rad)*scale, 2*math.pi/float(ep.counts_per_revolution)*scale)
    sensors = getattr(scenario, 'current_sensors', None) or ()
    if len(sensors) > k:                                            # U3: current sensor (Level A Kalman measurement)
        cp = sensors[k].parameters
        common['current_sensor'] = (float(cp.noise_std_A), float(cp.bias_A), float(cp.range_A))
    if form == 'B':
        return AxisPlantModel(K=None, R=None, L=None, V_bus=None, I_lim=None, w_max=_limit(motor, 'speed_limit_rad_s'),
                              T_peak=float(p.t_peak_Nm), T_cont=None if p.t_cont_Nm is None else float(p.t_cont_Nm),
                              output_unit='N m (motor shaft)', **common)
    return AxisPlantModel(K=float(p.kt_Nm_A), R=float(p.resistance_ohm), L=(float(p.inductance_H) if form == 'A' else None),
                          V_bus=float(p.voltage_limit_V), I_lim=_limit(motor, 'current_limit_A'), w_max=_limit(motor, 'speed_limit_rad_s'),
                          T_peak=None, T_cont=None, output_unit='V', **common)

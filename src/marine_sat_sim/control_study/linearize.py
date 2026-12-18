"""Local linearization of the executable coupled antenna, and the discrete LQR weights.

The product plant is ``CoupledAntennaPlant.solve`` inside the hydrodynamic scenario.
This module reads that plant. It does not replace it and it does not retune the PID.

Continuous model, deviation from the trim ``(x_eq, u_eq)``:

    z_dot = A z + B v
    z = x - x_eq
    v = u - u_eq

``x = [i_az, w_az, theta_az, i_el, w_el, theta_el]`` with motor current (A),
motor speed (rad/s) and motor angle (rad). ``u`` is the two voltage commands (V).

``A`` and ``B`` are central differences of the executable derivative at the trim.
The trim current and voltage are the values that hold zero joint acceleration and
zero current derivative at the initial pointing, zero rate, with gravity and the
steady wind evaluated on a vessel state at the origin.

Discrete zero-order hold at the existing control period ``Ts = 0.01`` s:

    z_{k+1} = Ad z_k + Bd v_k

Bryson weights, fixed before any closed-loop comparison:

    Q_ii = 1 / z_i_max^2
    R_jj = 1 / u_max^2

``z_max`` is ``(3 A, 30 rad/s, N * 1 deg)`` per axis. ``u_max`` is 24 V.
The 1 deg scale is the modular tracking availability threshold. The default
hydrodynamic scenario does not publish a pointing weight. That scale is not
adjusted after the runs.

Discrete LQR gain from the discrete algebraic Riccati equation:

    K = (R + Bd^T P Bd)^{-1} Bd^T P Ad
    u = clip(u_eq - K (x_hat - x_ref), -24, 24)

``x_ref`` uses the trim current, zero speed, and ``N`` times the load-angle
target already computed for the PID. There is no extra integrator.
"""
from dataclasses import dataclass
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

# Modular tracking availability threshold in build_scenario. Not a fitted weight.
POINTING_BRYSON_RAD = float(np.deg2rad(1.0))
CONTROL_PERIOD_S = 0.01
_STATE_EPS = np.array([1e-6, 1e-7, 1e-6, 1e-6, 1e-7, 1e-6])
_INPUT_EPS = 1e-5
_SECANT_MOTOR_SPEED = 2.0

ASSUMPTIONS = (
    'The controlled plant is the executable coupled antenna in the hydrodynamic scenario. '
    'Scalar DynamicAxis inertias are not the executed inertia.',
    'A and B are central differences of CoupledAntennaPlant.solve at the initial pointing, '
    'zero joint rate, and the current and voltage that cancel gravity and steady wind '
    'with the vessel state at the origin.',
    'Vessel motion is an exogenous disturbance. It is frozen at the rest pose inside A and B.',
    'The Jacobian includes the zero-speed slope of the tanh Coulomb model. That slope is '
    'local to joint rates much smaller than friction_transition_rad_s (0.01 rad/s).',
    'Joint contact, the current/speed voltage governor, and quadratic wind remain outside '
    'the linear model. The governor and the bus limit still act in the simulated plant.',
    'The discrete model is a zero-order hold at the existing 0.01 s control period. '
    'The 0.002 s RK4 integrator is unchanged.',
    'Bryson weights use the executable current limit, motor speed limit, and voltage limit. '
    'The angle scale is 1 degree. Weights are not changed after closed-loop runs.',
    'The command is clipped to the existing PID rails. The state predictor steps with that '
    'clipped command about the trim.',
    'The observer reads the two encoder channels, the same measurements the PID update receives. '
    'It does not read current, rate, or plant truth after the initial condition. '
    'It starts at the fixture initial antenna state.',
    'Encoder covariance is the declared noise variance plus the uniform quantization variance '
    'of counts_per_revolution.',
    'Process covariance is the discrete effect of a per-sample load torque whose standard '
    'deviation equals each axis Coulomb parameter.',
    'The law has no integral state and no pose-scheduled gravity feedforward beyond the '
    'constant trim voltage.',
    'No gain is adjusted to reduce pointing error relative to the existing PID.',
)


@dataclass(frozen=True)
class LQRDesign:
    """Numbers produced from one executable scenario trim. Gains are not free parameters."""
    sample_time_s: float
    ratios: np.ndarray
    x_eq: np.ndarray
    u_eq: np.ndarray
    A: np.ndarray
    B: np.ndarray
    Ad: np.ndarray
    Bd: np.ndarray
    Q: np.ndarray
    R_control: np.ndarray
    K: np.ndarray
    L: np.ndarray
    C: np.ndarray
    R_measurement: np.ndarray
    Q_process: np.ndarray
    command_lower: float
    command_upper: float
    open_loop_eigenvalues: np.ndarray
    closed_loop_spectral_radius: float
    observer_spectral_radius: float
    equilibrium_residual_norm: float
    secant_speed_difference_frobenius: float
    weight_sources: dict
    assumptions: tuple[str, ...]

    def reference_state(self, target_load_rad) -> np.ndarray:
        """Trim current, zero motor speed, motor angle at the PID's load target."""
        target = np.asarray(target_load_rad, dtype=float)
        return np.array([
            self.x_eq[0], 0.0, self.ratios[0] * target[0],
            self.x_eq[3], 0.0, self.ratios[1] * target[1],
        ])

    def record(self) -> dict:
        """JSON-ready provenance. Arrays are nested lists."""
        def pack(value):
            if isinstance(value, np.ndarray):
                return np.asarray(value).tolist()
            if isinstance(value, (np.floating, np.integer)):
                return value.item()
            return value
        body = {
            'controller_id': 'discrete_lqr_kalman',
            'sample_time_s': self.sample_time_s,
            'state': '[i_az_A, w_az_rad_s, theta_az_rad, i_el_A, w_el_rad_s, theta_el_rad]',
            'input': '[az_command_V, el_command_V]',
            'ratios': pack(self.ratios),
            'x_eq': pack(self.x_eq),
            'u_eq': pack(self.u_eq),
            'A': pack(self.A),
            'B': pack(self.B),
            'Ad': pack(self.Ad),
            'Bd': pack(self.Bd),
            'Q': pack(self.Q),
            'R_control': pack(self.R_control),
            'K': pack(self.K),
            'L': pack(self.L),
            'C': pack(self.C),
            'R_measurement': pack(self.R_measurement),
            'Q_process': pack(self.Q_process),
            'command_lower_V': self.command_lower,
            'command_upper_V': self.command_upper,
            'open_loop_eigenvalues': [[float(np.real(v)), float(np.imag(v))] for v in self.open_loop_eigenvalues],
            'closed_loop_spectral_radius': self.closed_loop_spectral_radius,
            'observer_spectral_radius': self.observer_spectral_radius,
            'equilibrium_residual_norm': self.equilibrium_residual_norm,
            'secant_speed_difference_frobenius': self.secant_speed_difference_frobenius,
            'weight_sources': self.weight_sources,
            'assumptions': list(self.assumptions),
            'tuning_method': 'discrete algebraic Riccati equation with Bryson weights; not closed-loop search',
            'saturation': 'clip command to the existing PID rails; predictor uses the clipped command',
        }
        return body


def _derivative(scenario, state0, x, u, tau):
    """Antenna derivative from the executable plant. Vessel state stays at the copied trim."""
    full = state0.copy()
    full[12:] = x
    vessel_derivative = scenario.vessel_rhs(0.0, full)
    base = scenario.base_motion(full, vessel_derivative)

    def wind(kin):
        wrench, force, moment = scenario.wind_load(0.0, full, kin)
        if tau is not None:
            wrench = wrench + tau
        return wrench, force, moment

    return scenario.plant.solve(x, u, base, wind)['derivative']


def _jacobian(derivative, x_eq, u_eq, eps_state):
    """Central differences. ``eps_state[1]`` and ``eps_state[4]`` are the motor-speed steps."""
    a = np.zeros((6, 6))
    b = np.zeros((6, 2))
    b_tau = np.zeros((6, 2))
    for index in range(6):
        step = np.zeros(6)
        step[index] = eps_state[index]
        a[:, index] = (derivative(x_eq + step, u_eq, None) - derivative(x_eq - step, u_eq, None)) / (2 * eps_state[index])
    for index in range(2):
        step = np.zeros(2)
        step[index] = _INPUT_EPS
        b[:, index] = (derivative(x_eq, u_eq + step, None) - derivative(x_eq, u_eq - step, None)) / (2 * _INPUT_EPS)
        torque = np.zeros(2)
        torque[index] = _INPUT_EPS
        b_tau[:, index] = (derivative(x_eq, u_eq, torque) - derivative(x_eq, u_eq, -torque)) / (2 * _INPUT_EPS)
    return a, b, b_tau


def _psd(matrix: np.ndarray) -> np.ndarray:
    """Symmetrize and drop roundoff-negative eigenvalues."""
    symmetric = 0.5 * (matrix + matrix.T)
    eigenvalues, vectors = np.linalg.eigh(symmetric)
    eigenvalues = np.clip(eigenvalues, 0.0, None)
    return (vectors * eigenvalues) @ vectors.T


def _encoder_variance(encoder) -> float:
    """Per-sample load-angle variance: declared noise plus uniform quantization."""
    parameters = encoder.parameters
    step = 2.0 * np.pi / parameters.counts_per_revolution
    return float(parameters.noise_std_rad**2 + step**2 / 12.0)


def design_lqr(scenario) -> LQRDesign:
    """Build the discrete LQR and Kalman gain from one executable scenario object."""
    state0 = scenario.initial_state.copy()
    if np.linalg.norm(state0[:12]) > 1e-12:
        raise RuntimeError('LQR trim requires the fixture vessel state at the origin')
    ratios = np.asarray(scenario.plant.ratios, dtype=float)
    q0 = state0[[14, 17]] / ratios
    base = scenario.base_motion(state0, scenario.vessel_rhs(0.0, state0))
    _mass, bias, kin = scenario.plant.mechanism.terms(q0, np.zeros(2), base)
    wind, _force, _moment = scenario.wind_load(0.0, state0, kin)
    kt = np.array([axis.motor.parameters.kt_Nm_A for axis in scenario.axes])
    resistance = np.array([axis.motor.parameters.resistance_ohm for axis in scenario.axes])
    inductance = np.array([axis.motor.parameters.inductance_H for axis in scenario.axes])
    ke = np.array([axis.motor.parameters.ke_V_s_rad for axis in scenario.axes])
    i_eq = (bias - wind) / (kt * ratios)
    u_eq = resistance * i_eq
    x_eq = np.array([i_eq[0], 0.0, q0[0] * ratios[0], i_eq[1], 0.0, q0[1] * ratios[1]])

    def derivative(x, u, tau):
        return _derivative(scenario, state0, x, u, tau)

    residual = float(np.linalg.norm(derivative(x_eq, u_eq, None)))
    if residual > 1e-8:
        raise RuntimeError(f'Trim is not an equilibrium of the executable plant: residual {residual}')
    a, b, b_tau = _jacobian(derivative, x_eq, u_eq, _STATE_EPS)
    expected_a00 = -resistance[0] / inductance[0]
    expected_b00 = 1.0 / inductance[0]
    expected_a01 = -ke[0] / inductance[0]
    if abs(a[0, 0] - expected_a00) > 1e-6 or abs(b[0, 0] - expected_b00) > 1e-6 or abs(a[0, 1] - expected_a01) > 1e-6:
        raise RuntimeError('Electrical row of the Jacobian does not match the executable motor equation')
    secant_eps = _STATE_EPS.copy()
    secant_eps[1] = _SECANT_MOTOR_SPEED
    secant_eps[4] = _SECANT_MOTOR_SPEED
    a_secant, _b_secant, _tau_secant = _jacobian(derivative, x_eq, u_eq, secant_eps)
    secant_difference = float(np.linalg.norm(a_secant - a))

    ad_aug, bd_aug, _cd, _dd, _dt = cont2discrete(
        (a, np.hstack([b, b_tau]), np.eye(6), np.zeros((6, 4))), CONTROL_PERIOD_S, method='zoh')
    ad = np.asarray(ad_aug, dtype=float)
    bd = np.asarray(bd_aug[:, :2], dtype=float)
    bd_tau = np.asarray(bd_aug[:, 2:], dtype=float)

    current_limit = float(scenario.limit_parameters.current_limit_A)
    speed_limit = float(scenario.limit_parameters.speed_limit_rad_s)
    voltage_limit = float(scenario.axes[0].motor.parameters.voltage_limit_V)
    rails = scenario.controllers[0].parameters
    if rails.lower != -voltage_limit or rails.upper != voltage_limit:
        raise RuntimeError('PID rails and motor voltage limit disagree; LQR will not invent a third limit')
    if scenario.controllers[1].parameters.lower != rails.lower or scenario.controllers[1].parameters.upper != rails.upper:
        raise RuntimeError('Azimuth and elevation PID rails differ')
    z_max = np.array([
        current_limit, speed_limit, ratios[0] * POINTING_BRYSON_RAD,
        current_limit, speed_limit, ratios[1] * POINTING_BRYSON_RAD,
    ])
    q_weight = np.diag(1.0 / z_max**2)
    r_weight = np.diag([1.0 / voltage_limit**2, 1.0 / voltage_limit**2])
    p_control = solve_discrete_are(ad, bd, q_weight, r_weight)
    k = np.linalg.solve(r_weight + bd.T @ p_control @ bd, bd.T @ p_control @ ad)
    closed = ad - bd @ k
    closed_radius = float(np.max(np.abs(np.linalg.eigvals(closed))))
    if closed_radius >= 1.0:
        raise RuntimeError('Discrete LQR closed loop is not asymptotically stable on the linear model')

    coulomb = np.array([axis.parameters.coulomb_Nm for axis in scenario.axes])
    q_process = _psd(bd_tau @ np.diag(coulomb**2) @ bd_tau.T)
    c = np.zeros((2, 6))
    c[0, 2] = 1.0
    c[1, 5] = 1.0
    measurement = np.diag([(ratios[j] ** 2) * _encoder_variance(scenario.encoders[j]) for j in range(2)])
    p_observer = solve_discrete_are(ad.T, c.T, q_process, measurement)
    l_gain = p_observer @ c.T @ np.linalg.inv(c @ p_observer @ c.T + measurement)
    observer = ad - l_gain @ c @ ad
    observer_radius = float(np.max(np.abs(np.linalg.eigvals(observer))))
    if observer_radius >= 1.0:
        raise RuntimeError('Encoder observer is not asymptotically stable on the linear model')

    weight_sources = {
        'current_limit_A': current_limit,
        'current_limit_source': 'MovingBaseDemo LimitParameters.current_limit_A',
        'speed_limit_rad_s': speed_limit,
        'speed_limit_source': 'MovingBaseDemo LimitParameters.speed_limit_rad_s (motor shaft)',
        'voltage_limit_V': voltage_limit,
        'voltage_limit_source': 'MotorParameters.voltage_limit_V and PIDParameters lower/upper',
        'pointing_bryson_rad': POINTING_BRYSON_RAD,
        'pointing_scale_source': 'np.deg2rad(1) matching tracking_tolerance_rad in build_scenario modular mode',
        'motor_angle_scale': 'gear ratio times pointing_bryson_rad',
        'encoder_noise_std_rad': [encoder.parameters.noise_std_rad for encoder in scenario.encoders],
        'encoder_counts_per_revolution': [encoder.parameters.counts_per_revolution for encoder in scenario.encoders],
        'coulomb_Nm': coulomb.tolist(),
        'finite_difference_state_eps': _STATE_EPS.tolist(),
        'finite_difference_input_eps': _INPUT_EPS,
        'secant_motor_speed_rad_s': _SECANT_MOTOR_SPEED,
    }
    return LQRDesign(
        sample_time_s=CONTROL_PERIOD_S,
        ratios=ratios,
        x_eq=x_eq,
        u_eq=u_eq,
        A=a,
        B=b,
        Ad=ad,
        Bd=bd,
        Q=q_weight,
        R_control=r_weight,
        K=k,
        L=l_gain,
        C=c,
        R_measurement=measurement,
        Q_process=q_process,
        command_lower=float(rails.lower),
        command_upper=float(rails.upper),
        open_loop_eigenvalues=np.linalg.eigvals(a),
        closed_loop_spectral_radius=closed_radius,
        observer_spectral_radius=observer_radius,
        equilibrium_residual_norm=residual,
        secant_speed_difference_frobenius=secant_difference,
        weight_sources=weight_sources,
        assumptions=ASSUMPTIONS,
    )

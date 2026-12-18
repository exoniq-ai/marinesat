"""Linear axis reference used only by the offline MATLAB cross-check.

The continuous model is the documented DC motor plus lossless gear reflection
with Coulomb friction, joint stops, and external torque removed. It is not the
MarineSat sea-state run and it is not a hull.
"""
from __future__ import annotations

import math

import numpy as np
from scipy.linalg import expm

from marine_sat_sim.research_extension.discrete_pid import PIDGains, PIDState, pid_step


def reflected_plant(motor: dict, load: dict, gearbox: dict) -> dict:
    """Motor-side inertia and viscous damping, plus the continuous state-space."""
    ratio = float(gearbox['ratio'])
    if ratio <= 0 or float(gearbox.get('efficiency', 1)) != 1:
        raise ValueError('Linear reference supports a positive lossless gear ratio only')
    inertia = float(motor['inertia_kg_m2']) + float(load['inertia_kg_m2']) / ratio**2
    damping = float(motor['damping_Nm_s']) + float(load['damping_Nm_s']) / ratio**2
    resistance = float(motor['resistance_ohm'])
    inductance = float(motor['inductance_H'])
    kt = float(motor['kt_Nm_A'])
    ke = float(motor['ke_V_s_rad'])
    continuous_a = np.array(
        [
            [-resistance / inductance, -ke / inductance, 0.0],
            [kt / inertia, -damping / inertia, 0.0],
            [0.0, 1.0, 0.0],
        ],
        dtype=float,
    )
    continuous_b = np.array([[1.0 / inductance], [0.0], [0.0]], dtype=float)
    return {
        'gear_ratio': ratio,
        'inertia_motor_side_kg_m2': inertia,
        'viscous_damping_motor_side_Nm_s': damping,
        'A': continuous_a,
        'B': continuous_b,
        'omitted': [
            'Coulomb friction',
            'joint stops',
            'wind and base-disturbance torque',
            'encoder noise',
            'current and speed limiters',
        ],
    }


def zoh_discretize(continuous_a: np.ndarray, continuous_b: np.ndarray, dt_s: float) -> tuple[np.ndarray, np.ndarray]:
    """Zero-order hold via the augmented matrix exponential. dt_s is the plant step."""
    if dt_s <= 0:
        raise ValueError('Plant step must be positive')
    augmented = np.zeros((4, 4), dtype=float)
    augmented[:3, :3] = continuous_a
    augmented[:3, 3:] = continuous_b
    discrete = expm(augmented * dt_s)
    return discrete[:3, :3], discrete[:3, 3]


def closed_loop_step(
    plant: dict,
    gains: PIDGains,
    *,
    reference_rad: float,
    duration_s: float,
    plant_dt_s: float,
) -> dict:
    """Step the load-angle reference. PID updates every documented control period."""
    if duration_s <= 0 or plant_dt_s <= 0:
        raise ValueError('Step duration and plant step must be positive')
    steps_per_control = gains.sample_time_s / plant_dt_s
    control_stride = int(round(steps_per_control))
    if control_stride < 1 or not math.isclose(control_stride * plant_dt_s, gains.sample_time_s, rel_tol=1e-10, abs_tol=1e-12):
        raise ValueError('PID sample time must be an integer multiple of the plant step')
    discrete_a, discrete_b = zoh_discretize(plant['A'], plant['B'], plant_dt_s)
    n_steps = int(round(duration_s / plant_dt_s))
    if not math.isclose(n_steps * plant_dt_s, duration_s, rel_tol=1e-10, abs_tol=1e-12):
        raise ValueError('Step duration must be an integer multiple of the plant step')
    state = np.zeros(3, dtype=float)
    controller = PIDState()
    voltage = 0.0
    ratio = float(plant['gear_ratio'])
    time_s: list[float] = []
    load_rad: list[float] = []
    voltage_v: list[float] = []
    for tick in range(n_steps + 1):
        load = float(state[2] / ratio)
        if tick % control_stride == 0:
            voltage = pid_step(reference_rad, load, controller, gains)
        time_s.append(tick * plant_dt_s)
        load_rad.append(load)
        voltage_v.append(voltage)
        if tick != n_steps:
            state = discrete_a @ state + discrete_b * voltage
    return {
        'method': 'augmented matrix exponential zero-order hold',
        'plant_dt_s': plant_dt_s,
        'control_stride_steps': control_stride,
        'reference_rad': reference_rad,
        'duration_s': duration_s,
        'discrete_A': discrete_a.tolist(),
        'discrete_B': discrete_b.reshape(-1).tolist(),
        'time_s': time_s,
        'load_angle_rad': load_rad,
        'voltage_V': voltage_v,
    }

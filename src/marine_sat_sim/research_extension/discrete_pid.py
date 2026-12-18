"""Transcription of the documented MarineSat discrete voltage PID.

Matches ``marine_sat_sim.control.pid.PID.update`` when ``angular`` is false:
derivative on measurement, first-order difference filter, conditional integration.
This module does not integrate the plant and is not used by GUI Run.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class PIDGains:
    """Documented controller numbers. Units are volts and radians."""

    kp: float
    ki: float
    kd: float
    sample_time_s: float
    derivative_filter_s: float
    lower_v: float
    upper_v: float

    def __post_init__(self) -> None:
        if self.sample_time_s <= 0 or self.derivative_filter_s < 0:
            raise ValueError('PID sample time must be positive and the filter time nonnegative')
        if self.lower_v >= self.upper_v:
            raise ValueError('PID voltage limits must be ordered')


@dataclass
class PIDState:
    integral_v: float = 0.0
    derivative_rad_s: float = 0.0
    previous_measurement_rad: float | None = None


def pid_step(target_rad: float, measured_rad: float, state: PIDState, gains: PIDGains) -> float:
    """One control update. Returns the saturated voltage command."""
    error = target_rad - measured_rad
    difference = 0.0 if state.previous_measurement_rad is None else measured_rad - state.previous_measurement_rad
    alpha = gains.sample_time_s / (gains.derivative_filter_s + gains.sample_time_s)
    state.derivative_rad_s += alpha * (difference / gains.sample_time_s - state.derivative_rad_s)
    candidate = state.integral_v + gains.ki * error * gains.sample_time_s
    raw = gains.kp * error + candidate - gains.kd * state.derivative_rad_s
    saturated_against_error = (raw > gains.upper_v and error > 0) or (raw < gains.lower_v and error < 0)
    if not saturated_against_error:
        state.integral_v = candidate
    state.previous_measurement_rad = measured_rad
    command = gains.kp * error + state.integral_v - gains.kd * state.derivative_rad_s
    return float(min(gains.upper_v, max(gains.lower_v, command)))


def replay_held_commands(
    target_rad: list[float],
    measured_rad: list[float],
    gains: PIDGains,
) -> list[float]:
    """Replay one axis at the control instants, in stored order."""
    if len(target_rad) != len(measured_rad) or not target_rad:
        raise ValueError('PID replay needs a nonempty target and measurement pair')
    state = PIDState()
    return [pid_step(target, measured, state, gains) for target, measured in zip(target_rad, measured_rad, strict=True)]

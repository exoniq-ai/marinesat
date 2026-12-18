"""Discrete LQR with a Kalman corrector driven by the existing encoders.

Prediction uses the affine trim model

    x <- x_eq + Ad (x - x_eq) + Bd (u_clipped - u_eq)

so a zero deviation and the trim voltage stay at the trim. The corrector runs
once per control sample, after the scenario has stored the encoder readings.
"""
import numpy as np
from marine_sat_sim.control_study.linearize import LQRDesign


class DiscreteLQRKalman:
    """Same call rhythm as the PID: one command vector per 0.01 s sample."""

    def __init__(self, design: LQRDesign, initial_antenna_state):
        self.design = design
        self.x = np.asarray(initial_antenna_state, dtype=float).copy()
        if self.x.shape != (6,):
            raise ValueError('Antenna state must be the six motor states')

    def command(self, target_load_rad, measured_load_rad) -> np.ndarray:
        """Return saturated azimuth and elevation voltage commands."""
        design = self.design
        measured = np.asarray(measured_load_rad, dtype=float)
        motor_angle = design.ratios * measured
        innovation = motor_angle - design.C @ self.x
        self.x = self.x + design.L @ innovation
        reference = design.reference_state(target_load_rad)
        voltage = design.u_eq - design.K @ (self.x - reference)
        voltage = np.clip(voltage, design.command_lower, design.command_upper)
        deviation = self.x - design.x_eq
        self.x = design.x_eq + design.Ad @ deviation + design.Bd @ (voltage - design.u_eq)
        return np.asarray(voltage, dtype=float)

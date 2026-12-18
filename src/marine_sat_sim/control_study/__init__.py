"""Opt-in control benchmark. Importing this package does not change the product plant or PID."""

from marine_sat_sim.control_study.identity import (
    DISCRETE_LQR,
    DISCRETE_LQR_VERSION,
    EXISTING_PID,
    EXISTING_PID_VERSION,
)
from marine_sat_sim.control_study.product_fingerprint import DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT

__all__ = [
    'DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT',
    'DISCRETE_LQR',
    'DISCRETE_LQR_VERSION',
    'EXISTING_PID',
    'EXISTING_PID_VERSION',
]

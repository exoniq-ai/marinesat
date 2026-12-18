"""Rigid-body inertia about an arbitrary origin, using parallel-axis theorem."""
import numpy as np
from marine_sat_sim.math.rotations import skew
from marine_sat_sim.core.validation import symmetric

def mass_matrix(mass_kg: float, inertia_cg, cg_body) -> np.ndarray:
    """Inertia tensor entries use tensor signs, not unsigned products of inertia."""
    if not np.isfinite(mass_kg) or mass_kg <= 0:
        raise ValueError('Mass must be positive')
    inertia = symmetric(inertia_cg, 3, True)
    s = skew(cg_body)
    return np.block([[mass_kg*np.eye(3), -mass_kg*s], [mass_kg*s, inertia-mass_kg*s@s]])

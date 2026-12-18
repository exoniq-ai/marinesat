"""Explicit vector and rigid-point transforms."""
import numpy as np
from marine_sat_sim.core.validation import array
from .rotations import euler_rotation

def rotation(value) -> np.ndarray:
    """Validate a proper rotation."""
    r = array(value, (3, 3))
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-10) or not np.isclose(np.linalg.det(r), 1):
        raise ValueError('Expected SO(3) rotation')
    return r

def transform_vector(r_a_b, vector_b) -> np.ndarray:
    """Rotate a direction; do not apply translation."""
    return rotation(r_a_b) @ array(vector_b, (3,))

def transform_point(r_a_b, point_b, origin_b_in_a) -> np.ndarray:
    """Rotate and translate a point."""
    return transform_vector(r_a_b, point_b) + array(origin_b_in_a, (3,))

def body_to_ned(vector, attitude) -> np.ndarray:
    """Body components to NED."""
    return transform_vector(euler_rotation(*array(attitude, (3,))), vector)

def ned_to_body(vector, attitude) -> np.ndarray:
    """NED components to body."""
    return transform_vector(euler_rotation(*array(attitude, (3,))).T, vector)

"""Right-handed active rotations; R_n_b = Rz(yaw) Ry(pitch) Rx(roll)."""
import numpy as np
from marine_sat_sim.core.validation import array

def skew(vector) -> np.ndarray:
    """Return S(v) such that S(v) w = v cross w."""
    x, y, z = array(vector, (3,))
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])

def Rx(angle: float) -> np.ndarray:
    """Active rotation about positive x, radians."""
    array([angle], (1,))
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])

def Ry(angle: float) -> np.ndarray:
    """Active rotation about positive y, radians."""
    array([angle], (1,))
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

def Rz(angle: float) -> np.ndarray:
    """Active rotation about positive z, radians."""
    array([angle], (1,))
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

def euler_rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Body to NED rotation for intrinsic ZYX attitude."""
    return Rz(yaw) @ Ry(pitch) @ Rx(roll)

def euler_rate_matrix(roll: float, pitch: float) -> np.ndarray:
    """Map body p,q,r to Euler rates; reject the singular region."""
    array([roll, pitch], (2,))
    if abs(np.cos(pitch)) < 1e-6:
        raise ValueError('Euler singularity: quaternion integration required')
    s, c, t = np.sin(roll), np.cos(roll), np.tan(pitch)
    return np.array([[1, s*t, c*t], [0, c, -s], [0, s/np.cos(pitch), c/np.cos(pitch)]])

def wrap_pi(angle: float) -> float:
    """Wrap finite radians into [-pi, pi)."""
    array([angle], (1,))
    return float((angle + np.pi) % (2*np.pi) - np.pi)

def wrap_2pi(angle: float) -> float:
    """Wrap finite radians into [0, 2pi)."""
    array([angle], (1,))
    return float(angle % (2*np.pi))

def principal_delta(current: float, previous: float) -> float:
    """Shortest signed step on the circle; does not change the stored angle convention."""
    return wrap_pi(current-previous)

def principal_rate(current: float, previous: float, dt_s: float) -> float:
    """Finite-difference rate using principal_delta. dt_s must be positive."""
    array([dt_s], (1,))
    if dt_s <= 0:
        raise ValueError('Positive time step required for principal_rate')
    return principal_delta(current, previous)/dt_s

def quaternion_rotation(quaternion) -> np.ndarray:
    """Future integrator seam: normalized scalar-first (w,x,y,z) quaternion."""
    q = array(quaternion, (4,))
    if np.linalg.norm(q) == 0:
        raise ValueError('Zero quaternion')
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

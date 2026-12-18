"""Frame-independent pointing metrics for unit-normalized vectors."""
import numpy as np
from marine_sat_sim.core.validation import array

def pointing_error(antenna, satellite) -> float:
    """Angular separation in radians; both vectors must share a frame."""
    a, s = array(antenna, (3,)), array(satellite, (3,))
    if min(np.linalg.norm(a), np.linalg.norm(s)) == 0:
        raise ValueError('Zero pointing vector')
    return float(np.arccos(np.clip(np.dot(a/np.linalg.norm(a), s/np.linalg.norm(s)), -1, 1)))

def pointing_statistics(errors) -> dict[str, float]:
    """Sample RMS/max over the entire provided uniform record, no transient removal."""
    e = np.asarray(errors, dtype=float)
    if e.ndim != 1 or e.size == 0 or not np.isfinite(e).all() or np.any(e < 0):
        raise ValueError('Invalid errors')
    return dict(rms_rad=float(np.sqrt(np.mean(e**2))), maximum_rad=float(e.max()))

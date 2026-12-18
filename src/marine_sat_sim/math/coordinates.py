"""WGS84 geodetic/ECEF/NED coordinates (angles in radians)."""
import numpy as np
from marine_sat_sim.core.validation import array

WGS84_A = 6378137.0
WGS84_F = 1 / 298.257223563

def geodetic_to_ecef(latitude: float, longitude: float, altitude: float) -> np.ndarray:
    """Geodetic latitude/longitude and ellipsoidal altitude to ECEF metres."""
    array([latitude, longitude, altitude], (3,))
    if abs(latitude) > np.pi/2 or altitude <= -WGS84_A*(1-WGS84_F):
        raise ValueError('Invalid geodetic position')
    e2 = WGS84_F*(2-WGS84_F)
    n = WGS84_A / np.sqrt(1-e2*np.sin(latitude)**2)
    return np.array([(n+altitude)*np.cos(latitude)*np.cos(longitude),
                     (n+altitude)*np.cos(latitude)*np.sin(longitude),
                     (n*(1-e2)+altitude)*np.sin(latitude)])

def ecef_to_ned_rotation(latitude: float, longitude: float) -> np.ndarray:
    """Map ECEF vectors into the local tangent NED frame."""
    geodetic_to_ecef(latitude, longitude, 0)
    s, c, sl, cl = np.sin(latitude), np.cos(latitude), np.sin(longitude), np.cos(longitude)
    return np.array([[-s*cl, -s*sl, c], [-sl, cl, 0], [-c*cl, -c*sl, -s]])

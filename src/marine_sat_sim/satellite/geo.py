"""Fixed GEO satellite in ECEF, WGS84 ground geometry."""
import numpy as np
from pydantic import Field
from marine_sat_sim.core.validation import Parameters, array
from marine_sat_sim.math.coordinates import geodetic_to_ecef, ecef_to_ned_rotation

def az_el(direction) -> tuple[float, float]:
    """Signed azimuth [-pi,pi], elevation above local/pedestal horizontal."""
    n, e, d = array(direction, (3,))
    if np.linalg.norm([n,e,d]) == 0:
        raise ValueError('Zero direction')
    return float(np.arctan2(e,n)), float(np.arctan2(-d,np.hypot(n,e)))

class GEOSatellite(Parameters):
    """Circular equatorial fixed ECEF point; no station keeping/light time."""
    longitude_rad: float
    radius_m: float = Field(default=42164000.0, gt=6378137)

    def line_of_sight(self, latitude: float, longitude: float, altitude: float,
                      offset_ned=None) -> tuple[np.ndarray, bool]:
        """Unit LOS in reference NED, accounting for local vessel translation."""
        ground = geodetic_to_ecef(latitude, longitude, altitude)
        r = ecef_to_ned_rotation(latitude, longitude)
        if offset_ned is not None:
            ground = ground+r.T@array(offset_ned, (3,))
        satellite = self.radius_m*np.array([np.cos(self.longitude_rad), np.sin(self.longitude_rad), 0])
        los = r@(satellite-ground)
        los /= np.linalg.norm(los)
        return los, bool(los[2] < 0)

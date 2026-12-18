"""TEME (SGP4) to approximate ECEF. Polar motion is not modeled.

SGP4 produces TEME of date, not GCRF and not ITRS. This module rotates TEME
to a Greenwich-aligned PEF using the SGP4 GMST (gstime) and labels the result
ECEF_PEF_NO_POLAR_MOTION. Do not call that frame ECI or ITRF.
"""
from datetime import datetime, timezone
import numpy as np
from sgp4.api import jday
from sgp4.propagation import gstime


def julian_date(epoch_utc: datetime) -> float:
    if epoch_utc.tzinfo is None or epoch_utc.utcoffset() is None:
        raise ValueError('Timezone-aware UTC epoch required')
    epoch = epoch_utc.astimezone(timezone.utc)
    fraction = epoch.second + epoch.microsecond * 1e-6
    jd, fr = jday(epoch.year, epoch.month, epoch.day, epoch.hour, epoch.minute, fraction)
    return float(jd + fr)


def teme_to_pef(position_m, velocity_m_s, epoch_utc):
    """Right-handed R3(GMST) from TEME to PEF. Earth orientation / polar motion omitted."""
    gmst = float(gstime(julian_date(epoch_utc)))
    c, s = np.cos(gmst), np.sin(gmst)
    rotation = np.array([[c, s, 0.], [-s, c, 0.], [0., 0., 1.]])
    # SGP4 rptim comment: 7.29211514668855e-5 rad/s. LOD omitted.
    omega = np.array([0., 0., 7.29211514668855e-5])
    r = rotation @ np.asarray(position_m, float)
    v = rotation @ np.asarray(velocity_m_s, float) - np.cross(omega, r)
    return r, v, dict(frame='ECEF_PEF_NO_POLAR_MOTION', gmst_rad=gmst,
                      polar_motion='NOT_MODELED', eop='NOT_MODELED', teme_is_not_gcrf=True)

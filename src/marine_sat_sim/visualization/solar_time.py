"""Approximate Sun direction, ONLY for Earth presentation, not orbit dynamics.

USNO sun_approx (apparent longitude/mean obliquity) with GMST using UTC as UT1.
No EOP, polar motion, light-time solver or precision astronomical claim.
Source: https://aa.usno.navy.mil/faq/sun_approx
"""
import math
from marine_sat_sim.core.clock import SimulationClock


def earth_sun(epoch_utc, elapsed_s):
    utc = SimulationClock(epoch_utc).at(elapsed_s)
    if not 1800 <= utc.year <= 2200:
        raise ValueError('Presentation solar approximation supports 1800–2200')
    jd = utc.timestamp()/86400. + 2440587.5
    d = jd-2451545.
    g = math.radians((357.529+.98560028*d) % 360)
    q = (280.459+.98564736*d) % 360
    lon = math.radians(q+1.915*math.sin(g)+.020*math.sin(2*g))
    ob = math.radians(23.439-.00000036*d)
    ra = math.atan2(math.cos(ob)*math.sin(lon), math.cos(lon))
    dec = math.asin(math.sin(ob)*math.sin(lon))
    gmst = math.radians((280.46061837+360.98564736629*d) % 360)
    longitude = (ra-gmst+math.pi) % (2*math.pi)-math.pi
    direction = (math.cos(dec)*math.cos(longitude), math.cos(dec)*math.sin(longitude), math.sin(dec))
    return dict(utc=utc.isoformat(), elapsed_s=float(elapsed_s), classification='VISUAL_ONLY',
                sun_direction_ecef=list(direction), sun_direction_render=list(direction),
                subsolar_latitude_deg=math.degrees(dec), subsolar_longitude_deg=math.degrees(longitude),
                frame='ECEF-aligned geographic Earth; UTC approximates UT1',
                method='USNO approximate Sun + GMST; no EOP/polar motion',
                accuracy='Approximate terminator; not a precision ephemeris')

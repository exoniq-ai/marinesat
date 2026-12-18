# Orbit frame conventions

Normative for MarineSat SGP4 tracking. This file does not redefine
[COORDINATE_SYSTEMS.md](COORDINATE_SYSTEMS.md) vessel/antenna frames. It records
the orbital chain that was previously unspecified.

SGP4 TEME is **not** generic ECI and **not** GCRF/J2000. Do not label a TEME
state as ECEF, ITRF, or ITRS.

## Software and provenance

| Item | Record |
| --- | --- |
| Propagator | `sgp4==2.25` (PyPI), MIT License, Brandon Rhodes |
| Upstream theory | Vallado / Spacetrack Report No. 3 SGP4, WGS-72 constants inside the library |
| GMST | `sgp4.propagation.gstime` (IAU-82 GMST of date, as used by this SGP4 implementation) |
| TEME→PEF rotation | Right-handed `R3(GMST)` implemented in `marine_sat_sim.satellite.frames` |
| Polar motion | **NOT_MODELED** (`xp`, `yp` not applied) |
| Earth orientation (EOP/LOD) | **NOT_MODELED** |
| TEME↔GCRF | **NOT_IMPLEMENTED** (would require IAU-2000/2006 reduction, not an ad-hoc matrix) |

The PEF result is labelled `ECEF_PEF_NO_POLAR_MOTION`. It is an Earth-fixed
Greenwich-aligned frame consistent with the SGP4 library GMST. It is **not**
ITRF/ITRS.

## Chain

```
TLE or OMM (UTC epoch, mean elements)
  → sgp4.Satrec (WGS-72 internals)
  → TEME position/velocity (metres, metres/second)
  → R3(GMST) → PEF position
  → PEF velocity = R3(GMST)·v_TEME − ω_E × r_PEF
  → WGS-84 geodetic vessel position → ECEF
  → ECEF→NED at the vessel geodetic origin
  → LOS = r_sat_NED − r_antenna_NED (antenna offset already in NED)
  → azimuth/elevation (same az_el helper as GEO)
```

Vessel geodesy remains WGS-84 (`math/coordinates.py`). SGP4 propagation remains
WGS-72. That Earth-model mismatch is the established SGP4 engineering practice
and is **not** corrected here.

## Time scale

- TLE/OMM epoch is consumed as **timezone-aware UTC**. Naive datetimes are rejected.
- SGP4 conventionally treats the two-line epoch as UTC. UT1−UTC (DUT1) is **not**
  applied. Simulation `t = 0` is an explicit UTC instant stored on the
  composition as `simulation_start_utc`.
- Julian date for both `Satrec.sgp4` and `gstime` uses `sgp4.api.jday`.
- Leap seconds are those implied by the Python UTC datetime; no separate TAI
  conversion is performed.

## Earth rotation

- GMST from `gstime(jd)` in radians, IAU-82, matching the TEME-of-date definition
  used by `sgp4==2.25`.
- Earth-rate vector used for PEF velocity is the SGP4 comment value
  `ω_E = 7.29211514668855×10⁻⁵ rad/s` about PEF +z (LOD omitted).
- Polar motion, celestial pole offsets, and length-of-day are not applied.
  Therefore the Earth-fixed result must not be reported as ITRF.

## Coordinate frames

| Name | Definition in this code |
| --- | --- |
| TEME | True Equator, Mean Equinox of date; SGP4 output frame |
| PEF | Pseudo-Earth-fixed, Greenwich-aligned, no polar motion |
| ECEF (vessel) | WGS-84 geodetic conversion; used for the antenna location |
| NED | Local north-east-down at the scenario geodetic origin |
| ENU | **Not used** for tracking geometry |

GCRF, ITRF, and a generic “ECI” label are not assigned to SGP4 states.

## Units

SI throughout: metres, metres/second, radians, seconds. TLE mean motion remains
revolutions/day only inside the SGP4 element set. Degrees appear only in
`_deg` names and operator-facing reports.

## Longitude, latitude, altitude

- Longitude: geodetic, **east-positive**, radians in APIs, degrees in asset JSON.
- Latitude: geodetic, **north-positive**, WGS-84.
- Altitude: **ellipsoidal height** above the WGS-84 ellipsoid, metres.
- GEO nominal slots remain an equatorial circular approximation in ECEF; they
  are a different experiment mode and are not SGP4 states.

## Local navigation and pointing

- Local frame: **NED**, not ENU.
- Azimuth: `atan2(east, north)`, signed `[-π, π]`, same helper as GEO.
- Elevation: `atan2(-down, hypot(north, east))`, radians above the local
  horizontal.
- Visibility: `elevation > elevation_mask` (default mask 0). Horizon geometry
  is the local tangent plane; Earth-limb occultation beyond that simple mask is
  **not** a WGS-84 ellipsoid ray-trace.
- Antenna AZ/EL commanded from the LOS after pedestal/IMU rotation, unchanged
  from the GEO plant.

## What this is not

- Not a claim that TEME equals GCRF.
- Not a claim that PEF equals ITRF.
- Not light-time, aberration, or tropospheric delay.
- Not operator service availability.
- Stale TLEs are not timeless truth. Every executable orbital asset records
  source, retrieval time, element epoch, and payload SHA-256.

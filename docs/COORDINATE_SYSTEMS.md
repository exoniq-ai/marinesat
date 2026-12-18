# Coordinate Systems and Conventions

This file is normative. Code and tests must cite these definitions.

## Milestone 0.3 hydrodynamic boundary

Canonical generalized coefficients use forward/starboard/down at a declared
equilibrium reference point, DOFs surge/sway/heave/roll/pitch/yaw, and SI m/rad.
Wave elevation is positive upward independently of downward-positive heave.
Temporal phasors are exp(+iwt). Dataset headings are propagation-toward clockwise
from forward; JONSWAP headings remain absolute clockwise from north, and wave-facing
hydrodynamic APIs subtract vessel_heading_rad. Source forward/port/up conversion
is explicit and audited; no reference-point translation is inferred. See
[HYDRODYNAMIC_DATA_FORMAT.md](HYDRODYNAMIC_DATA_FORMAT.md).

## 1. Common rules

- Frames are right-handed.
- Column vectors are used.
- `R_a_b` maps coordinates from frame `b` to frame `a`: `v_a = R_a_b @ v_b`.
- Active rotations are used for vectors. Matrix composition is read right-to-left.
- Angles in APIs and state are radians unless a name explicitly ends in `_deg`.
- Angular velocity is a vector; it is not equal to Euler-angle rate.

## 2. Earth and navigation frames

### ECEF

Earth-Centered, Earth-Fixed is used for geodetic positions and satellite line-of-sight. The initial geometry model shall use WGS 84 ellipsoidal ship coordinates. A GEO satellite is initially represented at declared geocentric orbital radius and longitude on the equatorial plane. A spherical-Earth shortcut, if offered, must be a separately named approximation.

### Local NED (`n`)

- `x_n`: north
- `y_n`: east
- `z_n`: down

The NED origin is the scenario's geodetic reference point. Local vessel position is `[north, east, down]`. Sea-surface elevation is nevertheless reported positive upward as a scalar `wave_elevation_m`; conversion to NED displacement therefore changes sign.

## 3. Ship body frame (`b`)

- `x_b`: forward
- `y_b`: starboard
- `z_b`: down

The body-frame origin and the reference point for moments must be configured; the default candidate is the vessel center of gravity, not an implicit global origin.

External vessel pose is

`eta = [north, east, down, roll, pitch, yaw]^T`.

Body velocity is

`nu = [u, v, w, p, q, r]^T`.

Positive roll is starboard side down, positive pitch is bow up under the right-hand rule about `y_b`, and positive yaw turns the bow toward east when level. Orientation uses the yaw-pitch-roll sequence

`R_n_b = R_z(yaw) R_y(pitch) R_x(roll)`.

The inverse is `R_b_n = R_n_b.T`. Euler kinematics are allowed away from `cos(pitch)=0`; quaternion integration is the preferred internal extension.

## 4. Pedestal frame (`p`)

The pedestal base frame is fixed to the ship by a calibrated rigid transform:

- translation `r_b_p_b`: body-origin to pedestal-origin, expressed in body coordinates;
- rotation `R_b_p0`: zeroed pedestal base axes into body axes.

No identity mount transform may be silently assumed in production scenarios. A test fixture may use identity if explicitly labeled.

## 5. Antenna frame (`a`)

The boresight axis is `+x_a`. The remaining axes complete a right-handed frame. For the baseline two-axis pedestal:

1. positive azimuth rotates about the configured pedestal up/down axis;
2. positive elevation rotates the boresight upward in the post-azimuth vertical plane.

Milestone 0.1 freezes a synthetic convention: `R_p_a(az, el) = Rz(az) Ry(el)`. Positive AZ rotates about pedestal +z (down); positive EL about post-AZ +y lifts boresight toward -z. The synthetic mount is explicitly identity at body position `[0,0,-5] m`. Vendor signs and zero references still require calibration. Mechanical angles, encoder angles, and target az/el are separate values.

## 6. GEO target conversion

1. Convert ship geodetic latitude, longitude, altitude to `r_ecef_ship`.
2. Form satellite ECEF position `r_ecef_sat` from its declared longitude and orbital radius.
3. Normalize `r_ecef_sat - r_ecef_ship` to obtain line-of-sight in ECEF.
4. Rotate the line-of-sight ECEF -> NED -> body -> pedestal/antenna as needed.

For `u_sat_n = [N, E, D]`, report

`azimuth = wrap_0_2pi(atan2(E, N))`

The control-facing `az_el` helper and CSV use the equivalent signed `atan2` range `[-pi,pi]`, matching synthetic AZ travel. Use `wrap_2pi` for the navigation display convention above.

`elevation = atan2(-D, sqrt(N^2 + E^2))`.

Targets at or below the local horizon must be flagged; an az/el pair alone does not imply visibility.

## 7. Pointing error

Both vectors must be represented in the same frame:

`theta_error = acos(clip(dot(unit(u_boresight), unit(u_sat)), -1, 1))`.

Angle wrapping is used for displays and controller errors, but vector pointing error is the authoritative total angular separation.

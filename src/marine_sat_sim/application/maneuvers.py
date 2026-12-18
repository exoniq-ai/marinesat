"""PRESCRIBED HEADING MANEUVER: an explicit kinematic heading input. Not a manoeuvring model.

The installed scientific model has no manoeuvring dynamics (no rudder, propeller, MMG
or sway/yaw manoeuvring derivatives; zero forward speed). A heading change is therefore
offered only as a *prescribed* yaw history psi(t) that is superposed on the existing
Cummins seakeeping yaw. Exact Euler/body kinematics of the existing HydroMotion adapter
are reused unchanged, so the antenna base sees the consistent yaw angle, yaw rate and
yaw acceleration. Stated limitations (also recorded in run metadata):

* no trajectory / track is computed (zero speed, position is the seakeeping motion only);
* wave excitation and the Cummins response are NOT recomputed for the changing
  encounter angle; the sea keeps its configured direction;
* turn rates are operator inputs, not vessel capability; no survival/safety claim.

Profile: each segment is a quintic smoothstep s(u)=10u^3-15u^4+6u^5 (C2: zero rate and
acceleration at both ends, no instantaneous turns). Peak rate = 1.875*|delta|/T.
NED yaw convention: positive = clockwise from north = STARBOARD; PORT is negative.
Absent maneuver keys leave build_scenario bit-identical.
"""
from __future__ import annotations
import math

import numpy as np

PREFIX = 'scenario.maneuver.'
TYPES = ('STRAIGHT', 'PORT', 'STARBOARD', 'COURSE CHANGE', 'S-CURVE', 'CUSTOM')
DIRECTIONS = {-1: 'PORT', 0: 'SHORTEST', 1: 'STARBOARD'}
# Input-range validation only (operator entry bounds), never a claimed vessel capability.
RANGES = {
    'type': (0, len(TYPES)-1), 'initial_heading_rad': (-2*math.pi, 2*math.pi),
    'change_rad': (-math.pi, math.pi), 'target_heading_rad': (-2*math.pi, 2*math.pi),
    'direction': (-1, 1), 'rate_rad_s': (math.radians(.1), math.radians(10.)),
    'duration_s': (0., 600.), 'start_s': (0., 600.), 'hold_s': (0., 600.),
    'seg1_delta_rad': (-math.pi, math.pi), 'seg1_start_s': (0., 600.),
    'seg2_delta_rad': (-math.pi, math.pi), 'seg2_start_s': (0., 600.),
    'seg3_delta_rad': (-math.pi, math.pi), 'seg3_start_s': (0., 600.),
}
SMOOTHSTEP_PEAK = 1.875
LIMITATIONS = ('PRESCRIBED HEADING MANEUVER — kinematic yaw input, not a manoeuvring model',
               'No rudder/propeller/MMG/manoeuvring derivatives; zero forward speed; no trajectory',
               'Wave excitation and seakeeping response not recomputed for the changing encounter angle',
               'Turn rate is an operator input, not a vessel capability; no survival or safety claim')


def wrap(angle):
    return (float(angle) + math.pi) % (2*math.pi) - math.pi


def validate_key(key, value):
    name = key[len(PREFIX):]
    if name not in RANGES:
        raise ValueError(f'Unsupported maneuver parameter: {key}')
    low, high = RANGES[name]
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{key} requires {low:g} … {high:g}')


def split(overrides):
    """(maneuver values without prefix, remaining overrides)."""
    maneuver = {k[len(PREFIX):]: v for k, v in overrides.items() if k.startswith(PREFIX)}
    rest = {k: v for k, v in overrides.items() if not k.startswith(PREFIX)}
    return maneuver, rest


def to_overrides(spec):
    """Operator spec dict (type name + values) -> validated scalar override keys."""
    out = {}
    for name, value in spec.items():
        if name == 'type':
            value = TYPES.index(value) if isinstance(value, str) else int(value)
        if value is None:
            continue
        out[PREFIX+name] = float(value) if name != 'type' else int(value)
    for k, v in out.items():
        validate_key(k, v)
    segments(maneuver_values(out))
    return out


def maneuver_values(overrides):
    return split(overrides)[0]


class HeadingProfile:
    """psi(t) = psi0 + sum_i delta_i * s((t - t_i)/T_i). Pure function of time."""

    def __init__(self, initial, segs):
        self.initial = float(initial)
        self.segments = tuple((float(t0), float(d), float(T)) for t0, d, T in segs)

    def __call__(self, t, order=0):
        t = np.asarray(t, float); value = np.full(t.shape, self.initial if order == 0 else 0.)
        for t0, d, T in self.segments:
            u = np.clip((t - t0)/T, 0., 1.); inside = (t > t0) & (t < t0 + T)
            if order == 0:
                value = value + d*(u**3*(10 - 15*u + 6*u*u))
            elif order == 1:
                value = value + np.where(inside, d*30*u*u*(1 - u)**2/T, 0.)
            else:
                value = value + np.where(inside, d*60*u*(1 - u)*(1 - 2*u)/T**2, 0.)
        return value

    def final(self):
        return self.initial + sum(d for _, d, _ in self.segments)

    def peak_rate(self):
        return max((SMOOTHSTEP_PEAK*abs(d)/T for _, d, T in self.segments), default=0.)

    def summary(self):
        return dict(initial_heading_rad=self.initial, final_heading_rad=self.final(),
                    segments=[dict(start_s=a, delta_rad=d, duration_s=T, end_s=a+T,
                                   peak_rate_rad_s=SMOOTHSTEP_PEAK*abs(d)/T) for a, d, T in self.segments])


def _duration(delta, values):
    if values.get('duration_s', 0.) > 0.:
        return float(values['duration_s'])
    rate = float(values.get('rate_rad_s', math.radians(2.)))
    return max(SMOOTHSTEP_PEAK*abs(delta)/rate, 1e-3)


def segments(values):
    """Maneuver values -> HeadingProfile. STRAIGHT gives a constant heading."""
    kind = TYPES[int(values.get('type', 0))]
    psi0 = float(values.get('initial_heading_rad', 0.)); start = float(values.get('start_s', 0.))
    change = abs(float(values.get('change_rad', math.radians(30.))))
    segs = []
    if kind in ('PORT', 'STARBOARD'):
        d = -change if kind == 'PORT' else change
        segs.append((start, d, _duration(d, values)))
    elif kind == 'COURSE CHANGE':
        if 'target_heading_rad' in values:
            d = wrap(float(values['target_heading_rad']) - psi0)
            direction = int(values.get('direction', 0))
            if direction == 1 and d < 0: d += 2*math.pi
            if direction == -1 and d > 0: d -= 2*math.pi
        else:
            d = float(values.get('change_rad', math.radians(30.)))
        segs.append((start, d, _duration(d, values)))
    elif kind == 'S-CURVE':
        d = change*(1 if int(values.get('direction', 1)) >= 0 else -1); T = _duration(d, values)
        hold = float(values.get('hold_s', 0.))
        segs += [(start, d, T), (start + T + hold, -2*d, 2*T), (start + 3*T + 2*hold, d, T)]
    elif kind == 'CUSTOM':
        for i in (1, 2, 3):
            if f'seg{i}_delta_rad' in values and abs(values[f'seg{i}_delta_rad']) > 0:
                d = float(values[f'seg{i}_delta_rad'])
                segs.append((float(values.get(f'seg{i}_start_s', start)), d, _duration(d, values)))
        segs.sort()
        for (a, _, T), (b, _, _) in zip(segs, segs[1:]):
            if b < a + T - 1e-9:
                raise ValueError('Custom maneuver segments must not overlap')
    return HeadingProfile(psi0, segs)


class _WithYaw:
    """Callable polynomial wrapper adding a prescribed yaw history to DOF index 5."""

    def __init__(self, base, profile, order):
        self.base, self.profile, self.order = base, profile, order

    def __call__(self, t):
        value = np.array(self.base(t), float, copy=True)
        value[..., 5] = value[..., 5] + self.profile(t, self.order)
        return value


def prescribed_motion(motion, profile):
    """HydroMotion with psi(t) superposed; the original sample() kinematics are reused."""
    result = object.__new__(type(motion))
    result.__dict__.update(motion.__dict__)
    result.polynomial = _WithYaw(motion.polynomial, profile, 0)
    result.first = _WithYaw(motion.first, profile, 1)
    result.second = _WithYaw(motion.second, profile, 2)
    result.heading_profile = profile
    return result


def apply_prescribed_heading(scenario, values):
    """Install the prescribed heading on a built scenario (after all other overrides)."""
    profile = segments(values)
    scenario.motion = prescribed_motion(scenario.motion, profile)
    scenario.initial_state[:12] = scenario.motion.sample(0)[0]
    ratio = scenario.axes[0].gearbox.ratio
    los, _ = scenario.satellite.line_of_sight(scenario.latitude, scenario.longitude, scenario.altitude)
    from marine_sat_sim.satellite.geo import az_el
    az_ned, _ = az_el(los)
    # Already acquired at the initial heading (same convention as the zero-heading start).
    scenario.initial_state[14] = wrap(az_ned - profile.initial)*ratio
    scenario.heading_maneuver = dict(profile.summary(), type=TYPES[int(values.get('type', 0))],
                                     classification='PRESCRIBED_HEADING_MANEUVER', limitations=list(LIMITATIONS))
    original = scenario.configuration

    def configuration():
        config = original()
        config['heading_maneuver'] = scenario.heading_maneuver
        return config
    scenario.configuration = configuration
    return scenario


def body_azimuth_track(profile, az_ned, times):
    """Body-frame target azimuth along the maneuver (for the +/-180 deg AZ-limit warning)."""
    psi = profile(np.asarray(times, float))
    raw = az_ned - psi
    wrapped = (raw + np.pi) % (2*np.pi) - np.pi
    return raw, wrapped


def crosses_az_limit(profile, az_ned, duration_s, limit=math.pi):
    """True when the target leaves the existing AZ travel (-pi..pi body) during the run."""
    times = np.linspace(0., duration_s, 2001)
    raw, _ = body_azimuth_track(profile, az_ned, times)
    start = wrap(az_ned - profile.initial)
    continuous = start + (raw - raw[0])
    return bool(np.any(np.abs(continuous) >= limit - 1e-9))

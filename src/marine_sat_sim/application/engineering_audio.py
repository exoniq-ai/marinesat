"""Event/state-driven engineering audio logic (no Qt). PRESENTATION AUDIO ONLY.

Every cue is derived from state the application already owns:
* the representative installation ServiceSequence frame (steps, fastener rotation),
* recorded/live telemetry (axis angular rates, motor current),
* the existing geometric tracking readout (recorded error vs. recorded criterion),
* simulation lifecycle states.
No timers generate random sounds, no RPM or acoustic model is invented, and
nothing here is written back to the scientific model or its outputs.
"""
from __future__ import annotations
import math

from .audio_presentation import settings_from_display, level, environment_intensity

CATEGORIES = ('MASTER', 'MECHANICAL', 'ENVIRONMENT', 'NOTIFICATION')
LOOPS = ('fastener_tool_run', 'fastener_tool_torque', 'component_slide', 'servo_az_low', 'servo_az_high',
         'servo_el_low', 'servo_el_high', 'ambience_water', 'ambience_wind', 'ambience_machinery')
CATEGORY = {'fastener_tool_run': 'MECHANICAL', 'fastener_tool_torque': 'MECHANICAL', 'fastener_click': 'MECHANICAL',
            'fastener_release': 'MECHANICAL', 'fastener_insert': 'MECHANICAL', 'connector_unlock': 'MECHANICAL',
            'connector_disconnect': 'MECHANICAL', 'connector_reconnect': 'MECHANICAL', 'component_slide': 'MECHANICAL',
            'component_seat': 'MECHANICAL', 'servo_az_low': 'MECHANICAL', 'servo_az_high': 'MECHANICAL',
            'servo_el_low': 'MECHANICAL', 'servo_el_high': 'MECHANICAL', 'ambience_water': 'ENVIRONMENT',
            'ambience_wind': 'ENVIRONMENT', 'ambience_machinery': 'ENVIRONMENT', 'lock_confirm': 'NOTIFICATION',
            'lock_lost': 'NOTIFICATION'}
# Mix trims (linear) so the bank sits at engineering-lab levels relative to each other.
TRIM = {'fastener_tool_run': .55, 'fastener_tool_torque': .6, 'fastener_click': .8, 'fastener_release': .6,
        'fastener_insert': .45, 'connector_unlock': .7, 'connector_disconnect': .7, 'connector_reconnect': .75,
        'component_slide': .25, 'component_seat': .7, 'servo_az_low': .45, 'servo_az_high': .45, 'servo_el_low': .4,
        'servo_el_high': .4, 'ambience_water': .30, 'ambience_wind': .16, 'ambience_machinery': .12,
        'lock_confirm': .55, 'lock_lost': .5}
SERVO_DEADBAND_RAD_S = .004
SERVO_FULL_RAD_S = .35
LOCK_COOLDOWN_S = 3.0
LOCK_DEBOUNCE_S = .5
RECONNECT_CUE_AT = .77
# Notification-only hysteresis (the recorded lock criterion itself is never changed):
# announce ENTER only well inside the criterion, LOST only well outside it, each after
# a sustained dwell and with a minimum spacing between cues.
LOCK_ENTER_FRACTION = .85
LOCK_LOST_FRACTION = 1.15
LOCK_DWELL_S = 1.0
LOCK_MIN_SPACING_S = 6.0


def engineering_settings(display):
    """Master/mute plus the three engineering categories; legacy keys stay readable."""
    s = settings_from_display(display)
    s.setdefault('MECHANICAL', .7); s.setdefault('NOTIFICATION', .6)
    return s


def gain(settings, sound):
    return level(settings, CATEGORY[sound])*TRIM[sound]


def _finite(value, default=0.):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return number if math.isfinite(number) else default


def servo_mix(rate_rad_s):
    """Axis angular velocity -> (low, high) loop weights. Below deadband: silent."""
    rate = abs(_finite(rate_rad_s))
    if rate < SERVO_DEADBAND_RAD_S:
        return 0., 0.
    x = min(1., (rate-SERVO_DEADBAND_RAD_S)/(SERVO_FULL_RAD_S-SERVO_DEADBAND_RAD_S))
    presence = min(1., .35+.65*math.sqrt(x))
    high = x*x*(3-2*x)
    return presence*(1-high), presence*high


DEFAULT_GEAR_RATIO = 10.   # baseline fixture IdealGearbox(ratio=10); the run metadata ratio overrides it


def axis_rate(row, axis, previous=None, gear_ratio=None):
    """Recorded actual axis rate (existing telemetry). Fallbacks, in order, for scenario classes that do not
    record the rate (HydrodynamicDemo rows): recorded motor shaft speed / gear ratio (ratio from the run
    metadata configuration, default fixture 10), then the finite difference of the recorded axis angle between
    the previous and the current sample. Nothing is invented: every value is a recorded channel or its quotient."""
    if row is None:
        return 0.
    key = 'antenna_azimuth_rate_rad_s' if axis == 'az' else 'antenna_elevation_rate_rad_s'
    if key in row:
        return _finite(row.get(key))
    motor = f'{axis}_motor_speed_rad_s'
    if motor in row:
        ratio = _finite(gear_ratio, 0.) or DEFAULT_GEAR_RATIO
        return _finite(row.get(motor))/ratio
    angle = 'antenna_azimuth_rad' if axis == 'az' else 'antenna_elevation_rad'
    if previous is not None and angle in row and angle in previous:
        dt = _finite(row.get('time_s'))-_finite(previous.get('time_s'))
        if dt > 0:
            delta = _finite(row[angle])-_finite(previous[angle])
            if axis == 'az':
                delta = (delta+math.pi) % (2*math.pi)-math.pi   # shortest path across the AZ wrap
            return delta/dt
    return 0.


def telemetry_targets(row, settings, active, previous=None, hs_m=None, gear_ratios=None):
    """Loop target gains for live/replay telemetry. ``active`` = simulation running/playing.
    ``hs_m`` is the run's significant wave height (metadata configuration waves.hs_m, the rows carry none);
    ``gear_ratios`` = {'az': r, 'el': r} from the same metadata; ``previous`` = the preceding row."""
    targets = {name: 0. for name in LOOPS if name.startswith(('servo', 'ambience'))}
    if not active or row is None:
        return targets
    ratios = gear_ratios or {}
    for axis in ('az', 'el'):
        low, high = servo_mix(axis_rate(row, axis, previous, ratios.get(axis)))
        targets[f'servo_{axis}_low'] = gain(settings, f'servo_{axis}_low')*low
        targets[f'servo_{axis}_high'] = gain(settings, f'servo_{axis}_high')*high
    hs = row.get('ocean_hs_m', row.get('hs_m')) if hs_m is None else hs_m
    sea = environment_intensity(hs) if hs is not None else .25
    wind = min(1., abs(_finite(row.get('wind_speed_mps'), 6.))/15.)
    targets['ambience_water'] = gain(settings, 'ambience_water')*(.45+.55*sea)
    targets['ambience_wind'] = gain(settings, 'ambience_wind')*(.35+.65*wind)
    targets['ambience_machinery'] = gain(settings, 'ambience_machinery')
    return targets


class ServiceAudioTracker:
    """Turns successive installation frames into discrete, synchronized audio events."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.step = None; self.bolts = None; self.connector = None; self.moving = False; self.tool = None
        self.reconnected = False

    def update(self, frame):
        """Return (events, loop_state). Events are emitted on state edges only."""
        events = []
        if frame is None:
            if self.tool: events.append(('FASTENER_STOP', {}))
            if self.moving: events.append(('COMPONENT_STOPPED', {}))
            self.reset(); return events, dict(tool=None, slide=False)
        step = frame.get('step'); connector = frame.get('connector', {}).get('state')
        if step != self.step:
            previous = self.step; self.step = step
            wired = connector != 'NONE'
            if step == 'CONNECTOR_UNLOCK' and wired: events.append(('CONNECTOR_UNLOCK', {}))
            elif step == 'CONNECTOR_DISCONNECT' and wired: events.append(('CONNECTOR_DISCONNECT', {}))
            elif step == 'FASTENERS_INSERT' and previous == 'COMPONENT_SEATING': events.append(('COMPONENT_SEATED', {}))
            elif step == 'INSTALL_COMPLETE': events.append(('INSTALL_COMPLETE', {}))
            if step == 'FASTENERS_INSERT' and previous != 'COMPONENT_SEATING' and previous is not None:
                events.append(('COMPONENT_SEATED', {}))
        # The reconnect cue's latch transient sits ~0.17 s into the sample; start it so
        # the latch coincides with the plug reaching the new connector anchor.
        latch = connector == 'RECONNECTING' and frame.get('step_progress', 0.) >= RECONNECT_CUE_AT
        if (latch or connector == 'CONNECTED_NEW') and not self.reconnected and self.connector in ('RECONNECTING', 'PARKED'):
            events.append(('CONNECTOR_RECONNECT', {})); self.reconnected = True
        if connector in ('UNLOCKING', 'DISCONNECTING'):
            self.reconnected = False
        self.connector = connector
        bolts = frame.get('bolts', [])
        if self.bolts is None or len(self.bolts) != len(bolts):
            self.bolts = [dict(b) for b in bolts]
        rotating = [b.get('rotating') for b in bolts]
        for i, (old, new) in enumerate(zip(self.bolts, bolts)):
            if frame.get('phase') == 'UNLOCK' and old['turns'] < .25-1e-9 <= new['turns']:
                events.append(('FASTENER_RELEASE', dict(index=i)))
            if frame.get('phase') == 'LOCK' and old['travel'] >= .06-1e-9 > new['travel']:
                events.append(('FASTENER_INSERT', dict(index=i)))
            if frame.get('phase') in ('LOCK', 'COMMIT') and old['turns'] > 1e-12 and new['turns'] <= 1e-12:
                events.append(('FASTENER_FINAL_CLICK', dict(index=i)))
        loaded = any(r and (frame.get('phase') == 'UNLOCK' and b['turns'] < .25 or
                            frame.get('phase') == 'LOCK' and b['travel'] <= 1e-9) for r, b in zip(rotating, bolts))
        tool = ('fastener_tool_torque' if loaded else 'fastener_tool_run') if any(rotating) else None
        if tool != self.tool:
            if tool and not self.tool: events.append(('FASTENER_ROTATING', dict(loop=tool)))
            elif not tool: events.append(('FASTENER_STOP', {}))
            else: events.append(('FASTENER_LOAD_CHANGE', dict(loop=tool)))
            self.tool = tool
        moving = bool(frame.get('component_moving'))
        if moving != self.moving:
            events.append(('COMPONENT_MOVING' if moving else 'COMPONENT_STOPPED', {}))
            self.moving = moving
        self.bolts = [dict(b) for b in bolts]
        return events, dict(tool=self.tool, slide=self.moving)


ONE_SHOT = {'CONNECTOR_UNLOCK': 'connector_unlock', 'CONNECTOR_DISCONNECT': 'connector_disconnect',
            'CONNECTOR_RECONNECT': 'connector_reconnect', 'COMPONENT_SEATED': 'component_seat',
            'FASTENER_RELEASE': 'fastener_release', 'FASTENER_INSERT': 'fastener_insert',
            'FASTENER_FINAL_CLICK': 'fastener_click', 'GEOMETRIC_LOCK_ENTER': 'lock_confirm',
            'GEOMETRIC_LOCK_LOST': 'lock_lost'}


class LockAudioTracker:
    """GEOMETRIC POINTING LOCK edges from the recorded tracking readout. Not RF lock.

    A new state must persist for LOCK_DEBOUNCE_S of simulation time before its cue,
    so threshold chatter around the recorded criterion never produces repeats."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.locked = None; self.pending = None; self.pending_since = None; self.last_edge = None

    def update(self, tracking, sim_time):
        if not tracking or tracking.get('state') in (None, 'NO SAMPLES'):
            return []
        locked = bool(tracking.get('locked')); t = _finite(sim_time, 0.); events = []
        error, tolerance = tracking.get('error'), tracking.get('tolerance')
        hysteresis = error is not None and tolerance is not None and _finite(tolerance) > 0
        if self.locked is None:
            self.locked = locked; return events
        if hysteresis:
            return self._hysteresis(locked, _finite(error), _finite(tolerance), str(tracking.get('state', '')), t)
        if locked == self.locked:
            self.pending = None; return events
        if self.pending != locked:
            self.pending, self.pending_since = locked, t
        cooled = self.last_edge is None or t - self.last_edge >= LOCK_COOLDOWN_S
        if t - self.pending_since >= LOCK_DEBOUNCE_S and cooled:
            # The announced state only changes when its cue is played, so cues always
            # alternate ENTER / LOST and never repeat the same edge.
            events.append(('GEOMETRIC_LOCK_ENTER' if locked else 'GEOMETRIC_LOCK_LOST', dict(time_s=t)))
            self.last_edge = t; self.locked = locked; self.pending = None
        return events

    def _hysteresis(self, locked, error, tolerance, state, t):
        """Presentation hysteresis/dwell/spacing for the cue only; ``locked`` stays the record."""
        if self.locked:
            # Leaving lock is announced only when clearly outside (or the target is lost).
            candidate = False if (not locked and (error >= LOCK_LOST_FRACTION*tolerance or state.startswith('LOST'))) else True
        else:
            candidate = True if (locked and error <= LOCK_ENTER_FRACTION*tolerance) else False
        if candidate == self.locked:
            self.pending = None; return []
        if self.pending != candidate:
            self.pending, self.pending_since = candidate, t
        spaced = self.last_edge is None or t - self.last_edge >= LOCK_MIN_SPACING_S
        if t - self.pending_since >= LOCK_DWELL_S and spaced:
            self.last_edge = t; self.locked = candidate; self.pending = None
            return [('GEOMETRIC_LOCK_ENTER' if candidate else 'GEOMETRIC_LOCK_LOST', dict(time_s=t))]
        return []

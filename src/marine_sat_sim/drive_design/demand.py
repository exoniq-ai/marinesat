"""Torque / speed / current demand and tracking metrics from recorded simulation rows (MODELLED).

Channels used (all recorded by the existing scenario, never recomputed here):
  {az,el}_joint_required_torque_Nm   = M·qdd + bias + friction − wind  (what the drive had to supply)
  {az,el}_wind_torque_Nm, _base_disturbance_torque_Nm, _gravity_torque_Nm, _effective_inertia_kg_m2
  {az,el}_motor_current_A / _speed_rad_s / _torque_Nm / _voltage_V, _current_limit_active, _voltage_saturated,
  _limit_hit, pointing_error_deg, target/antenna az/el.
In a saturated run the recorded demand is the demand of the saturated trajectory (the dish sits
at a travel stop); the sizing therefore also reports the analytic wind-torque bound of the fixture.
Mechanism identity (coupled plant, RHS loads recorded with their own sign):
    M·qdd + Coriolis + friction = required + wind + gravity_RHS + base_RHS
so the inertial + friction residual is  required + wind + other  (NOT required − wind − other).
Start-up: the fixture starts aligned, unenergised and under the full steady wind at t = 0, so the
first samples are a step response (the drive catches a free-falling dish), not a tracking demand.
The samples t < SETTLE_S (ASSUMED window) are reported separately as `startup_peak_Nm` and
excluded from the tracking peak `required_peak_Nm`.
"""
from __future__ import annotations
import math
import numpy as np

AXES = ('az', 'el')
SETTLE_S = .3     # ASSUMED start-up settle window (s): fixture starts aligned, unenergised, under full wind at t = 0


def _col(rows, key, default=0.):
    return np.array([float(r.get(key, default) or 0.) for r in rows], float)


def _flags(rows, key):
    return np.array([bool(r.get(key, False)) for r in rows])


def _events(flags):
    """Number of OFF->ON transitions."""
    f = flags.astype(int)
    return int(np.sum(np.diff(f) > 0) + (1 if len(f) and f[0] else 0))


def axis_demand(rows, axis, ratio, settle_s=SETTLE_S):
    """Per-axis demand at the joint and at the motor (MODELLED from the run).

    `required_peak_Nm` is the TRACKING peak: max(recorded drive demand, recorded disturbance) over the
    samples with t ≥ settle_s (ASSUMED window, labelled) and outside travel-stop impacts.
    `startup_peak_Nm` is the global |max| of the recorded drive demand including t < settle_s."""
    req = _col(rows, f'{axis}_joint_required_torque_Nm'); wind = _col(rows, f'{axis}_wind_torque_Nm')
    base = _col(rows, f'{axis}_base_disturbance_torque_Nm'); grav = _col(rows, f'{axis}_gravity_torque_Nm')
    inertia = _col(rows, f'{axis}_effective_inertia_kg_m2'); speed_m = _col(rows, f'{axis}_motor_speed_rad_s')
    current = _col(rows, f'{axis}_motor_current_A'); mtorque = _col(rows, f'{axis}_motor_torque_Nm')
    joint_speed = speed_m/ratio; t = _col(rows, 'time_s')
    # Travel-stop impacts (projection) produce non-physical spikes in speed/acceleration: samples within
    # 0.1 s of a limit hit are excluded from the inertial / speed demand (flagged in the result).
    hit = _flags(rows, f'{axis}_limit_hit'); mask = np.ones(len(rows), bool)
    if hit.any() and len(t) > 1:
        dt = float(np.median(np.diff(t))); w = max(1, int(round(.1/dt)))
        idx = np.where(hit)[0]
        for k in idx:
            mask[max(0, k-w):k+w+1] = False
    if len(rows) > 4:
        dt = float(np.median(np.diff(t))); n = min(max(1, int(round(.1/dt))), len(rows))     # a run shorter than the 0.1 s kernel keeps its own length
        kernel = np.ones(n)/n; smooth = np.convolve(joint_speed, kernel, mode='same')
        qdd = np.gradient(smooth, t)
    else:
        qdd = np.zeros_like(joint_speed)
    inertial = inertia*qdd                      # inertia x smoothed joint acceleration (diagnostic estimate)
    other = base + grav                         # recorded modelled RHS loads other than wind (signed)
    residual = req + wind + other               # = M·qdd + Coriolis + friction (mechanism identity, see module docstring)
    rms = lambda v: float(np.sqrt(np.mean(np.square(v)))) if len(v) else 0.
    peak = lambda v: float(np.max(np.abs(v))) if len(v) else 0.
    valid = lambda v: v[mask] if mask.any() else v
    # Start-up window (ASSUMED): samples with t < settle_s are a step response of the unenergised, aligned
    # fixture under full wind; they are reported as startup_peak_Nm and excluded from the tracking peak.
    settled = (t >= settle_s) if len(t) else np.ones(0, bool)
    track_mask = mask & settled if (mask & settled).any() else mask
    track = lambda v: v[track_mask] if track_mask.any() else v
    after = lambda v: v[settled] if settled.any() else v       # disturbance is recorded at every sample (stops included)
    return dict(
        wind_peak_Nm=peak(wind), wind_rms_Nm=rms(wind), inertial_peak_Nm=peak(valid(inertial)), inertial_rms_Nm=rms(valid(inertial)),
        base_disturbance_peak_Nm=peak(base), gravity_peak_Nm=peak(grav), other_peak_Nm=peak(valid(other)), residual_peak_Nm=peak(track(residual)),
        # In a saturated run the drive torque recorded at a travel stop is NOT the tracking demand (the stop
        # reaction carries the rest); the disturbance that must be rejected (wind + other modelled loads, which
        # are recorded at every sample) therefore also bounds the required torque.
        required_peak_Nm=max(peak(track(req)), peak(after(wind + other))), required_rms_Nm=max(rms(track(req)), rms(after(wind + other))),
        recorded_drive_peak_Nm=peak(track(req)), disturbance_peak_Nm=peak(after(wind + other)),
        startup_peak_Nm=peak(req), settle_s=float(settle_s), settle_status='ASSUMED settle window (fixture starts aligned, unenergised, under full wind at t = 0)',
        startup_samples=int((~settled).sum()) if len(t) else 0,
        joint_speed_peak_rad_s=peak(valid(joint_speed)), motor_speed_peak_rad_s=peak(valid(speed_m)),
        excluded_samples=int((~mask).sum()),
        current_peak_A=peak(current), current_rms_A=rms(current), motor_torque_peak_Nm=peak(mtorque),
        current_limit_fraction=float(np.mean(_flags(rows, f'{axis}_current_limit_active'))) if rows else 0.,
        voltage_saturated_fraction=float(np.mean(_flags(rows, f'{axis}_voltage_saturated'))) if rows else 0.,
        travel_limit_fraction=float(np.mean(_flags(rows, f'{axis}_limit_hit'))) if rows else 0.,
        travel_limit_events=_events(_flags(rows, f'{axis}_limit_hit')), saturation_events=_events(_flags(rows, f'{axis}_current_limit_active')),
        effective_inertia_kg_m2=float(np.max(inertia)) if len(inertia) else None)


def tracking_metrics(rows):
    """Pointing / tracking metrics of a run (numbers only; PASS needs a user-defined criterion)."""
    err = _col(rows, 'pointing_error_deg'); t = _col(rows, 'time_s')
    daz = np.degrees(_col(rows, 'target_azimuth_rad') - _col(rows, 'antenna_azimuth_rad'))
    daz = (daz + 180.) % 360. - 180.
    del_ = np.degrees(_col(rows, 'target_elevation_rad') - _col(rows, 'antenna_elevation_rad'))
    sat = _flags(rows, 'az_current_limit_active') | _flags(rows, 'el_current_limit_active') | _flags(rows, 'az_voltage_saturated') | _flags(rows, 'el_voltage_saturated')
    limit = _flags(rows, 'az_limit_hit') | _flags(rows, 'el_limit_hit')
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.
    rms = lambda v: float(np.sqrt(np.mean(np.square(v)))) if len(v) else 0.
    return dict(samples=len(rows), duration_s=float(t[-1]) if len(t) else 0.,
                pointing_error_rms_deg=rms(err), pointing_error_peak_deg=float(np.max(err)) if len(err) else 0.,
                pointing_error_final_deg=float(err[-1]) if len(err) else 0.,
                az_tracking_error_rms_deg=rms(daz), az_tracking_error_peak_deg=float(np.max(np.abs(daz))) if len(daz) else 0.,
                el_tracking_error_rms_deg=rms(del_), el_tracking_error_peak_deg=float(np.max(np.abs(del_))) if len(del_) else 0.,
                saturation_fraction=float(np.mean(sat)) if len(sat) else 0., saturation_duration_s=float(np.sum(sat))*dt,
                saturation_events=_events(sat), travel_limit_events=_events(limit), travel_limit_fraction=float(np.mean(limit)) if len(limit) else 0.,
                current_peak_A=max(float(np.max(np.abs(_col(rows, f'{a}_motor_current_A')))) for a in AXES) if rows else 0.,
                current_rms_A=max(rms(_col(rows, f'{a}_motor_current_A')) for a in AXES) if rows else 0.,
                motor_torque_peak_Nm=max(float(np.max(np.abs(_col(rows, f'{a}_motor_torque_Nm')))) for a in AXES) if rows else 0.,
                motor_speed_peak_rad_s=max(float(np.max(np.abs(_col(rows, f'{a}_motor_speed_rad_s')))) for a in AXES) if rows else 0.,
                nan=bool(any(not math.isfinite(v) for v in err)))


def demand(rows, ratio=10., settle_s=SETTLE_S):
    return {axis: axis_demand(rows, axis, ratio, settle_s) for axis in AXES} | dict(tracking=tracking_metrics(rows))


def wind_torque_bound(speed_m_s, cd=.6, area_m2=1., rho=1.225, lever_m=math.hypot(.1, .2)):
    """Analytic STEADY-WIND bound of the fixture's wind torque about either axis for a still dish (DERIVED
    from the scenario DragLoad: F = ½ρCdAv², application point (0.1, 0, -0.2) m dish-fixed). The plant uses
    the relative air velocity (air − dish-point velocity), so the recorded torque can exceed this value when
    the dish moves against the wind: steady-wind bound (relative velocity excluded), not an upper bound."""
    force = .5*rho*cd*area_m2*speed_m_s**2
    return dict(force_N=force, torque_bound_Nm=force*lever_m, formula='T_still = ½·ρ·Cd·A·v²·|r|, |r| = 0.224 m', cd=cd, area_m2=area_m2, rho=rho, lever_m=lever_m,
                status='steady-wind bound (relative velocity excluded)')


def envelope(demands):
    """Design envelope: the maximum of each demand quantity over several evaluated runs."""
    keys = ('wind_peak_Nm', 'inertial_peak_Nm', 'residual_peak_Nm', 'base_disturbance_peak_Nm', 'gravity_peak_Nm', 'other_peak_Nm', 'required_peak_Nm',
            'required_rms_Nm', 'startup_peak_Nm', 'joint_speed_peak_rad_s', 'current_peak_A')
    out = {}
    for axis in AXES:
        out[axis] = {k: max(float(d[axis].get(k, 0.)) for d in demands) for k in keys}
        out[axis]['effective_inertia_kg_m2'] = max(float(d[axis]['effective_inertia_kg_m2'] or 0.) for d in demands)
    return out

"""ADVANCED ENGINEERING MODE — per-axis metrics and numerical-validity report (non-core).

* historical_numerical_validity(motor, dt): dt/τe of a MotorSpec under the HISTORICAL explicit RK4 (DESIGN §2.2-2.3).
  dt/τe > 1 -> 'NUMERICALLY INVALID UNDER HISTORICAL SOLVER' (used by the drive_design guard).
* ratio_from_rows_per_axis(rows): per-axis round(motor position / joint angle) (drive_design.ratio_from_rows takes one median
  over both axes, which is wrong when the ratios differ).
* axis_summary(rows, axis): current RMS, saturation fraction, speed-exceedance fraction.

CONSTANTS
  | name                  | value                         | status                                                         |
  | HISTORICAL_DT_S       | Project.dt_s (Literal 0.002)  | read from application/project.Project (the only executable dt)  |
  | MIN_ANGLE_RAD         | drive_design default .05      | same exclusion as drive_design.experiment.ratio_from_rows      |
  | INVALID_LABEL         | text                          | label (contract)                                               |
"""
from __future__ import annotations
import inspect
import numpy as np
from .motor_models import AUTO_RK4_THRESHOLD

INVALID_LABEL = 'NUMERICALLY INVALID UNDER HISTORICAL SOLVER'


def historical_dt():
    from marine_sat_sim.application.project import Project
    return float(Project.model_fields['dt_s'].default)


def historical_numerical_validity(motor, dt=None):
    """dict(valid, dt_over_tau_e, label). τe = L/R; UNKNOWN L -> not evaluable (motor not executable anyway)."""
    dt = historical_dt() if dt is None else float(dt)
    L, R = getattr(motor, 'L', None), getattr(motor, 'R', None)
    if not L or not R:
        return dict(valid=None, dt_over_tau_e=None, tau_e_s=None, label='τe UNKNOWN (L or R UNKNOWN): historical numerics not evaluable')
    ratio = dt/(L/R)
    if ratio > AUTO_RK4_THRESHOLD:
        return dict(valid=False, dt_over_tau_e=ratio, tau_e_s=L/R,
                    label=f'{INVALID_LABEL} (dt/τe = {ratio:.2f} > 1 with explicit RK4 at dt = {dt*1e3:g} ms; evaluate in ADVANCED ENGINEERING MODE)')
    return dict(valid=True, dt_over_tau_e=ratio, tau_e_s=L/R, label=f'numerically valid under the historical RK4 (dt/τe = {ratio:.2f} ≤ 1)')


def _min_angle():
    from marine_sat_sim.drive_design.experiment import ratio_from_rows
    return inspect.signature(ratio_from_rows).parameters['min_angle_rad'].default


def ratio_from_rows_per_axis(rows, min_angle_rad=None):
    lim = _min_angle() if min_angle_rad is None else min_angle_rad
    out = {}
    for axis, mk, jk in (('az', 'az_motor_position_rad', 'antenna_azimuth_rad'), ('el', 'el_motor_position_rad', 'antenna_elevation_rad')):
        vals = [float(r[mk])/float(r[jk]) for r in rows if r.get(mk) is not None and r.get(jk) is not None and abs(float(r[jk])) > lim]
        out[axis] = float(np.median(vals)) if vals else None
    return out


def axis_summary(rows, axis):
    i = np.array([float(r[f'{axis}_motor_current_A']) for r in rows])
    sat = np.array([bool(r.get(f'{axis}_current_limit_active')) or bool(r.get(f'{axis}_voltage_saturated')) for r in rows])
    spd = np.array([bool(r.get(f'{axis}_speed_exceeded', False)) for r in rows])
    return dict(current_rms_A=float(np.sqrt(np.mean(i**2))), current_peak_A=float(np.abs(i).max()), saturation_fraction=float(sat.mean()),
                speed_exceeded_fraction=float(spd.mean()))


def pointing_summary(rows):
    e = np.array([float(r['pointing_error_deg']) for r in rows])
    return dict(pointing_rms_deg=float(np.sqrt(np.mean(e**2))), pointing_peak_deg=float(np.abs(e).max()))

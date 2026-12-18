"""Qt-free wind status text for the Conditions toolbar (red team round 2: stale wind display).

The project can hold a wind direction override (scenario.wind_heading_rad) that differs from what the user has typed in
the speed / FROM spin boxes; the typed values act only after 'Apply wind'. The status label therefore always names the
ACTIVE (applied, next-run) wind and, when the spin boxes differ from it, says so explicitly as PENDING — NOT APPLIED.

Comparison resolution = the spin boxes' displayed precision (speed 1 decimal, FROM 0 decimals; gui/motion_ux.py), so a
difference that cannot be seen in the boxes is not reported. No physical constants.
"""
from __future__ import annotations

SPEED_DECIMALS = 1      # = wind_speed.setDecimals(1) in gui/motion_ux.py (display precision)
FROM_DECIMALS = 0       # = wind_from.setDecimals(0) in gui/motion_ux.py (display precision)


def applied_wind(project):
    """(speed m/s, FROM deg) the next run compiles: wind component speed + the direction override if present."""
    from marine_sat_sim.visualization.wind_instrument import wind_from_deg
    wind = next(c for c in project.graph.components if c.type == 'wind').parameters
    toward = project.experiment_overrides.get('scenario.wind_heading_rad', wind['direction'])
    return float(wind['speed']), float(wind_from_deg(toward)) % 360.


def _same_from(a, b):
    d = (round(a, FROM_DECIMALS) - round(b, FROM_DECIMALS)) % 360.
    return min(d, 360. - d) == 0.


def is_pending(applied, edited):
    (sa, fa), (se, fe) = applied, edited
    return round(sa, SPEED_DECIMALS) != round(se, SPEED_DECIMALS) or not _same_from(fa, fe)


def status_text(applied, edited=None):
    """' WIND ACTIVE x m/s FROM y° · PHYSICS ACTIVE ' plus ' · PENDING … — NOT APPLIED (click Apply wind)' when the boxes differ."""
    sa, fa = applied
    text = f' WIND ACTIVE {sa:.1f} m/s FROM {fa:.0f}° · PHYSICS ACTIVE '
    if edited is not None and is_pending(applied, edited):
        text += f'· PENDING {edited[0]:.1f} m/s FROM {edited[1] % 360.:.0f}° — NOT APPLIED (click Apply wind) '
    return text

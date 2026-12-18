"""Renderer-only satellite presentation. Never an orbit propagator.

Scientific ECEF/PEF metres stay in the scientific objects. This module copies
them into Unreal centimetres. Apparent sky distance is not a range.
"""
import math

GEO_IDENTITY = 'GENERIC_GEO_COMMUNICATIONS_SATELLITE_UNREAL_VISUAL_V1'
LEO_IDENTITY = 'GENERIC_LEO_COMMUNICATIONS_SATELLITE_UNREAL_VISUAL_V1'
GEO_ID = 'visual.satellite.generic-geo-communications-unreal-v1'
LEO_ID = 'visual.satellite.generic-leo-communications-unreal-v1'
IDS = (GEO_ID, LEO_ID)
CLASSIFICATION = ('GENERIC_VISUAL', 'NON_GEOMETRY_MATCHED', 'VISUAL_ONLY')
LOCAL_MODE = 'LOCAL_MARITIME_SKY'
OVERVIEW_MODE = 'EARTH_ORBIT_OVERVIEW'
FOCUS_MODE = 'SELECTED_SATELLITE_FOCUS'
MODES = (LOCAL_MODE, OVERVIEW_MODE, FOCUS_MODE)
# Renderer-only. These labels never enter the scientific state.
VISUAL_SCALE_MODE = 'EARTH_ORBIT_OVERVIEW'
NOT_TO_SCALE = True
SCHEMATIC_EARTH = 'SCHEMATIC_EARTH'
EARTH_CLASSIFICATION = ('VISUAL_ONLY', 'SCHEMATIC_EARTH', 'NOT_A_NAVIGATION_CHART')
# WGS-84 equatorial radius, metres. Used only as the renderer scale denominator.
WGS84_A_M = 6378137.0
# Overview Earth radius in Unreal centimetres. Not a scientific length.
EARTH_RADIUS_RENDER_CM = 20000.0
# Directional sky marker distance. DIRECTIONAL_SKY_REPRESENTATION, not range.
SKY_RADIUS_CM = 4500.0
# Lightweight markers beyond this count stay as points. Selected satellite is full mesh.
CONSTELLATION_FULL_MESH_LIMIT = 1
SAMPLE_LABEL = 'SCIENTIFIC_STATE_SAMPLED_VISUAL_TRAJECTORY'


def resolve(value):
    if value in (GEO_IDENTITY, GEO_ID):
        return GEO_ID
    if value in (LEO_IDENTITY, LEO_ID):
        return LEO_ID
    return GEO_ID


def resolve_mode(value):
    return value if value in MODES else LOCAL_MODE


def renderer_scale_cm_per_m(earth_radius_render_cm=EARTH_RADIUS_RENDER_CM):
    return float(earth_radius_render_cm) / WGS84_A_M


def renderer_cm_from_metres(position_m, earth_radius_render_cm=EARTH_RADIUS_RENDER_CM):
    """Copy a scientific metre vector into overview centimetres. Input is not written."""
    scale = renderer_scale_cm_per_m(earth_radius_render_cm)
    x, y, z = (float(position_m[0]), float(position_m[1]), float(position_m[2]))
    if not all(math.isfinite(v) for v in (x, y, z, scale)):
        raise ValueError('Nonfinite renderer mapping')
    return (x * scale, y * scale, z * scale)


def presentation_cm(position_m, mode):
    """Copy a scientific position into a presentation frame. The input is not written.

    EARTH_ORBIT_OVERVIEW compresses a GEO-class radius so Earth and the orbit
    fit one 70 degree frame. SELECTED_SATELLITE_FOCUS places the same direction
    near the limb. Both are NOT_TO_SCALE. LOCAL mode keeps the renderer scale.
    """
    copied = renderer_cm_from_metres(position_m)
    if mode not in (OVERVIEW_MODE, FOCUS_MODE):
        return copied
    length = math.sqrt(sum(value * value for value in copied))
    if length == 0.0 or not math.isfinite(length):
        raise ValueError('Nonfinite presentation position')
    direction = tuple(value / length for value in copied)
    if mode == FOCUS_MODE:
        shown = EARTH_RADIUS_RENDER_CM * 1.45
    elif length > EARTH_RADIUS_RENDER_CM * 3.0:
        shown = EARTH_RADIUS_RENDER_CM * 1.72
    else:
        shown = max(length, EARTH_RADIUS_RENDER_CM * 1.06)
    return tuple(component * shown for component in direction)


def ned_to_unreal_metres(vector_ned):
    """Visualization-only. x=north, y=east, z=-down. Does not write the input."""
    n, e, d = (float(vector_ned[0]), float(vector_ned[1]), float(vector_ned[2]))
    return (n, e, -d)


def sky_offset_cm(los_ned, radius_cm=SKY_RADIUS_CM):
    """Place a marker along an authoritative unit LOS. Radius is not range_m."""
    n, e, d = ned_to_unreal_metres(los_ned)
    length = math.sqrt(n * n + e * e + d * d)
    if length == 0 or not math.isfinite(length):
        raise ValueError('Zero LOS')
    gain = float(radius_cm) / length
    return (n * gain, e * gain, d * gain)


def display_number(value, unit):
    """Scientific numbers only. Missing values stay UNKNOWN, never zero."""
    if value is None:
        return 'UNKNOWN'
    try:
        number = float(value)
    except (TypeError, ValueError):
        return 'UNKNOWN'
    if not math.isfinite(number):
        return 'UNKNOWN'
    return f'{number:.4f} {unit}'


def pointing_error_label(pointing_error_rad):
    if pointing_error_rad is None:
        return 'POINTING ERROR UNKNOWN'
    try:
        number = float(pointing_error_rad)
    except (TypeError, ValueError):
        return 'POINTING ERROR UNKNOWN'
    if not math.isfinite(number):
        return 'POINTING ERROR UNKNOWN'
    return f'POINTING ERROR {math.degrees(number):.4f} deg'


def visibility_label(visible):
    if visible is True:
        return 'VISIBLE'
    if visible is False:
        return 'NOT_VISIBLE'
    return 'UNKNOWN'


def handover_labels(event, active_id, previous_id):
    """Copy a scientific handover decision. Does not choose a satellite."""
    event_name = event if event in ('NONE', 'ACQUISITION', 'LOSS', 'HANDOVER') else 'UNKNOWN'
    return dict(
        event=event_name,
        current=active_id if active_id else 'UNKNOWN',
        previous=previous_id if previous_id else 'UNKNOWN',
        source='SCIENTIFIC_HANDOVER_DECISION',
    )

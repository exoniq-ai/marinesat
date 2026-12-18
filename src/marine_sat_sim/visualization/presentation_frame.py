"""Presentation cameras and mount composition. Scientific state is not written."""
import math

from marine_sat_sim.visualization.antenna_unreal import MOUNTS_CM
from marine_sat_sim.visualization.satellite_runtime import (
    EARTH_RADIUS_RENDER_CM, FOCUS_MODE, OVERVIEW_MODE, presentation_cm,
)
from marine_sat_sim.visualization.vessel_runtime import IDS

# Rear-quarter offset and look point, centimetres. Yaw is applied later.
# The previous (-16000, -9000, 6500) view left the ship small in the frame.
# This one is a closer quarter view and stays world-upright.
# Lower and slightly closer than (-11000, -15500, 6200) so the waterline reads.
FOLLOW_OFFSET_CM = (-9000.0, -12800.0, 2600.0)
FOLLOW_FOCUS_CM = (200.0, 0.0, 420.0)
# Outboard of the mount so the deck cranes fall behind the camera.
ANTENNA_EXTERNAL_OFFSET_CM = (200.0, -1600.0, 140.0)
ANTENNA_EXTERNAL_FOCUS_CM = (0.0, 0.0, 40.0)
ANTENNA_ENGINEERING_OFFSET_CM = (500.0, -1900.0, 640.0)
ANTENNA_ENGINEERING_FOCUS_CM = (0.0, 0.0, 80.0)


def _rotate(vector, pitch_deg, yaw_deg, roll_deg):
    """Unreal FRotationMatrix. Pitch about Y, yaw about Z, roll about X."""
    pitch, yaw, roll = (math.radians(float(v)) for v in (pitch_deg, yaw_deg, roll_deg))
    sp, cp = math.sin(pitch), math.cos(pitch)
    sy, cy = math.sin(yaw), math.cos(yaw)
    sr, cr = math.sin(roll), math.cos(roll)
    m00, m01, m02 = cp * cy, cp * sy, sp
    m10 = sr * sp * cy - cr * sy
    m11 = sr * sp * sy + cr * cy
    m12 = -sr * cp
    m20 = -(cr * sp * cy + sr * sy)
    m21 = cy * sr - cr * sp * sy
    m22 = cr * cp
    x, y, z = (float(vector[0]), float(vector[1]), float(vector[2]))
    return (
        x * m00 + y * m10 + z * m20,
        x * m01 + y * m11 + z * m21,
        x * m02 + y * m12 + z * m22,
    )


def _add(a, b):
    return tuple(float(a[i]) + float(b[i]) for i in range(3))


def ned_to_unreal_cm(ned_m):
    north, east, down = (float(ned_m[0]), float(ned_m[1]), float(ned_m[2]))
    return (north * 100.0, east * 100.0, -down * 100.0)


def mount_local_cm(visual_vessel_id):
    return tuple(MOUNTS_CM.get(visual_vessel_id, MOUNTS_CM[IDS[2]]))


def mount_world_cm(vessel_location_cm, pitch_yaw_roll_deg, mount_local):
    """One vessel rotation. The mount offset is not rotated a second time."""
    pitch, yaw, roll = pitch_yaw_roll_deg
    return _add(vessel_location_cm, _rotate(mount_local, pitch, yaw, roll))


def antenna_point_world(vessel_location_cm, pitch_yaw_roll_deg, mount_local, azimuth_deg, elevation_deg, point_cm):
    """EL in the elevation frame, then AZ, then one vessel rotation."""
    pitched = _rotate(point_cm, elevation_deg, 0.0, 0.0)
    yawed = _rotate(pitched, 0.0, azimuth_deg, 0.0)
    return mount_world_cm(vessel_location_cm, pitch_yaw_roll_deg, _add(mount_local, yawed))


def follow_vessel_camera(vessel_location_cm, pitch_yaw_roll_deg):
    """Track vessel position and heading. Pitch and roll do not duck the lens."""
    _pitch, yaw, _roll = pitch_yaw_roll_deg
    level = (0.0, yaw, 0.0)
    return (
        mount_world_cm(vessel_location_cm, level, FOLLOW_OFFSET_CM),
        mount_world_cm(vessel_location_cm, level, FOLLOW_FOCUS_CM),
    )


def bounds_camera(center, extent, yaw_deg=0.0, view='VESSEL_OVERVIEW', horizontal_fov_deg=90.0, aspect=16/9):
    """Fit an active visual AABB, never the ocean or a hidden vessel.

    Uses a bounding sphere and the smaller frustum angle, with 15% margin.
    Inputs and outputs are presentation centimetres; no plant state is changed.
    """
    values = (*center, *extent, yaw_deg, horizontal_fov_deg, aspect)
    if not all(math.isfinite(float(v)) for v in values):
        raise ValueError('Non-finite camera bounds')
    if len(center) != 3 or len(extent) != 3 or min(extent) < 0 or max(extent) <= 0:
        raise ValueError('Empty or invalid vessel bounds')
    if not 1 < horizontal_fov_deg < 179 or aspect <= 0:
        raise ValueError('Invalid camera frustum')
    directions = {'VESSEL_OVERVIEW': (-1.0, -1.5, .65),
                  'VESSEL_ORBIT': (-1.0, -1.5, .65),
                  'BOW': (1.0, -.25, .3), 'STERN': (-1.0, -.25, .3)}
    if view not in directions:
        raise ValueError('Unknown bounds camera')
    horizontal = math.radians(horizontal_fov_deg) / 2
    vertical = math.atan(math.tan(horizontal) / aspect)
    radius = math.sqrt(sum(float(v)**2 for v in extent))
    distance = 1.15 * radius / math.sin(min(horizontal, vertical))
    direction = _normalize(_rotate(directions[view], 0, yaw_deg, 0))
    return _add(center, _scale(direction, distance)), tuple(center)


def antenna_camera(vessel_location_cm, pitch_yaw_roll_deg, mount_local, mode):
    if mode == 'ANTENNA_ENGINEERING':
        offset, focus = ANTENNA_ENGINEERING_OFFSET_CM, ANTENNA_ENGINEERING_FOCUS_CM
    else:
        offset, focus = ANTENNA_EXTERNAL_OFFSET_CM, ANTENNA_EXTERNAL_FOCUS_CM
    return (
        mount_world_cm(vessel_location_cm, pitch_yaw_roll_deg, _add(mount_local, offset)),
        mount_world_cm(vessel_location_cm, pitch_yaw_roll_deg, _add(mount_local, focus)),
    )


def _length(vector):
    return math.sqrt(sum(float(v) * float(v) for v in vector))


def _scale(vector, gain):
    return tuple(float(v) * float(gain) for v in vector)


def _normalize(vector):
    length = _length(vector) or 1.0
    return _scale(vector, 1.0 / length)


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _frame(position_m, mode):
    """Side and up axes for a presentation satellite. Scientific metres are only read."""
    sat = presentation_cm(position_m, mode)
    outward = _normalize(sat)
    side = (outward[1], -outward[0], 0.0)
    if _length(side) < 1e-6:
        side = (0.0, 1.0, 0.0)
    side = _normalize(side)
    return sat, side, _normalize(_cross(side, outward))


def earth_overview_camera(position_m):
    """EARTH_ORBIT_OVERVIEW. NOT_TO_SCALE. Earth near half the 70 degree frame."""
    sat, side, up = _frame(position_m, OVERVIEW_MODE)
    # About half the 70 degree frame. A fraction of the presented satellite
    # position keeps GEO and LEO framings distinct without moving science.
    distance = EARTH_RADIUS_RENDER_CM / math.sin(math.radians(16.8))
    look = _scale(sat, 0.32)
    location = _add(look, _add(_scale(side, distance * 0.82), _scale(up, distance * 0.16)))
    return location, look


def space_system_camera(position_m):
    """Wider presentation of Earth, orbit, and the selected satellite. NOT_TO_SCALE."""
    sat, side, up = _frame(position_m, OVERVIEW_MODE)
    distance = EARTH_RADIUS_RENDER_CM / math.sin(math.radians(14.2))
    look = _scale(sat, 0.36)
    location = _add(look, _add(_scale(side, distance * 0.78), _scale(up, distance * 0.18)))
    return location, look


def _focus_rig(position_m, side_cm, out_cm, up_cm, toward_earth):
    """Renderer camera. The scientific position tuple is only read."""
    sat, side, up = _frame(position_m, FOCUS_MODE)
    outward = _normalize(sat)
    location = _add(sat, _add(_scale(side, side_cm), _add(_scale(outward, out_cm), _scale(up, up_cm))))
    to_sat = tuple(sat[i] - location[i] for i in range(3))
    to_earth = tuple(-location[i] for i in range(3))
    mix = _add(
        _scale(_normalize(to_sat), 1.0 - toward_earth),
        _scale(_normalize(to_earth), toward_earth),
    )
    return location, _add(location, _scale(_normalize(mix), 8000.0))


def satellite_focus_camera(position_m):
    """SELECTED_SATELLITE_FOCUS. NOT_TO_SCALE. Craft beside the limb."""
    return _focus_rig(position_m, 6400.0, 2800.0, 1600.0, 0.14)


def satellite_close_camera(position_m):
    """Closer presentation of the generic craft. NOT_TO_SCALE. Scientific range is unchanged."""
    return _focus_rig(position_m, 3900.0, 1700.0, 980.0, 0.08)

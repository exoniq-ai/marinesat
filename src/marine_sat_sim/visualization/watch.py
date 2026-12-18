"""R4 watch presentation. VISUAL ONLY. Not hydrodynamic input.

Camera poses, the sea contract, and the HUD are derived from the recorded
row and the visual descriptor. Nothing here is written back into a
SimulationFrame, a CSV, or the scientific fingerprint.
"""
from __future__ import annotations
import math
import numpy as np

PRODUCT_CAMERAS = ('FOLLOW', 'BOW', 'STERN', 'ANTENNA', 'ENGINEERING', 'FREE')
HUD_MODES = ('MINIMAL', 'ENGINEERING', 'FULL', 'PAPER')
SEA_CLASSIFICATION = 'VISUAL ONLY — NOT HYDRODYNAMIC INPUT'

# Look-at points in the same frame as the matching descriptor eye anchor.
# FOLLOW is a world offset and is not rotated with the vessel.
LOOK_LOCAL = {
    'FOLLOW': (0.0, 4.2, 0.0),
    'BOW': (6.0, 3.0, 0.0),
    'STERN': (-9.5, 3.4, -1.6),
    'ANTENNA': None,
    'ENGINEERING': (0.0, 3.5, 0.0),
}
FIELD_OF_VIEW = {'FOLLOW': 34.0, 'BOW': 42.0, 'STERN': 38.0, 'ANTENNA': 36.0, 'ENGINEERING': 32.0, 'FREE': 42.0}
_ALIASES = {
    'Follow Vessel': 'FOLLOW', 'Follow': 'FOLLOW', 'Maritime': 'FOLLOW',
    'Bow': 'BOW', 'Fit Vessel': 'ENGINEERING',
    'Stern': 'STERN',
    'Antenna Close-Up': 'ANTENNA', 'Antenna': 'ANTENNA', 'Antenna Inspection': 'ANTENNA',
    'Engineering Overview': 'ENGINEERING', 'Engineering': 'ENGINEERING',
    'Perspective': 'FREE', 'Orbit / Pan / Zoom': 'FREE', 'Vessel Perspective': 'FREE',
}


def canonical_quality(name: str) -> str:
    """STANDARD is the P2200 acceptance preset. It uses the existing MEDIUM mesh."""
    return {'STANDARD': 'MEDIUM', 'MEDIUM': 'MEDIUM', 'LOW': 'LOW', 'HIGH': 'HIGH'}.get(str(name), 'MEDIUM')


def visual_sea_state(hs_m, tp_s, heading_rad, time_s, vessel_speed_m_s=0.0, quality_level='STANDARD') -> dict:
    """Presentation sea. VISUAL ONLY. NOT HYDRODYNAMIC INPUT.

    Amplitude and wavelength are a display mapping of the recorded Hs and Tp.
    They are not forces and they are not written into the solver.
    """
    hs = float(hs_m)
    tp_in = float(tp_s)
    heading = float(heading_rad)
    if not math.isfinite(hs) or not math.isfinite(tp_in) or not math.isfinite(heading):
        raise ValueError('Non-finite visual sea value')
    hs = max(0.0, hs)
    tp = tp_in if tp_in > 0.0 else 7.0
    return {
        'time_s': float(time_s),
        'hs_visual_m': hs,
        'tp_visual_s': tp,
        'heading_rad': heading,
        'vessel_speed_m_s': float(vessel_speed_m_s or 0.0),
        'quality_level': canonical_quality(quality_level),
        'amplitude_m': 0.0 if hs == 0.0 else hs * 0.5,
        'wavelength_m': 1.56 * tp * tp,
        'classification': SEA_CLASSIFICATION,
    }


def normalize_camera(name: str | None) -> str:
    if name in PRODUCT_CAMERAS:
        return name
    return _ALIASES.get(name or '', 'FOLLOW')


def _rotate(quaternion, vector):
    w, x, y, z = [float(v) for v in quaternion]
    q = np.array([x, y, z], dtype=float)
    v = np.asarray(vector, dtype=float)
    t = 2.0 * np.cross(q, v)
    return v + w * t + np.cross(q, t)


def _qt_look(pitch_deg, yaw_deg):
    """Qt Quick 3D camera look direction for euler (pitch, yaw, 0). Looks along -Z."""
    pitch, yaw = math.radians(pitch_deg), math.radians(yaw_deg)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    quat = (cy * cp, cy * sp, sy * cp, -sy * sp)
    return _rotate(quat, (0.0, 0.0, -1.0))


def aim_euler(eye, target) -> tuple[float, float]:
    """Pitch and yaw, degrees, so a Qt camera at eye looks at target.

    Matches Qt's fromEulerAngles with roll 0: look = (-sin(yaw) cos(pitch), sin(pitch), -cos(yaw) cos(pitch)).
    """
    direction = np.asarray(target, dtype=float) - np.asarray(eye, dtype=float)
    norm = float(np.linalg.norm(direction))
    if norm < 1e-6:
        return 0.0, 0.0
    direction /= norm
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, float(direction[1])))))
    yaw = math.degrees(math.atan2(-float(direction[0]), -float(direction[2])))
    return pitch, yaw


DISTANCE_MIN = 4.0
DISTANCE_MAX = 140.0
PITCH_MIN = -80.0
PITCH_MAX = 75.0


def clamp_orbit(pitch_deg, distance_m) -> tuple[float, float]:
    pitch = min(PITCH_MAX, max(PITCH_MIN, float(pitch_deg)))
    distance = min(DISTANCE_MAX, max(DISTANCE_MIN, float(distance_m)))
    if not math.isfinite(pitch) or not math.isfinite(distance):
        raise ValueError('Non-finite orbit')
    return pitch, distance


def preset_orbit(name, vessel_position, vessel_quaternion, mount, anchors: dict) -> dict:
    """Orbit seed for a preset. The seed is applied once, not on every frame."""
    camera = normalize_camera(name)
    if camera == 'FREE':
        return {'camera': 'FREE', 'apply': False}
    placed = camera_pose(camera, vessel_position, vessel_quaternion, mount, anchors)
    key = 'CAMERA_' + camera
    eye_local = np.asarray(anchors[key], dtype=float)
    if camera == 'ANTENNA':
        look_local = np.asarray(mount, dtype=float) + np.array([0.3, 1.3, 0.0])
    else:
        look_local = np.asarray(LOOK_LOCAL[camera], dtype=float)
    origin = np.asarray(vessel_position, dtype=float)
    if camera == 'FOLLOW':
        look = origin + look_local
    else:
        look = origin + _rotate(vessel_quaternion, look_local)
    eye = np.asarray(placed['position'], dtype=float)
    pitch, yaw = aim_euler(eye, look)
    pitch, distance = clamp_orbit(pitch, float(np.linalg.norm(eye - look)))
    offset = look - origin
    return {
        'camera': camera, 'apply': True,
        'yaw': float(yaw), 'pitch': float(pitch), 'distance': float(distance),
        'focus_offset': [float(v) for v in offset],
    }


class OrbitAuthority:
    """Presentation orbit. Vessel motion moves the focus. It does not rewrite the user's angles."""

    def __init__(self):
        self.camera = 'FOLLOW'
        self.serial = 0
        self.seed_pending = False
        self.yaw = 40.0
        self.pitch = -18.0
        self.distance = 48.0
        self.focus_offset = [0.0, 4.2, 0.0]
        self.free_focus = None

    def select(self, name, vessel_position, vessel_quaternion, mount, anchors):
        self.camera = normalize_camera(name)
        origin = [float(v) for v in vessel_position]
        if self.camera == 'FREE':
            self.free_focus = [a + b for a, b in zip(origin, self.focus_offset)]
            self.seed_pending = False
            return
        seed = preset_orbit(self.camera, origin, vessel_quaternion, mount, anchors)
        self.yaw = seed['yaw']
        self.pitch = seed['pitch']
        self.distance = seed['distance']
        self.focus_offset = seed['focus_offset']
        self.free_focus = None
        self.serial += 1
        self.seed_pending = True

    def frame_focus(self, vessel_position) -> list[float]:
        if self.camera == 'FREE':
            if self.free_focus is None:
                self.free_focus = [float(v) for v in vessel_position]
            return list(self.free_focus)
        return [float(a) + float(b) for a, b in zip(vessel_position, self.focus_offset)]

    def orbit(self, yaw_delta_deg, pitch_delta_deg, distance_factor=1.0):
        self.yaw = float(self.yaw + yaw_delta_deg)
        self.pitch, self.distance = clamp_orbit(self.pitch + pitch_delta_deg, self.distance * distance_factor)

    def pan(self, dx_m, dy_m):
        if self.camera == 'FREE' and self.free_focus is not None:
            self.free_focus[0] += float(dx_m)
            self.free_focus[1] += float(dy_m)
            return
        self.focus_offset[0] += float(dx_m)
        self.focus_offset[1] += float(dy_m)

    def consume_seed(self) -> dict:
        pending = self.seed_pending
        self.seed_pending = False
        return {
            'view_serial': self.serial,
            'apply_orbit_seed': pending,
            'orbit_yaw': self.yaw,
            'orbit_pitch': self.pitch,
            'orbit_distance': self.distance,
        }


def camera_pose(name, vessel_position, vessel_quaternion, mount, anchors: dict) -> dict:
    """World pose for a product camera. FREE is not an authored anchor."""
    camera = normalize_camera(name)
    if camera == 'FREE':
        return {'camera': 'FREE', 'authored': False, 'fov': FIELD_OF_VIEW['FREE']}
    key = 'CAMERA_' + camera
    if key not in anchors:
        raise KeyError(key)
    eye_local = np.asarray(anchors[key], dtype=float)
    if camera == 'ANTENNA':
        look_local = np.asarray(mount, dtype=float) + np.array([0.3, 1.3, 0.0])
    else:
        look_local = np.asarray(LOOK_LOCAL[camera], dtype=float)
    origin = np.asarray(vessel_position, dtype=float)
    if camera == 'FOLLOW':
        eye = origin + eye_local
        look = origin + look_local
    else:
        eye = origin + _rotate(vessel_quaternion, eye_local)
        look = origin + _rotate(vessel_quaternion, look_local)
    pitch, yaw = aim_euler(eye, look)
    pose = {
        'camera': camera, 'authored': True,
        'position': [float(v) for v in eye],
        'euler': [float(pitch), float(yaw), 0.0],
        'fov': FIELD_OF_VIEW[camera],
    }
    if not all(math.isfinite(v) for v in pose['position'] + pose['euler']):
        raise ValueError('Non-finite camera pose')
    return pose


def hud_readout(row: dict, camera: str, sea: dict, mode: str, run_state: str, vessel: str = 'Research Vessel II') -> dict:
    """Degrees for the watch HUD. The scientific row stays in radians."""
    def deg(key):
        return float(np.rad2deg(float(row[key])))
    mode = mode if mode in HUD_MODES else 'ENGINEERING'
    fields = {
        'mode': mode,
        'run_state': str(run_state),
        'camera': normalize_camera(camera),
        'time_s': float(row['time_s']),
        'roll_deg': deg('vessel_roll_rad'),
        'pitch_deg': deg('vessel_pitch_rad'),
        'yaw_deg': deg('vessel_yaw_rad') % 360.0,   # display convention HDG 0-360; the data row keeps the unwrapped yaw
        'azimuth_deg': deg('antenna_azimuth_rad'),
        'elevation_deg': deg('antenna_elevation_rad'),
        'pointing_error_deg': float(row.get('pointing_error_deg', 0.0)),
        'hs_m': float(sea['hs_visual_m']),
        'tp_s': float(sea['tp_visual_s']),
        'identity': f'{vessel} · synthetic 6DOF fixture · NOT MATCHED',
        'sea_class': SEA_CLASSIFICATION,
    }
    if mode == 'MINIMAL':
        line = f"t {fields['time_s']:.2f} s   {fields['run_state']}   {fields['camera']}   NOT MATCHED"
    elif mode == 'PAPER':
        line = f'{vessel} · NOT MATCHED · synthetic fixture, not this hull'
    elif mode == 'FULL':
        line = (
            f"t {fields['time_s']:.2f} s  {fields['run_state']}  {fields['camera']}\n"
            f"R {fields['roll_deg']:.1f}°  P {fields['pitch_deg']:.1f}°  Y {fields['yaw_deg']:.1f}°\n"
            f"AZ {fields['azimuth_deg']:.1f}°  EL {fields['elevation_deg']:.1f}°  err {fields['pointing_error_deg']:.3f}°\n"
            f"Hs {fields['hs_m']:.2f} m  Tp {fields['tp_s']:.1f} s\n"
            f"{fields['identity']}\n{fields['sea_class']}"
        )
    else:
        line = (
            f"t {fields['time_s']:.2f} s   {fields['run_state']}   {fields['camera']}\n"
            f"R {fields['roll_deg']:.1f}°   P {fields['pitch_deg']:.1f}°   Y {fields['yaw_deg']:.1f}°   "
            f"AZ {fields['azimuth_deg']:.1f}°   EL {fields['elevation_deg']:.1f}°   err {fields['pointing_error_deg']:.3f}°\n"
            f"Hs {fields['hs_m']:.2f} m   Tp {fields['tp_s']:.1f} s   NOT MATCHED"
        )
    fields['text'] = line
    return fields


def watch_health(*, qt_renderer=True, mesh_loaded=False, texture_groups=0, mount_found=False,
                 anchors_ok=False, ocean_active=False, frame_received=False, az_el_received=False,
                 hud_active=False, replay_valid=True, performance_measured=False, unreal_required=False) -> dict:
    """UNKNOWN is not a status here. Missing evidence stays NOT TESTED or FAIL."""
    def flag(ok, fail_status='FAIL'):
        return 'PASS' if ok else fail_status
    return {
        'qt_renderer_available': flag(bool(qt_renderer)),
        'visual_asset_loaded': flag(bool(mesh_loaded)),
        'texture_groups_loaded': 'PASS' if texture_groups >= 51 else ('WARNING' if texture_groups else 'FAIL'),
        'antenna_mount_found': flag(bool(mount_found)),
        'camera_anchors_valid': flag(bool(anchors_ok)),
        'ocean_visual_active': flag(bool(ocean_active)),
        'simulation_frame_received': 'PASS' if frame_received else 'NOT TESTED',
        'actual_az_el_received': 'PASS' if az_el_received else 'NOT TESTED',
        'hud_binding_active': flag(bool(hud_active)),
        'replay_source_valid': 'PASS' if replay_valid else 'NOT TESTED',
        'renderer_performance_measured': 'PASS' if performance_measured else 'NOT TESTED',
        'unreal_required': 'NOT APPLICABLE' if not unreal_required else 'FAIL',
    }


def frame_metrics(timestamps) -> dict:
    """FPS from real frame timestamps. Does not invent a rate."""
    stamps = [float(t) for t in timestamps]
    if len(stamps) < 3:
        return {'measured': False, 'samples': len(stamps), 'reason': 'fewer than 3 frames'}
    dt = np.diff(stamps)
    dt = dt[dt > 0]
    if len(dt) < 2:
        return {'measured': False, 'samples': len(stamps), 'reason': 'no positive frame intervals'}
    return {
        'measured': True,
        'samples': int(len(dt)),
        'duration_s': float(stamps[-1] - stamps[0]),
        'average_fps': float(1.0 / np.mean(dt)),
        'median_frame_s': float(np.median(dt)),
        'p95_frame_s': float(np.percentile(dt, 95)),
        'method': 'intervals between recorded frame timestamps',
    }

"""Presentation-only antenna routing; standard library, safe in Unreal Python.

Dimensions and mounts are illustrative, NEVER inputs to dynamics or RF.
Positive AZ turns +X towards +Y; positive EL raises +X towards +Z in Unreal.
The parent is the existing authoritative vessel root, not desired LOS.
"""
import math
import threading
from .vessel_runtime import resolve as resolve_vessel, IDS as VESSELS

IDENTITY = 'GENERIC_MARITIME_STABILIZED_VSAT_UNREAL_VISUAL_V1'
NEW_ID = 'visual.antenna.generic-maritime-stabilized-vsat-unreal-v1'
LEGACY_ID = 'visual.antenna.generic-maritime-stabilized-v2'
IDS = (LEGACY_ID, NEW_ID)


def resolve(value):
    if value == IDENTITY:
        return NEW_ID
    return value if isinstance(value, str) and value in IDS else LEGACY_ID


def stage_degrees(azimuth_deg, elevation_deg):
    """Presentation mapping only. Positive AZ yaws +X toward +Y; positive EL pitches +X toward +Z."""
    az, el = float(azimuth_deg), float(elevation_deg)
    if not (math.isfinite(az) and math.isfinite(el)):
        raise ValueError('Nonfinite presentation angle')
    return dict(AZIMUTH_STAGE=dict(pitch_deg=0., yaw_deg=az, roll_deg=0.),
                ELEVATION_STAGE=dict(pitch_deg=el, yaw_deg=0., roll_deg=0.))


def angles(message):
    if message.get('schema_version') != 1:
        raise ValueError('Unsupported bridge schema')
    antenna = message['antenna']
    if antenna.get('drives') != 'actual_plant':
        raise ValueError('Only actual plant AZ/EL may drive the visual')
    # Radians are the authoritative schema-1 channels. Display degrees are
    # accepted only for old receiver-only payloads without radians.
    values = tuple(math.degrees(float(antenna[k+'_rad'])) if k+'_rad' in antenna
                   else float(antenna[k+'_deg']) for k in ('azimuth', 'elevation'))
    if not all(math.isfinite(v) for v in values):
        raise ValueError('Nonfinite actual antenna angle')
    return values


class AntennaVisualManager:
    def __init__(self, backend):
        self.backend = backend
        self.thread = threading.get_ident()
        self.active = None
        self.switch_count = 0
        self.last = None
        backend.prepare()

    def apply(self, message):
        if threading.get_ident() != self.thread:
            raise RuntimeError('Antenna mutation requires owning game/editor thread')
        az, el = angles(message)
        scene = message.get('scene', {})
        radome = scene.get('radome_visible', True)
        if not isinstance(radome, bool):
            raise ValueError('radome_visible must be boolean')
        selected = resolve(scene.get('visual_antenna_asset_id'))
        vessel = resolve_vessel(scene.get('visual_vessel_asset_id'))
        if selected != self.active:
            self.backend.activate(selected)
            self.active = selected
            self.switch_count += 1
        self.backend.mount(vessel)
        self.backend.pose(**stage_degrees(az, el))
        self.backend.radome(radome)
        if hasattr(self.backend,'component_bindings'):
            self.backend.component_bindings(message.get('component_visual_bindings',{}))
        if hasattr(self.backend,'select_component'):
            self.backend.select_component((message.get('component_selection') or {}).get('component_id'))
        self.last = dict(asset=selected, vessel=vessel, azimuth_deg=az,
                         elevation_deg=el, radome_visible=radome)
        return selected

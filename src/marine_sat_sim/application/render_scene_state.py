"""Renderer-neutral presentation state. Never a physics owner.

Visual Vessel / Antenna Visual remain independent of VesselDefinition,
HydrodynamicModel, AntennaDynamics, Controller, and RF models.

NEXT-7.0 Unreal visualization consumes the same state through a versioned
localhost bridge. Unreal must not become the scientific authority.
"""
from __future__ import annotations
from datetime import datetime, timezone
from typing import Any
import numpy as np

SCHEMA_VERSION = 1
BRIDGE_HOST = '127.0.0.1'
BRIDGE_PORT = 17890
REPLAY_LABEL = 'MARINESAT_REFERENCE_REPLAY'

UNITS = dict(
    length='m',
    time='s',
    angle='rad',
    angle_display='deg',
    linear_velocity='m/s',
    angular_velocity='rad/s',
    significant_wave_height='m',
    peak_period='s',
)

FRAMES = dict(
    vessel_position='NED metres; origin at the illustrated waterline',
    vessel_orientation='intrinsic roll,pitch,yaw radians, body to NED',
    antenna_azimuth='radians about vessel up; actual plant antenna_azimuth_rad',
    antenna_elevation='radians; actual plant antenna_elevation_rad, not required LOS',
    required_los='unit vector NED (body LOS rotated by vessel roll/pitch/yaw); required pointing, visualization overlay only',
    actual_boresight='unit vector NED (body boresight rotated by vessel attitude); plant boresight from actual AZ/EL',
    tracking_origin='legacy Unreal client draws LOS/boresight from ANTENNA_MOUNT_ROOT (pedestal base), not the aperture',
    unreal_z_up='Unreal conversion is visualization-only: x=north, y=east, z=-down',
)


CAMERAS = (
    'ENGINEERING_OVERVIEW',
    'PORT_QUARTER',
    'STARBOARD_QUARTER',
    'TRUE_WATERLINE',
    'BOW_WAKE',
    'ANTENNA_CLOSEUP',
    'ANTENNA_REAR_MECHANISM',
    'ANTENNA_ENGINEERING',
    'ANTENNA_RADOME',
    'TRACKING_VIEW',
    'TRACKING',
    'TOP_DECK',
)

CAMERA_PRESETS = {
    'ENGINEERING_OVERVIEW': dict(yaw=42., pitch=-12., distance=16.2, focus=(0., 1.55, 0.)),
    'PORT_QUARTER': dict(yaw=148., pitch=-14., distance=19.5, focus=(0., 1.55, 0.)),
    'STARBOARD_QUARTER': dict(yaw=32., pitch=-14., distance=19.5, focus=(0., 1.55, 0.)),
    'TRUE_WATERLINE': dict(yaw=58., pitch=-7., distance=6.8, focus=(0.6, 0.04, 0.35)),
    'BOW_WAKE': dict(yaw=36., pitch=-28., distance=20.5, focus=(0., 1.2, 0.)),
    'ANTENNA_ENGINEERING': dict(yaw=-52., pitch=-16., distance=4.2, focus=(0., 5.05, 0.)),
    'ANTENNA_CLOSEUP': dict(yaw=-55., pitch=-18., distance=3.4, focus=(0., 5.55, 0.)),
    'ANTENNA_REAR_MECHANISM': dict(yaw=25., pitch=-12., distance=2.7, focus=(0., 5.55, 0.)),
    'ANTENNA_RADOME': dict(yaw=-36., pitch=-22., distance=4.8, focus=(0., 5.05, 0.)),
    'TRACKING': dict(yaw=-28., pitch=-24., distance=6.6, focus=(0., 5.05, 0.)),
    'TRACKING_VIEW': dict(yaw=-28., pitch=-24., distance=6.6, focus=(0., 5.05, 0.)),
    'TOP_DECK': dict(yaw=18., pitch=-78., distance=22., focus=(0., 2.4, 0.)),
}


def from_simulation_row(row: dict[str, Any], **overrides: Any) -> dict[str, Any]:
    """Map a physics row into presentation state. Does not mutate the row."""
    from marine_sat_sim.math.rotations import Rz, Ry, euler_rotation
    az = float(row['antenna_azimuth_rad'])
    el = float(row['antenna_elevation_rad'])
    # AZ/EL (actual and target) are pedestal/body-frame angles. Rotate by the vessel attitude
    # (body -> NED, same helper as the Qt path in visualization/antenna_reference.py) so the
    # stored vectors are really NED, as FRAMES declares. Body vectors stay available too.
    roll, pitch, yaw = (float(row['vessel_roll_rad']), float(row['vessel_pitch_rad']), float(row['vessel_yaw_rad']))
    vessel = euler_rotation(roll, pitch, yaw)
    bore_body = Rz(az) @ Ry(el) @ np.array([1., 0., 0.])
    los_body = Rz(float(row['target_azimuth_rad'])) @ Ry(float(row['target_elevation_rad'])) @ np.array([1., 0., 0.])
    bore = vessel @ bore_body
    los = vessel @ los_body
    state = default_render_scene_state()
    state.update(
        simulation_time_s=float(row.get('time_s', 0.)),
        vessel_position_ned=(
            float(row['vessel_surge_m']), float(row['vessel_sway_m']), float(row['vessel_heave_m'])),
        vessel_orientation_rad=(
            float(row['vessel_roll_rad']), float(row['vessel_pitch_rad']), float(row['vessel_yaw_rad'])),
        antenna_azimuth_rad=az,
        antenna_elevation_rad=el,
        required_los_ned=tuple(float(x) for x in los),
        actual_boresight_ned=tuple(float(x) for x in bore),
        required_los_body=tuple(float(x) for x in los_body),
        actual_boresight_body=tuple(float(x) for x in bore_body),
        # The legacy Unreal client draws both lines from the ANTENNA_MOUNT_ROOT actor
        # (pedestal base), not from the dish aperture (visualization/satellite_unreal.py).
        origin='ANTENNA_MOUNT_ROOT (not aperture) — legacy renderer',
        pointing_error_rad=float(row.get('pointing_error_rad', 0.)),
    )
    if all(k in row for k in ('vessel_u_m_s', 'vessel_v_m_s', 'vessel_w_m_s')):
        state['vessel_linear_velocity_ned'] = (
            float(row['vessel_u_m_s']), float(row['vessel_v_m_s']), float(row['vessel_w_m_s']))
    if all(k in row for k in ('vessel_p_rad_s', 'vessel_q_rad_s', 'vessel_r_rad_s')):
        state['vessel_angular_velocity_rad_s'] = (
            float(row['vessel_p_rad_s']), float(row['vessel_q_rad_s']), float(row['vessel_r_rad_s']))
    state.update(overrides)
    return state


def default_render_scene_state() -> dict[str, Any]:
    return dict(
        simulation_time_s=1.35,
        vessel_position_ned=(0., 0., 0.),
        vessel_orientation_rad=(0., 0., 0.),
        vessel_linear_velocity_ned=(2.6, 0., 0.),
        vessel_angular_velocity_rad_s=(0., 0., 0.),
        antenna_azimuth_rad=2.793,
        antenna_elevation_rad=0.811,
        required_los_ned=(0.42, 0.18, 0.89),
        actual_boresight_ned=(0.40, 0.16, 0.90),
        ocean_hs_m=1.0,
        ocean_tp_s=7.0,
        ocean_heading_rad=0.0,
        visual_seed=17,
        camera='ENGINEERING_OVERVIEW',
        lighting='DAY_CLEAR',
        wake_speed_m_s=2.6,
        radome_visible=True,
        overlays=True,
        visual_vessel_id='visual.vessel.generic-research-v3',
        visual_antenna_id='visual.antenna.generic-maritime-stabilized-v2',
        visual_ocean_id='visual.ocean.parameter-linked-jonswap',
        pointing_error_rad=0.0,
        experiment_id=REPLAY_LABEL,
        physical_vessel_id='SYNTHETIC_oscillator_fixture',
        hydrodynamic_model_id='SYNTHETIC_exponential_oscillators',
        antenna_dynamics_id='actual_plant_antenna_azimuth_rad',
        orbit_mode='GEO',
        environment_id='DAY_CLEAR',
    )


def state_fingerprint(state: dict[str, Any]) -> dict[str, Any]:
    """Comparable presentation inputs. Pixels are allowed to differ across renderers."""
    keys = (
        'simulation_time_s', 'vessel_position_ned', 'vessel_orientation_rad',
        'antenna_azimuth_rad', 'antenna_elevation_rad', 'required_los_ned',
        'actual_boresight_ned', 'ocean_hs_m', 'ocean_tp_s', 'ocean_heading_rad',
        'visual_seed', 'visual_vessel_id', 'visual_antenna_id', 'visual_ocean_id',
        'wake_speed_m_s', 'lighting',
    )
    return {k: state[k] for k in keys if k in state}


def _tuple3(value) -> tuple[float, float, float]:
    seq = tuple(float(x) for x in value)
    if len(seq) != 3:
        raise ValueError('expected 3-vector')
    return seq


def to_bridge_message(state: dict[str, Any], sequence: int = 0, **meta: Any) -> dict[str, Any]:
    """Versioned localhost payload. Does not mutate scientific rows."""
    roll, pitch, yaw = _tuple3(state['vessel_orientation_rad'])
    az = float(state['antenna_azimuth_rad'])
    el = float(state['antenna_elevation_rad'])
    err = float(state.get('pointing_error_rad', 0.))
    message = dict(
        schema_version=SCHEMA_VERSION,
        timestamp_unix_s=datetime.now(timezone.utc).timestamp(),
        sequence=int(sequence),
        simulation_time_s=float(state['simulation_time_s']),
        replay_label=str(state.get('experiment_id', REPLAY_LABEL)),
        units=dict(UNITS),
        frames=dict(FRAMES),
        vessel=dict(
            position_ned_m=_tuple3(state['vessel_position_ned']),
            roll_rad=roll, pitch_rad=pitch, yaw_rad=yaw,
            roll_deg=float(np.rad2deg(roll)), pitch_deg=float(np.rad2deg(pitch)),
            yaw_deg=float(np.rad2deg(yaw)),
            linear_velocity_ned_m_s=_tuple3(state.get('vessel_linear_velocity_ned', (0., 0., 0.))),
            angular_velocity_rad_s=_tuple3(state.get('vessel_angular_velocity_rad_s', (0., 0., 0.))),
        ),
        antenna=dict(
            azimuth_rad=az, elevation_rad=el,
            azimuth_deg=float(np.rad2deg(az)), elevation_deg=float(np.rad2deg(el)),
            drives='actual_plant',
        ),
        tracking=dict(
            required_los_ned=_tuple3(state['required_los_ned']),
            actual_boresight_ned=_tuple3(state['actual_boresight_ned']),
            pointing_error_rad=err,
            pointing_error_deg=float(np.rad2deg(err)),
            origin=str(state.get('origin', 'ANTENNA_MOUNT_ROOT (not aperture) — legacy renderer')),
        ),
        ocean_visual=dict(
            Hs_m=float(state['ocean_hs_m']),
            Tp_s=float(state['ocean_tp_s']),
            heading_rad=float(state['ocean_heading_rad']),
            heading_deg=float(np.rad2deg(float(state['ocean_heading_rad']))),
            seed=int(state['visual_seed']),
            mapping='PARAMETER_LINKED_VISUAL_OCEAN',
            scientific_equality=False,
        ),
        scene=dict(
            visual_vessel_asset_id=str(state['visual_vessel_id']),
            visual_antenna_asset_id=str(state['visual_antenna_id']),
            environment_id=str(state.get('environment_id', state.get('lighting', 'DAY_CLEAR'))),
            camera=str(state.get('camera', 'ENGINEERING_OVERVIEW')),
            radome_visible=bool(state.get('radome_visible', True)),
            lighting=str(state.get('lighting', 'DAY_CLEAR')),
        ),
        metadata=dict(
            experiment_id=str(state.get('experiment_id', REPLAY_LABEL)),
            physical_vessel_id=str(state.get('physical_vessel_id', 'SYNTHETIC')),
            hydrodynamic_model_id=str(state.get('hydrodynamic_model_id', 'SYNTHETIC')),
            antenna_dynamics_id=str(state.get('antenna_dynamics_id', 'actual_plant')),
            orbit_mode=str(state.get('orbit_mode', 'GEO')),
            production_renderer='qt_quick_3d',
            visualization_client='unreal_engine_5',
        ),
    )
    message['metadata'].update({k: v for k, v in meta.items()})
    presentation = state.get('satellite_presentation')
    if presentation:
        # Optional schema-1 extension. Absent on older messages.
        message['scene']['visual_satellite_asset_id'] = str(presentation.get('visual_asset_id', ''))
        message['scene']['space_view_mode'] = str(presentation.get('space_view_mode', 'LOCAL_MARITIME_SKY'))
        message['scene']['telemetry_overlay'] = bool(state.get('overlays', False))
        message['satellite'] = dict(presentation)
    for extension in ('earth_presentation','component_visual_bindings','component_selection'):
        if extension in state:
            message[extension] = state[extension]
    return message


def validate_bridge_message(message: Any) -> dict[str, Any]:
    """Reject malformed visualization payloads. Never writes science."""
    if not isinstance(message, dict):
        raise ValueError('bridge message must be an object')
    if int(message.get('schema_version', -1)) != SCHEMA_VERSION:
        raise ValueError('unsupported schema_version')
    for key in ('simulation_time_s', 'sequence', 'vessel', 'antenna', 'tracking', 'ocean_visual', 'scene', 'metadata'):
        if key not in message:
            raise ValueError(f'missing {key}')
    vessel, antenna = message['vessel'], message['antenna']
    for key in ('position_ned_m', 'roll_rad', 'pitch_rad', 'yaw_rad'):
        if key not in vessel:
            raise ValueError(f'missing vessel.{key}')
    _tuple3(vessel['position_ned_m'])
    for key in ('azimuth_rad', 'elevation_rad'):
        if key not in antenna:
            raise ValueError(f'missing antenna.{key}')
    if str(antenna.get('drives', '')) != 'actual_plant':
        raise ValueError('antenna must be driven by actual plant angles, not required LOS')
    _tuple3(message['tracking']['required_los_ned'])
    _tuple3(message['tracking']['actual_boresight_ned'])
    if 'satellite' in message:
        satellite = message['satellite']
        if not isinstance(satellite, dict):
            raise ValueError('satellite block must be an object')
        if 'position_m' in satellite:
            _tuple3(satellite['position_m'])
        samples = satellite.get('orbit_positions_m')
        if samples is not None:
            for sample in samples:
                _tuple3(sample)
    if 'earth_presentation' in message:
        earth = message['earth_presentation']
        if earth.get('classification') != 'VISUAL_ONLY':raise ValueError('Earth presentation must be VISUAL_ONLY')
        direction = _tuple3(earth['sun_direction_render'])
        if abs(sum(v*v for v in direction)-1)>1e-6:raise ValueError('Sun direction must be unit length')
    if 'component_visual_bindings' in message:
        bindings=message['component_visual_bindings']
        if not isinstance(bindings,dict):raise ValueError('Bindings must be an object')
        for binding in bindings.values():
            if binding.get('classification')!='VISUAL_ONLY' or binding.get('geometry_matched') is not False:
                raise ValueError('Only explicit non-matched presentation bindings are supported')
    if 'component_selection' in message:
        from marine_sat_sim.visualization.component_identity import selection_role
        selection_role(message['component_selection'])
    return message


def ned_to_unreal_translation(position_ned_m) -> tuple[float, float, float]:
    """Visualization-only NED → Unreal Z-up centimetres-ready metres. Not a physics transform."""
    n, e, d = _tuple3(position_ned_m)
    return n, e, -d


def antenna_unreal_degrees(azimuth_rad: float, elevation_rad: float) -> dict[str, float]:
    """Actual plant angles for Unreal AZ/EL stages. Required LOS is not used."""
    return dict(
        azimuth_deg=float(np.rad2deg(float(azimuth_rad))),
        elevation_deg=float(np.rad2deg(float(elevation_rad))),
        azimuth_rad=float(azimuth_rad),
        elevation_rad=float(elevation_rad),
    )

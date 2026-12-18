"""t = 0 Qt presentation. Configuration and rest pose only.

This module does not import the scenario builder, the Cummins solver, or
SimulationEngine. It does not write a scientific telemetry row.
"""
import numpy as np
from marine_sat_sim.application.scene import P, scene_snapshot
from marine_sat_sim.math.rotations import euler_rotation
from marine_sat_sim.visualization.research_vessel_mesh import mount_local_m
from marine_sat_sim.visualization.visual_asset import identity_banner, view_decision
from marine_sat_sim.visualization.watch import (
    HUD_MODES, PRODUCT_CAMERAS, OrbitAuthority, hud_readout, normalize_camera, visual_sea_state,
)


def startup_rest_frame(
    *,
    visual_id,
    mesh_ok,
    camera='FOLLOW',
    hud_mode='ENGINEERING',
    quality='MEDIUM',
    hs_m=1.0,
    tp_s=7.0,
    wave_heading_rad=0.0,
    vessel_yaw_rad=0.0,
    azimuth_rad=0.0,
    elevation_rad=0.0,
    mount=None,
    anchors=None,
    has_waves=False,
):
    """Vessel and antenna at rest. Yaw and sea numbers come from the loaded project.

    Surge, sway, heave, roll, and pitch stay at the unloaded rest pose. The
    hydrodynamic t = 0 sample is not available until Run.
    """
    yaw = float(vessel_yaw_rad)
    azimuth = float(azimuth_rad)
    elevation = float(elevation_rad)
    row = {
        'time_s': 0.0,
        'vessel_surge_m': 0.0,
        'vessel_sway_m': 0.0,
        'vessel_heave_m': 0.0,
        'vessel_roll_rad': 0.0,
        'vessel_pitch_rad': 0.0,
        'vessel_yaw_rad': yaw,
        'vessel_u_m_s': 0.0,
        'antenna_azimuth_rad': azimuth,
        'antenna_elevation_rad': elevation,
        'target_azimuth_rad': azimuth,
        'target_elevation_rad': elevation,
        'pointing_error_deg': 0.0,
    }
    local = np.array(mount if mount is not None else mount_local_m(), dtype=float)
    frame = scene_snapshot(row, mount=tuple(float(v) for v in local))
    decision = view_decision(visual_id, bool(mesh_ok))
    frame['use_real_vessel'] = decision['use_real_vessel']
    frame['legacy_procedural'] = decision['legacy_procedural']
    frame['vessel_mesh_ok'] = bool(mesh_ok)
    frame['watch_status'] = decision['watch']
    frame['azimuth_deg'] = float(np.rad2deg(azimuth))
    frame['elevation_deg'] = float(np.rad2deg(elevation))
    frame['time_s'] = 0.0
    frame['rest_frame'] = True
    frame['preview'] = True
    frame['mode'] = 'READY'
    if decision['use_real_vessel']:
        rotation = P @ euler_rotation(0.0, 0.0, yaw) @ P.T
        origin = np.array(frame['position'], dtype=float)
        frame['mount'] = [float(v) for v in local]
        frame['mount_world'] = (origin + rotation @ local).tolist()
    banner = identity_banner(decision)
    banner += (
        f"\nACTUAL AZ {frame['azimuth_deg']:.1f}°"
        f"\nACTUAL EL {frame['elevation_deg']:.1f}°"
        f"\nt 0.000 s"
    )
    frame['identity_banner'] = banner
    camera = normalize_camera(camera)
    frame['camera'] = camera
    frame['hud_mode'] = hud_mode if hud_mode in HUD_MODES else 'ENGINEERING'
    sea = visual_sea_state(hs_m, tp_s, wave_heading_rad, 0.0, quality_level=quality)
    frame['visual_sea'] = sea
    frame['hs_visual_m'] = sea['hs_visual_m']
    frame['tp_visual_s'] = sea['tp_visual_s']
    frame['wave_heading_rad'] = sea['heading_rad']
    readout = hud_readout(
        row, camera if camera in PRODUCT_CAMERAS else 'FOLLOW', sea, frame['hud_mode'], 'READY',
        vessel='Generic procedural hull' if decision['legacy_procedural'] else 'Research Vessel II')
    frame['hud_text'] = readout['text']
    frame['hud'] = readout['text']
    if not mesh_ok and decision['use_real_vessel'] is False and decision['watch'] == 'FAIL':
        frame['hud_text'] = 'VISUALIZATION FAILED\n' + banner
        frame['hud'] = frame['hud_text']
    frame['product_camera'] = False
    if anchors is not None and decision['use_real_vessel'] and camera in PRODUCT_CAMERAS:
        authority = OrbitAuthority()
        mount_point = frame.get('mount') or anchors['ANTENNA_MOUNT_01']
        authority.select(camera, frame['position'], frame['vessel_rotation'], mount_point, anchors)
        frame['camera_focus'] = authority.frame_focus(frame['position'])
        frame['product_camera'] = True
        frame.update(authority.consume_seed())
    frame['has_waves'] = bool(has_waves)
    return frame

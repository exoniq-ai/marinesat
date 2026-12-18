"""R4 watch presentation. These tests do not change scientific results."""
import math
from pathlib import Path
import numpy as np
import pytest
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.replay import Replay
from marine_sat_sim.application.service import build_scenario, telemetry
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.engineering.importer import import_project
from marine_sat_sim.visualization.visual_asset import research_vessel_descriptor
from marine_sat_sim.visualization.watch import (
    DISTANCE_MAX, DISTANCE_MIN, PITCH_MAX, PITCH_MIN, PRODUCT_CAMERAS, OrbitAuthority,
    _qt_look, aim_euler, camera_pose, canonical_quality, clamp_orbit, frame_metrics,
    hud_readout, normalize_camera, visual_sea_state, watch_health)


def _anchors():
    return {item.id: item.position_m for item in research_vessel_descriptor().anchors}


def _row(**overrides):
    row = dict(
        time_s=1.25, vessel_surge_m=0.0, vessel_sway_m=0.0, vessel_heave_m=0.0,
        vessel_roll_rad=0.1, vessel_pitch_rad=-0.2, vessel_yaw_rad=0.3,
        vessel_u_m_s=0.0, antenna_azimuth_rad=-0.4, antenna_elevation_rad=0.7,
        target_azimuth_rad=1.2, target_elevation_rad=0.1, pointing_error_deg=0.25,
    )
    row.update(overrides)
    return row


def test_product_cameras_and_anchors_resolve():
    anchors = _anchors()
    for name in PRODUCT_CAMERAS:
        if name == 'FREE':
            assert camera_pose(name, [0, 0, 0], [1, 0, 0, 0], anchors['ANTENNA_MOUNT_01'], anchors)['authored'] is False
            continue
        pose = camera_pose(name, [1, 2, 3], [1, 0, 0, 0], anchors['ANTENNA_MOUNT_01'], anchors)
        assert pose['camera'] == name
        assert all(math.isfinite(v) for v in pose['position'] + pose['euler'])


def test_follow_ignores_vessel_roll_and_antenna_follows_root():
    anchors = _anchors()
    mount = anchors['ANTENNA_MOUNT_01']
    upright = camera_pose('FOLLOW', [4, 0, 0], [1, 0, 0, 0], mount, anchors)
    rolled = camera_pose('FOLLOW', [4, 0, 0], [0.7071, 0.7071, 0, 0], mount, anchors)
    assert upright['position'] == pytest.approx(rolled['position'])
    origin = camera_pose('ANTENNA', [0, 0, 0], [1, 0, 0, 0], mount, anchors)
    moved = camera_pose('ANTENNA', [5, 1, -2], [1, 0, 0, 0], mount, anchors)
    assert np.array(moved['position']) - np.array(origin['position']) == pytest.approx([5, 1, -2])


def test_aim_matches_qt_look_direction():
    eye, target = (16, 11, 20), (0, 4, 0)
    pitch, yaw = aim_euler(eye, target)
    look = _qt_look(pitch, yaw)
    direction = np.subtract(target, eye, dtype=float)
    direction /= np.linalg.norm(direction)
    assert look == pytest.approx(direction, abs=1e-6)


def test_camera_choice_is_outside_the_scientific_fingerprint():
    config = import_project(new_project())
    before = config.scientific_fingerprint
    visual_sea_state(2.0, 9.0, 1.2, 3.0, quality_level='HIGH')
    assert config.scientific_fingerprint == before
    assert canonical_quality('STANDARD') == 'MEDIUM'


def test_visual_sea_contract_and_limits():
    calm = visual_sea_state(0, 7, 0, 1)
    low = visual_sea_state(0.4, 6, 0.2, 1)
    high = visual_sea_state(2.5, 10, 1.4, 1)
    other = visual_sea_state(2.5, 10, -0.8, 1)
    assert calm['amplitude_m'] == 0
    assert calm['classification'].startswith('VISUAL ONLY')
    assert high['amplitude_m'] > low['amplitude_m'] > calm['amplitude_m']
    assert high['wavelength_m'] > low['wavelength_m']
    assert other['heading_rad'] != high['heading_rad']
    assert all(math.isfinite(high[key]) for key in ('amplitude_m', 'wavelength_m', 'heading_rad'))
    with pytest.raises(ValueError):
        visual_sea_state(float('nan'), 7, 0, 0)


def test_hud_uses_degrees_and_actual_plant_not_the_target():
    sea = visual_sea_state(1.0, 8.0, 0.5, 1.25)
    readout = hud_readout(_row(), 'FOLLOW', sea, 'ENGINEERING', 'RUNNING')
    assert readout['azimuth_deg'] == pytest.approx(math.degrees(-0.4))
    assert readout['elevation_deg'] == pytest.approx(math.degrees(0.7))
    assert readout['azimuth_deg'] != pytest.approx(math.degrees(1.2))
    assert 'NOT MATCHED' in readout['text']
    assert 'Hs 1.00 m' in readout['text']
    assert readout['roll_deg'] == pytest.approx(math.degrees(0.1))
    minimal = hud_readout(_row(), 'STERN', sea, 'MINIMAL', 'REPLAY')
    assert 'NOT MATCHED' in minimal['text']
    assert 'STERN' in minimal['text']


def test_missing_mount_and_invalid_camera_do_not_pass():
    anchors = _anchors()
    incomplete = dict(anchors)
    del incomplete['CAMERA_ANTENNA']
    with pytest.raises(KeyError):
        camera_pose('ANTENNA', [0, 0, 0], [1, 0, 0, 0], anchors['ANTENNA_MOUNT_01'], incomplete)
    health = watch_health(mesh_loaded=False, texture_groups=0, mount_found=False, anchors_ok=False,
                          ocean_active=False, frame_received=False, performance_measured=False)
    assert health['visual_asset_loaded'] == 'FAIL'
    assert health['simulation_frame_received'] == 'NOT TESTED'
    assert health['unreal_required'] == 'NOT APPLICABLE'
    assert 'PASS' not in health['renderer_performance_measured']
    assert normalize_camera('Orbit / Pan / Zoom') == 'FREE'
    assert normalize_camera('not-a-camera') == 'FOLLOW'


def test_replay_reads_recorded_rows_without_another_integration(tmp_path):
    project = new_project()
    project.duration_s = 0.2
    rows = [telemetry(item) for item in SimulationEngine(project.dt_s, project.duration_s).run(build_scenario(project))]
    path = Path(tmp_path) / 'results.csv'
    header = list(rows[0])
    path.write_text(','.join(header) + '\n' + '\n'.join(','.join(str(row[key]) for key in header) for row in rows), encoding='utf-8')
    replay = Replay.load(path)
    chosen = rows[len(rows) // 2]
    played = replay.seek(chosen['time_s'])
    assert played['antenna_azimuth_rad'] == chosen['antenna_azimuth_rad']
    assert played['antenna_elevation_rad'] == chosen['antenna_elevation_rad']
    assert played['vessel_roll_rad'] == chosen['vessel_roll_rad']
    assert replay.metadata == {}


def test_orbit_changes_camera_only_and_preserves_user_offset():
    anchors = _anchors()
    mount = anchors['ANTENNA_MOUNT_01']
    authority = OrbitAuthority()
    authority.select('FOLLOW', [0, 0, 0], [1, 0, 0, 0], mount, anchors)
    yaw, pitch, distance = authority.yaw, authority.pitch, authority.distance
    authority.orbit(80, -12, 0.5)
    authority.pan(2.0, -1.0)
    moved = authority.frame_focus([6, 1, -3])
    home = [6 + authority.focus_offset[0], 1 + authority.focus_offset[1], -3 + authority.focus_offset[2]]
    assert moved == pytest.approx(home)
    assert authority.yaw == pytest.approx(yaw + 80)
    assert authority.pitch == pytest.approx(clamp_orbit(pitch - 12, distance)[0])
    second = authority.frame_focus([8, 1, -3])
    assert second[0] - moved[0] == pytest.approx(2)
    assert authority.yaw == pytest.approx(yaw + 80)
    authority.select('FREE', [8, 1, -3], [1, 0, 0, 0], mount, anchors)
    frozen = authority.frame_focus([20, 4, 9])
    assert frozen == pytest.approx(authority.frame_focus([0, 0, 0]))
    assert authority.seed_pending is False
    fit = OrbitAuthority()
    fit.select('ENGINEERING', [0, 0, 0], [1, 0, 0, 0], mount, anchors)
    assert math.isfinite(fit.distance) and DISTANCE_MIN <= fit.distance <= DISTANCE_MAX
    assert PITCH_MIN <= fit.pitch <= PITCH_MAX
    tight = clamp_orbit(-120, 0.2)
    assert tight == (PITCH_MIN, DISTANCE_MIN)


def test_camera_motion_does_not_change_the_scientific_fingerprint():
    project = new_project()
    config = import_project(project)
    before = config.scientific_fingerprint
    row = _row()
    snapshot = dict(row)
    anchors = _anchors()
    authority = OrbitAuthority()
    authority.select('ANTENNA', [0, 0, 0], [1, 0, 0, 0], anchors['ANTENNA_MOUNT_01'], anchors)
    authority.orbit(140, 20, 0.4)
    authority.pan(-4, 2)
    authority.frame_focus([3, 0.2, 1])
    assert row == snapshot
    assert import_project(project).scientific_fingerprint == before


def test_frame_metrics_require_real_intervals():
    assert frame_metrics([0.0, 1.0])['measured'] is False
    metrics = frame_metrics([0.0, 0.03, 0.06, 0.10])
    assert metrics['measured'] is True
    assert metrics['average_fps'] == pytest.approx(1 / np.mean([0.03, 0.03, 0.04]))

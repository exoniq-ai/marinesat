"""R3 visual contract: authored mount, Qt adapter, no scientific contamination."""
from pathlib import Path
import numpy as np
import pytest
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.service import build_scenario, telemetry
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.engineering.importer import import_project, with_presentation
from marine_sat_sim.engineering.compiler import compile_scenario
from marine_sat_sim.visualization.research_vessel_mesh import (
    VISUAL_ID, LEGACY_ID, adapt_points, mount_local_m, MOUNT_FILE_XYZ)
from marine_sat_sim.visualization.visual_asset import (
    qt_pose, view_decision, identity_banner, research_vessel_descriptor)


def _frame(**pose):
    base = dict(position_ned_m=[0, 0, 0], orientation_rad=[0, 0, 0], azimuth_rad=0, elevation_rad=0)
    base.update(pose)
    return {
        'vessel': {'pose': {'position_ned_m': base['position_ned_m'], 'orientation_rad': base['orientation_rad']}},
        'antenna': {'azimuth_rad': base['azimuth_rad'], 'elevation_rad': base['elevation_rad']},
    }


def test_descriptor_is_not_matched_and_mount_is_authored():
    descriptor = research_vessel_descriptor()
    assert descriptor.geometry_match_status == 'NOT_MATCHED'
    assert descriptor.visual_asset_id == VISUAL_ID
    mount = descriptor.anchor('ANTENNA_MOUNT_01').position_m
    assert mount == pytest.approx(mount_local_m())
    adapted = adapt_points(np.array([MOUNT_FILE_XYZ], float))[0]
    assert mount == pytest.approx(tuple(adapted))
    assert 'ANTENNA_MOUNT_01' in {item.id for item in descriptor.anchors}


def test_transform_cases_and_actual_plant_angles():
    zero = qt_pose(_frame())
    assert zero['position'] == pytest.approx([0, 0, 0])
    rolled = qt_pose(_frame(orientation_rad=[0.4, 0, 0]))
    negative = qt_pose(_frame(orientation_rad=[-0.4, 0, 0]))
    pitched = qt_pose(_frame(orientation_rad=[0, 0.3, 0]))
    yawed = qt_pose(_frame(orientation_rad=[0, 0, 0.5]))
    combined = qt_pose(_frame(orientation_rad=[0.2, -0.15, 0.4], position_ned_m=[10, 2, -1]))
    assert rolled['vessel_rotation'] != zero['vessel_rotation']
    assert negative['vessel_rotation'] != rolled['vessel_rotation']
    assert pitched['vessel_rotation'] != zero['vessel_rotation']
    assert yawed['vessel_rotation'] != zero['vessel_rotation']
    assert combined['position'][0] == pytest.approx(10)
    assert combined['position'][1] == pytest.approx(1)  # -down
    positive_az = qt_pose(_frame(azimuth_rad=0.7))
    negative_az = qt_pose(_frame(azimuth_rad=-0.7))
    positive_el = qt_pose(_frame(elevation_rad=0.5))
    assert positive_az['az_rotation'] != zero['az_rotation']
    assert negative_az['az_rotation'] != positive_az['az_rotation']
    assert positive_el['el_rotation'] != zero['el_rotation']
    # Required LOS is not an input to qt_pose. Changing it cannot change AZ/EL.
    same = qt_pose(_frame(azimuth_rad=0.3, elevation_rad=0.2))
    assert same['azimuth_rad'] == pytest.approx(0.3)
    assert same['elevation_rad'] == pytest.approx(0.2)


def test_unknown_visual_does_not_fall_back_and_legacy_is_labeled():
    missing = view_decision(VISUAL_ID, mesh_available=False)
    unknown = view_decision('visual.vessel.not-a-ship', mesh_available=True)
    legacy = view_decision(LEGACY_ID, mesh_available=True)
    assert missing['watch'] == 'FAIL' and missing['legacy_procedural'] is False
    assert unknown['use_real_vessel'] is False and unknown['legacy_procedural'] is False
    assert 'UNKNOWN' in unknown['banner_vessel']
    assert legacy['legacy_procedural'] is True
    assert 'LEGACY PROCEDURAL' in legacy['banner_vessel']
    assert 'NOT MATCHED' in identity_banner(view_decision(None, True))


def test_visual_choice_does_not_change_science():
    project = new_project()
    project.duration_s = 0.2
    config = import_project(project)
    other = with_presentation(config, visual_vessel_id=VISUAL_ID, camera_mode='BOW', radome_visible=False)
    legacy = with_presentation(config, visual_vessel_id=LEGACY_ID)
    assert config.scientific_fingerprint == other.scientific_fingerprint == legacy.scientific_fingerprint
    assert other.configuration_hash != config.configuration_hash
    rows_a = [telemetry(row) for row in SimulationEngine(project.dt_s, project.duration_s).run(compile_scenario(config))]
    rows_b = [telemetry(row) for row in SimulationEngine(project.dt_s, project.duration_s).run(compile_scenario(other))]
    assert rows_a == rows_b


def test_runtime_mesh_matches_source_when_present():
    root = Path(__file__).resolve().parents[1]
    archive = root / 'research-vessel-ii.zip'
    if not archive.is_file():
        pytest.skip('source zip not in this checkout')
    from marine_sat_sim.visualization.research_vessel_mesh import load_runtime_arrays
    positions, triangles, normals, digest = load_runtime_arrays(root)
    assert len(triangles) > 100000
    assert positions.shape[1] == 3
    assert normals.shape == positions.shape
    assert float(positions[:, 1].min()) < 0 < float(positions[:, 1].max())
    descriptor = research_vessel_descriptor(root)
    assert descriptor.content_hash == digest
    assert descriptor.commercial_distribution.startswith('CC BY 4.0')

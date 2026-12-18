"""Earth texture, dome ownership rules, and antenna visibility. Science is only read."""
import hashlib
from pathlib import Path

from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.render_scene_state import from_simulation_row, to_bridge_message, validate_bridge_message
from marine_sat_sim.experiments.models import scientific_project
from marine_sat_sim.visualization.antenna_display import ENGINEERING_OPEN, RADOME_MODE, maritime_presentation, visibility
from marine_sat_sim.visualization.antenna_unreal import MOUNTS_CM
from marine_sat_sim.visualization.earth_visual import (
    ATTRIBUTION, CLASSIFICATION, ORIENTATION, RETIRED_SHADERS, SHA256, SOURCE_FILE, SOURCE_URL, V3_SOURCE_MESH,
    V3_SOURCE_SHA256,
)
from marine_sat_sim.visualization.presentation_frame import follow_vessel_camera
from marine_sat_sim.visualization.satellite_geometry import earth_sphere, geographic_uv
from marine_sat_sim.visualization.satellite_runtime import presentation_cm
from marine_sat_sim.visualization.vessel_runtime import IDS


def _row():
    return dict(
        time_s=1.0, antenna_azimuth_rad=0.2, antenna_elevation_rad=0.3,
        target_azimuth_rad=0.21, target_elevation_rad=0.31,
        vessel_surge_m=10.0, vessel_sway_m=2.0, vessel_heave_m=0.1,
        vessel_roll_rad=0.0, vessel_pitch_rad=0.0, vessel_yaw_rad=0.0,
        pointing_error_rad=0.00881740972910693,
    )


def test_earth_asset_does_not_change_science_or_coordinates():
    project = new_project()
    before = scientific_project(project)
    position = (42164000.0, 1200000.0, 400000.0)
    shown = presentation_cm(position, 'EARTH_ORBIT_OVERVIEW')
    assert position == (42164000.0, 1200000.0, 400000.0)
    assert shown != position
    assert 'EARTH_POLISH_20260923D' in RETIRED_SHADERS
    assert CLASSIFICATION == ('VISUAL_ONLY',)
    assert scientific_project(project) == before


def test_earth_orientation_and_source_hash():
    assert ORIENTATION['extra_yaw_deg'] == 0
    assert ORIENTATION['mesh_plus_z'].startswith('ECEF +Z')
    assert ORIENTATION['left_edge'].startswith('longitude -180')
    assert ATTRIBUTION == 'NASA Earth Observatory'
    assert SOURCE_URL.startswith('https://eoimages.gsfc.nasa.gov/')
    source = Path(SOURCE_FILE)
    assert source.is_file()
    assert hashlib.sha256(source.read_bytes()).hexdigest() == SHA256
    mesh = earth_sphere(100.0, 8)
    assert len(mesh.uvs) == len(mesh.vertices)
    assert geographic_uv(0.0, 0.0)[0] == 0.5
    assert geographic_uv(0.0, 0.0)[1] == 0.0


def test_v3_source_mesh_hash_and_mount():
    mesh = Path(V3_SOURCE_MESH)
    assert mesh.is_file()
    assert hashlib.sha256(mesh.read_bytes()).hexdigest() == V3_SOURCE_SHA256
    assert MOUNTS_CM[IDS[2]] == (-800.0, 0.0, 658.0)
    assert IDS[0] != IDS[2] and IDS[1] != IDS[2]


def test_antenna_modes_are_mutually_exclusive():
    open_mode = visibility(ENGINEERING_OPEN)
    closed = visibility(RADOME_MODE)
    assert open_mode['radome_visible'] is False and open_mode['mechanism_visible'] is True
    assert closed['radome_visible'] is True and closed['mechanism_visible'] is False
    assert maritime_presentation() == RADOME_MODE
    assert open_mode != closed


def test_bridge_values_stay_on_the_message():
    project = new_project()
    before = scientific_project(project)
    row = _row()
    message = to_bridge_message(from_simulation_row(row))
    validate_bridge_message(message)
    assert message['tracking']['pointing_error_rad'] == row['pointing_error_rad']
    assert message['tracking']['required_los_ned'] != message['tracking']['actual_boresight_ned']
    assert message['antenna']['azimuth_rad'] == row['antenna_azimuth_rad']
    legacy = dict(message)
    legacy.pop('satellite', None)
    validate_bridge_message(legacy)
    home = follow_vessel_camera((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    moved = follow_vessel_camera((5000.0, 0.0, 0.0), (8.0, 20.0, 3.0))
    assert moved[0][2] > 2000.0
    assert abs(moved[0][0] - home[0][0]) > 1000.0
    assert scientific_project(project) == before

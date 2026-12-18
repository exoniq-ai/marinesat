"""Space presentation polish. Scientific coordinates are only read."""
import hashlib
from pathlib import Path

from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.render_scene_state import from_simulation_row, to_bridge_message, validate_bridge_message
from marine_sat_sim.experiments.models import scientific_project
from marine_sat_sim.visualization.earth_visual import (
    CLASSIFICATION, NIGHT_FLOOR, ORIENTATION, SHA256, SOURCE_FILE, SOURCE_URL,
)
from marine_sat_sim.visualization.presentation_frame import satellite_close_camera, satellite_focus_camera
from marine_sat_sim.visualization.satellite_fill import FILL_AFFECTS, FILL_EXCLUDES
from marine_sat_sim.visualization.satellite_runtime import presentation_cm
from marine_sat_sim.visualization.satellite_unreal import ATMOSPHERE_CODE, EARTH_LIT


def _row():
    return dict(
        time_s=1.0, antenna_azimuth_rad=0.2, antenna_elevation_rad=0.3,
        target_azimuth_rad=0.21, target_elevation_rad=0.31,
        vessel_surge_m=10.0, vessel_sway_m=2.0, vessel_heave_m=0.1,
        vessel_roll_rad=0.0, vessel_pitch_rad=0.0, vessel_yaw_rad=0.0,
        pointing_error_rad=0.00881740972910693,
    )


def test_earth_texture_and_orientation_stay():
    assert SOURCE_URL.startswith('https://eoimages.gsfc.nasa.gov/')
    assert ORIENTATION['extra_yaw_deg'] == 0
    assert ORIENTATION['mesh_plus_x'].startswith('ECEF +X')
    assert hashlib.sha256(Path(SOURCE_FILE).read_bytes()).hexdigest() == SHA256
    assert CLASSIFICATION == ('VISUAL_ONLY',)
    assert 0.15 <= NIGHT_FLOOR <= 0.30
    assert 'EARTH_READABILITY_20260924' in EARTH_LIT
    assert 'ATMOSPHERE_LIMB_20260924' in ATMOSPHERE_CODE


def test_earth_and_camera_do_not_change_science():
    project = new_project()
    before = scientific_project(project)
    position = (42164000.0, 1200000.0, 400000.0)
    shown = presentation_cm(position, 'EARTH_ORBIT_OVERVIEW')
    satellite_focus_camera(position)
    satellite_close_camera(position)
    assert position == (42164000.0, 1200000.0, 400000.0)
    assert shown != position
    assert scientific_project(project) == before


def test_fill_light_is_isolated_from_earth_and_the_ship():
    assert 'SAT_GEO' in FILL_AFFECTS and 'SAT_LEO' in FILL_AFFECTS
    for name in ('SAT_EARTH', 'SAT_ATMOSPHERE', 'SAT_ORBIT', 'PARAMETER_LINKED_VISUAL_OCEAN', 'MarijemBetV3', 'ANTENNA'):
        assert name in FILL_EXCLUDES
    assert set(FILL_AFFECTS).isdisjoint(FILL_EXCLUDES)


def test_bridge_geo_los_and_pointing_stay():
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
    assert scientific_project(project) == before

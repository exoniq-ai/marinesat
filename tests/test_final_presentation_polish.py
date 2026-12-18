"""Presentation polish. Scientific coordinates are only read."""
import math

from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.render_scene_state import from_simulation_row, to_bridge_message, validate_bridge_message
from marine_sat_sim.application.satellite_visual_selection import set_mode
from marine_sat_sim.application.vessel_visual_selection import set_visual
from marine_sat_sim.experiments.models import scientific_project
from marine_sat_sim.visualization.antenna_unreal import MOUNTS_CM
from marine_sat_sim.visualization.presentation_frame import (
    FOLLOW_OFFSET_CM, antenna_camera, earth_overview_camera, follow_vessel_camera, satellite_focus_camera,
)
from marine_sat_sim.visualization.satellite_runtime import (
    EARTH_RADIUS_RENDER_CM, FOCUS_MODE, OVERVIEW_MODE, presentation_cm, renderer_cm_from_metres,
)
from marine_sat_sim.visualization.v3_presentation import v3_marinesat_configuration
from marine_sat_sim.visualization.vessel_runtime import IDS


def _row():
    return dict(
        time_s=1.0, antenna_azimuth_rad=0.2, antenna_elevation_rad=0.3,
        target_azimuth_rad=0.21, target_elevation_rad=0.31,
        vessel_surge_m=10.0, vessel_sway_m=2.0, vessel_heave_m=0.1,
        vessel_roll_rad=0.0, vessel_pitch_rad=0.0, vessel_yaw_rad=0.0,
        pointing_error_rad=0.00881740972910693,
    )


def test_maritime_camera_follows_and_is_closer():
    home = follow_vessel_camera((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    moved = follow_vessel_camera((4000.0, -500.0, 200.0), (4.0, 12.0, -2.0))
    assert abs(moved[0][0] - home[0][0]) > 1000.0
    turned = follow_vessel_camera((0.0, 0.0, 0.0), (0.0, 90.0, 0.0))
    assert turned[0] != home[0]
    pitched = follow_vessel_camera((8000.0, 2000.0, 100.0), (25.0, -3.0, 4.0))
    assert pitched[0][2] > 2000.0
    assert abs(FOLLOW_OFFSET_CM[0]) < 16000.0
    assert math.hypot(FOLLOW_OFFSET_CM[0], FOLLOW_OFFSET_CM[1]) > 8000.0


def test_cameras_do_not_write_science():
    project = new_project()
    before = scientific_project(project)
    row = _row()
    original = dict(row)
    set_visual(project, IDS[2])
    set_mode(project, FOCUS_MODE)
    follow_vessel_camera((0.0, 0.0, 0.0), (1.0, 2.0, 3.0))
    antenna_camera((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), MOUNTS_CM[IDS[2]], 'ANTENNA_CLOSEUP')
    assert scientific_project(project) == before
    assert row == original
    assert MOUNTS_CM[IDS[2]] == (-800.0, 0.0, 658.0)


def test_v3_dome_is_not_destructively_hidden():
    report = v3_marinesat_configuration()
    assert report['applied'] is False
    assert report['hidden_sections'] == ()
    assert report['affects_v1'] is False
    assert report['affects_v2'] is False
    assert report['source_mesh_edited'] is False
    assert IDS[0] != IDS[2] and IDS[1] != IDS[2]


def test_presentation_scale_does_not_change_science_direction():
    geo = (42164000.0, 0.0, 0.0)
    leo = (7000000.0, 0.0, 1200000.0)
    for position, mode in ((geo, OVERVIEW_MODE), (geo, FOCUS_MODE), (leo, OVERVIEW_MODE)):
        shown = presentation_cm(position, mode)
        true = renderer_cm_from_metres(position)
        assert position == (42164000.0, 0.0, 0.0) or position[0] == 7000000.0
        shown_length = math.sqrt(sum(v * v for v in shown))
        true_length = math.sqrt(sum(v * v for v in true))
        dot = sum(shown[i] * true[i] for i in range(3)) / (shown_length * true_length)
        assert dot > 0.999999
        assert shown_length > EARTH_RADIUS_RENDER_CM
    overview = presentation_cm(geo, OVERVIEW_MODE)
    assert math.sqrt(sum(v * v for v in overview)) < math.sqrt(sum(v * v for v in renderer_cm_from_metres(geo)))
    assert presentation_cm(geo, 'LOCAL_MARITIME_SKY') == renderer_cm_from_metres(geo)
    focus = satellite_focus_camera(geo)
    wide = earth_overview_camera(geo)
    assert focus[1] != wide[1]
    assert earth_overview_camera(geo) == wide
    assert earth_overview_camera(geo)[0] != earth_overview_camera(leo)[0]


def test_bridge_values_and_legacy_schema_stay():
    project = new_project()
    before = scientific_project(project)
    row = _row()
    state = from_simulation_row(row)
    message = to_bridge_message(state)
    validate_bridge_message(message)
    assert message['tracking']['pointing_error_rad'] == row['pointing_error_rad']
    assert message['tracking']['required_los_ned'] != message['tracking']['actual_boresight_ned']
    legacy = dict(message)
    legacy.pop('satellite', None)
    validate_bridge_message(legacy)
    assert scientific_project(project) == before

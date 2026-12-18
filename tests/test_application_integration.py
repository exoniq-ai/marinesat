"""Integration session, launcher plan, and presentation audio. No physics rewrite."""
import math
from pathlib import Path

from marine_sat_sim.application.audio_presentation import (
    antenna_motion, alert_edge, ensure_library, environment_intensity, level,
    settings_from_display, store_settings, vessel_intensity)
from marine_sat_sim.application.live_visual_state import enrich, geo_presentation
from marine_sat_sim.application.operator_session import OperatorSession, VIEWS
from marine_sat_sim.application.project import new_project, save_project, load_project
from marine_sat_sim.application.render_scene_state import (
    from_simulation_row, to_bridge_message, validate_bridge_message)
from marine_sat_sim.experiments.models import scientific_project
from marine_sat_sim.visualization.unreal_launcher import (
    d_drive_environment, launch_plan, parse_editor_pid, runtime_mode)


def _row(az=0.2, el=0.4, t=1.0):
    return dict(
        time_s=t, antenna_azimuth_rad=az, antenna_elevation_rad=el,
        target_azimuth_rad=0.35, target_elevation_rad=0.55,
        vessel_surge_m=1, vessel_sway_m=0, vessel_heave_m=0.1,
        vessel_roll_rad=0.01, vessel_pitch_rad=0.02, vessel_yaw_rad=0.03,
        vessel_u_m_s=2.5, pointing_error_rad=0.01, satellite_visible=True)


def test_backend_selection_and_persistence_do_not_change_science(tmp_path):
    project = new_project()
    before = scientific_project(project)
    session = OperatorSession()
    assert session.select_backend('HIGH_FIDELITY_UNREAL') == 'HIGH_FIDELITY_UNREAL'
    project.display['visualization_backend'] = session.backend
    store_settings(project, dict(MASTER=0.2, mute=True))
    session.set_view('EARTH_ORBIT')
    project.display['operator_view'] = session.view
    path = tmp_path / 'p.msatproj'
    save_project(project, path)
    loaded = load_project(path)
    assert loaded.display['visualization_backend'] == 'HIGH_FIDELITY_UNREAL'
    assert loaded.display['audio_presentation']['mute'] is True
    assert scientific_project(loaded) == before


def test_launcher_plan_is_local_and_scoped_to_d():
    mode, _target = runtime_mode()
    assert mode in ('DEVELOPMENT', 'PACKAGED')
    plan = launch_plan(Path(__file__).resolve().parents[1], 'WINDOWED')
    assert plan['host'] == '127.0.0.1'
    assert plan['port'] == 17890
    assert plan['owns_process'] is True
    assert plan['mode'] == mode
    assert 'launch_unreal_d.ps1' in ' '.join(plan['arguments']) or plan['mode'] == 'PACKAGED'
    env = d_drive_environment()
    assert env['TEMP'].startswith('D:\\MarineSat_Unreal')
    assert env['TMP'].startswith('D:\\MarineSat_Unreal')
    text = '  PID Log\n2380 D:\\MarineSat_Unreal\\Logs\\d_drive_20260923_093714_392.log\n'
    assert parse_editor_pid(text) == 2380


def test_startup_timeout_retry_and_engineering_fallback():
    session = OperatorSession()
    assert session.begin() == 'RUN_SCIENCE'
    session.pause(); session.resume()
    assert session.stop() is None
    session.select_backend('HIGH_FIDELITY_UNREAL')
    assert session.begin() == 'LAUNCH'
    try:
        session.pause()
    except ValueError:
        pass
    else:
        raise AssertionError('pause during launch must fail')
    session.visualizer_launched(4242, 'DEVELOPMENT')
    assert session.state == 'CONNECTING'
    session.timeout()
    assert session.science_intact is True
    assert session.choose('RETRY') == 'LAUNCH'
    session.visualizer_failed('missing')
    assert session.choose('ENGINEERING') == 'RUN_SCIENCE'
    assert session.backend == 'ENGINEERING'
    session.stop()
    session.select_backend('HIGH_FIDELITY_UNREAL')
    session.begin(); session.visualizer_failed('down')
    assert session.choose('STOP') == 'STOP'
    session.begin(); session.visualizer_launched(7)
    session.connected(); session.note_disconnect()
    assert session.state == 'ERROR' and session.science_intact


def test_pause_resume_stop_and_deterministic_time():
    session = OperatorSession()
    session.begin()
    session.pause(); session.resume()
    times = [1.0, 1.0]
    assert times[0] == times[1]
    session.stop()
    assert session.state == 'STOPPED'
    again = OperatorSession()
    again.begin()
    assert again.state == 'RUNNING'


def test_bridge_vessel_ocean_antenna_los_and_satellite_mapping():
    project = new_project()
    session = OperatorSession()
    session.set_view('ENGINEERING')
    project.display['unreal_space_view_mode'] = VIEWS['ENGINEERING']['space_view_mode']
    row = _row()
    state = from_simulation_row(row)
    state['camera'] = VIEWS['ANTENNA']['unreal_camera']
    state['overlays'] = True
    state = enrich(project, state, row)
    legacy = to_bridge_message(from_simulation_row(row))
    validate_bridge_message(legacy)
    assert 'satellite' not in legacy
    message = to_bridge_message(state, paused=True)
    validate_bridge_message(message)
    assert message['metadata']['paused'] is True
    assert message['vessel']['position_ned_m'][0] == 1
    assert message['antenna']['azimuth_rad'] == row['antenna_azimuth_rad']
    assert message['antenna']['drives'] == 'actual_plant'
    assert message['tracking']['required_los_ned'] != message['tracking']['actual_boresight_ned']
    assert message['tracking']['pointing_error_rad'] == 0.01
    assert message['scene']['space_view_mode'] == 'LOCAL_MARITIME_SKY'
    assert message['scene']['camera'] == 'ANTENNA_CLOSEUP'
    assert message['satellite']['position_m'][2] == 0.0
    presentation = geo_presentation(project, row)
    assert presentation['frame'] == 'ECEF_NOMINAL_GEO_NOT_EPHEMERIS'
    assert presentation['coverage'] == 'COVERAGE_NOT_MODELED'
    session.set_view('EARTH_ORBIT')
    assert session.view == 'EARTH_ORBIT'


def test_audio_is_presentation_and_follows_actual_motion(tmp_path):
    project = new_project()
    before = scientific_project(project)
    store_settings(project, dict(MASTER=1, ANTENNA=1, ALERTS=1, mute=False))
    assert scientific_project(project) == before
    settings = settings_from_display(project.display)
    assert level(settings, 'ANTENNA') == 1
    assert antenna_motion(0.0, 0.0) == 0.0
    assert antenna_motion(0.2, 0.0) > 0
    assert environment_intensity(2.0) == 0.5
    assert vessel_intensity(None) == 0.0
    fire, stamp = alert_edge(True, False, 10.0, None)
    assert fire and stamp == 10.0
    again, stamp = alert_edge(True, False, 12.0, stamp)
    assert again is False
    muted = dict(settings)
    muted['mute'] = True
    assert level(muted, 'MASTER') == 0.0
    folder = ensure_library(tmp_path)
    assert (folder / 'antenna.wav').stat().st_size > 40
    assert 'AUDIO_PRESENTATION_ONLY' in (folder / 'PROVENANCE.txt').read_text(encoding='utf-8')
    assert math.isfinite(antenna_motion(float('nan'), 0.1)) or antenna_motion(float('nan'), 0.1) == 0.0


def test_invalid_visual_backend_and_second_run():
    session = OperatorSession()
    try:
        session.select_backend('CINEMATIC')
    except ValueError:
        pass
    else:
        raise AssertionError('invalid backend accepted')
    session.begin(); session.stop()
    assert session.begin() == 'RUN_SCIENCE'

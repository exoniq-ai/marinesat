"""WIND / ANTENNA TRACKING audit.

The user saw AZ ≈ 180°, EL ≈ 0°, pointing error ≈ 49.6° after applying 20 m/s FROM 30°.
These tests pin the traced truth: the wind input is a scenario input of the EXISTING
scientific fixture (SteadyWind + radome DragLoad acting on the coupled AZ/EL plant); at
20 m/s the dish wind torque exceeds the 3 A current-limited drive, both axes run into
their travel limits (AZ +180°, EL 0°) — actuator saturation, not a UI reset. Workspace,
Apply Wind and camera never touch the target, controller or physics.
"""
import math
import numpy as np
import pytest

from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.sea_presets import apply_sea_preset
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.visualization.wind_instrument import toward_rad, wind_from_deg
from marine_sat_sim.visualization.service_sequence import tracking_reason


def _project(speed, from_deg, duration=2., sea='MODERATE'):
    project = new_project(); project.duration_s = duration; apply_sea_preset(project, sea)
    wind = next(c for c in project.graph.components if c.type == 'wind')
    wind.parameters = dict(wind.parameters, speed=float(speed))
    toward = toward_rad(from_deg)
    if toward > math.pi:
        toward -= 2*math.pi
    project.experiment_overrides = {'scenario.wind_heading_rad': float(toward)}
    return project.validate_project(True)


def test_wind_frame_convention_and_wrap_continuity():
    # GUI FROM -> model TOWARD (blowing toward, clockwise from north); 359.9 -> 0 is continuous
    assert math.isclose(wind_from_deg(toward_rad(30.)), 30.)
    assert math.isclose(toward_rad(30.), math.radians(210.))
    a, b = toward_rad(359.9), toward_rad(0.)
    assert abs(((a - b + math.pi) % (2*math.pi)) - math.pi) < math.radians(0.2)
    s1 = build_scenario(_project(20., 359.9)); s0 = build_scenario(_project(20., 0.))
    d = abs(((s1.wind.direction_rad - s0.wind.direction_rad + math.pi) % (2*math.pi)) - math.pi)
    assert d < math.radians(0.2)
    assert s0.wind.speed_mps == 20. and s1.wind.speed_mps == 20.


def test_wind_change_keeps_target_identity_and_controller_setup():
    a = build_scenario(_project(6., 45.)); b = build_scenario(_project(20., 30.))
    assert a.satellite.model_dump() == b.satellite.model_dump()                  # same GEO target
    assert np.allclose(a.target, b.target)                                       # same target AZ/EL at t=0
    assert np.allclose(a.initial_state, b.initial_state)                         # same initial alignment
    assert [c.parameters.model_dump() for c in a.controllers] == [c.parameters.model_dump() for c in b.controllers]
    assert a.wind.speed_mps == 6. and b.wind.speed_mps == 20.                    # only the wind differs


def test_scientific_wind_load_model_exists_and_is_the_synthetic_radome_fixture():
    s = build_scenario(_project(20., 30.))
    assert s.radome_drag.cd == 0.6 and s.radome_drag.area_m2 == 1. and s.wind.rho_air == 1.225
    config = s.configuration()
    assert 'radome_drag' in config and 'vessel_drag' not in config                # wind acts on the antenna only
    assert 'PHYSICAL VALIDATION PENDING' in config['status']


def test_twenty_m_s_from_30_saturates_the_drive_and_hits_both_travel_limits():
    rows = SimulationEngine(.002, 4.).run(build_scenario(_project(20., 30., 4.)))
    last = rows[-1]
    assert last['el_current_limit_active'] and last['az_current_limit_active']  # ACTUATOR SATURATION
    assert abs(last['el_wind_torque_Nm']) > 6.                                   # > 3 A x Kt 0.2 x ratio 10
    assert last['az_limit_hit'] and last['el_limit_hit']
    assert math.isclose(math.degrees(last['antenna_azimuth_rad']), 180., abs_tol=.5)
    assert math.isclose(math.degrees(last['antenna_elevation_rad']), 0., abs_tol=.5)
    assert last['pointing_error_deg'] > 20.
    assert math.isclose(math.degrees(last['target_azimuth_rad']), 160., abs_tol=2.)   # target unchanged
    reason = tracking_reason(last)
    assert 'TRAVEL LIMIT AZ/EL' in reason and 'ACTUATOR SATURATION' in reason and 'WIND TORQUE' in reason


def test_six_m_s_baseline_tracks_without_any_recorded_cause():
    rows = SimulationEngine(.002, 2.).run(build_scenario(_project(6., 45., 2.)))
    last = rows[-1]
    assert not last['az_limit_hit'] and not last['el_limit_hit'] and not last['el_current_limit_active']
    assert last['pointing_error_deg'] < 3.
    assert tracking_reason(last) == ''                                           # nothing invented


def test_tracking_reason_only_reports_recorded_causes():
    assert tracking_reason(dict(pointing_error_deg=49.5)) == ''
    r = tracking_reason(dict(az_limit_hit=True, el_limit_hit=True, az_current_limit_active=True, el_current_limit_active=True,
                             az_wind_torque_Nm=7.8, el_wind_torque_Nm=-25.5, wind_speed_mps=20.))
    assert r == 'TRAVEL LIMIT AZ/EL · ACTUATOR SATURATION (current limit AZ/EL) · WIND TORQUE AZ +7.8 Nm / EL -25.5 Nm @ 20.0 m/s'
    assert tracking_reason(dict(satellite_visible=False)) == 'TARGET BELOW HORIZON'


def test_workspace_is_not_a_scenario_input():
    """The scientific run is built from the project only; workspace / camera / display never enter."""
    p1 = _project(20., 30.); p2 = _project(20., 30.)
    p2.display = dict(p2.display, workspace='COMPONENT LAB', camera='Selected Component', ocean_life='HIGH')
    a, b = build_scenario(p1), build_scenario(p2)
    assert a.configuration() == b.configuration()


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _conditions(qt):
    from types import SimpleNamespace
    from PySide6.QtWidgets import QMainWindow
    from marine_sat_sim.gui.motion_ux import Conditions
    host = QMainWindow(); host.project = new_project().validate_project(True); host.messages = []; host.dirty = 0
    host.message = lambda level, text: host.messages.append((level, text)); host.mark_dirty = lambda: setattr(host, 'dirty', host.dirty+1)
    host.refresh_summary = lambda: None; host.safe = lambda fn: fn(); host.change_display = lambda *a: None
    host.controller = SimpleNamespace(state='READY', ACTIVE=('RUNNING', 'PAUSED'))
    host.viewport = SimpleNamespace(update_wind=lambda project: None, maneuver_display=None)
    host.require_editable = lambda: None
    return host, Conditions(host)


def test_apply_wind_changes_only_the_wind_input_and_reports_physics_active(qt):
    host, c = _conditions(qt)
    before = host.project.model_dump(mode='json')
    c.apply_wind(20., 30.)
    after = host.project.model_dump(mode='json')
    wind = next(x for x in host.project.graph.components if x.type == 'wind')
    assert wind.parameters['speed'] == 20. and math.isclose(host.project.experiment_overrides['scenario.wind_heading_rad'], math.radians(210.) - 2*math.pi)
    # nothing else changed: same satellite, same ocean, same engineering, same display
    for key in ('asset_composition', 'display', 'engineering', 'duration_s', 'dt_s'):
        assert before.get(key) == after.get(key)
    sat_before = [x for x in before['graph']['components'] if x['type'] == 'satellite']
    sat_after = [x for x in after['graph']['components'] if x['type'] == 'satellite']
    assert sat_before == sat_after
    assert host.messages and host.messages[-1][1].startswith('WIND APPLIED 20.0 m/s FROM 30° · PHYSICS ACTIVE')
    assert 'PHYSICS ACTIVE' in c.wind_status.text() and '20.0 m/s FROM 30°' in c.wind_status.text()
    assert c.wind_speed.value() == 20. and c.wind_from.value() == 30.


def test_wind_controls_disabled_with_reason_while_a_run_is_active(qt):
    host, c = _conditions(qt)
    c.set_wind_editable(False, 'Stop the simulation and wait for it to finish before changing configuration.')
    assert not c.apply_wind_button.isEnabled() and not c.wind_speed.isEnabled()
    assert c.apply_wind_button.toolTip().startswith('Disabled: Stop the simulation')
    c.set_wind_editable(True, '')
    assert c.apply_wind_button.isEnabled() and 'TRUE WIND' in c.wind_speed.toolTip()


def test_wind_speed_outside_the_model_range_is_refused_not_clamped(qt):
    host, c = _conditions(qt)
    with pytest.raises(ValueError):
        c.apply_wind(25., 30.)
    wind = next(x for x in host.project.graph.components if x.type == 'wind')
    assert wind.parameters['speed'] != 25.

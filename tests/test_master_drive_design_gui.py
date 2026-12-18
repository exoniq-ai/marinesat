"""MASTER GUI tests for the DRIVE DESIGN panel: D-10 pair-consistent recommendation + result colours, D-11 envelope counts
runs not clicks, D-06 stale-run warning, A6-11 disabled tooltips, A6-19 busy()."""
import pytest
from types import SimpleNamespace


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _host(qt):
    from PySide6.QtWidgets import QMainWindow
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    host = QMainWindow(); host.project = new_project().validate_project(True); host.project_path = None; host.messages = []
    host.message = lambda level, text: host.messages.append((level, text)); host.mark_dirty = lambda: None; host.safe = lambda fn: fn()
    host.require_editable = lambda: None; host.data_model = SimpleNamespace(rows=[]); host.controller = SimpleNamespace(run_folder=None)
    host.viewport = SimpleNamespace(install_components=lambda project: None)
    def install_project(project, path=None):
        host.project = project
    host.install_project = install_project
    panel = DriveDesignPanel(host); host.drive_design = panel
    return host, panel


DEMAND = {'az': dict(wind_peak_Nm=20.8, inertial_peak_Nm=.5, base_disturbance_peak_Nm=.03, gravity_peak_Nm=.02, other_peak_Nm=.6, required_peak_Nm=20.8,
                     required_rms_Nm=19.8, joint_speed_peak_rad_s=.25, current_peak_A=3., effective_inertia_kg_m2=.91, current_limit_fraction=.99,
                     travel_limit_fraction=.9, travel_limit_events=1, saturation_events=1, startup_peak_Nm=22.),
          'el': dict(wind_peak_Nm=28.2, inertial_peak_Nm=.6, base_disturbance_peak_Nm=.04, gravity_peak_Nm=1.6, other_peak_Nm=2.2, required_peak_Nm=29.7,
                     required_rms_Nm=28., joint_speed_peak_rad_s=.35, current_peak_A=3., effective_inertia_kg_m2=.81, current_limit_fraction=.99,
                     travel_limit_fraction=.9, travel_limit_events=1, saturation_events=1, startup_peak_Nm=46.)}


def _rows(ratio, n=200):
    rows = []
    for k in range(n):
        rows.append(dict(time_s=k*.002, pointing_error_deg=.1, target_azimuth_rad=.3, antenna_azimuth_rad=.3, target_elevation_rad=.7, antenna_elevation_rad=.7,
                         az_motor_position_rad=.3*ratio, el_motor_position_rad=.7*ratio, wind_speed_mps=20.,
                         **{f'{a}_{k2}': v for a in ('az', 'el') for k2, v in dict(joint_required_torque_Nm=5., wind_torque_Nm=-4., base_disturbance_torque_Nm=0.,
                            gravity_torque_Nm=-.5, effective_inertia_kg_m2=.6, motor_speed_rad_s=.5, motor_current_A=1., motor_torque_Nm=1., limit_hit=False,
                            current_limit_active=False, voltage_saturated=False).items()}))
    return rows


def test_find_suitable_drive_is_pair_consistent_and_coloured(qt):
    from marine_sat_sim.gui.drive_design import RESULT_COLOUR
    from marine_sat_sim.drive_design import apply as da
    host, panel = _host(qt)
    panel.demands.append(DEMAND); panel.find_drive()
    best = panel.best_pair(panel.ranking)
    assert best and best['az']['gearbox'] == best['el']['gearbox'] == panel.gearbox.currentData()
    assert panel.az_motor.currentData() == best['az']['motor'] and panel.el_motor.currentData() == best['el']['motor']
    assert best['result'] == 'PASS' and 'same gearbox for both axes' in host.messages[-1][1]
    assert da.active_record(host.project) is None
    for r in range(panel.table.rowCount()):
        item = panel.table.item(r, 1); result = item.text().split(' ')[0]
        assert item.background().color().name() == RESULT_COLOUR[result].lower()


def test_find_suitable_drive_names_a_marginal_set_when_no_pass_exists(qt):
    host, panel = _host(qt)
    heavy = {a: dict(DEMAND[a], required_peak_Nm=50.) for a in ('az', 'el')}       # 62.8 N m available / 50 = 1.26 < 1.5
    panel.demands.append(heavy); panel.margin.setCurrentIndex(2)                   # design margin 1.50
    panel.find_drive()
    best = panel.best_pair(panel.ranking)
    assert best and best['result'] == 'MARGINAL' and 'best MARGINAL set' in host.messages[-1][1] and 'NO executable PASS' in host.messages[-1][1]


def test_envelope_counts_runs_not_clicks_and_names_the_drive(qt):
    host, panel = _host(qt)
    host.data_model.rows = _rows(10.)
    panel.analyse_last_run(); panel.analyse_last_run()
    assert len(panel.demands) == 1 and 'covers 1 run(s)' in host.messages[-1][1]
    assert panel.budget.toPlainText().startswith('ROWS FROM: gear ratio 10 (rows') and 'BASELINE / SYNTHETIC RESEARCH CONFIGURATION' in panel.budget.toPlainText()
    host.data_model.rows = _rows(10., n=150)                                          # a new run → new rows object
    panel.analyse_last_run()
    assert len(panel.demands) == 2 and 'covers 2 run(s)' in host.messages[-1][1]


def test_analyse_after_apply_warns_about_stale_rows(qt):
    host, panel = _host(qt)
    host.data_model.rows = _rows(10.)                                                 # run with the fixture (i = 10)
    panel.analyse_last_run(); assert host.messages[-1][0] == 'INFO'
    panel.demands.append(DEMAND); panel.find_drive(); panel.apply_design()          # i = 5 now installed
    panel.analyse_last_run()
    level, text = host.messages[-1]
    assert level == 'WARNING' and 'ratio 10' in text and 'ratio 5' in text and 'run again' in text
    assert panel.last_eval['ratio'] == 10.                                           # joint speed evaluated with the run's own ratio
    assert 'linear design (rigid body + back-EMF)' in [m for _, m in host.messages if m.startswith('DESIGN APPLIED')][-1]


def test_disabled_controls_say_why_and_busy_is_exposed(qt):
    host, panel = _host(qt)
    assert not panel.revert.isEnabled() and panel.revert.toolTip().startswith('Disabled: ')
    assert panel.busy() is False
    panel.demands.append(DEMAND); panel.find_drive(); panel.apply_design()
    assert panel.revert.isEnabled() and not panel.revert.toolTip().startswith('Disabled: ')
    panel._set_enabled(panel.compare_button, False, 'test reason')
    assert panel.compare_button.toolTip() == 'Disabled: test reason'
    panel._set_enabled(panel.compare_button, True, '')
    assert not panel.compare_button.toolTip().startswith('Disabled')
    assert 'PASS threshold' in panel.margin.toolTip()

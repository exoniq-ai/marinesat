"""Defects found by the real-GUI user flow (examples/phase3_user_flow.py) and fixed at their cause.
Pure tests run headless; Qt tests use the offscreen pattern of tests/test_phase2_advanced_gui.py."""
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application import run_verdict as rv
from marine_sat_sim.application.project import new_project
from marine_sat_sim.drive_design import apply as da
from marine_sat_sim.drive_design.products import binding_values, library_candidates

FIXTURE = 'synthetic.baseline.motor'
GP42C = 'manufacturer.maxon.203115'          # ratio 12.25; catalog max. efficiency 81 % only in component_bindings.json
KBMS = 'reference.kollmorgen.kbms-35x01-a'
SIMULATED = 'SIMULATED 7.35 N m (lossless gear)'
RATED = 'RATED 5.95 N m (catalog max. efficiency)'


def gp42c_project(requirement=.25):
    p = new_project()
    da.apply_to_project(p, da.design_record(FIXTURE, FIXTURE, GP42C, 1.25, 2., source='APPLY DESIGN (user)'))
    p.display = dict(p.display, pointing_requirement_deg=requirement)
    return p.validate_project(True)


def rows_of(errors, dt=.002):
    return [dict(time_s=i*dt, pointing_error_deg=float(e)) for i, e in enumerate(errors)]


# ------------------------------------------------------------------------------------------------ two capacities, both named
def test_capacity_names_the_simulated_and_the_rated_number():
    p = gp42c_project()
    assert da.capacity_labels(p) == f'{SIMULATED} · {RATED}'
    assert da.capacity_labels(new_project()) == 'SIMULATED 6.00 N m (lossless gear)'          # the fixture gear is the model: no second number
    cap = da.capacity(p)['az_available_Nm']
    with binding_values():
        assert da.capacity(p)['az_available_Nm'] == pytest.approx(5.9535) and cap == pytest.approx(7.35)


def test_rated_number_is_unknown_when_the_catalog_has_no_efficiency(monkeypatch):
    import dataclasses
    p = gp42c_project(); real = da.installed_specs
    monkeypatch.setattr(da, 'installed_specs', lambda project: (lambda a, e, g: (a, e, dataclasses.replace(g, efficiency=None, T_cont=None)))(*real(project)))
    text = da.capacity_labels(p)
    assert text == f'{SIMULATED} · RATED UNKNOWN (gearbox efficiency not in the catalog)'


def test_hud_line_and_drive_panel_line_carry_both_numbers_and_keep_the_old_text():
    from marine_sat_sim.gui.drive_design import status_line
    line = status_line(gp42c_project())
    assert SIMULATED in line and RATED in line and 'capacity 5.95 N m' in line                 # the existing wording stays
    assert da.hud_status(new_project()).startswith('DRIVE BASELINE · synthetic research fixture · capacity 6.00 N m (current-limited)')


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def host(qt, project):
    from PySide6.QtWidgets import QMainWindow
    h = QMainWindow(); h.project = project; h.project_path = None; h.messages = []
    h.message = lambda level, text: h.messages.append((level, text)); h.mark_dirty = lambda: None; h.safe = lambda fn: fn()
    h.require_editable = lambda: None; h.data_model = SimpleNamespace(rows=[]); h.controller = SimpleNamespace(run_folder=None)
    h.viewport = SimpleNamespace(install_components=lambda project: None)
    h.install_project = lambda project, path=None: setattr(h, 'project', project)
    return h


def test_analyse_last_run_states_both_capacities(qt):
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    h = host(qt, gp42c_project()); panel = DriveDesignPanel(h)
    az, el = math.radians(160.), math.radians(46.)
    h.data_model.rows = [dict(time_s=k*.01, pointing_error_deg=35., antenna_azimuth_rad=az, antenna_elevation_rad=el, target_azimuth_rad=az, target_elevation_rad=el,
                              az_motor_position_rad=az*12.25, el_motor_position_rad=el*12.25, wind_speed_mps=15., az_joint_required_torque_Nm=5., el_joint_required_torque_Nm=6.,
                              az_wind_torque_Nm=5., el_wind_torque_Nm=6.) for k in range(2001)]
    panel.analyse_last_run()
    assert f'CAPACITY · {SIMULATED} · {RATED}' in panel.budget.toPlainText()


# ------------------------------------------------------------------------------------------------ short runs name their window
def test_reason_line_of_a_short_run_names_the_tracking_window():
    project = new_project(); project.display = dict(project.display, pointing_requirement_deg=.25)
    manifest = rm.build(project).to_dict()
    short = rv.evaluate(rows_of([1.]*1000), manifest)                                  # 0 … 2.0 s
    assert short['window_s'] == [.3, pytest.approx(1.998)]
    assert rv.result_line(short).startswith('RESULT: REQUIREMENT 0.25° NOT MET · 0.0 % WITHIN · RMS 1.00° · NOT ATTRIBUTED (window 0.3–2.0 s)')
    assert short['primary_reason'] == 'NOT ATTRIBUTED'                                  # the stored reason itself is unchanged
    long = rv.evaluate(rows_of([1.]*10001), manifest)                                  # 20 s: nothing added
    assert '(window' not in rv.result_line(long) and rv.result_line(long).startswith('RESULT: REQUIREMENT 0.25° NOT MET · 0.0 % WITHIN · RMS 1.00° · NOT ATTRIBUTED')
    assert '(window' not in rv.result_line(rv.evaluate(rows_of([.1]*1000), manifest))  # MET carries no reason


# ------------------------------------------------------------------------------------------------ OPEN lists the project files
def test_open_dialog_filter_shows_json_projects(monkeypatch):
    from marine_sat_sim.gui import main as gm
    seen = {}
    monkeypatch.setattr(gm.QFileDialog, 'getOpenFileName', lambda parent, caption, directory, name_filter: seen.update(name_filter=name_filter) or ('', ''))
    gm.MainWindow.open_dialog(SimpleNamespace(confirm_discard=lambda: True, safe=lambda fn: fn()))
    first = seen['name_filter'].split(';;')[0]
    patterns = first[first.index('(') + 1:first.index(')')].split()
    assert '*.msatproj' in patterns and '*.json' in patterns and seen['name_filter'].endswith('All files (*)')


# ------------------------------------------------------------------------------------------------ a missing supply says where to enter it
def test_refused_run_names_the_field_for_the_missing_supply_and_never_assumes_it():
    from marine_sat_sim.gui import advanced as ga
    p = new_project()
    ga.store(p, 'ADVANCED', {'az': {'motor': {'record_id': KBMS}}, 'el': {'motor': {'record_id': KBMS}}})
    reason = ga.run_block_reason(p)
    assert reason.startswith('ADVANCED ENGINEERING MODE refused:') and 'bus voltage UNKNOWN' in reason
    assert 'ENTER the drive supply in the ADVANCED ENGINEERING MODE panel' in reason and 'AZ: SUPPLY U_ll rms (PMSM) / EL: SUPPLY U_ll rms (PMSM)' in reason
    assert 'none is assumed' in reason and reason.endswith('Or select HISTORICAL.')
    ga.store(p, 'ADVANCED', {'az': {'motor': {'record_id': KBMS}, 'drive': {'supply_line_line_rms_V': 480.}}, 'el': {'motor': {'record_id': KBMS}}})
    only_el = ga.run_block_reason(p)
    assert 'EL: SUPPLY U_ll rms (PMSM)' in only_el and 'AZ:' not in only_el.split('→')[-1]
    ga.store(p, 'ADVANCED', {'az': {'motor': {'record_id': KBMS}, 'drive': {'supply_line_line_rms_V': 480.}}, 'el': {'motor': {'record_id': KBMS}, 'drive': {'supply_line_line_rms_V': 480.}}})
    assert ga.run_block_reason(p) is None


def test_per_axis_apply_that_is_refused_brings_the_advanced_panel_forward(qt):
    from marine_sat_sim.gui import advanced as ga
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    h = host(qt, new_project().validate_project(True)); shown = []
    h.advanced_dock = SimpleNamespace(show=lambda: shown.append('show'), raise_=lambda: shown.append('raise'))
    panel = DriveDesignPanel(h)
    panel.per_axis = {a: dict(motor=KBMS, gearbox='reference.neugart.ple080-i-5', motor_name='KBMS', gearbox_name='PLE080', ratio=5., result='PASS', torque_margin=3.) for a in ('az', 'el')}
    panel.apply_per_axis()
    assert ga.run_block_reason(h.project) is not None and shown == ['show', 'raise']
    assert 'ENTER the drive supply' in h.messages[-1][1]


def test_advanced_panel_widgets_do_not_widen_the_dock(qt):
    from PySide6.QtWidgets import QComboBox
    from marine_sat_sim.gui import advanced as ga
    panel = ga.AdvancedModePanel(host(qt, new_project().validate_project(True)))
    policy = QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
    assert all(box.sizeAdjustPolicy() == policy for box in panel.findChildren(QComboBox))
    assert all(w['design'].text() == 'design gains' and 'linear per-axis design' in w['design'].toolTip() for w in panel.axis.values())


# ------------------------------------------------------------------------------------------------ the clock names the project's End [s]
def test_clock_label_follows_the_end_time_while_idle(qt):
    from PySide6.QtWidgets import QLabel
    from marine_sat_sim.gui.main import MainWindow
    clock = QLabel('  t 0.000 s / 20 s   dt 0.002 s')                       # the construction default a loaded 4 s project used to keep
    fake = SimpleNamespace(controller=SimpleNamespace(state='READY', ACTIVE=('RUNNING', 'PAUSED')), project=SimpleNamespace(duration_s=4., dt_s=.002), clock=clock)
    MainWindow._show_end_time(fake)
    assert clock.text() == '  t 0.000 / 4 s   dt 0.002 s'
    fake.controller.state = 'RUNNING'; fake.project.duration_s = 9.
    MainWindow._show_end_time(fake)
    assert clock.text() == '  t 0.000 / 4 s   dt 0.002 s'                     # a running run owns the label


# ------------------------------------------------------------------------------------------------ every surface names the run record
def run_record(requirement=.25):
    project = new_project(); project.display = dict(project.display, pointing_requirement_deg=requirement)
    return rm.build(project).to_dict()


def test_hud_view_and_tracking_text_carry_the_manifest_id(qt):
    from marine_sat_sim.gui import run_gate
    from marine_sat_sim.gui.viewport import Viewport
    record = run_record(); mid = record['manifest_id']
    view = run_gate.hud_view(run_gate.ActiveRun(run_gate.COMPLETED, record, rv.evaluate(rows_of([1.]*1000), record)))
    assert view['manifest_id'] == mid
    fake = SimpleNamespace(run_view=view, _run_lines=Viewport._run_lines)
    lines = Viewport._hud_with_result(fake, 'BASE', dict(hud_mode='ENGINEERING', tracking={})).splitlines()
    assert lines[0].startswith('RUN RESULT: REQUIREMENT 0.25° NOT MET') and lines[1] == 'REQUIREMENT 0.25° (USER)' and lines[-2:] == ['BASE', f'RUN MANIFEST {mid[:12]}']
    assert Viewport._hud_with_result(fake, 'BASE', dict(hud_mode='ENGINEERING', tracking_visible=True)) == 'BASE'          # the tracking panel carries it (one 321 px view)
    text = Viewport.run_tracking_text(view, dict(state='OUT OF TOLERANCE', reason=None), dict(pointing_error_deg=1., antenna_azimuth_rad=0., antenna_elevation_rad=0.), 2., 'TARGET').splitlines()
    assert text[0].startswith('RUN RESULT') and text[-1] == f'RUN MANIFEST {mid[:12]}' and 'GEOMETRIC ONLY · RF NOT IMPLEMENTED' in text
    assert run_gate.hud_view(run_gate.ActiveRun(run_gate.REPLAY))['manifest_id'] is None          # NOT RECORDED: no id is invented


def test_analyse_and_export_name_the_manifest_of_the_run_on_screen(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    project = gp42c_project(); h = host(qt, project); record = rm.build(project).to_dict()
    h.active_run = run_gate.ActiveRun(run_gate.COMPLETED, record)
    panel = DriveDesignPanel(h)
    az, el = math.radians(160.), math.radians(46.)
    h.data_model.rows = [dict(time_s=k*.01, pointing_error_deg=35., antenna_azimuth_rad=az, antenna_elevation_rad=el, target_azimuth_rad=az, target_elevation_rad=el,
                              az_motor_position_rad=az*12.25, el_motor_position_rad=el*12.25, wind_speed_mps=15., az_joint_required_torque_Nm=5., el_joint_required_torque_Nm=6.,
                              az_wind_torque_Nm=5., el_wind_torque_Nm=6.) for k in range(2001)]
    panel.analyse_last_run()
    assert f"RUN MANIFEST · {record['manifest_id']}" in panel.budget.toPlainText()
    h.controller = SimpleNamespace(run_folder=str(tmp_path))
    meta = json.loads((panel.export()/'experiment_metadata.json').read_text(encoding='utf-8'))
    assert meta['run_manifest_id'] == record['manifest_id'] and meta['pointing_requirement_deg'] == .25
    h.active_run = run_gate.ActiveRun()                                                           # nothing on screen: the project's last run record (or NOT RECORDED)
    assert panel._run_manifest_id() is None
    h.project.display = dict(h.project.display, **{run_gate.LAST_RUN_KEY: dict(record, run=dict(status='COMPLETED'))})
    assert panel._run_manifest_id() == record['manifest_id']


# ------------------------------------------------------------------------------------------------ no requirement: no MET anywhere
def test_without_a_requirement_no_text_carries_a_met_rule_or_claim(qt):
    import re
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    def met_words(text):
        return re.findall(r'(?<![A-Z])(?:NOT MET|MET)(?![A-Z])', text)
    record = run_record(None)
    result = rv.evaluate(rows_of([1.]*1000), record)
    assert result['status'] == rv.NOT_DEFINED and not met_words(rv.detail_text(result)) and not met_words(rv.result_line(result))
    assert result['met_rule'] is None and not met_words(json.dumps(result))                    # the stored record (manifest dialog dump) carries none either
    defined = rv.evaluate(rows_of([1.]*1000), run_record(.25))
    assert 'MET RULE (DRIVE DESIGN)' in rv.detail_text(defined)                                # with a requirement the rule stays
    project = gp42c_project(requirement=None)
    project.display = {k: v for k, v in project.display.items() if k != 'pointing_requirement_deg'}
    h = host(qt, project); panel = DriveDesignPanel(h)
    az, el = math.radians(160.), math.radians(46.)
    h.data_model.rows = [dict(time_s=k*.01, pointing_error_deg=35., antenna_azimuth_rad=az, antenna_elevation_rad=el, target_azimuth_rad=az, target_elevation_rad=el,
                              az_motor_position_rad=az*12.25, el_motor_position_rad=el*12.25, wind_speed_mps=15., az_joint_required_torque_Nm=5., el_joint_required_torque_Nm=6.,
                              az_wind_torque_Nm=5., el_wind_torque_Nm=6.) for k in range(2001)]
    panel.analyse_last_run()
    text = panel.budget.toPlainText()
    assert 'NOT DEFINED' in text.upper() and not met_words(text)


# ------------------------------------------------------------------------------------------------ small windows: no panel over a panel
def test_scene_hud_and_tracking_panel_share_the_view_instead_of_overlapping():
    scene = (Path(__file__).resolve().parents[1]/'src/marine_sat_sim/gui/scene.qml').read_text(encoding='utf-8')
    assert 'id: trackingPanel' in scene and 'id: hudPanel' in scene and scene.count('fontSizeMode:Text.Fit') + scene.count('fontSizeMode: Text.Fit') >= 2
    assert 'trackingPanel.visible ? Math.max(60, parent.height - trackingPanel.height - 28)' in scene           # the HUD stays below the tracking panel
    assert 'hudShown ? Math.max(80,(parent.height-36)*.5)' in scene                                              # the tracking panel leaves the HUD half the view
    assert 'readonly property bool tinyView: height < 230' in scene and scene.count('!root.tinyView') >= 4       # tiny view: one panel, no dial / wind box / label on top of it
    assert 'trackingPanel.width+18' in scene and 'headingIndicator.visible ? 188 : 0' in scene                   # the label and the HUD stop at their neighbours


def test_open_bottom_panel_in_a_small_window_does_not_lie_under_the_tab_widget(qt):
    from PySide6.QtCore import Qt
    from PySide6.QtWidgets import QDockWidget, QLabel, QMainWindow, QTabWidget
    from marine_sat_sim.gui import responsive
    window = QMainWindow(); tabs = QTabWidget(); tabs.addTab(QLabel('3D'), '3D'); tabs.setMinimumSize(420, responsive.CENTRAL_MIN_PX); window.setCentralWidget(tabs)
    window.statusBar().showMessage('status')
    dock = QDockWidget('panel'); content = QLabel('x'); content.setMinimumHeight(160); dock.setWidget(content)
    window.addDockWidget(Qt.DockWidgetArea.BottomDockWidgetArea, dock)
    window.tabs = tabs; window.drive_dock = dock; window.setFixedSize(1100, 450); window.show(); qt.processEvents()
    assert responsive.fit_central(window) < responsive.CENTRAL_MIN_PX                          # not enough room for 360 + the panel: the tab widget gives way
    for _ in range(5):
        qt.processEvents()
    assert tabs.geometry().bottom() <= dock.geometry().top() + 1, (tabs.geometry(), dock.geometry())
    window.setFixedSize(1100, 900); qt.processEvents()
    assert responsive.fit_central(window) == responsive.CENTRAL_MIN_PX                         # a big window keeps the full minimum
    window.close()


def test_rated_basis_names_the_catalog_value_that_was_applied():
    p = new_project()
    da.apply_to_project(p, da.design_record(KBMS, KBMS, 'reference.neugart.ple080-i-5', 1.25, None))
    assert da.capacity_labels(p) == 'SIMULATED 64.11 N m (lossless gear) · RATED 62.83 N m (catalog efficiency)'          # record efficiency, not a MAX. value
    from marine_sat_sim.drive_design import run_context as rc
    motors, gears = da.catalogue()
    cap = rc._capacity_from({a: dict(motor=motors[KBMS], gearbox=gears['reference.neugart.ple080-i-5'], ratio=5.) for a in rc.AXES}, 'x')
    assert rc.capacity_text(cap) == da.capacity_labels(p)
    with binding_values():
        motors, gears = da.catalogue()
        cap = rc._capacity_from({a: dict(motor=motors[FIXTURE], gearbox=gears[GP42C], ratio=12.25) for a in rc.AXES}, 'x')
    assert rc.capacity_text(cap) == f'{SIMULATED} · {RATED}'
    plain = rc._capacity_from({a: dict(motor=motors[FIXTURE], gearbox=da.catalogue()[1][GP42C], ratio=12.25) for a in rc.AXES}, 'x')
    assert rc.capacity_text(plain) == f'{SIMULATED} · RATED UNKNOWN (gearbox efficiency not in the catalog)'

"""Panels on the RUN gate and the run on screen: DRIVE DESIGN, ADVANCED, components, experiments, 3D HUD. Qt offscreen; no MainWindow is
instantiated (pattern of tests/test_drive_design_gui.py). Runs no solver."""
import csv
import inspect
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application import run_verdict as rv
from marine_sat_sim.application.project import new_project
from marine_sat_sim.drive_design import apply as da

DATA = Path(__file__).with_name('data')
USER = 'USER-DEFINED POINTING ERROR REQUIREMENT'


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def rows_14():
    with (DATA/'run_rows_14.csv').open(encoding='utf-8', newline='') as stream:
        return [{k: (v == 'True' if v in ('True', 'False') else float(v)) for k, v in row.items()} for row in csv.DictReader(stream)]


def manifest(requirement=.25):
    project = new_project()
    display = dict(project.display); display.pop('pointing_requirement_deg', None)
    if requirement:
        display['pointing_requirement_deg'] = requirement
    project.display = display
    return rm.build(project).to_dict()


def drive_host(qt):
    from PySide6.QtWidgets import QMainWindow
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    host = QMainWindow(); host.project = new_project().validate_project(True); host.project_path = None; host.messages = []
    host.message = lambda level, text: host.messages.append((level, text)); host.mark_dirty = lambda: None; host.safe = lambda fn: fn()
    host.require_editable = lambda: None; host.data_model = SimpleNamespace(rows=[]); host.controller = SimpleNamespace(run_folder=None)
    host.viewport = SimpleNamespace(install_components=lambda project: None)
    def install_project(project, path=None):
        host.project = project
        host.drive_design.sync_from_project()
    host.install_project = install_project
    panel = DriveDesignPanel(host); host.drive_design = panel
    return host, panel


def record_of(panel, gearbox=None):
    return da.design_record(panel.az_motor.currentData(), panel.el_motor.currentData(), gearbox or panel.gearbox.currentData(), 1.25, None, source='test')


# ---------------------------------------------------------------- DRIVE DESIGN hooks
def test_drive_boxes_are_pending_against_the_baseline_and_the_record(qt):
    from marine_sat_sim.gui.drive_design import CANDIDATE_TEXT
    host, panel = drive_host(qt)
    assert panel.pending_edits() == [] and panel.candidate.isHidden() and panel.candidate.text() == CANDIDATE_TEXT
    first = panel.az_motor.currentIndex()
    panel.az_motor.setCurrentIndex(first + 1)
    edits = panel.pending_edits()
    assert len(edits) == 1 and edits[0].startswith('drive: selected ') and 'active baseline drive' in edits[0] and not panel.candidate.isHidden()
    panel.az_motor.setCurrentIndex(first)
    assert panel.pending_edits() == [] and panel.candidate.isHidden()
    record = record_of(panel); da.apply_to_project(host.project, record); panel.sync_from_project()
    assert panel.pending_edits() == []
    panel.el_motor.setCurrentIndex((panel.el_motor.currentIndex() + 1) % panel.el_motor.count())
    assert record['label'] in panel.pending_edits()[0] and not panel.candidate.isHidden()


def test_a_record_item_the_box_cannot_show_is_not_a_permanent_pending(qt):
    host, panel = drive_host(qt)
    record = record_of(panel); da.apply_to_project(host.project, record); panel.sync_from_project()
    host.project.display['drive_design'] = dict(host.project.display['drive_design'], gearbox='not listed')
    assert panel._expected_boxes()[2] == panel._box_ids()[2] and panel.pending_edits() == []


def test_apply_pending_is_apply_design(qt, monkeypatch):
    host, panel = drive_host(qt); calls = []
    monkeypatch.setattr(panel, 'apply_design', lambda: calls.append('applied'))
    panel.apply_pending()
    assert calls == ['applied']


def test_find_drive_selection_shows_as_a_candidate_until_applied(qt):
    from test_master_drive_design_gui import DEMAND
    host, panel = drive_host(qt)
    panel.demands.append(DEMAND); panel.find_drive()
    assert not panel.candidate.isHidden() and panel.pending_edits()
    panel.apply_pending()
    assert panel.candidate.isHidden() and panel.pending_edits() == [] and da.active_record(host.project)


def test_set_requirement_is_refused_during_a_run_and_the_box_goes_back(qt):
    host, panel = drive_host(qt)
    host.project.display = dict(host.project.display, pointing_requirement_deg=.25); panel.sync_from_project()
    def busy():
        raise ValueError('Stop the simulation and wait for it to finish before changing configuration.')
    host.require_editable = busy
    with pytest.raises(ValueError, match='Stop the simulation'):
        panel.set_requirement(1.)
    assert host.project.display['pointing_requirement_deg'] == .25 and panel.requirement.value() == .25


def test_apply_design_is_refused_during_a_run(qt):
    host, panel = drive_host(qt)
    def busy():
        raise ValueError('Reset replay before changing physical configuration.')
    host.require_editable = busy
    with pytest.raises(ValueError, match='Reset replay'):
        panel.apply_design()
    assert da.active_record(host.project) is None


def test_set_editable_locks_requirement_and_apply_with_a_reason(qt):
    host, panel = drive_host(qt)
    panel.set_editable(False, 'run active')
    assert not panel.requirement.isEnabled() and not panel.apply_button.isEnabled() and panel.apply_button.toolTip() == 'Disabled: run active'
    panel.set_editable(True, '')
    assert panel.requirement.isEnabled() and panel.apply_button.isEnabled()


def test_main_locks_the_panel_with_the_rest_of_the_configuration():
    from marine_sat_sim.gui.main import MainWindow
    assert 'drive_design.set_editable' in inspect.getsource(MainWindow.set_locked)


def on_screen(host, state, data=None, result=None):
    from marine_sat_sim.gui import run_gate
    host.active_run = run_gate.ActiveRun(state, data, result)


def test_criterion_comes_from_the_manifest_of_the_run_on_screen(qt):
    from marine_sat_sim.gui import run_gate
    host, panel = drive_host(qt)
    host.project.display = dict(host.project.display, pointing_requirement_deg=1.)
    assert panel._criterion() == 1.                                       # no run on screen: the project
    on_screen(host, run_gate.COMPLETED, manifest(.25)); assert panel._criterion() == .25
    on_screen(host, run_gate.COMPLETED, manifest(None)); assert panel._criterion() == 0.
    on_screen(host, run_gate.REPLAY, None); assert panel._criterion() == 0.        # old replay: today's requirement is not its criterion
    on_screen(host, run_gate.NONE); assert panel._criterion() == 1.


def test_analyse_last_run_shows_the_same_result_as_the_strip(qt):
    from marine_sat_sim.gui import run_gate
    host, panel = drive_host(qt)
    rows = rows_14(); data = manifest(.25); result = rv.evaluate(rows, data)
    host.controller = SimpleNamespace(run_folder=None, bus=SimpleNamespace(all_rows=lambda: rows), metadata={})
    on_screen(host, run_gate.COMPLETED, data, result)
    panel.analyse_last_run()
    text = panel.budget.toPlainText()
    assert panel.last_eval['run_result'] is result and rv.result_line(result) in text
    assert 'COMMAND ERROR' in text and 'WIND-ONSET TRANSIENT' in text
    assert 'NOT ATTRIBUTED' not in text and 'UNATTRIBUTED' not in text
    headline = next(m for level, m in host.messages if 'TRACKING REQUIREMENT' in m)
    assert 'PRIMARY CAUSE: COMMAND ERROR' in headline


def test_analyse_without_a_recorded_result_evaluates_the_same_way(qt):
    host, panel = drive_host(qt)
    rows = rows_14()
    host.project.display = dict(host.project.display, pointing_requirement_deg=.25)
    host.controller = SimpleNamespace(run_folder=None, bus=SimpleNamespace(all_rows=lambda: rows), metadata={})
    panel.analyse_last_run()
    assert panel.last_eval['run_result']['primary_reason'] == rv.evaluate(rows, manifest(.25))['primary_reason']


def test_rows_of_a_run_still_going_can_never_read_met(qt):
    from marine_sat_sim.gui import run_gate
    host, panel = drive_host(qt)
    rows = [dict(time_s=i*.002, pointing_error_deg=.1) for i in range(400)]
    on_screen(host, run_gate.RUNNING, rm.build(new_project()))
    host.active_run.manifest = manifest(.25)
    result = panel._run_result(rows)
    assert result['status'] == rv.NOT_EVALUATED and result['partial'] and 'NO MET CLAIM' in result['primary_reason']


def test_export_takes_requirement_and_result_from_the_run(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = drive_host(qt)
    rows = rows_14(); data = manifest(.25); result = rv.evaluate(rows, data)
    host.project.display = dict(host.project.display, pointing_requirement_deg=2.)      # changed after the run
    host.controller = SimpleNamespace(run_folder=str(tmp_path), bus=SimpleNamespace(all_rows=lambda: rows), metadata={})
    on_screen(host, run_gate.COMPLETED, data, result)
    panel.analyse_last_run()
    meta = json.loads((panel.export()/'experiment_metadata.json').read_text(encoding='utf-8'))
    assert meta['pointing_requirement_deg'] == .25 and meta['run_result']['status'] == rv.NOT_MET
    assert meta['tracking_verdict']['engineering_reason'].startswith('POINTING LOSS — COMMAND ERROR')


def test_compare_goes_through_the_gate_before_reading_the_record(qt, monkeypatch):
    host, panel = drive_host(qt); actions = []
    host.confirm_pending = lambda action: (actions.append(action), False)[1]
    assert panel.compare_designs() is None and actions == ['COMPARE'] and panel._thread is None
    host.confirm_pending = lambda action: True
    with pytest.raises(ValueError, match='APPLY DESIGN first'):
        panel.compare_designs()


# ---------------------------------------------------------------- ADVANCED
def advanced_host(qt):
    from PySide6.QtWidgets import QMainWindow
    from marine_sat_sim.gui.advanced import AdvancedModePanel
    host = QMainWindow(); host.project = new_project().validate_project(True); host.messages = []
    host.message = lambda level, text: host.messages.append((level, text)); host.mark_dirty = lambda: None; host.safe = lambda fn: fn()
    host.require_editable = lambda: None
    return host, AdvancedModePanel(host)


def test_advanced_reports_an_invalid_selection_and_cannot_apply_it(qt):
    host, panel = advanced_host(qt)
    assert panel.pending_edits() == []
    panel.apply_pending()                                                  # nothing pending: no error
    panel.pending_error = 'ADVANCED ENGINEERING MODE selection invalid: x'
    assert panel.pending_edits() == ['advanced: ADVANCED ENGINEERING MODE selection invalid: x']
    with pytest.raises(ValueError, match='selection invalid'):
        panel.apply_pending()


def test_advanced_selection_is_refused_during_a_run_and_the_boxes_go_back(qt):
    from marine_sat_sim.gui import advanced as ga
    host, panel = advanced_host(qt)
    def busy():
        raise ValueError('Stop the simulation first.')
    host.require_editable = busy
    panel.mode.setCurrentIndex(panel.mode.findData('ADVANCED'))
    assert ga.stored(host.project)['mode'] == 'HISTORICAL' and panel.mode.currentData() == 'HISTORICAL'
    assert any('not changed: Stop the simulation first.' in text for _, text in host.messages)
    host.require_editable = lambda: None
    panel.mode.setCurrentIndex(panel.mode.findData('ADVANCED'))
    assert ga.stored(host.project)['mode'] == 'ADVANCED'


# ---------------------------------------------------------------- component inspector
def test_workspace_reports_and_applies_the_component_inspector(qt):
    from PySide6.QtWidgets import QLineEdit, QWidget
    from marine_sat_sim.gui import run_gate
    from marine_sat_sim.gui.components import ComponentsWorkspace
    frame = QWidget(); edit = QLineEdit('0.2', frame); edit.setObjectName('physics_K'); calls = []
    frame.apply_physics = lambda: calls.append(edit.text())
    host = SimpleNamespace(inspector=SimpleNamespace(widget=lambda: frame))
    workspace = SimpleNamespace(main=host)
    run_gate.track_inspector(host, 'AZ Motor', [edit])
    assert ComponentsWorkspace.pending_edits(workspace) == []
    edit.setText('0.3')
    assert ComponentsWorkspace.pending_edits(workspace) == ['inspector: AZ Motor · physics_K 0.2 → 0.3']
    ComponentsWorkspace.apply_pending(workspace)
    assert calls == ['0.3']
    host.inspector = SimpleNamespace(widget=lambda: QWidget())
    with pytest.raises(ValueError, match='inspector page changed'):
        ComponentsWorkspace.apply_pending(workspace)


def test_component_inspector_exposes_its_apply_to_the_gate():
    from marine_sat_sim.gui import components
    assert 'frame.apply_physics=apply_physics' in inspect.getsource(components.inspector)


# ---------------------------------------------------------------- batch
def batch_widget(project, frozen=None, confirm=None):
    from marine_sat_sim.gui.experiments import ExperimentsWidget
    log = []
    main = SimpleNamespace(project=project, require_editable=lambda: None, components_workspace=None, controller=SimpleNamespace(thread=None))
    if confirm is not None:
        main.confirm_pending = confirm
    return log, SimpleNamespace(main=main, runner=SimpleNamespace(start=lambda: log.append('started')), events=SimpleNamespace(appendPlainText=log.append),
                                store=SimpleNamespace(experiment=SimpleNamespace(baseline=SimpleNamespace(project=frozen or project)))), ExperimentsWidget.start_batch


def test_batch_refuses_a_drive_design_or_advanced_project_and_says_why(qt):
    from marine_sat_sim.gui import advanced as ga
    host, panel = drive_host(qt)
    designed = da.apply_to_project(new_project().validate_project(True), record_of(panel))
    log, widget, start = batch_widget(designed)
    with pytest.raises(ValueError, match='batch runs do not apply the DRIVE DESIGN record'):
        start(widget)
    assert log == []
    log, widget, start = batch_widget(new_project().validate_project(True), frozen=designed)       # the frozen definition counts too
    with pytest.raises(ValueError, match='BATCH REFUSED'):
        start(widget)
    advanced = new_project().validate_project(True); ga.store(advanced, 'ADVANCED', ga.stored(advanced)['spec'])
    log, widget, start = batch_widget(advanced)
    with pytest.raises(ValueError, match='ADVANCED ENGINEERING MODE'):
        start(widget)
    assert log == []


def test_batch_runs_the_baseline_project_through_the_gate(qt):
    actions = []
    log, widget, start = batch_widget(new_project().validate_project(True), confirm=lambda action: (actions.append(action), False)[1])
    start(widget)
    assert actions == ['BATCH'] and log == []
    log, widget, start = batch_widget(new_project().validate_project(True), confirm=lambda action: True)
    start(widget)
    assert log[0] == 'started'
    log, widget, start = batch_widget(new_project().validate_project(True))    # hosts without the gate keep working
    start(widget)
    assert log[0] == 'started'


# ---------------------------------------------------------------- what the 3D view is told
@pytest.mark.parametrize('data, expected', [(manifest(.25), 'REQUIREMENT 0.25° (USER)'), (manifest(None), 'REQUIREMENT NOT DEFINED'), (None, 'REQUIREMENT NOT RECORDED')])
def test_requirement_line(qt, data, expected):
    from marine_sat_sim.gui import run_gate
    assert run_gate.hud_view(run_gate.ActiveRun(run_gate.REPLAY, data))['requirement'] == expected


def test_view_exists_only_for_a_run_on_screen_and_shows_a_result_only_when_finished(qt):
    from marine_sat_sim.gui import run_gate
    assert run_gate.hud_view(run_gate.ActiveRun()) is None
    running = run_gate.hud_view(run_gate.ActiveRun(run_gate.RUNNING, rm.build(new_project())))
    assert running['result'] is None and running['colour'] is None and running['drive_line'] is None
    result = rv.evaluate(rows_14(), manifest())
    done = run_gate.hud_view(run_gate.ActiveRun(run_gate.COMPLETED, manifest(), result))
    assert done['result'].startswith('RUN RESULT: REQUIREMENT 0.25° NOT MET') and done['colour'] == run_gate.RESULT_COLOUR[rv.NOT_MET]
    old = run_gate.hud_view(run_gate.ActiveRun(run_gate.REPLAY))
    assert old['result'] == 'RUN RESULT: NOT RECORDED' and old['drive_line'] == 'DRIVE NOT RECORDED' and old['colour'] == run_gate.RESULT_OTHER_COLOUR


_VIEWPORT = []


def viewport(qt):
    """One Viewport for the module: its meshes are heavy, and these tests need only its text and policy paths."""
    from marine_sat_sim.gui.viewport import Viewport
    if not _VIEWPORT:
        _VIEWPORT.append(Viewport())
    vp = _VIEWPORT[0]
    vp.set_run_view(None); vp.tracking_policy = {}; vp._run_drive_line = None; vp.drive_state = 'BASELINE'
    vp.bridge.value.update(hud_mode='ENGINEERING', mode='COMPLETED', tracking_visible=False, drive_design='', drive_capacity={}, drive_capacity_note=None)
    return vp


def sample(**kw):
    from test_master_gui_b import _row
    return _row(**kw)


def view_of(state, data, result=None):
    from marine_sat_sim.gui import run_gate
    return run_gate.hud_view(run_gate.ActiveRun(state, data, result))


def test_finished_run_leads_with_its_result_and_never_ends_green(qt):
    from marine_sat_sim.gui import run_gate
    vp = viewport(qt); rows = rows_14(); result = rv.evaluate(rows, manifest())
    vp.set_run_view(view_of(run_gate.COMPLETED, manifest(), result))
    vp.present(sample(pointing_error_deg=.14))                              # last sample inside 0.25°: the instant state is a lock
    f = vp.bridge.value
    assert f['tracking']['locked'] and f['tracking_colour'] == run_gate.RESULT_COLOUR[rv.NOT_MET]
    lines = f['tracking_text'].splitlines()
    assert lines[0].startswith('RUN RESULT: REQUIREMENT 0.25° NOT MET') and lines[1] == 'REQUIREMENT 0.25° (USER)' and lines[2] == 'INSTANT: GEOMETRIC POINTING LOCK'
    assert 'criterion' not in f['tracking_text'] and 'LOCK CRITERION' not in f['tracking_text']
    assert f['hud_text'].startswith('RUN RESULT: REQUIREMENT 0.25° NOT MET') and 'COMMAND ERROR' not in lines[0] and 'NEXT' not in lines[0]
    vp.bridge.value['tracking_visible'] = True; vp.present(sample(pointing_error_deg=.14))     # the panel leads with it: not twice
    assert not vp.bridge.value['hud_text'].startswith('RUN RESULT') and vp.bridge.value['tracking_text'].startswith('RUN RESULT')
    scene = (Path(__file__).resolve().parents[1]/'src/marine_sat_sim/gui/scene.qml').read_text(encoding='utf-8')
    assert 'color:root.f.tracking_colour ||' in scene


def test_run_in_progress_keeps_the_instant_colour_and_no_result(qt):
    from marine_sat_sim.gui import run_gate
    vp = viewport(qt)
    vp.set_run_view(view_of(run_gate.RUNNING, manifest()))
    vp.present(sample(pointing_error_deg=.14))
    f = vp.bridge.value
    assert f['tracking_colour'] == '' and f['tracking_text'].splitlines()[0] == 'REQUIREMENT 0.25° (USER)'
    assert f['hud_text'].splitlines()[0] == 'REQUIREMENT 0.25° (USER)'


def test_requirement_of_the_run_wins_over_the_project_on_screen(qt):
    from marine_sat_sim.gui import run_gate
    vp = viewport(qt); project = new_project().validate_project(True)
    project.display = dict(project.display, pointing_requirement_deg=5.)
    vp.install_components(project)
    assert math.degrees(vp.tracking_policy['pointing_tolerance_rad']) == pytest.approx(5.)
    vp.set_run_view(view_of(run_gate.COMPLETED, manifest(.25), rv.evaluate(rows_14(), manifest())))
    assert math.degrees(vp.tracking_policy['pointing_tolerance_rad']) == pytest.approx(.25)
    vp.install_components(project)                                          # a later reinstall does not bring the project's value back
    assert math.degrees(vp.tracking_policy['pointing_tolerance_rad']) == pytest.approx(.25)
    vp.present(sample(pointing_error_deg=1.)); assert not vp.bridge.value['tracking']['locked']
    vp.set_run_view(None)
    assert math.degrees(vp.tracking_policy['pointing_tolerance_rad']) == pytest.approx(5.) and vp.bridge.value['tracking_colour'] == ''


def test_old_replay_has_no_criterion_of_today_and_shows_not_recorded(qt):
    from marine_sat_sim.gui import run_gate
    vp = viewport(qt); project = new_project().validate_project(True)
    project.display = dict(project.display, pointing_requirement_deg=5.)
    vp.install_components(project)
    vp.set_run_view(view_of(run_gate.REPLAY, None))
    assert 'pointing_tolerance_rad' not in vp.tracking_policy
    vp.present(sample(pointing_error_deg=.1, az_joint_required_torque_Nm=1., el_joint_required_torque_Nm=1.))
    f = vp.bridge.value
    assert f['drive_capacity'] == {} and f['drive_status'] == 'DRIVE NOT RECORDED' and 'DRIVE NOT RECORDED' in f['hud_text'] and 'torque margin' not in f['hud_text']
    assert f['tracking_text'].splitlines()[:3] == ['RUN RESULT: NOT RECORDED', 'REQUIREMENT NOT RECORDED', 'INSTANT: TRACKING · CRITERION NOT DEFINED']
    assert f['hud_text'].splitlines()[:2] == ['RUN RESULT: NOT RECORDED', 'REQUIREMENT NOT RECORDED']


def test_recorded_scenario_criterion_gets_its_own_line(qt):
    from marine_sat_sim.gui import run_gate
    vp = viewport(qt)
    vp.set_run_view(view_of(run_gate.COMPLETED, manifest(.25), rv.evaluate(rows_14(), manifest())))
    vp.present(sample(pointing_error_deg=.5, tracking_tolerance_rad=math.radians(1.)))
    lines = vp.bridge.value['tracking_text'].splitlines()
    assert lines[1:4] == ['REQUIREMENT 0.25° (USER)', 'LOCK CRITERION 1° (RECORDED SCENARIO)', 'INSTANT: GEOMETRIC POINTING LOCK']
    assert vp.bridge.value['hud_text'].splitlines()[1:3] == ['REQUIREMENT 0.25° (USER)', 'LOCK CRITERION 1° (RECORDED SCENARIO)']


def test_drive_margin_line_is_instant_while_a_run_is_on_screen(qt):
    from marine_sat_sim.gui import run_gate
    vp = viewport(qt); project = new_project().validate_project(True); vp.install_components(project)
    vp.bridge.value['drive_design'] = 'DESIGN'
    row = sample(pointing_error_deg=.1, az_joint_required_torque_Nm=1., el_joint_required_torque_Nm=1.)
    vp.present(row); assert '\nDRIVE DESIGN · torque margin' in vp.bridge.value['hud_text']       # no run on screen: unchanged
    vp.set_run_view(view_of(run_gate.COMPLETED, manifest(.25), rv.evaluate(rows_14(), manifest())))
    vp.bridge.value['drive_design'] = 'DESIGN'
    vp.present(row); assert '\nINSTANT DRIVE DESIGN · torque margin' in vp.bridge.value['hud_text']


def test_the_end_of_a_run_updates_the_last_frame_without_a_new_sample(qt):
    from marine_sat_sim.gui import run_gate
    vp = viewport(qt); data = manifest(.25)
    vp.set_run_view(view_of(run_gate.RUNNING, data)); vp.present(sample(pointing_error_deg=.14))
    assert 'RUN RESULT' not in vp.bridge.value['tracking_text']
    vp.set_run_view(view_of(run_gate.COMPLETED, data, rv.evaluate(rows_14(), data)))
    assert vp.bridge.value['tracking_text'].startswith('RUN RESULT') and vp.bridge.value['hud_text'].startswith('RUN RESULT')
    vp.lifecycle_state('COMPLETED', sample(pointing_error_deg=.14))
    assert vp.bridge.value['hud_text'].startswith('RUN RESULT')


def test_paper_hud_stays_clean(qt):
    from marine_sat_sim.gui import run_gate
    vp = viewport(qt); vp.bridge.value['hud_mode'] = 'PAPER'
    vp.set_run_view(view_of(run_gate.COMPLETED, manifest(.25), rv.evaluate(rows_14(), manifest())))
    vp.present(sample(pointing_error_deg=.14))
    assert 'RUN RESULT' not in vp.bridge.value['hud_text']


# ---------------------------------------------------------------- replay and report records
def test_overlay_puts_the_side_file_drive_and_requirement_on_the_replay_project(qt):
    from marine_sat_sim.gui import run_gate
    host, panel = drive_host(qt)
    designed = da.apply_to_project(new_project().validate_project(True), record_of(panel))
    designed.display = dict(designed.display, pointing_requirement_deg=.25)
    data = rm.build(designed).to_dict()
    replay = new_project().validate_project(True); replay.display = dict(replay.display, pointing_requirement_deg=9.)
    run_gate.overlay_record(replay, (Path('x'), data))
    assert replay.display['pointing_requirement_deg'] == .25 and da.active_record(replay)['label'] == da.active_record(designed)['label']
    run_gate.overlay_record(replay, (None, None))
    assert 'pointing_requirement_deg' not in replay.display and da.active_record(replay) is None


def test_load_replay_reads_the_record_before_the_visual_install():
    from marine_sat_sim.gui.main import MainWindow
    source = inspect.getsource(MainWindow.load_replay)
    assert source.index('run_gate.overlay_record') < source.index('install_components') < source.index('run_gate.replay_loaded')


def test_result_report_sits_beside_the_side_file_and_report_md_is_untouched(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    folder = tmp_path/'runs'/'RUN-1'; folder.mkdir(parents=True)
    data = rm.finalize(manifest(.25), dict(run_id='RUN-1', run_state='COMPLETED'), run_folder=folder)
    data['result'] = rv.evaluate(rows_14(), data)
    rm.write_sidecar(data, run_gate.sidecar_path(folder, 'RUN-1'))
    path = run_gate.write_result_report(folder)
    text = path.read_text(encoding='utf-8')
    assert path.name == 'RUN-1.result.md' and path.parent.name == run_gate.MANIFEST_DIR and sorted(p.name for p in folder.iterdir()) == []
    assert '- Requirement: 0.25°' in text and 'COMMAND ERROR' in text
    assert run_gate.write_result_report(tmp_path/'runs'/'RUN-2') is None

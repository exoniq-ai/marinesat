"""Red team 4 (outputs/phase3_20261104/redteam4/REPORT.md): RT4-01 … RT4-18. Real panels and gui/run_gate functions on a host window, Qt offscreen; only the COMPARE test runs the solver,
for a fraction of a second. The real-window versions are outputs/phase3_20261104/redteam4/fix/."""
import csv
import ctypes
import json
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application import run_verdict as rv
from marine_sat_sim.drive_design import apply as da
from marine_sat_sim.drive_design import run_context as rc
from marine_sat_sim.drive_design.products import bindings_active, library_candidates
from test_redteam1_a import GP42C, KBMS, PLE5, do_run, host_with_panel, project_of, recorded
from test_redteam2 import design_like_project, installed, real_gearbox

RE40 = 'manufacturer.maxon.148866'


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


@pytest.fixture(autouse=True)
def no_real_folder_dialog(monkeypatch):
    from marine_sat_sim.gui import drive_design as gd
    monkeypatch.setattr(gd.QFileDialog, 'getExistingDirectory', staticmethod(lambda *a, **k: ''))


@pytest.fixture()
def library_config():
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.parametric.assembly import from_project
    return from_project(new_project().validate_project(True))


def exported(panel):
    return json.loads((panel.export()/'experiment_metadata.json').read_text(encoding='utf-8'))


def at_margin(panel, margin):
    panel.margin.setCurrentIndex(panel.margin.findData(margin))


def found(qt, tmp_path, margin=1.):
    """A run, then FIND at this margin; the boxes hold a pair of the ranking."""
    host, panel = host_with_panel(qt, tmp_path)
    host.project = project_of(.25, wind=3.)
    do_run(host, tmp_path, recorded(14)); at_margin(panel, margin); panel.find_drive()
    for box, value in ((panel.az_motor, KBMS), (panel.el_motor, KBMS), (panel.gearbox, PLE5)):
        box.setCurrentIndex(box.findData(value))
    return host, panel


def rated_project(requirement=30.):
    """The pair of the report: a catalogue motor on a gearbox whose rating only the sourced rows hold."""
    project = real_gearbox(project_of(requirement), '203115').validate_project(True)
    from marine_sat_sim.drive_design.products import binding_values
    with binding_values():
        return da.apply_to_project(project, da.design_record(KBMS, KBMS, GP42C, 1.25, None, source='test', ranked=dict(az='PASS', el='PASS')))


def invalid_project(requirement=30.):
    project = real_gearbox(project_of(requirement), '203115').validate_project(True)
    return da.apply_to_project(project, da.design_record(RE40, RE40, GP42C, 1.25, None, source='test'))


def lock(path):
    """Exclusive handle, as a sync client or an open spreadsheet holds a file."""
    kernel = ctypes.windll.kernel32; kernel.CreateFileW.restype = ctypes.c_void_p
    return kernel.CreateFileW(str(path), 0x80000000, 0, None, 3, 0x80, None)


def unlock(handle):
    ctypes.windll.kernel32.CloseHandle(ctypes.c_void_p(handle))


# ---------------------------------------------------------------- RT4-01 / RT4-17 a ranking belongs to its margin
@pytest.mark.parametrize('ranked, box', [(1., 2.), (2., 1.)])
def test_apply_refuses_a_ranking_made_at_another_margin(qt, tmp_path, ranked, box):
    host, panel = found(qt, tmp_path, ranked)
    before = da.active_record(host.project)
    at_margin(panel, box)
    assert host.messages[-1] == ('WARNING', f'MARGIN CHANGED: RUN FIND AT {box:.2f} (the ranking on screen was made at {ranked:.2f})')
    with pytest.raises(ValueError, match=f'MARGIN CHANGED: RUN FIND AT {box:.2f}'):
        panel.apply_design()
    assert da.active_record(host.project) == before


def test_find_at_the_new_margin_lifts_the_refusal_and_the_record_carries_it(qt, tmp_path):
    host, panel = found(qt, tmp_path, 1.)
    at_margin(panel, 2.); panel.find_drive()
    for box, value in ((panel.az_motor, KBMS), (panel.el_motor, KBMS), (panel.gearbox, PLE5)):
        box.setCurrentIndex(box.findData(value))
    panel.apply_design()
    record = da.active_record(host.project)
    assert record['design_margin'] == 2. == panel.ranking_margin and record['ranked'] is not None


def test_a_margin_back_at_the_ranking_needs_no_new_find(qt, tmp_path):
    host, panel = found(qt, tmp_path, 1.)
    at_margin(panel, 2.); at_margin(panel, 1.)
    assert not panel.margin_changed()
    panel.apply_design()
    assert da.active_record(host.project)['design_margin'] == 1.


def test_next_goes_back_to_find_while_the_ranking_is_stale(qt, tmp_path):
    host, panel = found(qt, tmp_path, 1.)
    model = dict(next_step=rv.FIND_DRIVE, result=dict(decomposition=dict(dominant='servo')))
    assert panel.next_after_find(model) != rv.FIND_DRIVE
    at_margin(panel, 2.)
    assert panel.next_after_find(model) == rv.FIND_DRIVE


def test_a_new_run_ends_the_ranking_and_its_margin(qt, tmp_path):
    host, panel = found(qt, tmp_path, 1.)
    do_run(host, tmp_path, recorded(14))
    assert panel.ranking is None and panel.ranking_margin is None and not panel.margin_changed()


def test_the_file_states_the_margin_of_the_sizing_not_the_box(qt, tmp_path):
    host, panel = found(qt, tmp_path, 1.)
    at_margin(panel, 2.)
    meta = exported(panel)
    assert meta['design_margin'] == 1. and meta['design_margin_source'] == 'FIND SUITABLE DRIVE ranking of this run'


def test_the_file_states_the_margin_of_the_analysis(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14)); at_margin(panel, 1.); panel.analyse_last_run(); at_margin(panel, 2.)
    meta = exported(panel)
    assert meta['design_margin'] == 1. and meta['design_margin_source'] == 'ANALYSE LAST RUN of this run'


def test_the_file_states_the_margin_of_the_record_without_an_analysis(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project = design_like_project(); at_margin(panel, 2.)
    do_run(host, tmp_path, recorded(14))
    meta = exported(panel)
    assert meta['design_margin'] == 1.25 and meta['design_margin_source'].startswith('design record')


def test_the_file_claims_no_margin_with_no_sizing(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14)); at_margin(panel, 2.)
    meta = exported(panel)
    assert meta['design_margin'] is None and meta['design_margin_source'].startswith('NO ANALYSIS')


# ---------------------------------------------------------------- RT4-02 one capacity path
def test_analyse_and_the_files_read_the_rated_capacity_of_find_and_the_hud(qt, tmp_path):
    from marine_sat_sim.gui.drive_design import status_line
    host, panel = host_with_panel(qt, tmp_path)
    host.project = rated_project()
    do_run(host, tmp_path, recorded(14)); panel.analyse_last_run()
    evaluation = panel.last_eval['evaluation']['az']
    assert evaluation['available_continuous_Nm'] == pytest.approx(7.5) and 'gearbox continuous torque rating UNKNOWN' not in evaluation['unknown']
    assert 'capacity 7.50 N m (gearbox-rating-limited)' in status_line(host.project)
    folder = panel.export()
    with (folder/'last_run_drive_channels.csv').open(encoding='utf-8', newline='') as stream:
        assert float(next(csv.DictReader(stream))['az_torque_available_Nm']) == pytest.approx(7.5)
    meta = json.loads((folder/'experiment_metadata.json').read_text(encoding='utf-8'))
    assert meta['az_gearbox']['status']['T_cont'] != 'UNKNOWN' and 'UNVERIFIED' not in meta['drive_design_status']
    assert 'RATED 7.50 N m (gearbox rating)' in meta['capacity'] and meta['capacity'].startswith('SIMULATED ')


def test_a_modified_real_gearbox_states_both_numbers():
    project = real_gearbox(project_of(), '203115').validate_project(True)
    assert da.capacity_labels(project) == 'SIMULATED 7.35 N m (lossless gear) · RATED 5.95 N m (catalog max. efficiency)'


def test_a_rating_no_source_holds_reads_unknown():
    gear = next(g for g in library_candidates()[1] if g.id == GP42C)
    from dataclasses import replace
    motor = next(m for m in library_candidates()[0] if m.id == KBMS)
    ran = dict(record=None, az=motor, el=motor, gearbox=replace(gear, T_cont=None, efficiency=.8, id='no.rating', source='x'), label='x')
    assert da.capacity_labels(None, ran).endswith(' · RATED UNKNOWN (gearbox torque rating not in the catalog)')


def test_the_library_record_itself_stays_unknown_outside_the_binding():
    assert next(g for g in library_candidates()[1] if g.id == GP42C).T_cont is None and not bindings_active()


def test_one_formula_on_every_path():
    from marine_sat_sim.drive_design.sizing import continuous_capacity, evaluate
    motors, gears = library_candidates()
    demand = dict(required_peak_Nm=1., required_rms_Nm=.5, joint_speed_peak_rad_s=.1)
    for motor in (m for m in motors if m.executable):
        for gear in (g for g in gears if g.executable):
            value, bound = continuous_capacity(motor, gear)
            assert evaluate(motor, gear, demand, 1.25, 'az')['available_continuous_Nm'] == value and bound in ('current', 'gearbox', 'voltage')


def test_the_compare_worker_reports_with_the_same_values(qt, tmp_path, monkeypatch):
    from marine_sat_sim.gui import drive_design as gd
    host, panel = host_with_panel(qt, tmp_path); host.project = design_like_project(); seen = []
    monkeypatch.setattr(gd, 'compare', lambda spec, record, margin: seen.append(bindings_active()) or dict(spec=dict(sea='x', wind_speed=1., wind_from_deg=1., duration_s=1.), table=[], baseline=dict(why=''), candidate=dict(why='')))
    panel.compare_designs(); panel._thread.join(20.)
    assert seen == [True]


# ---------------------------------------------------------------- RT4-03 / RT4-16 Close
def close_window(**parts):
    return SimpleNamespace(**dict(dict(controller=SimpleNamespace(state='READY', ACTIVE={'RUNNING', 'PAUSED', 'STOPPING'})), **parts))


@pytest.mark.parametrize('parts, word', [
    (dict(experiments=SimpleNamespace(active=True)), 'experiment batch'),
    (dict(components_workspace=SimpleNamespace(comparison_job=SimpleNamespace(active=True))), 'component comparison'),
    (dict(_starting_science=True), 'A run is starting'),
    (dict(controller=SimpleNamespace(state='RUNNING', ACTIVE={'RUNNING'})), 'A run is in progress')])
def test_close_asks_for_every_work_and_says_what_is_lost(qt, monkeypatch, parts, word):
    from marine_sat_sim.gui import main as gui_main
    asked = []
    monkeypatch.setattr(gui_main.QMessageBox, 'question', staticmethod(lambda *a, **k: asked.append(a) or gui_main.QMessageBox.StandardButton.Cancel))
    assert gui_main.MainWindow.confirm_close_run(close_window(**parts)) is False and word in asked[0][2]


def test_nothing_running_closes_without_a_question(qt, monkeypatch):
    from marine_sat_sim.gui import main as gui_main
    monkeypatch.setattr(gui_main.QMessageBox, 'question', staticmethod(lambda *a, **k: pytest.fail('no question')))
    window = close_window(experiments=SimpleNamespace(active=False), components_workspace=SimpleNamespace(comparison_job=None))
    assert gui_main.MainWindow.is_working(window) == [] and gui_main.MainWindow.confirm_close_run(window) is True


def test_two_works_are_both_named(qt):
    from marine_sat_sim.gui.main import MainWindow
    window = close_window(controller=SimpleNamespace(state='RUNNING', ACTIVE={'RUNNING'}), experiments=SimpleNamespace(active=True))
    assert len(MainWindow.is_working(window)) == 2


# ---------------------------------------------------------------- RT4-04 / RT4-13 NEXT and the label of an invalid solution
def advanced_invalid():
    from marine_sat_sim.gui import advanced as ga
    project = invalid_project(); ga.store(project, ga.ADVANCED, {})
    return project


def test_next_is_not_the_mode_the_run_is_in():
    result = rv.evaluate(recorded(14), rm.build(advanced_invalid()), dict(run_state='COMPLETED'))
    assert result['status'] == rv.NOT_EVALUATED and result['next_step'] == rv.SELECT_AXIS_MOTOR != rv.EVALUATE_ADVANCED
    assert f'NEXT: {rv.SELECT_AXIS_MOTOR}' in rv.result_line(result)


def test_a_historical_run_keeps_its_step():
    assert rv.evaluate(recorded(14), rm.build(invalid_project()), dict(run_state='COMPLETED'))['next_step'] == rv.EVALUATE_ADVANCED


def test_find_stops_with_the_step_of_the_mode(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project = advanced_invalid()
    from marine_sat_sim.advanced.mode import MODEL_MODE
    do_run(host, tmp_path, recorded(14), advanced=dict(resolved=dict(axes=dict(az={}, el={}))))
    assert host.active_run.result['next_step'] == rv.SELECT_AXIS_MOTOR
    host.controller.metadata = dict(host.controller.metadata, model_mode=MODEL_MODE)
    panel.find_drive()
    assert rv.SELECT_AXIS_MOTOR in panel.budget.toPlainText() and rv.EVALUATE_ADVANCED not in panel.budget.toPlainText() and panel.ranking is None


def test_next_takes_the_operator_to_the_axis_motor():
    from PySide6.QtWidgets import QComboBox
    from marine_sat_sim.gui import run_gate
    dock = MagicMock(); panel = MagicMock()
    strip = SimpleNamespace(model=dict(next_step=rv.SELECT_AXIS_MOTOR), main=SimpleNamespace(advanced_dock=dock, advanced_panel=panel))
    run_gate.ActiveConfigStrip.open_next(strip)
    dock.show.assert_called_once(); panel.findChild.assert_called_once_with(QComboBox, 'azMotorAdv'); panel.findChild.return_value.setFocus.assert_called_once()


def test_no_requirement_labels_the_numbers_and_does_not_send_to_the_requirement():
    result = rv.evaluate(recorded(14), rm.build(invalid_project(0.)), dict(run_state='COMPLETED'))
    line = rv.result_line(result)
    assert result['status'] == rv.NOT_DEFINED and result['next_step'] == rv.EVALUATE_ADVANCED and '(INVALID SOLUTION)' in line and rv.SET_REQUIREMENT not in line


def test_a_valid_run_without_requirement_keeps_its_step():
    result = rv.evaluate(recorded(14), rm.build(project_of(0.)), dict(run_state='COMPLETED'))
    assert result['next_step'] == rv.SET_REQUIREMENT and 'INVALID' not in rv.result_line(result)


# ---------------------------------------------------------------- RT4-05 the CSV pair
def write_pair(path, rows, metadata):
    from marine_sat_sim.application.service import export_csv
    export_csv(path, rows, metadata)


def pair_folder(tmp_path):
    target = tmp_path/'run.csv'; sidecar = tmp_path/'run.metadata.json'
    target.write_text('time_s\n1.0\n', encoding='utf-8'); sidecar.write_text('{"run_id": "RUN-1", "manifest_id": "m1"}', encoding='utf-8')
    return target, sidecar


def test_a_pair_is_put_in_place_whole(tmp_path):
    from marine_sat_sim.gui.export_files import place
    target, sidecar = pair_folder(tmp_path)
    place(write_pair, target, sidecar, [dict(time_s=2.), dict(time_s=3.)], dict(run_id='RUN-2', manifest_id='m2'))
    assert '3.0' in target.read_text(encoding='utf-8') and json.loads(sidecar.read_text(encoding='utf-8'))['run_id'] == 'RUN-2'
    assert sorted(p.name for p in tmp_path.iterdir()) == ['run.csv', 'run.metadata.json']


@pytest.mark.parametrize('held', ['run.csv', 'run.metadata.json'])
def test_a_lock_taken_after_the_check_leaves_the_old_pair(tmp_path, held):
    from marine_sat_sim.gui.export_files import NotPlaced, place
    target, sidecar = pair_folder(tmp_path); old = target.read_bytes(), sidecar.read_bytes(); handles = []

    def racing(path, rows, metadata):
        handles.append(lock(tmp_path/held)); write_pair(path, rows, metadata)
    try:
        with pytest.raises(NotPlaced) as caught:
            place(racing, target, sidecar, [dict(time_s=2.)], dict(run_id='RUN-2', manifest_id='m2'))
    finally:
        unlock(handles[0])
    assert caught.value.file.name == held and (target.read_bytes(), sidecar.read_bytes()) == old
    assert sorted(p.name for p in tmp_path.iterdir()) == ['run.csv', 'run.metadata.json']


def test_what_does_not_read_back_is_not_put_in_place(tmp_path):
    from marine_sat_sim.gui.export_files import NotPlaced, place
    target, sidecar = pair_folder(tmp_path); old = target.read_bytes()

    def short(path, rows, metadata):
        write_pair(path, rows[:1], metadata)
    with pytest.raises(NotPlaced, match='rows read back'):
        place(short, target, sidecar, [dict(time_s=2.), dict(time_s=3.)], dict(run_id='RUN-2', manifest_id='m2'))
    assert target.read_bytes() == old and len(list(tmp_path.iterdir())) == 2


def test_a_sidecar_of_another_run_does_not_pass_the_read_back(tmp_path):
    from marine_sat_sim.gui.export_files import NotPlaced, place
    target, sidecar = pair_folder(tmp_path)

    def other(path, rows, metadata):
        write_pair(path, rows, dict(metadata, run_id='RUN-9'))
    with pytest.raises(NotPlaced, match='does not name this run'):
        place(other, target, sidecar, [dict(time_s=2.)], dict(run_id='RUN-2', manifest_id='m2'))


def test_the_error_names_the_file_and_the_real_identity(qt, tmp_path, monkeypatch):
    from marine_sat_sim.gui import main as gui_main
    target, sidecar = pair_folder(tmp_path); reports = []; handles = []

    def racing(path, rows, metadata):
        handles.append(lock(sidecar)); gui_main.__dict__['_real'](path, rows, metadata)
    monkeypatch.setitem(gui_main.__dict__, '_real', gui_main.export_csv)
    monkeypatch.setattr(gui_main, 'export_csv', racing)
    monkeypatch.setattr(gui_main.QFileDialog, 'getSaveFileName', staticmethod(lambda *a, **k: (str(target), 'CSV')))
    window = SimpleNamespace(replay=None, controller=SimpleNamespace(bus=SimpleNamespace(all_rows=lambda: [dict(time_s=2.)]), metadata=dict(run_id='RUN-2')), message=lambda level, text: reports.append(text),
                             report_error=lambda context, error, action=None: reports.append((context, action)), split_export_text=gui_main.MainWindow.split_export_text)
    try:
        gui_main.MainWindow.export(window, 'csv')
    finally:
        unlock(handles[0])
    assert reports == [('Export could not be written', 'run.metadata.json stopped the export. run.csv and run.metadata.json stay as they were (RUN RUN-1): RUN RUN-2 was not written, nothing was replaced.')]
    assert 'RUN-1' in sidecar.read_text(encoding='utf-8')


def test_a_mat_file_is_put_in_place_too(tmp_path):
    from marine_sat_sim.application.service import export_mat
    from marine_sat_sim.gui.export_files import place
    target = tmp_path/'run.mat'
    place(export_mat, target, None, [dict(time_s=1., a=2.)], dict(run_id='R'))
    assert target.stat().st_size > 0 and [p.name for p in tmp_path.iterdir()] == ['run.mat']


# ---------------------------------------------------------------- RT4-06 / RT4-15 a record that disagrees with itself
def sealed(project):
    result = rv.evaluate(recorded(14), rm.build(project), dict(run_state='COMPLETED'))
    return rm.seal_result(dict(rm.finalize(rm.build(project), dict(run_id='RUN-7', run_state='COMPLETED')), result=result))


def host_of(record):
    from marine_sat_sim.gui import run_gate
    return SimpleNamespace(project=SimpleNamespace(display={run_gate.LAST_RUN_KEY: record}))


def tampered(project=None):
    record = deepcopy(sealed(project or design_like_project(30.)))
    record['display_keys']['drive_design'].update(az_motor=RE40, el_motor=RE40)
    return record


def test_a_hand_edited_drive_reads_not_recorded_and_keeps_the_run():
    from marine_sat_sim.gui import run_gate
    record = tampered(); view = run_gate._last_run(host_of(record))
    assert view['drive_problem'].startswith('record az_motor') and view['result']['status'] is None and view['run']['run_id'] == 'RUN-7'
    assert rc.drive_of_run(record) is None
    model = run_gate.strip_model(run_gate.ActiveRun(), view, [], view)
    assert model['status'] == 'DRIVE NOT RECORDED' and model['kind'] == 'warn'


def test_the_panel_refuses_a_drive_it_cannot_believe(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    host.project = design_like_project(30.); host.project.display = dict(host.project.display, **{run_gate.LAST_RUN_KEY: tampered()})
    with pytest.raises(ValueError, match='DRIVE NOT RECORDED'):
        panel.export()


def test_a_replay_of_such_a_record_reads_the_same(tmp_path):
    from marine_sat_sim.gui import run_gate
    record = tampered(); folder = tmp_path/'runs'/'RUN-7'; folder.mkdir(parents=True)
    side = run_gate.sidecar_path(folder, 'RUN-7'); rm.write_sidecar(record, side)
    file, data = run_gate.read_record(folder/'results.csv', dict(run_id='RUN-7'))
    assert file == side and data['drive_problem'] and data['result']['status'] is None and data['run']['run_id'] == 'RUN-7'


def test_the_install_says_it(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    messages = []
    host = SimpleNamespace(project=SimpleNamespace(display={run_gate.LAST_RUN_KEY: tampered()}, experiment_overrides={}), message=lambda level, text: messages.append(text))
    run_gate.project_warnings(host)
    assert messages and messages[0].startswith('DRIVE NOT RECORDED: the record of run RUN-7')


@pytest.mark.parametrize('edit, word', [
    (lambda r: r['display_keys']['drive_design'].update(gearbox=PLE5), 'gearbox'),
    (lambda r: r['display_keys']['drive_design'].update(label='x'), 'label'),
    (lambda r: r['display_keys'].pop('drive_design'), 'missing')])
def test_every_part_of_the_record_copy_is_compared(edit, word):
    record = deepcopy(sealed(design_like_project(30.))); edit(record)
    assert word in rm.drive_record_problem(record)


def test_a_record_copy_beside_a_baseline_run_is_refused():
    record = deepcopy(sealed(project_of(30.)))
    record['display_keys']['drive_design'] = dict(az_motor=KBMS, el_motor=KBMS, gearbox=PLE5, label='x')
    assert 'beside a hashed drive without one' in rm.drive_record_problem(record) and rc.drive_of_run(record) is None


def test_edited_values_of_a_modified_drive_are_compared():
    record = deepcopy(sealed(installed(project_of(30.), 'gearbox', 'generic.gearbox.8')))
    assert rm.drive_record_problem(record) is None and rc.drive_of_run(record)['gearbox'].ratio == 8.
    edited = deepcopy(record); edited['bound_drive']['ratio'] = 12.
    assert 'ratio' in rm.drive_record_problem(edited)
    edited = deepcopy(record); edited['bound_drive']['axes']['az']['values']['current_limit'] = 9.
    assert 'current limit' in rm.drive_record_problem(edited)
    edited = deepcopy(record); edited['bound_drive'] = None
    assert 'bound_drive is missing' in rm.drive_record_problem(edited) and rc.drive_of_run(edited) is None


@pytest.mark.parametrize('make', [lambda: project_of(30.), lambda: design_like_project(30.), lambda: installed(project_of(30.), 'az_motor', 'generic.motor.higher_k')])
def test_an_untouched_record_agrees_with_itself(make):
    assert rm.drive_record_problem(sealed(make())) is None


def test_an_axis_with_its_own_selection_does_not_read_as_tampering():
    from marine_sat_sim.gui import advanced as ga
    project = design_like_project(30.)
    ga.store(project, ga.ADVANCED, dict(az=dict(motor=dict(record_id=RE40, fidelity='AUTO'), drive=dict(supply_line_line_rms_V=480.))))
    assert rm.drive_record_problem(sealed(project)) is None


def test_a_library_record_is_not_compared(library_config):
    assert rm.drive_record_problem(rm.build_library(library_config)) is None


def test_a_record_without_a_seal_is_not_green():
    from marine_sat_sim.gui import run_gate
    last = dict(manifest_id='m', run=dict(status='COMPLETED'), result=run_gate.NO_RESULT)
    model = run_gate.strip_model(run_gate.ActiveRun(), dict(manifest_id='m'), [], last)
    assert model['status'] == run_gate.RESULT_NOT_RECORDED and model['kind'] == 'warn'
    assert run_gate.strip_model(run_gate.ActiveRun(), dict(manifest_id='m'), [], dict(last, result=dict(status='MET')))['kind'] == 'ok'


# ---------------------------------------------------------------- RT4-07 / 08 / 09 / 18 experiments
def batch_record(overrides=None, seed=1, hash_='a', files=None, **scenario):
    return SimpleNamespace(overrides=overrides or {}, seed=seed, configuration_hash=hash_, files=files or {}, run_id=f'R{hash_}{seed}', status='COMPLETED', source_run_id=None,
                           scenario=SimpleNamespace(model_dump=lambda: dict(dict(hs_m=1., name=hash_), **scenario), hs_m=1.))


def test_the_comparison_says_the_exact_override_difference():
    from marine_sat_sim.gui.experiments import configuration_differences_text
    text = configuration_differences_text(batch_record({'pid.Kp': 40.}, hash_='a'), batch_record({'pid.Kp': 60.}, hash_='b', hs_m=2.))
    assert 'pid.Kp: 40.0 → 60.0' in text and 'scenario.hs_m: 1.0 → 2.0' in text and 'scenario.name' not in text
    assert configuration_differences_text(batch_record({'pid.Kp': 40.}), batch_record({'pid.Kp': 40.})) == ''


def test_the_boxes_tell_the_configurations_apart():
    from marine_sat_sim.gui.experiments import varying_overrides
    assert varying_overrides([batch_record({'pid.Kp': 40., 'pid.Ki': 1.}), batch_record({'pid.Kp': 60., 'pid.Ki': 1.})]) == ['pid.Kp']


def experiment_view(tmp_path, configuration):
    from marine_sat_sim.gui.experiments import ExperimentsWidget
    (tmp_path/'metadata.json').write_text(json.dumps(dict(configuration=configuration)), encoding='utf-8')
    ws = SimpleNamespace(store=SimpleNamespace(resolve=lambda name: tmp_path/name))
    ws.ran_value = lambda r, path: ExperimentsWidget.ran_value(ws, r, path)
    return ws, ExperimentsWidget


def test_x_reads_the_value_that_ran(tmp_path):
    ws, widget = experiment_view(tmp_path, dict(axes=[dict(gearbox=dict(ratio=8.), motor=dict(kt_Nm_A=.3)), dict(gearbox=dict(ratio=8.), motor=dict(kt_Nm_A=.2))], pid=[dict(kp=60., ki=12., kd=12.)]))
    record = batch_record(files=dict(metadata='metadata.json'))
    assert widget.parameter(ws, record, 'gearbox.ratio') == 8. and widget.parameter(ws, record, 'pid.Kp') == 60. and widget.parameter(ws, record, 'az_motor.K') == .3


def test_x_of_a_run_without_metadata_is_not_a_constant(tmp_path):
    ws, widget = experiment_view(tmp_path, {})
    assert widget.parameter(ws, batch_record(), 'gearbox.ratio') is None
    assert widget.parameter(ws, batch_record({'gearbox.ratio': 9.}), 'gearbox.ratio') == 9.


def test_a_plot_says_what_was_left_out():
    from marine_sat_sim.gui.experiments import ExperimentsWidget
    ws = MagicMock(); ws.x.currentText.return_value = 'gearbox.ratio'; ws.kind.currentText.return_value = 'Scatter'; ws.metric_selector.currentData.return_value = 'm'
    runs = [batch_record(hash_='a'), batch_record(hash_='b')]; ws.records = runs
    ws.metric_cache = {r.run_id: [SimpleNamespace(metric_id='m', status='OK', value=1., unit='deg')] for r in runs}
    ws.parameter.side_effect = lambda r, path: None if r is runs[1] else 8.
    ExperimentsWidget.draw(ws)
    assert 'X NOT RECORDED for 1 run(s): left out' in ws.plot_note.setText.call_args[0][0]


def test_a_refused_line_plot_touches_nothing():
    from marine_sat_sim.gui.experiments import ExperimentsWidget
    ws = MagicMock(); ws.x.currentText.return_value = 'scenario.hs_m'; ws.kind.currentText.return_value = 'Line'; ws.metric_selector.currentData.return_value = 'm'
    runs = [batch_record(hash_='a'), batch_record(hash_='b')]; ws.records = runs; ws.parameter.return_value = 1.
    ws.metric_cache = {r.run_id: [SimpleNamespace(metric_id='m', status='OK', value=1., unit='deg')] for r in runs}
    with pytest.raises(ValueError, match='Line plot requires X'):
        ExperimentsWidget.draw(ws)
    ws.plot.clear.assert_not_called(); ws.plot.plot.assert_not_called(); ws.plot_note.setText.assert_not_called()


def paired_view():
    ws = MagicMock(); ws.records = []; ws.baseline.currentData.return_value = 'a'; ws.candidate.currentData.return_value = 'b'; ws.metric_selector.currentData.return_value = 'm'
    return ws


def test_no_common_seeds_clears_the_old_result_and_names_a_real_path(monkeypatch):
    from marine_sat_sim.gui import experiments as gex
    def refuse(records, cache, definition):
        raise ValueError('No common seeds; explicitly select UNPAIRED if intended')
    monkeypatch.setattr(gex, 'compare', refuse)
    ws = paired_view()
    with pytest.raises(ValueError, match='Paired / common random numbers') as caught:
        gex.ExperimentsWidget.comparison(ws)
    assert 'UNPAIRED' not in str(caught.value)
    ws.comparison_text.clear.assert_called_once()
    assert ws.comparison_text.setPlainText.call_args[0][0].startswith('NO COMPARISON')


def test_another_failure_clears_the_old_result_too(monkeypatch):
    from marine_sat_sim.gui import experiments as gex
    def refuse(records, cache, definition):
        raise ValueError('Comparison requires matching units and analysis windows')
    monkeypatch.setattr(gex, 'compare', refuse)
    ws = paired_view()
    with pytest.raises(ValueError, match='matching units'):
        gex.ExperimentsWidget.comparison(ws)
    ws.comparison_text.clear.assert_called_once()


# ---------------------------------------------------------------- RT4-10 no run, no file
def test_export_with_no_run_writes_nothing(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    with pytest.raises(ValueError, match='NO RUN ON RECORD'):
        panel.export()
    assert not any(tmp_path.rglob('experiment_metadata.json'))


# ---------------------------------------------------------------- RT4-11 / RT4-12 overrides
def overridden():
    project = design_like_project(30.)
    project.experiment_overrides = dict(project.experiment_overrides, **{'pid.Kp': 7., 'az_motor.K': .4})
    return project


def test_overrides_a_record_binds_over_are_named():
    assert da.ignored_overrides(overridden()) == ['az_motor.K', 'pid.Kp'] and da.ignored_overrides(project_of()) == []
    manifest = rm.build(overridden())
    assert manifest.conditions['ignored_overrides'] == ['az_motor.K', 'pid.Kp'] and 'OVERRIDES IGNORED: az_motor.K, pid.Kp' in rm.summary_line(manifest)


def test_the_ignored_list_changes_no_id():
    manifest = rm.build(overridden()); data = manifest.to_dict(); data['conditions'] = None
    assert rm._manifest_id(data) == manifest.manifest_id


def test_the_panel_and_the_hud_line_say_it(qt):
    from marine_sat_sim.gui.drive_design import active_text, status_line
    assert 'OVERRIDES IGNORED: az_motor.K, pid.Kp: the DRIVE DESIGN record binds these roles' in active_text(overridden())
    assert 'OVERRIDES IGNORED: az_motor.K, pid.Kp' in status_line(overridden())


def test_the_file_says_it(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path); host.project = overridden()
    do_run(host, tmp_path, recorded(14))
    assert exported(panel)['ignored_overrides'] == ['az_motor.K', 'pid.Kp']


def test_the_install_says_it_once(qt):
    from marine_sat_sim.gui import run_gate
    messages = []
    run_gate.project_warnings(SimpleNamespace(project=overridden(), message=lambda level, text: messages.append((level, text))))
    assert len(messages) == 1 and messages[0][0] == 'WARNING' and messages[0][1].startswith('OVERRIDES IGNORED: az_motor.K, pid.Kp')


def test_a_clean_project_says_nothing(qt):
    from marine_sat_sim.gui import run_gate
    messages = []
    run_gate.project_warnings(SimpleNamespace(project=project_of(), message=lambda level, text: messages.append(text)))
    assert messages == []


def test_the_hud_line_shows_a_pid_override():
    project = project_of(); project.experiment_overrides = dict(project.experiment_overrides, **{'pid.Kp': 90.})
    assert da.hud_status(project).endswith(' · PID OVERRIDDEN') and 'PID OVERRIDDEN' not in da.hud_status(project_of())
    changed = installed(project, 'gearbox', 'generic.gearbox.8')
    assert da.hud_status(changed).startswith('DRIVE MODIFIED') and da.hud_status(changed).endswith(' · PID OVERRIDDEN')


# ---------------------------------------------------------------- RT4-14 no sample of an older run
def test_an_install_drops_the_last_sample():
    import ast
    source = Path(__file__).resolve().parents[1]/'src'/'marine_sat_sim'/'gui'/'main.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    install = next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == 'install_project')
    assert 'self.last_row=None' in ast.get_source_segment(source.read_text(encoding='utf-8'), install)

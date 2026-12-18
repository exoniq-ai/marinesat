"""Red team 2 (outputs/phase3_20261104/redteam2/REPORT.md): RT2-01 … RT2-24. Real panels and gui/run_gate functions on a host window, Qt offscreen. Only the COMPARE
tests run the solver, for a fraction of a second. The real-window versions are outputs/phase3_20261104/redteam2/fix/."""
import ast
import csv
import json
from functools import partial
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application import run_verdict as rv
from marine_sat_sim.application.project import new_project
from marine_sat_sim.components.catalog import assembly_for, generic_catalog
from marine_sat_sim.components.service import replace
from marine_sat_sim.drive_design import apply as da
from marine_sat_sim.drive_design import experiment as ex
from test_redteam1_a import FIXTURE, GP42C, KBMS, PLE5, do_run, host_with_panel, project_of, read_rows, recorded
from test_redteam1_b import make_host, type_into

ROOT = Path(__file__).resolve().parents[1]
DATA = Path(__file__).with_name('data')
SRC = ROOT/'src'/'marine_sat_sim'


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


@pytest.fixture()
def turkish(qt):
    from PySide6.QtCore import QLocale
    previous = QLocale()
    QLocale.setDefault(QLocale(QLocale.Language.Turkish, QLocale.Country.Turkey))
    yield
    QLocale.setDefault(previous)


@pytest.fixture()
def host(qt, tmp_path):
    return make_host(qt, tmp_path)


@pytest.fixture()
def library_config():
    from marine_sat_sim.parametric.assembly import from_project
    return from_project(new_project().validate_project(True))


def installed(project, role, definition_id):
    return replace(project, role, generic_catalog().definitions[definition_id], 'test', acknowledge=True)


def real_gearbox(project, part):
    from marine_sat_sim.application.component_extension import real_definitions
    return replace(project, 'gearbox', next(d for d in real_definitions().values() if part in d.id), 'test', acknowledge=True)


def design_like_project(requirement=.25):
    """Like outputs/master_20261031/m1_drive/design_project.json: a record and its real gearbox installed through the catalog path."""
    project = real_gearbox(project_of(requirement), '203115').validate_project(True)
    return da.apply_to_project(project, da.design_record(FIXTURE, FIXTURE, GP42C, 1.25, None, source='test'))


def library_folder(tmp_path, rows_file='run_rows_15.csv', run_id='LIB-7'):
    """A run folder as the library leaves it. The recorded test rows lack channels a replay requires: those are added as zero."""
    from marine_sat_sim.application.replay import REQUIRED
    folder = tmp_path/'lib'/'next8_abc'; folder.mkdir(parents=True)
    rows = read_rows(DATA/rows_file)
    with (folder/'results.csv').open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys((*rows[0], *REQUIRED)))); writer.writeheader()
        writer.writerows({**{key: 0. for key in REQUIRED}, **row} for row in rows)
    (folder/'manifest.json').write_text(json.dumps(dict(run_id=run_id, timestamp_utc='2026-11-05T10:00:00+00:00', identities={})), encoding='utf-8')
    (folder/'metadata.json').write_text(json.dumps(dict(configuration={})), encoding='utf-8')
    return folder


# ---------------------------------------------------------------- RT2-01 a Library run has its own life cycle
def test_finish_leaves_a_library_run_to_its_worker(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14))
    assert host.active_run.state == 'COMPLETED' and host.controller.state == 'COMPLETED'
    earlier = host.active_run.manifest['run']['run_id']; earlier_rms = host.active_run.result['rms_deg']
    run_gate.library_started(host, library_config)
    for _ in range(3):                                                  # the display tick
        assert run_gate.finish(host) is False
    assert host.active_run.state == run_gate.RUNNING and host.active_run.result is None and host.active_run.library
    assert run_gate.strip_model(host.active_run, None, [], None)['status'] == run_gate.RUN_IN_PROGRESS
    run_gate.library_finished(host, library_folder(tmp_path), 'COMPLETED')
    run = host.active_run
    assert run.state == 'COMPLETED' and run.manifest['run']['run_id'] == 'LIB-7' != earlier and run.manifest['drive']['source'] == rm.LIBRARY
    expected = rv.evaluate(recorded(15), run.manifest, dict(run_state='COMPLETED'))
    assert run.result['rms_deg'] == pytest.approx(expected['rms_deg']) and run.result['rms_deg'] != earlier_rms


def test_a_library_run_that_left_no_rows_is_not_evaluated_and_keeps_no_old_result(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14)); earlier = host.active_run.result
    run_gate.library_started(host, library_config)
    folder = tmp_path/'lib'/'next8_x'; folder.mkdir(parents=True)
    run_gate.library_finished(host, folder, 'ERROR')
    assert host.active_run.result is not earlier and host.active_run.result['status'] == rv.NOT_EVALUATED and host.active_run.result['rms_deg'] is None


def test_a_library_run_is_refused_while_a_replay_is_on_screen(qt, monkeypatch):
    from PySide6.QtWidgets import QWidget
    from marine_sat_sim.gui import parametric as gp
    from marine_sat_sim.gui.parametric import ParametricDialog
    monkeypatch.setattr(gp.QFileDialog, 'getExistingDirectory', staticmethod(lambda *a, **k: ''))     # never a modal in a test
    host = QWidget(); host.project = new_project().validate_project(True)
    dialog = ParametricDialog(host)
    try:
        host.replay = object()
        with pytest.raises(ValueError, match='replay is on screen'):
            dialog.run_config()
    finally:
        dialog.close(); host.close()


def test_main_export_does_not_put_a_library_record_on_the_rows_of_an_older_run(qt, tmp_path, library_config):
    from marine_sat_sim.gui import main as gui_main, run_gate
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14))
    run_gate.library_started(host, library_config); run_gate.library_finished(host, library_folder(tmp_path), 'COMPLETED')
    w = SimpleNamespace(replay=None, controller=host.controller, message=host.message, active_run=host.active_run, project=host.project)
    with pytest.raises(ValueError, match='Component Library run'):
        gui_main.MainWindow.export(w, 'csv')


def test_a_library_run_takes_the_older_samples_off_the_window(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    from marine_sat_sim.gui.main import MainWindow
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14))
    seen = []; host.clear_run_display = lambda: seen.append(host.active_run.state)
    run_gate.library_started(host, library_config)
    assert seen == ['COMPLETED']
    window = MagicMock()
    MainWindow.clear_run_display(window)
    window.controller.reset.assert_called_once(); window.data_model.set_rows.assert_called_once_with([]); window.analysis.clear.assert_called_once()
    assert window.last_row is None and window.latest_rows == []


def test_a_library_run_replays_with_its_record(qt, tmp_path, library_config):
    """Real window: Replay last run read NOT RECORDED, the run id of a library run is in manifest.json, not in metadata.json."""
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    folder = library_folder(tmp_path)
    run_gate.library_started(host, library_config); run_gate.library_finished(host, folder, 'COMPLETED')
    record = run_gate.read_record(folder/'results.csv', {})
    assert record[1] is not None and record[1]['run']['run_id'] == 'LIB-7' and run_gate.record_problem(folder/'results.csv', {}) is None
    run_gate.replay_loaded(host, folder/'results.csv', {}, record)
    assert host.active_run.state == run_gate.REPLAY and 'DRIVE LIBRARY' in rm.summary_line(host.active_run.manifest) and host.active_run.result['status'] is not None
    assert run_gate.write_result_report(folder).name == 'LIB-7.result.md'


def test_the_folder_on_screen_is_the_library_run(qt, tmp_path, library_config):
    from marine_sat_sim.gui import main as gui_main, run_gate
    host, panel = host_with_panel(qt, tmp_path)
    folder = do_run(host, tmp_path, recorded(14))
    assert gui_main.MainWindow.shown_run_folder(SimpleNamespace(replay=None, controller=host.controller, active_run=host.active_run)) == folder
    run_gate.library_started(host, library_config); library = library_folder(tmp_path); run_gate.library_finished(host, library, 'COMPLETED')
    host.replay = None
    assert gui_main.MainWindow.shown_run_folder(host) == str(library)


# ---------------------------------------------------------------- RT2-02 / RT2-18 the manifest names what ran
def advanced_project(requirement=5.):
    from marine_sat_sim.advanced.sensor_aid import aid_corner
    from marine_sat_sim.gui import advanced as ga
    project = project_of(requirement)
    spec = ga.stored(project)['spec']
    spec['estimator'] = dict(kind='SENSOR_AIDED_CF', tau_s=5., accel_aid='NONE', init='ACCELEROMETER', aid=aid_corner('MID', seed=0).model_dump(mode='json'))
    ga.store(project, ga.ADVANCED, spec)
    return project


def test_a_library_manifest_is_historical_whatever_the_project_selects(library_config):
    project = advanced_project()
    library_config.project.display = dict(project.display)
    data = rm.build_library(library_config).to_dict()
    assert data['model_mode'] == rm.HISTORICAL and data['advanced_spec'] is None and rm.ADVANCED_KEY not in data['display_keys']
    assert rm.research_aid_label(data) is None and 'ADVANCED' not in rm.summary_line(data) and 'RESEARCH' not in rm.summary_line(data)
    result = rv.evaluate(recorded(14), data, dict(run_state='COMPLETED'))
    assert 'research_aid' not in result


def test_the_library_gate_says_advanced_is_not_used(qt, tmp_path, library_config, monkeypatch):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path); host.project = advanced_project()
    host._parametric_dialog = SimpleNamespace(authoritative=True, config=library_config)
    seen = {}
    def ask(main, action, items):
        seen.update(items=[item.text for item in items], apply=[item.apply for item in items]); return run_gate.RUN_ACTIVE
    monkeypatch.setattr(run_gate, 'ask', ask)
    assert run_gate.confirm(host, 'LIBRARY') is True
    assert 'LIBRARY RUNS THE HISTORICAL PATH — ADVANCED SELECTION NOT USED' in seen['items'] and host._run_gate_ignored
    assert run_gate.LIBRARY_HISTORICAL in host._run_gate_ignored


def test_a_library_gate_stays_shut_without_anything_to_say(qt, tmp_path, library_config, monkeypatch):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path); host.project = library_config.project
    host._parametric_dialog = SimpleNamespace(authoritative=True, config=library_config)
    monkeypatch.setattr(run_gate, 'ask', lambda *a: pytest.fail('no dialog: nothing is left out'))
    assert run_gate.confirm(host, 'LIBRARY') is True


def test_the_library_gate_names_a_record_it_does_not_use(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path); host.project = library_config.project
    da.apply_to_project(host.project, da.design_record(KBMS, KBMS, PLE5, 1.25, None, source='test'))
    assert any('DRIVE DESIGN record NOT USED' in item.text and 'Kollmorgen' in item.text for item in run_gate.library_notices(host))


def test_a_loaded_configuration_with_another_environment_goes_through_the_gate(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path); host.project = project_of(.25, wind=14.)
    host._parametric_dialog = SimpleNamespace(authoritative=True, config=library_config)
    text = [item.text for item in run_gate.library_notices(host) if item.text.startswith('environment:')]
    assert text and 'WIND 14.0 m/s' in text[0] and 'this run uses WIND' in text[0]


def test_the_hud_shows_the_library_drive_while_the_library_is_active(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    lines = []
    host.viewport = SimpleNamespace(install_components=lambda project: None, set_run_view=lambda view: None, set_configuration_drive=lines.append)
    strip = run_gate.ActiveConfigStrip(host); host.active_config_strip = strip
    strip.refresh(); assert lines[-1] is None
    host._parametric_dialog = SimpleNamespace(authoritative=True, config=library_config)
    strip.refresh()
    assert lines[-1].startswith('DRIVE LIBRARY · COMPONENT LIBRARY') and 'capacity 6.00 N m' in lines[-1]
    run_gate.library_started(host, library_config)
    view = run_gate.hud_view(host.active_run)
    assert view['drive_line'].startswith('DRIVE LIBRARY') and 'capacity 6.00 N m' in view['drive_line']
    assert run_gate.hud_view(run_gate.ActiveRun(run_gate.RUNNING, rm.build(project_of())))['drive_line'] is None


def test_the_hud_line_says_unknown_without_a_limit(library_config):
    data = rm.build_library(library_config).to_dict(); data['drive']['current_limit_A']['az'] = None
    assert rm.library_drive_line(data).endswith('capacity UNKNOWN')


def test_the_viewport_takes_the_configuration_drive_line():
    from marine_sat_sim.gui.viewport import Viewport
    source = (SRC/'gui'/'viewport.py').read_text(encoding='utf-8')
    assert 'configuration_drive_line' in source and hasattr(Viewport, 'set_configuration_drive')


# ---------------------------------------------------------------- RT2-03 / RT2-12 COMPARE
def test_true_baseline_has_the_fixture_gear_and_revert_project_keeps_its_contract():
    design = design_like_project()
    baseline = da.true_baseline(design)
    assert assembly_for(baseline).instances['gearbox'].definition_id == da.BASELINE_GEARBOX_DEFINITION and da.active_record(baseline) is None
    assert 'gearbox.ratio' not in baseline.experiment_overrides and da.modified_drive(baseline) is None
    assert rm.build(baseline).drive['ratio'] == 10. and 'modified' not in rm.build(baseline).drive
    assert da.active_record(design) and assembly_for(design).instances['gearbox'].definition_id != da.BASELINE_GEARBOX_DEFINITION       # a copy
    assert da.capacity(baseline)['az_available_Nm'] == pytest.approx(6.)
    kept = da.revert_project(design_like_project())
    assert rm.build(kept).drive['ratio'] == 12.25 and 'DRIVE MODIFIED (AZ i=12.25 · EL i=12.25)' in rm.summary_line(rm.build(kept))


def test_the_revert_button_ends_on_the_true_baseline(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path); host.project = design_like_project(); panel.sync_from_project()
    assert panel.revert.isEnabled()
    panel.revert_design()
    assert da.modified_drive(host.project) is None and panel.active.text().startswith('ACTIVE DRIVE: BASELINE') and rm.build(host.project).drive['ratio'] == 10.


def test_compare_of_the_panel_runs_the_baseline_gear_and_names_the_columns(qt, tmp_path, monkeypatch):
    import marine_sat_sim.gui.drive_design as gd
    host, panel = host_with_panel(qt, tmp_path); host.project = design_like_project(); panel.sync_from_project()
    specs = []
    def fake(spec, record, margin):
        specs.append(spec)
        return dict(spec=dict(sea='MODERATE', wind_speed=14., wind_from_deg=225., duration_s=4.), table=[('pointing_error_rms_deg', 1., 2.)], baseline=dict(why='a'), candidate=dict(why='b'),
                    columns=dict(baseline=dict(name='BASELINE', drive='x', ratio=10., model_mode='HISTORICAL', estimator='e', manifest_id='m'*16, run_verdict='RESULT: NOT EVALUATED'),
                                 candidate=dict(name='CANDIDATE', drive='y', ratio=12.25, model_mode='HISTORICAL', estimator='e', manifest_id='n'*16, run_verdict='RESULT: NOT EVALUATED')))
    monkeypatch.setattr(gd, 'compare', fake)
    panel.compare_designs(); panel._thread.join()
    from PySide6.QtWidgets import QApplication
    QApplication.processEvents()
    assert da.modified_drive(specs[0]['baseline_project']) is None and specs[0]['base_project'].display.get('drive_design')
    text = panel.budget.toPlainText()
    assert 'BASELINE: x · i 10 · HISTORICAL' in text and 'RESULT: NOT EVALUATED' in text


def comparison(requirement=30., duration=.4, true=True):
    project = design_like_project(requirement)
    spec = ex.spec_from_project(project, duration)
    if true:
        spec['baseline_project'] = da.true_baseline(project)
    return project, ex.compare(spec, da.active_record(project), 1.25)


def test_compare_baseline_column_is_the_true_baseline():
    project, result = comparison()
    assert result['baseline']['ratio'] == 10. and result['candidate']['ratio'] == 12.25
    assert result['columns']['baseline']['name'] == 'BASELINE' and result['columns']['candidate']['name'] == 'CANDIDATE'
    assert result['baseline']['evaluated_drive']['label'] == da.BASELINE_DRIVE_LABEL


def test_a_first_column_that_is_not_the_baseline_does_not_carry_the_name():
    project, result = comparison(true=False)
    assert result['baseline']['ratio'] == 12.25
    assert result['columns']['baseline']['name'] == 'INSTALLED DRIVE MODIFIED (AZ i=12.25 · EL i=12.25)'
    other = project_of(30.); other = installed(other, 'az_motor', 'generic.motor.higher_k')
    record = da.design_record(KBMS, KBMS, PLE5, 1.25, None, source='test'); da.apply_to_project(other, record)
    spec = ex.spec_from_project(other, .2); spec['baseline_project'] = da.true_baseline(other)
    named = ex.compare(spec, record, 1.25)['columns']['baseline']['name']
    assert named.startswith('INSTALLED DRIVE MODIFIED') and 'generic.motor.higher_k' in named


def test_a_compare_column_with_advanced_selected_records_the_historical_path():
    from marine_sat_sim.gui import advanced as ga
    project = design_like_project(30.); ga.store(project, ga.ADVANCED, {})
    result = ex.compare(ex.spec_from_project(project, .2), da.active_record(project), 1.25)
    assert result['columns']['candidate']['model_mode'] == 'HISTORICAL' and result['columns']['candidate']['record']['advanced_spec'] is None


def test_compare_passes_the_window_rule_and_the_file_says_what_ran(tmp_path):
    project, result = comparison()
    for side in ('baseline', 'candidate'):
        column = result['columns'][side]
        assert column['run_verdict'].startswith('RESULT: NOT EVALUATED — WINDOW SHORTER THAN Tp')
        assert result[side]['verdict']['headline'].startswith('TRACKING REQUIREMENT NOT EVALUATED') and result[side]['verdict']['met'] is None
    folder = ex.export_experiment(tmp_path/'comparison', result)
    data = json.loads((folder/'experiment.json').read_text(encoding='utf-8'))
    assert 'TRACKING REQUIREMENT MET' not in json.dumps(data, ensure_ascii=False)
    for side in ('baseline', 'candidate'):
        column = data['columns'][side]
        for key in ('name', 'model_mode', 'drive', 'ratio', 'estimator', 'scenario', 'duration_s', 'window_s', 'manifest_id', 'run_id', 'run_verdict', 'requirement'):
            assert column[key] is not None or key == 'window_s', key
        assert column['model_mode'] == 'HISTORICAL' and column['duration_s'] == .4 and column['requirement'] == '30°' and column['estimator'].startswith('HISTORICAL_CF')
        record = column['record']
        assert record['manifest_id'] == column['manifest_id'] and record['run']['run_id'] == column['run_id'] and rm.verified_result(record)['status'] == rv.NOT_EVALUATED


def test_compare_export_rows_carry_the_capacity_of_the_run_that_made_them(tmp_path):
    import csv
    project, result = comparison(true=False)
    folder = ex.export_experiment(tmp_path/'comparison', result)
    with (folder/'baseline_drive.csv').open(encoding='utf-8', newline='') as stream:
        row = next(csv.DictReader(stream))
    assert float(row['az_torque_available_Nm']) == pytest.approx(da.capacity(result['run_projects']['baseline'])['az_available_Nm']) and float(row['az_torque_available_Nm']) != 6.


# ---------------------------------------------------------------- RT2-04 the limit that ran
def library_metadata(core=3.):
    axes = [dict(motor=dict(kt_Nm_A=.2, voltage_limit_V=24.), gearbox=dict(ratio=10.)) for _ in range(2)]
    pid = [dict(kp=60., ki=12., kd=12., lower=-24., upper=24.) for _ in range(2)]
    return dict(run_id='LIB-1', run_state='COMPLETED', configuration=dict(axes=axes, pid=pid, actuator_limits=dict(current_limit_A=core)))


def test_a_library_manifest_reads_the_limit_of_its_own_motor(library_config):
    library_config.project.display = dict(library_config.project.display, drive_design=da.design_record(KBMS, KBMS, PLE5, 1.25, None, source='test'))
    final = rm.finalize(rm.build_library(library_config), library_metadata())
    for axis in ('az', 'el'):
        assert final['run']['resolved'][axis]['current_limit_A'] == 3. and final['run']['resolved'][axis]['current_limit_source'] == rm.LIMIT_DRIVE
    assert 'core_metadata_note' not in final and rm.DRIVE_DESIGN_KEY not in final['display_keys']


def test_a_limit_that_cannot_be_read_stays_unknown_and_nothing_is_authoritative(qt, library_config):
    from marine_sat_sim.gui import run_gate
    data = rm.build_library(library_config).to_dict(); data['drive']['current_limit_A'] = dict(az=None, el=None)
    final = rm.finalize(data, library_metadata(core=9.))
    assert final['run']['resolved']['az']['current_limit_A'] is None and 'core_metadata_note' not in final
    data['drive'].pop('current_limit_A')
    assert rm.finalize(data, library_metadata(core=9.))['run']['resolved']['el']['current_limit_A'] is None
    host = SimpleNamespace(active_run=run_gate.ActiveRun(run_gate.COMPLETED, final), active_config_strip=SimpleNamespace(current=None), project=project_of())
    assert 'RAN AZ: current limit UNKNOWN A' in run_gate.manifest_text(host)


def test_a_modified_drive_reports_the_limit_of_the_installed_motor():
    from marine_sat_sim.components.service import apply_executable_parameters
    project = apply_executable_parameters(project_of(), 'az_motor', dict(current_limit=2.))
    manifest = rm.build(project)
    final = rm.finalize(manifest, library_metadata())
    assert final['run']['resolved']['az']['current_limit_A'] == 2. and final['run']['resolved']['el']['current_limit_A'] == 3.
    assert 'RUN LIMIT AZ 2.0 A / EL 3.0 A' in final['core_metadata_note']


# ---------------------------------------------------------------- RT2-05 the requirement comes from the open project
def test_the_library_run_uses_the_live_requirement(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    display = dict(library_config.project.display, pointing_requirement_deg=5.); library_config.project.display = display      # the library opened at 5°
    host.project.display = dict(host.project.display, pointing_requirement_deg=.25)
    host._parametric_dialog = SimpleNamespace(authoritative=True, config=library_config)
    assert rm.requirement_label(run_gate.active_manifest(host)) == '0.25°' and 'REQ 0.25°' in rm.summary_line(run_gate.active_manifest(host))
    run_gate.library_started(host, library_config)
    assert rm.requirement_label(host.active_run.manifest) == '0.25°'
    run_gate.library_finished(host, library_folder(tmp_path, 'run_rows_14.csv'), 'COMPLETED')
    assert host.active_run.result['requirement_label'] == '0.25°' and host.active_run.manifest['display_keys']['pointing_requirement_deg'] == .25


def test_the_gate_says_which_requirement_judges_the_run(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path); host.project = library_config.project
    library_config.project.display = dict(library_config.project.display, pointing_requirement_deg=5.)
    host.project = host.project.model_copy(deep=True); host.project.display = dict(host.project.display, pointing_requirement_deg=.25)
    host._parametric_dialog = SimpleNamespace(authoritative=True, config=library_config)
    text = [item.text for item in run_gate.library_notices(host)]
    assert text == ['requirement: this run is judged against 0.25° of the open project · the library was opened at 5°']


def test_no_requirement_in_the_project_is_no_requirement_in_the_library_run(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path); host.project = project_of(None)
    library_config.project.display = dict(library_config.project.display, pointing_requirement_deg=5.)
    assert rm.requirement_label(run_gate.library_manifest(host, library_config)) == rm.NOT_DEFINED_LABEL


def test_a_changed_environment_is_refused_and_says_what_changed(qt):
    from PySide6.QtWidgets import QWidget
    from marine_sat_sim.gui.parametric import ParametricDialog
    host = QWidget(); host.project = project_of(.25, wind=5.)
    dialog = ParametricDialog(host)
    try:
        wind = next(c for c in host.project.graph.components if c.type == 'wind'); wind.parameters = dict(wind.parameters, speed=14.)
        with pytest.raises(ValueError, match='Project science changed') as caught:
            dialog.run_config()
        assert 'WIND 5.0 m/s' in str(caught.value) and 'WIND 14.0 m/s' in str(caught.value)
    finally:
        dialog.close(); host.close()


# ---------------------------------------------------------------- RT2-06 the source of a drive is what will run
def test_a_catalog_gearbox_is_named_with_its_ratio_and_real_capacity():
    project = installed(project_of(), 'gearbox', 'generic.gearbox.8')
    drive = rm.build(project).drive
    assert drive['modified'] == 'DRIVE MODIFIED (AZ i=8 · EL i=8)' and drive['ratio'] == 8.
    assert 'DRIVE MODIFIED (AZ i=8 · EL i=8)' in rm.summary_line(rm.build(project)) and 'DRIVE BASELINE' not in rm.summary_line(rm.build(project))
    assert da.hud_status(project).startswith('DRIVE MODIFIED (AZ i=8 · EL i=8) · capacity 4.80 N m') and da.capacity(project)['az_available_Nm'] == pytest.approx(4.8)
    assert 'baseline' not in da.hud_status(project).lower()


def test_a_motor_with_other_values_is_modified_at_the_same_ratio():
    project = installed(project_of(), 'el_motor', 'generic.motor.higher_k')
    changed = da.modified_drive(project)
    assert changed['label'] == 'DRIVE MODIFIED (AZ i=10 · EL i=10 generic.motor.higher_k)' and changed['current_limit_A'] == dict(az=3., el=3.)
    assert da.capacity(project)['el_available_Nm'] == pytest.approx(9.) and da.capacity(project)['az_available_Nm'] == pytest.approx(6.)


def test_overrides_count_like_definitions():
    project = project_of(); project.experiment_overrides = {'gearbox.ratio': 12.}
    assert da.modified_drive(project)['ratio'] == 12.
    project.experiment_overrides = {'az_motor.K': .3}
    assert da.modified_drive(project)['axes']['az']['values']['Kt'] == .3


def test_the_baseline_stays_the_baseline_with_an_identical_manifest():
    project = project_of()
    assert da.modified_drive(project) is None and 'modified' not in rm.build(project).drive
    same = installed(project_of(), 'gearbox', 'generic.gearbox.10')
    assert da.modified_drive(same) is None and rm.build(same).drive['source'] == 'BASELINE' and 'DRIVE BASELINE' in rm.summary_line(rm.build(same))


def test_panel_and_state_follow_the_modified_drive(qt, tmp_path):
    from marine_sat_sim.gui.drive_design import STATE_COLOUR, status_state
    host, panel = host_with_panel(qt, tmp_path); host.project = installed(project_of(), 'gearbox', 'generic.gearbox.8'); panel.sync_from_project()
    assert status_state(host.project) == 'MODIFIED' and panel.active.text().startswith('ACTIVE DRIVE: DRIVE MODIFIED (AZ i=8 · EL i=8)') and '4.80' in panel.active.text()
    assert 'i 10' not in panel.active.text() and STATE_COLOUR['MODIFIED'] in panel.active.styleSheet()


def test_analysis_evaluates_the_parts_that_ran(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path); host.project = installed(project_of(), 'gearbox', 'generic.gearbox.8')
    do_run(host, tmp_path, recorded(14)); panel.analyse_last_run()
    assert panel.last_eval['evaluated_drive']['label'].startswith('DRIVE MODIFIED') and panel.last_eval['evaluated_drive']['gearbox'] == 'generic.gearbox.8'


def test_the_viewport_names_a_modified_drive():
    from marine_sat_sim.gui.viewport import Viewport
    view = SimpleNamespace(drive_state='MODIFIED', run_metadata=dict(advanced=dict(resolved=dict(axes=dict(az={}, el={})))))
    assert Viewport._record_vs_run(view).startswith('the installed MODIFIED drive ran')


# ---------------------------------------------------------------- RT2-07 a record binds the drive roles
def workspace_on(host):
    from marine_sat_sim.gui.components import ComponentsWorkspace
    calls = []
    ws = SimpleNamespace(main=host, writable=lambda: None, selected_id='gearbox', apply_project=lambda project, key: calls.append((project, key)), calls=calls)
    ws.refuse_under_design = partial(ComponentsWorkspace.refuse_under_design, ws)
    return ws, ComponentsWorkspace


def test_undo_under_a_record_is_refused_and_the_history_stays(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path); host.project = design_like_project()
    ws, cls = workspace_on(host)
    before = len(assembly_for(host.project).history)
    with pytest.raises(ValueError, match='REVERT DESIGN FIRST'):
        cls.reverse_last(ws)
    assert ws.calls == [] and len(assembly_for(host.project).history) == before


def test_install_of_a_drive_role_under_a_record_is_refused_with_the_reason(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path); host.project = design_like_project()
    ws, cls = workspace_on(host)
    for role in da.DRIVE_ROLES:
        with pytest.raises(ValueError, match='REVERT DESIGN FIRST') as caught:
            ws.refuse_under_design(role, 'Install')
        assert role in str(caught.value) and 'would not reach the run' in str(caught.value)
    ws.refuse_under_design('imu', 'Install')                             # a sensor still reaches the run
    host.project = da.true_baseline(host.project)
    ws.refuse_under_design('gearbox', 'Install')


def test_undo_without_a_record_works_and_names_the_result(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path); host.project = installed(project_of(), 'gearbox', 'generic.gearbox.8')
    ws, cls = workspace_on(host)
    cls.reverse_last(ws)
    assert ws.calls and da.modified_drive(ws.calls[0][0]) is None


def test_every_workspace_door_uses_the_refusal():
    source = (SRC/'gui'/'components.py').read_text(encoding='utf-8')
    tree = ast.parse(source)
    calls = {node.name: ast.get_source_segment(source, node) for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)}
    for name in ('commit_replacement', 'replace_selected', 'custom', 'reverse_last', 'apply_physics'):
        assert 'refuse_under_design' in calls[name], name
    assert 'reverse_last' in (SRC/'gui'/'integrated_catalog.py').read_text(encoding='utf-8')


# ---------------------------------------------------------------- RT2-08 the catalog experiment
def experiment_workspace(host, confirm=True):
    from marine_sat_sim.gui.components import ComponentsWorkspace
    host.confirm_pending = lambda action: (host.gates.append(action), confirm)[1]; host.gates = []
    ws = SimpleNamespace(main=host, writable=lambda: None, selected_id='az_motor', list=SimpleNamespace(currentItem=lambda: None), comparison_text=MagicMock(), tabs=MagicMock(),
                         comparison_timer=MagicMock(), comparison_job=None)
    ws.refuse_experiment = partial(ComponentsWorkspace.refuse_experiment, ws)
    return ws, ComponentsWorkspace


def test_the_catalog_experiment_passes_the_gate(qt, tmp_path, monkeypatch):
    import marine_sat_sim.components.experiments as ce
    host, panel = host_with_panel(qt, tmp_path)
    jobs = []
    monkeypatch.setattr(ce, 'ComponentComparisonJob', lambda *a: jobs.append(a) or MagicMock())
    ws, cls = experiment_workspace(host)
    cls.compare_experiment(ws, candidate=generic_catalog().definitions['generic.motor.higher_k'], output_root=tmp_path)
    assert host.gates == ['EXPERIMENT'] and len(jobs) == 1
    ws, cls = experiment_workspace(host, confirm=False)
    cls.compare_experiment(ws, candidate=generic_catalog().definitions['generic.motor.higher_k'], output_root=tmp_path)
    assert host.gates == ['EXPERIMENT'] and len(jobs) == 1                 # cancelled: nothing started


@pytest.mark.parametrize('make, word', [(lambda: design_like_project(), 'DRIVE DESIGN record'), (lambda: advanced_project(), 'ADVANCED ENGINEERING MODE')])
def test_the_catalog_experiment_refuses_what_it_would_not_run(qt, tmp_path, make, word):
    host, panel = host_with_panel(qt, tmp_path); host.project = make()
    ws, cls = experiment_workspace(host)
    with pytest.raises(ValueError, match='COMPONENT EXPERIMENT REFUSED') as caught:
        cls.compare_experiment(ws, candidate=generic_catalog().definitions['generic.motor.higher_k'], output_root=tmp_path)
    assert word in str(caught.value) and host.gates == []


def test_an_apply_at_the_gate_cannot_start_a_baseline_experiment_under_a_new_design(qt, tmp_path, monkeypatch):
    host, panel = host_with_panel(qt, tmp_path)
    ws, cls = experiment_workspace(host)
    def gate(action):
        host.project = design_like_project(); return True
    host.confirm_pending = gate
    with pytest.raises(ValueError, match='REFUSED'):
        cls.compare_experiment(ws, candidate=generic_catalog().definitions['generic.motor.higher_k'], output_root=tmp_path)


def test_the_experiment_writes_a_manifest_beside_its_folders(tmp_path):
    from marine_sat_sim.gui import run_gate
    def store(name, project):
        folder = tmp_path/name; folder.mkdir()
        return SimpleNamespace(folder=folder, experiment=SimpleNamespace(id=name, baseline=SimpleNamespace(project=project)))
    job = SimpleNamespace(duration_s=.2, stores=[store('EXP-A', project_of()), store('EXP-B', installed(project_of(), 'az_motor', 'generic.motor.higher_k'))])
    paths = run_gate.record_experiment(job)
    assert [p.parent.name for p in paths] == [run_gate.MANIFEST_DIR]*2 and sorted(x.name for x in tmp_path.iterdir()) == ['EXP-A', 'EXP-B', run_gate.MANIFEST_DIR]
    data = rm.read_sidecar(paths[1])
    assert data['run']['run_id'] == 'EXP-B' and data['environment']['duration_s'] == .2 and 'DRIVE MODIFIED' in rm.summary_line(data) and 'result' not in data
    assert list((tmp_path/'EXP-A').iterdir()) == []


# ---------------------------------------------------------------- RT2-09 install reads, the check covers
def design_file(**edit):
    project = design_like_project()
    record = dict(project.display['drive_design'], **edit)
    project.display = dict(project.display, drive_design=record)
    return project


@pytest.mark.parametrize('edit, key', [(dict(design_margin='abc'), 'design_margin'), (dict(design_margin=None), 'design_margin'), (dict(applied=5), 'applied'), (dict(label=None), 'label'),
                                       (dict(controller='x'), 'controller'), (dict(controller=dict(kp=1.)), 'controller'), (dict(az_motor=7), 'az_motor')])
def test_a_field_install_reads_is_refused_by_name(edit, key):
    from marine_sat_sim.gui.project_check import check_display
    with pytest.raises(ValueError, match='Project file refused') as caught:
        check_display(design_file(**edit))
    assert f'drive_design.{key}' in str(caught.value) and "Unknown format code" not in str(caught.value)


@pytest.mark.parametrize('key, value', [('camera', ['x']), ('camera', dict(a=1)), ('overlays', 'x'), ('overlays', 1), ('overlays', None), ('workspace_layout', 5), ('workspace_layout', 'ı')])
def test_display_keys_of_the_main_window_are_refused_by_name(key, value):
    from marine_sat_sim.gui.project_check import check_display
    project = new_project().validate_project(True); project.display = dict(project.display, **{key: value})
    with pytest.raises(ValueError, match=f'Project file refused: {key}'):
        check_display(project)


def test_good_display_values_pass():
    from marine_sat_sim.gui.project_check import check_display
    project = new_project().validate_project(True); project.display = dict(project.display, camera='FOLLOW', overlays=True, workspace_layout='QUJD', ocean_life='x')
    check_display(project)
    check_display(design_like_project())


class Recording(dict):
    """A display dict that remembers which keys were read."""
    def __init__(self, *a, **k):
        super().__init__(*a, **k); self.read = set()
    def get(self, key, default=None):
        self.read.add(key); return super().get(key, default)
    def __getitem__(self, key):
        self.read.add(key); return super().__getitem__(key)
    def __contains__(self, key):
        self.read.add(key); return super().__contains__(key)


def source_keys():
    """Display keys read on the install path, from the source: literal keys of .get / [] on a display, and the settings the presentation module reads."""
    from marine_sat_sim.application.presentation import DISPLAY_DEFAULTS
    from marine_sat_sim.application.audio_presentation import DISPLAY_KEY as AUDIO_KEY
    functions = {'gui/main.py': ('install_project',), 'gui/drive_design.py': ('sync_from_project',), 'gui/motion_ux.py': ('sync_from_project',), 'gui/workstation.py': ('restore_layout',)}
    keys = set(DISPLAY_DEFAULTS) | {AUDIO_KEY, rm.ADVANCED_KEY, rm.REQUIREMENT_KEY, rm.DRIVE_DESIGN_KEY, 'last_run_manifest'}
    for path, names in functions.items():
        tree = ast.parse((SRC/path).read_text(encoding='utf-8'))
        for node in ast.walk(tree):
            if isinstance(node, ast.FunctionDef) and node.name in names:
                for call in ast.walk(node):
                    if isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute) and call.func.attr == 'get' and isinstance(call.func.value, (ast.Attribute, ast.Name)) \
                            and getattr(call.func.value, 'attr', getattr(call.func.value, 'id', '')) == 'display' and isinstance(call.args[0], ast.Constant):
                        keys.add(call.args[0].value)
                    if isinstance(call, ast.Subscript) and getattr(call.value, 'attr', '') == 'display' and isinstance(call.slice, ast.Constant):
                        keys.add(call.slice.value)
    return keys


def test_the_validated_keys_are_the_keys_install_reads():
    from marine_sat_sim.gui.project_check import CHECKED_KEYS, TOLERANT_KEYS
    assert source_keys() == set(CHECKED_KEYS) | set(TOLERANT_KEYS)


def test_an_install_on_the_real_panels_reads_no_other_key(qt, tmp_path):
    from marine_sat_sim.gui.advanced import AdvancedModePanel
    from marine_sat_sim.gui.main import MainWindow
    from marine_sat_sim.gui.project_check import CHECKED_KEYS, TOLERANT_KEYS
    host, panel = host_with_panel(qt, tmp_path)
    host.advanced_panel = AdvancedModePanel(host)
    window = MagicMock(); window.drive_design = panel; window.advanced_panel = host.advanced_panel
    window._parametric_dialog = None; window.project = host.project; window.project_path = None; window.dirty = False; window._restoring_project = False
    window.project.plot_layout = []
    project = design_like_project()
    project.display = Recording(project.display, camera='FOLLOW', overlays=True, workspace_layout='QUJD')
    host.project = project
    MainWindow.install_project(window, project, None)
    assert window.project is project
    assert project.display.read <= set(CHECKED_KEYS) | set(TOLERANT_KEYS) | {'selected_component_identity'} and {'camera', 'overlays', 'drive_design'} <= project.display.read


def failing_window(fail_at):
    from marine_sat_sim.gui.main import MainWindow
    old = project_of(2.); new = project_of(5.)
    calls = []
    window = MagicMock(); window.project = old; window.project_path = Path('old.json'); window.dirty = True; window._parametric_dialog = None; window._restoring_project = False
    window.drive_design = MagicMock(); window.advanced_panel = MagicMock()
    def boom(*a):
        calls.append(window.project)
        if window.project is new:
            raise RuntimeError('unforeseen')
    getattr(window, fail_at).side_effect = boom
    window._restore_project = partial(MainWindow._restore_project, window)
    window.install_project = partial(MainWindow.install_project, window)
    return window, old, new, calls


@pytest.mark.parametrize('fail_at', ['refresh_explorer', 'refresh_summary'])
def test_an_unforeseen_failure_restores_project_path_and_screen(qt, fail_at):
    from marine_sat_sim.gui.main import MainWindow
    window, old, new, calls = failing_window(fail_at)
    with pytest.raises(RuntimeError, match='unforeseen'):
        MainWindow.install_project(window, new, Path('new.json'))
    assert window.project is old and window.project_path == Path('old.json') and window.dirty is True
    assert calls[-1] is old and window.drive_design.sync_from_project.call_count == 2          # the boxes went back with the project
    window.report_error.assert_not_called()


def test_a_failing_restore_is_reported_not_repeated(qt):
    from marine_sat_sim.gui.main import MainWindow
    window, old, new, calls = failing_window('refresh_explorer')
    window.refresh_explorer.side_effect = RuntimeError('always')
    with pytest.raises(RuntimeError, match='always'):
        MainWindow.install_project(window, new, None)
    window.report_error.assert_called_once()


def test_a_failed_install_leaves_the_library_window_open(qt):
    from marine_sat_sim.gui.main import MainWindow
    window, old, new, calls = failing_window('refresh_explorer')
    dialog = MagicMock(); dialog.worker = None; window._parametric_dialog = dialog
    with pytest.raises(RuntimeError):
        MainWindow.install_project(window, new, None)
    dialog.close.assert_not_called()
    assert window.project is old and window._parametric_dialog is dialog


# ---------------------------------------------------------------- RT2-10 no demand from a run that says nothing
def stopped_rows():
    return [r for r in recorded(14) if r['time_s'] <= .24]


def test_a_stopped_run_gives_find_no_demand(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path); host.project = project_of(5.)
    do_run(host, tmp_path, stopped_rows(), state='STOPPED')
    result = host.active_run.result
    assert result['status'] == rv.NOT_EVALUATED and result['window_s'] is None and result['rms_deg'] is None and result['primary_reason'].startswith(rv.NO_WINDOW)
    with pytest.raises(ValueError, match='BEFORE ITS END'):
        panel.find_drive()
    assert panel.ranking is None and panel.table.rowCount() == 0


def test_a_stopped_run_past_the_window_gives_find_no_demand_either(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path); host.project = project_of(5.)
    do_run(host, tmp_path, recorded(14), state='STOPPED')
    assert host.active_run.result['window_s'] is not None
    with pytest.raises(ValueError, match='RUN STOPPED BEFORE ITS END'):
        panel.find_drive()
    assert panel.table.rowCount() == 0


def test_a_run_shorter_than_the_smoothing_kernel_is_analysed_and_refused_by_find(qt, tmp_path):
    """Real window: Stop after a few samples gave 'when 1d, distances must match the length of the corresponding dimension' from numpy."""
    host, panel = host_with_panel(qt, tmp_path); host.project = project_of(5.)
    rows = [dict(recorded(14)[0], time_s=i*.002, pointing_error_deg=.1) for i in range(20)]
    do_run(host, tmp_path, rows, state='STOPPED')
    panel.analyse_last_run()
    assert panel.last_eval['verdict']['headline'].startswith('TRACKING REQUIREMENT NOT EVALUATED')
    with pytest.raises(ValueError, match='RUN STOPPED BEFORE ITS END'):
        panel.find_drive()


def test_the_analysis_of_a_stopped_run_names_no_window_it_does_not_have(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path); host.project = project_of(5.)
    do_run(host, tmp_path, stopped_rows(), state='STOPPED'); panel.analyse_last_run()
    head = panel.last_eval['verdict']['headline']
    assert head.startswith('TRACKING REQUIREMENT NOT EVALUATED — NO TRACKING WINDOW') and 'on 100.0 %' not in head and 't ≥ 0.3 s' not in head


@pytest.mark.parametrize('state', ['COMPLETED', 'STOPPED'])
def test_rows_that_end_before_the_settle_window_are_never_met(state):
    rows = stopped_rows(); data = rm.build(project_of(5.)).to_dict()
    result = rv.evaluate(rows, data, dict(run_state=state))
    assert result['status'] == rv.NOT_EVALUATED and result['primary_reason'] == 'NO TRACKING WINDOW (LAST SAMPLE 0.24 s < START-UP WINDOW 0.3 s)' and result['next_step'] == rv.RUN_LONGER
    assert 'MET' not in rv.result_line(result).replace('NOT EVALUATED', '')


def test_a_caller_without_a_run_keeps_the_fallback():
    assert rv.evaluate(stopped_rows(), rm.build(project_of(5.)).to_dict())['status'] == rv.MET            # the locked test's path


def test_a_short_completed_run_without_a_requirement_gives_no_demand_either(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path); host.project = project_of(None, duration=1.)
    do_run(host, tmp_path, recorded(14)[:51])
    panel.find_drive()
    assert panel.ranking is None and panel.table.rowCount() == 0 and 'WINDOW SHORTER THAN Tp' in host.messages[-1][1] and host.messages[-1][0] == 'WARNING'


def test_demand_problem_passes_a_run_that_can_size():
    data = rm.build(project_of(.25)).to_dict(); rows = recorded(14)
    assert rv.demand_problem(rv.evaluate(rows, data, dict(run_state='COMPLETED')), rows, data) is None


# ---------------------------------------------------------------- RT2-11 a sizing result is no fit
def sized(qt, tmp_path, failing=True):
    from test_master_drive_design_gui import DEMAND
    host, panel = host_with_panel(qt, tmp_path)
    if failing:
        host.drive_design.last_eval = dict(evaluation=dict(az=dict(result='FAIL', torque_margin=.5), el=dict(result='PASS', torque_margin=2.)), verdict={})
    panel.demands.append(DEMAND); panel.analysed_run = panel.run_key(); panel._find_drive()
    return host, panel


def visible_cell(panel, row, column):
    assert not panel.table.isColumnHidden(column)
    return panel.table.item(row, column).text()


def test_the_table_shows_the_sizing_result_with_the_unknown_fit(qt, tmp_path):
    from marine_sat_sim.gui.drive_design import FIT_UNKNOWN_COLOUR, RESULT_COLOUR, RESULT_COLUMN
    host, panel = sized(qt, tmp_path)
    assert panel.table.isColumnHidden(1) and panel.table.horizontalHeader().visualIndex(RESULT_COLUMN) == 1
    assert visible_cell(panel, 0, RESULT_COLUMN) == 'SIZING PASS — MECHANICAL FIT UNKNOWN'
    item = panel.table.item(0, RESULT_COLUMN)
    assert item.background().color().name() == FIT_UNKNOWN_COLOUR != RESULT_COLOUR['PASS']
    assert panel.table.item(0, 1).text() == 'PASS'                       # the sizing word stays as ranking data


def test_a_fail_keeps_its_word_and_its_colour(qt, tmp_path):
    from marine_sat_sim.gui.drive_design import RESULT_COLOUR, RESULT_COLUMN
    host, panel = sized(qt, tmp_path)
    row = next(r for r in range(panel.table.rowCount()) if panel.table.item(r, 1).text() == 'FAIL')
    assert visible_cell(panel, row, RESULT_COLUMN) == 'FAIL' and panel.table.item(row, RESULT_COLUMN).background().color().name() == RESULT_COLOUR['FAIL']


def test_find_says_no_candidate_is_verified_before_the_locked_words(qt, tmp_path):
    host, panel = sized(qt, tmp_path)
    text = host.messages[-1][1]
    assert text.index('NO CANDIDATE VERIFIED') < text.index('BEST VERIFIED CONFIGURATION') and 'SIZING PASS — MECHANICAL FIT UNKNOWN, torque margin' in text
    assert 'best = highest min(AZ, EL) torque margin' in text and 'the order below is the sizing rank' in text


def test_a_verified_fit_would_lose_the_warning():
    from marine_sat_sim.drive_design.sizing import sizing_label
    assert sizing_label('PASS', 'VERIFIED') == 'SIZING PASS' and sizing_label('MARGINAL') == 'SIZING MARGINAL — MECHANICAL FIT UNKNOWN' and sizing_label('FAIL') == 'FAIL'


def test_the_hud_line_carries_the_fit_in_the_result():
    from marine_sat_sim.gui.drive_design import status_line
    project = project_of(.25); da.apply_to_project(project, da.design_record(KBMS, KBMS, PLE5, 1.25, None, source='test', ranked=dict(az='PASS', el='PASS')))
    assert da.hud_status(project).startswith('DRIVE DESIGN PASS · capacity ')                # the locked sentence of the application layer
    line = status_line(project)
    assert line.startswith('SIZING PASS — MECHANICAL FIT UNKNOWN · capacity ') and 'DRIVE DESIGN PASS' not in line and line.count('MECHANICAL FIT UNKNOWN') == 1


def test_per_axis_text_carries_the_fit(qt, tmp_path):
    host, panel = sized(qt, tmp_path)
    assert 'SIZING PASS — MECHANICAL FIT UNKNOWN' in panel.per_axis_label.text()


# ---------------------------------------------------------------- RT2-13 wizard numbers
@pytest.mark.parametrize('text, values', [('7,5', [7.5]), ('7.5', [7.5]), ('7,5; 8', [7.5, 8.]), ('1;2;3', [1., 2., 3.]), ('0.3; 1.0; 2.0', [.3, 1., 2.]), ('1e-3;2', [.001, 2.])])
def test_a_list_separates_with_semicolons(text, values):
    from marine_sat_sim.gui.numbers import parse_list
    assert parse_list(text) == values


@pytest.mark.parametrize('text', ['7, 5', '0.3, 1.0', '1,2,3', '7.5,8.5', '', ' ', 'a;b', '1;;2', '1;'])
def test_a_list_that_cannot_be_read_is_refused(text):
    from marine_sat_sim.gui.numbers import parse_list
    with pytest.raises(ValueError, match='list'):
        parse_list(text)


def wizard(qt):
    from marine_sat_sim.gui.experiments import ExperimentWizard
    return ExperimentWizard(new_project().validate_project(True))


def add_sweep(box, text, mode='LIST'):
    box.add_sweep(); row = box.sweeps.rowCount() - 1
    box.sweeps.cellWidget(row, 1).setCurrentText(mode); box.sweeps.item(row, 2).setText(text)
    return row


def test_the_wizard_reads_a_comma_as_a_decimal(qt):
    from marine_sat_sim.experiments.models import PARAMETERS
    box = wizard(qt); box.scenarios.item(0, 1).setText('0,5'); box.scenarios.item(0, 7).setText('2,5')
    row = add_sweep(box, '7,5'); box.sweeps.cellWidget(row, 0).setCurrentIndex(box.sweeps.cellWidget(row, 0).findData('scenario.tp_s'))
    definition = box.collect()
    assert definition.scenarios[0].hs_m == .5 and definition.scenarios[0].duration_s == 2.5 and definition.sweeps[0].values == [7.5]


def test_the_wizard_default_sweep_is_valid_and_a_stored_sweep_reads_back(qt):
    box = wizard(qt); row = add_sweep(box, box.sweeps.item(0, 2).text() if box.sweeps.rowCount() else '0.3; 1.0; 2.0')
    box.sweeps.cellWidget(row, 0).setCurrentIndex(box.sweeps.cellWidget(row, 0).findData('scenario.hs_m'))
    definition = box.collect()
    assert definition.sweeps[0].values == [.3, 1., 2.]
    assert box.add_sweep() is None and box.sweeps.item(box.sweeps.rowCount() - 1, 2).text() == '0.3; 1.0; 2.0'


@pytest.mark.parametrize('text, word', [('7, 5', 'ambiguous'), ('0.3, 1.0', 'ambiguous'), ('abc', 'not a number')])
def test_the_wizard_refuses_a_sweep_it_cannot_read_and_names_it(qt, text, word):
    box = wizard(qt); add_sweep(box, text)
    with pytest.raises(ValueError, match=word) as caught:
        box.collect()
    assert 'Sweep 1' in str(caught.value)


def test_a_range_sweep_uses_the_same_separator(qt):
    box = wizard(qt); row = add_sweep(box, '0,3; 2; 4', 'LINEAR')
    box.sweeps.cellWidget(row, 0).setCurrentIndex(box.sweeps.cellWidget(row, 0).findData('scenario.hs_m'))
    sweep = box.collect().sweeps[0]
    assert sweep.start == .3 and sweep.stop == 2. and sweep.count == 4


def test_a_bad_scenario_cell_names_the_cell(qt):
    box = wizard(qt); box.scenarios.item(0, 1).setText('x')
    with pytest.raises(ValueError, match=r'Scenario 1, Hs \[m\]') as caught:
        box.collect()
    assert 'not a number' in str(caught.value)


# ---------------------------------------------------------------- RT2-14 / RT2-16 the requirement is kept as typed
@pytest.mark.parametrize('text, value', [('0.125', .125), ('0,001', .001), ('0.004', .004), ('1e-5', 1e-5), ('0.000001', 1e-6), ('7,123456', 7.123456), ('30', 30.)])
def test_a_typed_requirement_is_kept_exactly(turkish, qt, tmp_path, text, value):
    host, panel = host_with_panel(qt, tmp_path); seen = []; panel.requirement.rejected.connect(seen.append)
    type_into(panel.requirement, text)
    assert seen == [] and panel.requirement.value() == value and host.project.display['pointing_requirement_deg'] == value
    assert rm.requirement_label(rm.build(host.project)) == f'{rm.requirement_text(value)}°'
    assert float(panel.requirement.text().split()[0].replace(',', '.')) == value


@pytest.mark.parametrize('text, word', [('0.0000001', 'smallest accepted value 0.000001'), ('1e-9', 'smallest accepted value'), ('0.1234567', 'more than 6 decimals'), ('31', 'outside')])
def test_a_requirement_the_box_cannot_keep_is_a_visible_refusal(turkish, qt, tmp_path, text, word):
    host, panel = host_with_panel(qt, tmp_path); host.project.display['pointing_requirement_deg'] = 2.; panel.sync_from_project()
    seen = []; panel.requirement.rejected.connect(seen.append)
    type_into(panel.requirement, text)
    assert len(seen) == 1 and word in seen[0] and panel.requirement.value() == 2. and host.project.display['pointing_requirement_deg'] == 2.


@pytest.mark.parametrize('text', ['1.2.3', '1.234.567'])
def test_a_text_is_never_rewritten_by_the_group_separator_of_the_locale(turkish, host, text):
    conditions = host.motion.conditions; conditions.wind_speed.setValue(5.); seen = []
    conditions.wind_speed.rejected.connect(seen.append)
    type_into(conditions.wind_speed, text)
    assert conditions.wind_speed.value() == 5. and len(seen) == 1 and 'not a number' in seen[0]


def test_zero_still_means_not_defined(turkish, qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    type_into(panel.requirement, '0')
    assert 'pointing_requirement_deg' not in host.project.display and panel.requirement.text() == 'NOT DEFINED'


@pytest.mark.parametrize('value, word', [(1e-9, 'smallest accepted value'), (4e-07, 'smallest accepted value'), (.1234567, 'more than 6 decimals')])
def test_the_file_obeys_the_rule_of_the_box(value, word):
    from marine_sat_sim.gui.project_check import check_display
    project = new_project().validate_project(True); project.display = dict(project.display, pointing_requirement_deg=value)
    with pytest.raises(ValueError, match='pointing_requirement_deg') as caught:
        check_display(project)
    assert word in str(caught.value)


@pytest.mark.parametrize('value', [.123456, 1e-06, 30., .25])
def test_box_strip_and_label_read_the_same_number(qt, tmp_path, value):
    from marine_sat_sim.gui.project_check import check_display
    host, panel = host_with_panel(qt, tmp_path); host.project = project_of(value); check_display(host.project); panel.sync_from_project()
    label = rm.requirement_label(rm.build(host.project))
    assert float(panel.requirement.text().split()[0].replace(',', '.')) == value == float(label.rstrip('°'))
    assert f'REQ {label}' in rm.summary_line(rm.build(host.project))


def test_an_old_record_keeps_its_value_in_the_label():
    assert rm.requirement_text(1e-9) == '1e-09' and rm.requirement_text(.25) == '0.25' and rm.requirement_text(2.) == '2'


# ---------------------------------------------------------------- RT2-15 what the gate says about a typed value
def test_the_gate_reads_the_text_not_the_prefix(turkish, host):
    from marine_sat_sim.gui import run_gate
    conditions = host.motion.conditions; conditions.wind_speed.setValue(5.)
    type_into(conditions.wind_speed, '143', enter=False)
    items = run_gate.collect_pending(host)
    assert conditions.wind_speed.value() == 14. and [i.source for i in items] == ['wind']        # keyboard tracking took the prefix
    assert '143 is outside' in items[0].text and 'not applied and not run' in items[0].text and 'typed 14.0' not in items[0].text and items[0].apply is None


def test_apply_and_run_cannot_run_a_value_outside_the_range(turkish, host, monkeypatch):
    from marine_sat_sim.gui import run_gate
    conditions = host.motion.conditions; conditions.wind_speed.setValue(5.)
    type_into(conditions.wind_speed, '143', enter=False)
    seen = {}
    def ask(main, action, items):
        seen['missing'] = [i for i in items if i.apply is None]; return run_gate.CANCEL
    monkeypatch.setattr(run_gate, 'ask', ask)
    assert run_gate.confirm(host) is False and seen['missing']


def test_a_valid_typed_value_is_still_a_normal_pending_edit(turkish, host):
    from marine_sat_sim.gui import run_gate
    conditions = host.motion.conditions
    type_into(conditions.wind_speed, '14', enter=False)
    items = run_gate.collect_pending(host)
    assert 'typed 14.0 m/s' in items[0].text and items[0].apply is not None


def test_sea_boxes_follow_the_same_rule(turkish, host):
    from marine_sat_sim.gui import run_gate
    type_into(host.motion.conditions.hs, '9', enter=False)
    items = run_gate.collect_pending(host)
    assert [i.source for i in items] == ['sea'] and 'outside' in items[0].text and items[0].apply is None


def test_a_refused_requirement_text_is_pending_and_cannot_apply(turkish, qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    type_into(panel.requirement, '31', enter=False)
    items = run_gate._requirement(host)
    assert items and 'outside' in items[0].text and items[0].apply is None


# ---------------------------------------------------------------- RT2-17 the label survives elision
def test_the_research_label_is_a_widget_of_its_own(qt, tmp_path):
    from test_redteam1_b import sensor_project
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path); host.project = sensor_project(); panel.sync_from_project()
    strip = run_gate.ActiveConfigStrip(host); host.active_config_strip = strip
    strip.resize(1100, 19)
    do_run(host, tmp_path, recorded(14), advanced={}); strip.refresh()
    assert strip.tag.text() == 'RESEARCH / SYNTHETIC AID' and not strip.tag.isHidden()
    assert isinstance(strip.tag, type(strip.status)) and strip.tag.sizePolicy().horizontalPolicy() != strip.result.sizePolicy().horizontalPolicy()


def test_no_label_without_the_aid(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    strip = run_gate.ActiveConfigStrip(host); host.active_config_strip = strip
    do_run(host, tmp_path, recorded(14)); strip.refresh()
    assert strip.tag.isHidden() and strip.tag.text() == ''


def test_the_label_follows_the_run_in_progress_and_the_replay(qt, tmp_path):
    from test_redteam1_b import sensor_project
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path); host.project = sensor_project()
    strip = run_gate.ActiveConfigStrip(host); host.active_config_strip = strip
    data = rm.build(host.project).to_dict(); host.project = project_of(.25)
    host.active_run = run_gate.ActiveRun(run_gate.REPLAY, data, None); strip.render()
    assert strip.tag.text() == 'RESEARCH / SYNTHETIC AID'


# ---------------------------------------------------------------- RT2-19 NEXT after FIND
def find_host(qt, tmp_path, speed=15, project=None):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    if project is not None:
        host.project = project; panel.sync_from_project()
    strip = run_gate.ActiveConfigStrip(host); host.active_config_strip = strip; strip.resize(1300, 19)
    do_run(host, tmp_path, recorded(speed)); strip.refresh()
    return host, panel, strip


def found(panel):
    """FIND on a demand the library can meet: the recorded fixtures are thinned and their peaks are not."""
    from test_master_drive_design_gui import DEMAND
    panel.analyse_last_run(); panel.demands[:] = [DEMAND]; panel._find_drive()
    assert panel.best_set


def test_before_find_next_is_find(qt, tmp_path):
    host, panel, strip = find_host(qt, tmp_path)
    assert strip.model['next_step'] == rv.FIND_DRIVE


def test_after_find_next_is_the_selected_drive(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel, strip = find_host(qt, tmp_path)
    found(panel); assert panel.pending_edits()
    strip.refresh()
    assert strip.model['next_step'] == run_gate.APPLY_DESIGN_STEP and strip.next.text() == 'NEXT: APPLY DESIGN'
    focused = []
    host.show_bottom_panel = focused.append; host.drive_dock = object(); panel.apply_button.setFocus = lambda: focused.append('apply')
    strip.open_next()
    assert focused == [host.drive_dock, 'apply']


def active_best_project(qt, tmp_path, speed):
    host, panel, strip = find_host(qt, tmp_path, speed)
    found(panel); best = panel.best_set
    return da.apply_to_project(project_of(.25), da.design_record(best['az']['motor'], best['el']['motor'], best['gearbox'], 1.25, None, source='test'))


@pytest.mark.parametrize('dominant, expected', [('command', 'REVIEW ATTITUDE ESTIMATOR'), ('servo', 'NO BETTER DRIVE IN THE LIBRARY'), (None, 'NO BETTER DRIVE IN THE LIBRARY')])
def test_with_the_best_drive_active_next_goes_to_the_dominant_cause(qt, tmp_path, dominant, expected):
    project = active_best_project(qt, tmp_path/'a', 15)
    host, panel, strip = find_host(qt, tmp_path, 15, project)
    found(panel)
    assert 'THE ACTIVE DRIVE IS ALREADY THE BEST SIZED SET' in host.messages[-1][1] and not panel.pending_edits()
    model = dict(next_step=rv.FIND_DRIVE, result=dict(decomposition=dict(dominant=dominant)))
    assert panel.next_after_find(model) == expected


def test_no_drive_found_is_no_reason_to_press_find_again(qt, tmp_path):
    host, panel, strip = find_host(qt, tmp_path, 20)
    panel.find_drive(); strip.refresh()
    assert panel.best_set is None and strip.model['next_step'] == rv.NO_BETTER_DRIVE


def test_boxes_taken_back_after_find_bring_find_back(qt, tmp_path):
    host, panel, strip = find_host(qt, tmp_path)
    found(panel); panel.sync_from_project(); strip.refresh()
    assert not panel.pending_edits() and strip.model['next_step'] == rv.FIND_DRIVE


def test_next_of_another_step_is_left_alone(qt, tmp_path):
    host, panel, strip = find_host(qt, tmp_path)
    found(panel)
    assert panel.next_after_find(dict(next_step=rv.REVIEW_ESTIMATOR)) == rv.REVIEW_ESTIMATOR


def test_a_new_run_brings_find_back(qt, tmp_path):
    host, panel, strip = find_host(qt, tmp_path)
    found(panel); do_run(host, tmp_path, recorded(15)); strip.refresh()
    assert strip.model['next_step'] == rv.FIND_DRIVE


# ---------------------------------------------------------------- RT2-20 table numbers
def test_table_numbers_have_six_digits_in_the_locale(turkish, qt):
    from PySide6.QtCore import Qt
    from marine_sat_sim.gui.experiments import NumberItem
    item = NumberItem(.2994599875097893)
    assert item.text() == '0,29946' and item.data(Qt.ItemDataRole.UserRole + 1) == .2994599875097893
    assert NumberItem(42).text() == '42' and NumberItem(1.5) < NumberItem(10.)


def test_table_rows_use_the_number_item():
    source = (SRC/'gui'/'experiments.py').read_text(encoding='utf-8')
    assert source.count('NumberItem(value) if isinstance(value,(int,float))') == 2


# ---------------------------------------------------------------- RT2-21 the gearbox box shows the baseline
def test_the_boxes_show_the_baseline_gear_while_the_baseline_is_active(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    assert panel.gearbox.currentData() == 'synthetic.baseline.gearbox' and 'i=10' in panel.gearbox.currentText() and 'maxon' not in panel.gearbox.currentText()
    assert not panel.candidate.isVisibleTo(panel) and panel.pending_edits() == []


# ---------------------------------------------------------------- RT2-22 messages name the file
def window_for_replay():
    from marine_sat_sim.gui.main import MainWindow
    return MainWindow, SimpleNamespace(require_idle=lambda: None)


def test_a_text_file_as_replay_names_the_file(tmp_path):
    MainWindow, window = window_for_replay()
    path = tmp_path/'notes.txt'; path.write_text('hello\nworld\n', encoding='utf-8')
    with pytest.raises(ValueError, match='notes.txt cannot be replayed') as caught:
        MainWindow.load_replay(window, path)
    assert 'results.csv' in str(caught.value)


def test_a_missing_replay_names_the_file(tmp_path):
    MainWindow, window = window_for_replay()
    with pytest.raises(ValueError, match='nothing.csv cannot be replayed'):
        MainWindow.load_replay(window, tmp_path/'nothing.csv')


def test_compare_of_a_folder_that_is_no_run_names_it(tmp_path, monkeypatch):
    from marine_sat_sim.gui import main as gui_main
    folder = tmp_path/'plain'; folder.mkdir()
    monkeypatch.setattr(gui_main.QFileDialog, 'getExistingDirectory', staticmethod(lambda *a, **k: str(folder)))
    with pytest.raises(ValueError, match='plain is not a run folder: results.csv is missing'):
        gui_main.MainWindow.compare_stored_runs(SimpleNamespace())


def test_export_to_a_missing_folder_names_it(tmp_path, monkeypatch):
    from marine_sat_sim.gui import main as gui_main, run_gate
    monkeypatch.setattr(gui_main.QFileDialog, 'getSaveFileName', staticmethod(lambda *a, **k: (str(tmp_path/'gone'/'x.csv'), '')))
    w = SimpleNamespace(replay=None, controller=SimpleNamespace(bus=SimpleNamespace(all_rows=lambda: [dict(time_s=0.)]), metadata={}), message=lambda *a: None, active_run=run_gate.ActiveRun())
    with pytest.raises(ValueError, match='does not exist') as caught:
        gui_main.MainWindow.export(w, 'csv')
    assert 'gone' in str(caught.value)


def test_library_load_save_compare_and_export_name_the_file(qt, tmp_path, monkeypatch):
    from PySide6.QtWidgets import QWidget
    from marine_sat_sim.gui import parametric as gp
    host = QWidget(); host.project = new_project().validate_project(True)
    dialog = gp.ParametricDialog(host)
    try:
        bad = tmp_path/'bad.json'; bad.write_text('{"a": 1}', encoding='utf-8')
        monkeypatch.setattr(gp.QFileDialog, 'getOpenFileName', staticmethod(lambda *a, **k: (str(bad), '')))
        old = dialog.config
        with pytest.raises(ValueError, match='bad.json is not a Component Library configuration'):
            dialog.load()
        assert dialog.config is old and not dialog.configuration_dirty
        monkeypatch.setattr(gp.QFileDialog, 'getSaveFileName', staticmethod(lambda *a, **k: (str(bad), '')))
        dialog.configuration_dirty = True
        with pytest.raises(ValueError, match='bad.json already exists'):
            dialog.save()
        assert dialog.configuration_dirty
        plain = tmp_path/'plain'; plain.mkdir()
        monkeypatch.setattr(gp.QFileDialog, 'getExistingDirectory', staticmethod(lambda *a, **k: str(plain)))
        with pytest.raises(ValueError, match='plain is not a Component Library run folder') as caught:
            dialog.compare()
        assert 'manifest.json' in str(caught.value)
    finally:
        dialog.configuration_dirty = False; dialog.close(); host.close()


# ---------------------------------------------------------------- RT2-23 export folder
def test_export_after_reopen_goes_beside_the_project(qt, tmp_path, monkeypatch):
    host, panel = host_with_panel(qt, tmp_path)
    run = do_run(host, tmp_path, recorded(14))
    host.project_path = tmp_path/'projects'/'p.json'; host.project_path.parent.mkdir()
    host.controller.run_folder = None
    monkeypatch.chdir(tmp_path)
    folder = panel.export()
    assert folder.parent == tmp_path/'projects'/'drive_design' and not (tmp_path/'outputs').exists()


def test_export_does_not_write_into_a_run_folder(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    run = do_run(host, tmp_path, recorded(14)); before = sorted(p.name for p in run.iterdir())
    folder = panel.export()
    assert folder.parent == run.parent/'drive_design' and sorted(p.name for p in run.iterdir()) == before


def test_export_with_no_place_asks_and_a_cancel_writes_nothing(qt, tmp_path, monkeypatch):
    import marine_sat_sim.gui.drive_design as gd
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14)); host.controller.run_folder = None
    monkeypatch.chdir(tmp_path)
    asked = []
    monkeypatch.setattr(gd.QFileDialog, 'getExistingDirectory', staticmethod(lambda *a, **k: asked.append(a[1]) or ''))
    assert panel.export() is None and asked and not (tmp_path/'outputs').exists() and 'cancelled' in host.messages[-1][1]
    monkeypatch.setattr(gd.QFileDialog, 'getExistingDirectory', staticmethod(lambda *a, **k: str(tmp_path)))
    assert panel.export().parent == tmp_path


# ---------------------------------------------------------------- RT2-24
@pytest.mark.parametrize('text', ['14 m/s', '14 m/s m/s', '14m/s', '14'])
def test_the_shown_unit_may_be_typed(turkish, host, text):
    conditions = host.motion.conditions
    type_into(conditions.wind_speed, text)
    assert conditions.wind_speed.value() == 14.


def test_other_units_still_read(turkish, host):
    conditions = host.motion.conditions
    type_into(conditions.hs, '1,5 m Hs'); assert conditions.hs.value() == 1.5
    type_into(conditions.tp, '8 s'); assert conditions.tp.value() == 8.
    type_into(conditions.wind_from, '225 °'); assert conditions.wind_from.value() == 225.


def test_a_foreign_unit_is_still_refused(turkish, host):
    conditions = host.motion.conditions; conditions.wind_speed.setValue(5.); seen = []
    conditions.wind_speed.rejected.connect(seen.append)
    type_into(conditions.wind_speed, '14 kn')
    assert conditions.wind_speed.value() == 5. and 'not a number' in seen[0]


@pytest.mark.parametrize('state, text', [('RUNNING', 'RUN IN PROGRESS, NOT FINISHED — NO MET CLAIM'), ('PAUSED', 'RUN PAUSED, NOT FINISHED — NO MET CLAIM'), ('STOPPED', 'RUN STOPPED BEFORE ITS END — NO MET CLAIM')])
def test_a_partial_run_says_what_it_is(state, text):
    result = rv.evaluate(recorded(14), rm.build(project_of(5.)).to_dict(), dict(run_state=state))
    assert result['primary_reason'] == text and 'RUN RUNNING' not in rv.result_line(result)


def test_the_panel_names_a_pause(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path); host.project = project_of(5.)
    run_gate.capture(host, host.project); run_gate.started(host)
    host.controller.state = 'PAUSED'; host.rows = recorded(14)
    assert panel._run_result(host.rows)['primary_reason'] == 'RUN PAUSED, NOT FINISHED — NO MET CLAIM'
    with pytest.raises(ValueError, match='in progress'):
        panel.find_drive()


# ---------------------------------------------------------------- APPLY DESIGN and an open Component Library
def library_host(qt, tmp_path, dirty=True):
    host, panel = host_with_panel(qt, tmp_path)
    host._parametric_dialog = SimpleNamespace(configuration_dirty=dirty, worker=None, authoritative=True, safe=lambda fn: fn(), save=lambda: None)
    return host, panel


@pytest.mark.parametrize('choice, applied', [('Cancel', False), ('Discard', True)])
def test_apply_design_asks_before_it_closes_an_open_library(qt, tmp_path, monkeypatch, choice, applied):
    from marine_sat_sim.gui import main as gui_main
    host, panel = library_host(qt, tmp_path)
    asked = []
    def question(parent, title, text, buttons):
        asked.append(text); return getattr(gui_main.QMessageBox.StandardButton, choice)
    monkeypatch.setattr(gui_main.QMessageBox, 'question', staticmethod(question))
    host.confirm_library_close = partial(gui_main.MainWindow.confirm_library_close, host)
    panel.az_motor.setCurrentIndex(panel.az_motor.findData(KBMS)); panel.el_motor.setCurrentIndex(panel.el_motor.findData(KBMS)); panel.gearbox.setCurrentIndex(panel.gearbox.findData(PLE5))
    panel.apply_design()
    assert asked and 'APPLY DESIGN reinstalls the project and closes the Component Library' in asked[0]
    assert bool(da.active_record(host.project)) is applied


def test_a_library_without_unsaved_work_is_closed_with_a_message(qt, tmp_path, monkeypatch):
    from marine_sat_sim.gui import main as gui_main
    host, panel = library_host(qt, tmp_path, dirty=False)
    monkeypatch.setattr(gui_main.QMessageBox, 'question', staticmethod(lambda *a: pytest.fail('nothing to lose: no question')))
    assert gui_main.MainWindow.confirm_library_close(host, 'REVERT TO BASELINE') is True
    assert 'REVERT TO BASELINE closes the Component Library' in host.messages[-1][1]


def test_a_save_that_fails_keeps_the_library_and_stops_the_action(qt, tmp_path, monkeypatch):
    from marine_sat_sim.gui import main as gui_main
    host, panel = library_host(qt, tmp_path)
    monkeypatch.setattr(gui_main.QMessageBox, 'question', staticmethod(lambda *a: gui_main.QMessageBox.StandardButton.Save))
    assert gui_main.MainWindow.confirm_library_close(host, 'APPLY DESIGN') is False


def test_revert_and_a_catalog_install_ask_too():
    drive = (SRC/'gui'/'drive_design.py').read_text(encoding='utf-8'); components = (SRC/'gui'/'components.py').read_text(encoding='utf-8')
    assert "_library_may_close('REVERT TO BASELINE')" in drive and "_library_may_close('APPLY DESIGN')" in drive
    for action in ('Install', 'Undo', 'Apply physics parameters'):
        assert f"library_may_close(self.main,'{action}')" in components or f"library_may_close(main,'{action}')" in components, action


def test_undo_stops_when_the_library_question_is_cancelled(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path); host.project = installed(project_of(), 'gearbox', 'generic.gearbox.8')
    host.confirm_library_close = lambda action: False
    ws, cls = workspace_on(host)
    cls.reverse_last(ws)
    assert ws.calls == []

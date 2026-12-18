"""Red team 3 (outputs/phase3_20261104/redteam3/REPORT.md): RT3-01 … RT3-24. Real panels and gui/run_gate functions on a host window, Qt offscreen. Only the COMPARE tests
run the solver, for a fraction of a second. The real-window versions are outputs/phase3_20261104/redteam3/fix/."""
import csv
import json
import os
import stat
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application import run_verdict as rv
from marine_sat_sim.application.project import new_project
from marine_sat_sim.components.catalog import generic_catalog
from marine_sat_sim.drive_design import apply as da
from marine_sat_sim.drive_design import experiment as ex
from marine_sat_sim.drive_design import run_context as rc
from marine_sat_sim.engineering.identity import project_physics_payload
from test_redteam1_a import FIXTURE, GP42C, KBMS, PLE5, do_run, host_with_panel, project_of, recorded
from test_redteam2 import comparison, design_like_project, installed, library_folder, real_gearbox, sized

ROOT = Path(__file__).resolve().parents[1]
RE40 = 'manufacturer.maxon.148866'


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


@pytest.fixture(autouse=True)
def no_real_folder_dialog(monkeypatch):
    """An export the code should refuse must not end in a modal: on the pre-fix code it reaches the folder dialog."""
    from marine_sat_sim.gui import drive_design as gd
    monkeypatch.setattr(gd.QFileDialog, 'getExistingDirectory', staticmethod(lambda *a, **k: ''))


@pytest.fixture()
def library_config():
    from marine_sat_sim.parametric.assembly import from_project
    return from_project(new_project().validate_project(True))


def exported(panel):
    return json.loads((panel.export()/'experiment_metadata.json').read_text(encoding='utf-8'))


def modified_host(qt, tmp_path, requirement=30.):
    """A run of i=12.25 without a record: the gearbox of the maxon record, nothing else."""
    host, panel = host_with_panel(qt, tmp_path)
    host.project = real_gearbox(project_of(requirement), '203115').validate_project(True)
    do_run(host, tmp_path, recorded(14))
    return host, panel


def library_replay(host, tmp_path, library_config):
    """A Component Library run back on screen through Replay."""
    from marine_sat_sim.gui import run_gate
    run_gate.library_started(host, library_config); run_gate.library_finished(host, library_folder(tmp_path), 'COMPLETED')
    record = host.active_run.manifest
    host.replay = SimpleNamespace(rows=recorded(15), metadata={})
    host.active_run = run_gate.ActiveRun(run_gate.REPLAY, record, record['result'])
    return record


def invalid_project(requirement=30.):
    """The drive of RT3-06: APPLY DESIGN of a motor the historical RK4 does not resolve."""
    project = real_gearbox(project_of(requirement), '203115').validate_project(True)
    return da.apply_to_project(project, da.design_record(RE40, RE40, GP42C, 1.25, None, source='test'))


# ---------------------------------------------------------------- RT3-01 the drive of a run is read from its manifest alone
def test_export_of_a_modified_run_is_not_the_gear_installed_after_it(qt, tmp_path):
    host, panel = modified_host(qt, tmp_path)
    host.project = da.true_baseline(host.project)                       # the REPORT's production: a 10:1 Install after the run
    assert da.modified_drive(host.project) is None
    meta = exported(panel)
    assert meta['az_gearbox']['ratio'] == 12.25 == meta['el_gearbox']['ratio'] and meta['az_gearbox']['id'] != 'synthetic.baseline.gearbox'
    assert meta['drive_design_status'] == host.active_run.manifest['drive']['modified'] and 'BASELINE' not in meta['drive_design_status']


def test_export_of_a_modified_run_says_so_with_nothing_changed(qt, tmp_path):
    host, panel = modified_host(qt, tmp_path)
    assert exported(panel)['drive_design_status'].startswith('DRIVE MODIFIED')


def test_export_of_a_baseline_run_is_not_the_gear_installed_after_it(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14))
    host.project = installed(host.project, 'gearbox', 'generic.gearbox.8')
    meta = exported(panel)
    assert meta['az_gearbox']['ratio'] == 10. and meta['az_gearbox']['id'] == 'synthetic.baseline.gearbox'
    assert meta['drive_design_status'] == da.BASELINE_DRIVE_LABEL


def test_the_csv_availability_is_that_of_the_run(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14))
    host.project = installed(host.project, 'gearbox', 'generic.gearbox.8')
    with (panel.export()/'last_run_drive_channels.csv').open(encoding='utf-8', newline='') as stream:
        assert float(next(csv.DictReader(stream))['az_torque_available_Nm']) == pytest.approx(6.)


def test_analyse_after_the_project_moved_evaluates_the_run_and_names_it(qt, tmp_path):
    host, panel = modified_host(qt, tmp_path)
    host.project = da.true_baseline(host.project)
    panel.analyse_last_run()
    text = panel.budget.toPlainText()
    assert panel.last_eval['evaluated_drive']['label'].startswith('DRIVE MODIFIED') and 'the drive of the run record: DRIVE MODIFIED' in text
    assert 'predates' not in text and panel.last_eval['capacity']['ratio'] == 12.25 and 'DRIVE OF THE RUN: DRIVE MODIFIED' in text


def test_a_record_applied_after_the_run_does_not_become_the_run(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14))
    da.apply_to_project(host.project, da.design_record(KBMS, KBMS, PLE5, 1.25, None, source='test'))
    meta = exported(panel)
    assert meta['drive_design'] is None and meta['az_motor']['id'] == FIXTURE and meta['drive_design_status'] == da.BASELINE_DRIVE_LABEL


def test_a_record_of_a_modified_drive_without_values_reads_drive_not_recorded(qt, tmp_path):
    host, panel = modified_host(qt, tmp_path)
    host.active_run.manifest.pop('bound_drive')                         # as a record written before the field
    assert rc.drive_of_run(host.active_run.manifest) is None
    with pytest.raises(ValueError, match='DRIVE NOT RECORDED'):
        panel.analyse_last_run()
    with pytest.raises(ValueError, match='DRIVE NOT RECORDED'):
        panel.export()


def test_a_run_without_a_manifest_assumes_no_drive(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    host.rows = recorded(14); host.active_run = run_gate.ActiveRun(run_gate.COMPLETED)
    with pytest.raises(ValueError, match='DRIVE NOT RECORDED'):
        panel.analyse_last_run()


def test_drive_of_run_reads_every_source(library_config):
    baseline = rc.drive_of_run(rm.build(project_of()))
    assert baseline['label'] == da.BASELINE_DRIVE_LABEL and baseline['record'] is None and baseline['gearbox'].ratio == 10.
    designed = rc.drive_of_run(rm.build(design_like_project()))
    assert designed['record']['gearbox'] == GP42C and designed['gearbox'].ratio == 12.25 and designed['status'] == da.record_status(designed['record'])
    changed = rc.drive_of_run(rm.build(installed(project_of(), 'az_motor', 'generic.motor.higher_k')))
    assert changed['label'].startswith('DRIVE MODIFIED') and changed['az'].K == .3 and changed['el'].K == .2
    assert rc.drive_of_run(rm.build_library(library_config)) is None and rc.drive_of_run(None) is None


def test_the_values_of_a_run_are_outside_the_hash():
    project = installed(project_of(), 'gearbox', 'generic.gearbox.8')
    manifest = rm.build(project)
    data = manifest.to_dict(); data['bound_drive'] = None; data['numerics'] = dict(x=1); data['conditions'] = None
    assert rm._manifest_id(data) == manifest.manifest_id


def test_the_controller_entry_is_what_the_run_bound(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project.experiment_overrides = dict(host.project.experiment_overrides, **{'pid.Kp': 90.})
    gains = dict(kp=90., ki=12., kd=12., lower=-24., upper=24.)
    do_run(host, tmp_path, recorded(14), configuration=dict(axes=[dict(motor=dict(), gearbox=dict())]*2, pid=[gains, gains]))
    entry = exported(panel)['controller']
    assert entry['source'] == rm.OVERRIDDEN_CONTROLLER and entry['gains']['az']['kp'] == 90.


def test_conditions_of_the_run_stand_when_the_project_moved(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project.experiment_overrides = dict(host.project.experiment_overrides, **{'scenario.heading_rad': .4, 'pid.Kp': 30.})
    ocean = next(c for c in host.project.graph.components if c.type == 'ocean'); ocean.parameters = dict(ocean.parameters, gamma=1.5)
    do_run(host, tmp_path, recorded(14))
    ocean = next(c for c in host.project.graph.components if c.type == 'ocean'); ocean.parameters = dict(ocean.parameters, gamma=2.2)
    satellite = next(c for c in host.project.graph.components if c.type == 'satellite'); satellite.parameters = dict(satellite.parameters, longitude_deg=7.)
    host.project.experiment_overrides = dict(host.project.experiment_overrides, **{'scenario.heading_rad': .9, 'pid.Kp': 90.})
    meta = exported(panel)
    assert meta['sea']['gamma'] == 1.5 and meta['scenario']['ocean']['gamma'] == 1.5 and meta['heading'] == .4 and meta['target']['longitude_deg'] == 42.
    assert meta['scenario']['overrides']['pid.Kp'] == 30.


def test_a_record_older_than_the_conditions_does_not_borrow_todays(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14))
    host.active_run.manifest.pop('conditions')
    meta = exported(panel)
    assert meta['sea']['gamma'] == rm.NOT_RECORDED and meta['heading'] == rm.NOT_RECORDED and meta['target']['longitude_deg'] == rm.NOT_RECORDED and meta['scenario']['overrides'] == rm.NOT_RECORDED


def test_an_advanced_run_after_reset_is_not_written_as_a_historical_one(qt, tmp_path):
    from marine_sat_sim.gui import advanced as ga, run_gate
    host, panel = host_with_panel(qt, tmp_path)
    ga.store(host.project, ga.ADVANCED, {})
    do_run(host, tmp_path, recorded(14))
    host.rows = []; host.controller.metadata = None; run_gate.clear(host)
    with pytest.raises(ValueError, match='ADVANCED ENGINEERING MODE run'):
        panel.export()


# ---------------------------------------------------------------- RT3-02 a Library run through any door
@pytest.mark.parametrize('action', ['analyse_last_run', 'find_drive', 'export'])
def test_a_replayed_library_run_is_refused_with_the_reason(qt, tmp_path, library_config, action):
    host, panel = host_with_panel(qt, tmp_path)
    library_replay(host, tmp_path, library_config)
    with pytest.raises(ValueError, match='Component Library run'):
        getattr(panel, action)()
    assert panel.demands == [] and panel.last_eval is None and panel.ranking is None


def test_a_library_run_after_reset_is_refused_by_the_export(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    run_gate.library_started(host, library_config); run_gate.library_finished(host, library_folder(tmp_path), 'COMPLETED')
    run_gate.clear(host)
    assert host.active_run.state == run_gate.NONE
    with pytest.raises(ValueError, match='Component Library run'):
        panel.export()


# ---------------------------------------------------------------- RT3-03 one requirement in the file
def test_the_file_has_the_requirement_of_the_run_and_names_the_box_apart(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    host.project = project_of(5.)
    do_run(host, tmp_path, recorded(14))
    host.rows = []; run_gate.clear(host)
    host.project.display = dict(host.project.display, pointing_requirement_deg=.25)
    assert panel._criterion() == 5.
    meta = exported(panel)
    assert meta['pointing_requirement_deg'] == 5. and meta['requirement'] == '5°' and meta['current_project_requirement_not_used_by_this_run'] == .25


def test_the_extra_field_is_absent_while_the_box_is_the_runs(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14))
    assert 'current_project_requirement_not_used_by_this_run' not in exported(panel)


def test_with_no_run_on_record_the_criterion_is_still_the_box(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    assert panel._criterion() == .25


# ---------------------------------------------------------------- RT3-04 ADVANCED kept axes of a modified drive
def advanced_metadata(ratio, kt=.2):
    from marine_sat_sim.advanced.mode import MODEL_MODE
    return dict(model_mode=MODEL_MODE, advanced=dict(resolved=dict(axes=dict(az={}, el={}))), configuration=dict(axes=[dict(gearbox=dict(ratio=ratio), motor=dict(kt_Nm_A=kt))]*2))


def test_a_kept_axis_of_a_modified_drive_is_the_installed_part():
    project = installed(project_of(), 'gearbox', 'generic.gearbox.8')
    cap = rc.capacity_for_run(project, advanced_metadata(8.))
    assert 'refused' not in cap and cap['ratio'] == 8. and cap['az_available_Nm'] == pytest.approx(4.8)


def test_a_real_disagreement_says_what_it_is():
    manifest = rm.build(project_of())
    with pytest.raises(rc.AdvancedRunRefused, match='gear ratio that ran .* the run record and the run metadata disagree'):
        rc.advanced_drivetrain(advanced_metadata(8.), ran=rc.drive_of_run(manifest))


def test_the_panel_passes_the_drive_that_ran_on_kept_axes(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project = installed(project_of(30.), 'gearbox', 'generic.gearbox.8')
    from marine_sat_sim.gui import advanced as ga
    ga.store(host.project, ga.ADVANCED, {})
    do_run(host, tmp_path, recorded(14), advanced=advanced_metadata(8.)['advanced'], configuration=advanced_metadata(8.)['configuration'])
    host.controller.metadata = dict(host.controller.metadata, model_mode=advanced_metadata(8.)['model_mode'])
    assert rc.is_advanced_run(panel._run_metadata())
    meta = exported(panel)
    assert meta['az_gearbox']['ratio'] == 8. and meta['drive_design_status'].startswith('DRIVE MODIFIED')


def test_a_kept_axis_with_no_record_is_refused_not_assumed():
    with pytest.raises(rc.AdvancedRunRefused, match='DRIVE NOT RECORDED'):
        rc.advanced_drivetrain(advanced_metadata(10.), ran=rc.UNRECORDED)


# ---------------------------------------------------------------- RT3-05 COMPARE carries the input set of Run
def edit_ocean(key, value):
    def edit(project):
        component = next(c for c in project.graph.components if c.type == 'ocean')
        component.parameters = dict(component.parameters, **{key: value})
    return edit


def edit_override(key, value):
    def edit(project):
        project.experiment_overrides = dict(project.experiment_overrides, **{key: value})
    return edit


def edit_part(kind, key, value):
    def edit(project):
        component = next(c for c in project.graph.components if c.type == kind)
        component.parameters = dict(component.parameters, **{key: value})
    return edit


# Every input of engineering.identity.project_physics_payload an operator can change; ocean direction_rad / omega_* and wind direction are read-only backend parameters.
EDITS = dict(gamma=edit_ocean('gamma', 1.5), hs=edit_ocean('hs_m', 2.2), tp=edit_ocean('tp_s', 9.1), bins=edit_ocean('bins', 64), seed=edit_ocean('seed', 7), wind_speed=edit_part('wind', 'speed', 11.),
             wind_override=edit_override('scenario.wind_heading_rad', 2.7), heading=edit_override('scenario.heading_rad', .6), maneuver=edit_override('scenario.maneuver.type', 2),
             pid=edit_override('pid.Kp', 90.), motor=edit_override('az_motor.R', 1.5), satellite=edit_part('satellite', 'longitude_deg', 12.5))


@pytest.mark.parametrize('name', sorted(EDITS))
def test_the_compare_project_has_the_input_set_of_run(name):
    project = design_like_project(); project.duration_s = 8.
    EDITS[name](project)
    ran = ex.project_for_spec(ex.spec_from_project(project, project.duration_s), da.active_record(project))
    assert project_physics_payload(ran) == project_physics_payload(project)


def test_the_baseline_column_keeps_the_same_inputs():
    project = design_like_project(); project.duration_s = 8.
    EDITS['gamma'](project); EDITS['heading'](project)
    baseline = da.true_baseline(project)
    spec = ex.spec_from_project(project, project.duration_s)
    assert project_physics_payload(ex.project_for_spec(spec, None, baseline)) == project_physics_payload(baseline)


def test_a_compare_candidate_is_the_same_run_as_run_with_another_gamma():
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.core.simulation_engine import SimulationEngine
    project = design_like_project(); project.duration_s = .1
    EDITS['gamma'](project)
    record = da.active_record(project)
    scenario = build_scenario(project); da.apply_to_scenario(scenario, record)
    direct = SimulationEngine(project.dt_s, project.duration_s).run(scenario)
    rows, _ = ex.run_spec(ex.spec_from_project(project, project.duration_s), record)
    assert [r['pointing_error_deg'] for r in rows] == [r['pointing_error_deg'] for r in direct]


def test_a_caller_that_changes_a_scenario_field_of_the_spec_still_gets_it():
    from marine_sat_sim.application.sea_presets import apply_sea_preset
    project = design_like_project()
    spec = ex.spec_from_project(project, 4.); spec['wind_from_deg'] = 90.; spec['wind_speed'] = 3.
    spec['sea'] = 'CALM'; spec['hs_m'] = None; spec['tp_s'] = None
    ran = ex.project_for_spec(spec, None)
    wind = next(c for c in ran.graph.components if c.type == 'wind')
    assert wind.parameters['speed'] == 3. and 'scenario.wind_heading_rad' in ran.experiment_overrides
    calm = new_project(); apply_sea_preset(calm, 'CALM')
    ocean, expected = [next(c for c in p.graph.components if c.type == 'ocean') for p in (ran, calm)]
    assert (ocean.parameters['hs_m'], ocean.parameters['gamma']) == (expected.parameters['hs_m'], expected.parameters['gamma'])


# ---------------------------------------------------------------- RT3-06 an invalid numerical solution is no evidence
def test_an_invalid_run_reads_not_evaluated_with_its_numbers_labelled():
    manifest = rm.build(invalid_project())
    assert manifest.numerics['dt_over_tau_e']['az'] > 1
    result = rv.evaluate(recorded(14), manifest, dict(run_state='COMPLETED'))
    assert result['status'] == rv.NOT_EVALUATED and result['primary_reason'].startswith('NUMERICALLY INVALID UNDER HISTORICAL SOLVER (AZ dt/τe')
    assert result['rms_deg'] is not None and result['next_step'] == rv.EVALUATE_ADVANCED
    line = rv.result_line(result)
    assert line.startswith('RESULT: NOT EVALUATED — NUMERICALLY INVALID') and '(INVALID SOLUTION)' in line and ' MET' not in line and f'NEXT: {rv.EVALUATE_ADVANCED}' in line
    assert 'no evidence' in rv.detail_text(result)


def test_the_numerics_change_no_id_and_no_run():
    project = invalid_project()
    manifest = rm.build(project)
    data = manifest.to_dict(); data['numerics'] = None
    assert rm._manifest_id(data) == manifest.manifest_id


def test_a_valid_run_carries_no_key_and_keeps_its_met():
    manifest = rm.build(project_of(30.))
    assert manifest.numerics is None
    result = rv.evaluate(recorded(14), manifest, dict(run_state='COMPLETED'))
    assert result['status'] == rv.MET and 'numerically_invalid' not in result


def test_no_requirement_keeps_its_label_and_tags_the_numbers():
    result = rv.evaluate(recorded(14), rm.build(invalid_project(0.)), dict(run_state='COMPLETED'))
    assert result['status'] == rv.NOT_DEFINED and rv.result_line(result).count('NUMERICALLY INVALID') == 1


def test_an_axis_with_its_own_advanced_motor_is_not_the_historical_solver():
    from marine_sat_sim.gui import advanced as ga
    project = invalid_project()
    ga.store(project, ga.ADVANCED, dict(az=dict(motor=dict(record_id=RE40, fidelity='AUTO'), drive=dict(supply_line_line_rms_V=480.))))
    numerics = rm.build(project).numerics
    assert list(numerics['dt_over_tau_e']) == ['el']


def test_the_library_path_is_judged_too(library_config):
    assert rm.build_library(library_config).numerics is None
    motor = library_config.components['az_motor']
    fast = SimpleNamespace(id=motor.id, parameter_set=SimpleNamespace(values=lambda: dict(motor.parameter_set.values(), L=1e-6, R=10.)))
    config = SimpleNamespace(project=library_config.project, components=dict(library_config.components, az_motor=fast), configuration_hash=library_config.configuration_hash)
    assert list(rm.build_library(config).numerics['dt_over_tau_e']) == ['az']


def test_a_demand_from_an_invalid_run_is_refused_with_the_mode_that_can_evaluate(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project = invalid_project()
    do_run(host, tmp_path, recorded(14))
    panel.find_drive()
    assert panel.ranking is None and panel.best_set is None and rv.EVALUATE_ADVANCED in panel.budget.toPlainText() and rv.RUN_LONGER not in panel.budget.toPlainText()
    assert panel.last_eval['verdict']['met'] is None and panel.last_eval['verdict']['state'] == 'TRACKING REQUIREMENT NOT EVALUATED'


def test_analyse_and_compare_label_the_numbers_of_an_invalid_solution(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project = invalid_project()
    do_run(host, tmp_path, recorded(14))
    panel.analyse_last_run()
    text = panel.budget.toPlainText()
    assert 'TRACKING (INVALID SOLUTION: NUMERICALLY INVALID' in text and 'WHY THIS DESIGN WORKS (INVALID SOLUTION' in text
    project = invalid_project(); result = ex.compare(ex.spec_from_project(project, .4), da.active_record(project), 1.25)
    panel._show_comparison(dict(result, run_path='HISTORICAL PATH'))
    assert 'CANDIDATE COLUMN: INVALID SOLUTION: NUMERICALLY INVALID' in panel.budget.toPlainText() and 'BASELINE COLUMN' not in panel.budget.toPlainText()


def test_next_opens_the_advanced_panel():
    from marine_sat_sim.gui import run_gate
    dock = MagicMock()
    strip = SimpleNamespace(model=dict(next_step=rv.EVALUATE_ADVANCED), main=SimpleNamespace(advanced_dock=dock))
    run_gate.ActiveConfigStrip.open_next(strip)
    dock.show.assert_called_once(); dock.raise_.assert_called_once()


def test_an_invalid_candidate_of_find_is_named_alike():
    from marine_sat_sim.drive_design.sizing import NOT_EVALUATED_INVALID, sizing_label
    assert sizing_label('UNVERIFIED', 'UNKNOWN', False) == NOT_EVALUATED_INVALID == 'NOT EVALUATED — NUMERICALLY INVALID'
    assert sizing_label('FAIL', 'UNKNOWN', False) == 'FAIL' and sizing_label('UNVERIFIED', 'UNKNOWN', None) == 'UNVERIFIED'


def test_a_result_sealed_before_the_rule_keeps_the_seal_not_the_claim(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    project = invalid_project()
    data = rm.build(project).to_dict(); data.pop('numerics')
    result = rv.evaluate(recorded(14), rm.build(project_of(30.)), dict(run_state='COMPLETED'))
    assert result['status'] == rv.MET
    sealed = rm.seal_result(dict(data, run=dict(run_id='OLD', status='COMPLETED'), result=result))
    assert rv.stored_result(sealed, result)['status'] == rv.NOT_EVALUATED
    host = SimpleNamespace(project=SimpleNamespace(display={run_gate.LAST_RUN_KEY: sealed}))
    assert run_gate._last_run(host)['result']['status'] == rv.NOT_EVALUATED and rm.verified_result(sealed)['status'] == rv.MET


# ---------------------------------------------------------------- RT3-07 REVERT says what is true
def test_revert_with_a_motor_left_installed_does_not_say_baseline(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project = da.apply_to_project(installed(project_of(), 'az_motor', 'generic.motor.higher_k'), da.design_record(FIXTURE, FIXTURE, GP42C, 1.25, None, source='test'))
    panel.sync_from_project()
    panel.revert_design()
    level, text = host.messages[-1]
    assert level == 'WARNING' and 'DRIVE MODIFIED' in text and 'REVERTED TO BASELINE' not in text and 'generic.motor.higher_k' in text


def test_revert_reaches_a_gear_without_a_record(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project = installed(project_of(), 'gearbox', 'generic.gearbox.8')
    panel.sync_from_project()
    assert panel.revert.isEnabled()
    panel.revert_design()
    assert host.messages[-1] == ('INFO', 'REVERTED TO BASELINE / SYNTHETIC RESEARCH CONFIGURATION') and da.modified_drive(host.project) is None


def test_a_motor_only_change_says_why_revert_is_off(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project = installed(project_of(), 'az_motor', 'generic.motor.higher_k')
    panel.sync_from_project()
    assert not panel.revert.isEnabled() and 'DRIVE MODIFIED' in panel.revert.toolTip() and 'baseline fixture active' not in panel.revert.toolTip()


# ---------------------------------------------------------------- RT3-08 / 09 the Component Library as the active configuration
def test_the_active_drive_line_follows_the_library(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    host.viewport = SimpleNamespace(install_components=lambda project: None, set_run_view=lambda view: None, set_configuration_drive=lambda line: None)
    strip = run_gate.ActiveConfigStrip(host); host.active_config_strip = strip
    strip.refresh()
    assert panel.active.text().startswith('ACTIVE DRIVE: BASELINE')
    host._parametric_dialog = SimpleNamespace(authoritative=True, config=library_config)
    strip.refresh()
    assert panel.active.text().startswith('ACTIVE DRIVE: DRIVE LIBRARY · COMPONENT LIBRARY') and 'BASELINE /' not in panel.active.text()
    host._parametric_dialog = None
    strip.refresh()
    assert panel.active.text().startswith('ACTIVE DRIVE: BASELINE')


@pytest.mark.parametrize('action', ['COMPARE', 'EXPERIMENT'])
def test_a_project_run_says_so_while_the_library_is_active(qt, tmp_path, library_config, monkeypatch, action):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    host.active_config_strip = SimpleNamespace(current=rm.build_library(library_config).to_dict())
    host._parametric_dialog = SimpleNamespace(authoritative=True, config=library_config)
    asked = []
    monkeypatch.setattr(run_gate, 'ask', lambda main, name, items: asked.append((name, items)) or run_gate.RUN_ACTIVE)
    assert run_gate.confirm(host, action) is True
    assert asked and 'NOT USED' in asked[0][1][-1].text and 'COMPONENT LIBRARY' in asked[0][1][-1].text
    assert host.messages[-1][1].startswith(run_gate.RUN_PROJECT)


@pytest.mark.parametrize('action', ['COMPARE', 'EXPERIMENT'])
def test_without_the_library_the_gate_stays_shut(qt, tmp_path, monkeypatch, action):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    monkeypatch.setattr(run_gate, 'ask', lambda *a: pytest.fail('no question'))
    assert run_gate.confirm(host, action) is True


# ---------------------------------------------------------------- RT3-10 Reproduce
def test_a_cancelled_reproduce_queues_nothing():
    from marine_sat_sim.gui.experiments import ExperimentsWidget
    ws = MagicMock(); ws.may_start.return_value = False
    ExperimentsWidget.reproduce(ws)
    ws.store.retry.assert_not_called(); ws.launch.assert_not_called()


def test_a_refused_reproduce_queues_nothing():
    from marine_sat_sim.gui.experiments import ExperimentsWidget
    ws = MagicMock(); ws.may_start.side_effect = ValueError('refused')
    with pytest.raises(ValueError, match='refused'):
        ExperimentsWidget.reproduce(ws)
    ws.store.retry.assert_not_called()


def test_an_accepted_reproduce_queues_and_starts():
    from marine_sat_sim.gui.experiments import ExperimentsWidget
    ws = MagicMock(); ws.may_start.return_value = True
    ExperimentsWidget.reproduce(ws)
    ws.store.retry.assert_called_once(); ws.launch.assert_called_once()


# ---------------------------------------------------------------- RT3-11 a split CSV pair
def export_window(rows, metadata, reports, messages):
    from marine_sat_sim.gui.main import MainWindow
    return SimpleNamespace(replay=None, controller=SimpleNamespace(bus=SimpleNamespace(all_rows=lambda: rows), metadata=metadata), message=lambda level, text: messages.append(text),
                           report_error=lambda context, error, action=None: reports.append((context, action)), split_export_text=MainWindow.split_export_text)


def test_a_sidecar_that_cannot_be_written_stops_the_export_before_the_csv(qt, tmp_path, monkeypatch):
    from marine_sat_sim.gui import main as gui_main
    target = tmp_path/'run.csv'; sidecar = tmp_path/'run.metadata.json'
    target.write_text('time_s\n1\n', encoding='utf-8'); sidecar.write_text('{"run_id": "RUN-1"}', encoding='utf-8')
    os.chmod(sidecar, stat.S_IREAD)
    monkeypatch.setattr(gui_main.QFileDialog, 'getSaveFileName', staticmethod(lambda *a, **k: (str(target), 'CSV')))
    reports, messages = [], []
    try:
        gui_main.MainWindow.export(export_window([dict(time_s=2.)], dict(run_id='RUN-2'), reports, messages), 'csv')
    finally:
        os.chmod(sidecar, stat.S_IWRITE)
    assert target.read_text(encoding='utf-8') == 'time_s\n1\n' and reports and reports[0][0] == 'Export not started' and 'stay as they were' in reports[0][1]
    assert not any('completed' in text for text in messages)


def test_a_csv_of_one_run_beside_the_sidecar_of_another_is_named(qt, tmp_path, monkeypatch):
    from marine_sat_sim.gui import main as gui_main
    target = tmp_path/'run.csv'; sidecar = tmp_path/'run.metadata.json'
    sidecar.write_text('{"run_id": "RUN-1"}', encoding='utf-8')

    def broken_export(path, rows, metadata):
        Path(path).write_text('time_s\n2\n', encoding='utf-8')
        raise PermissionError('locked')
    monkeypatch.setattr(gui_main, 'export_csv', broken_export)
    monkeypatch.setattr(gui_main.QFileDialog, 'getSaveFileName', staticmethod(lambda *a, **k: (str(target), 'CSV')))
    reports, messages = [], []
    gui_main.MainWindow.export(export_window([dict(time_s=2.)], dict(run_id='RUN-2'), reports, messages), 'csv')
    assert reports[0][0] == 'Export could not be written completely' and 'RUN ID MISMATCH' in reports[0][1] and 'RUN-2' in reports[0][1] and 'RUN-1' in reports[0][1]
    assert not any('completed' in text for text in messages)


# ---------------------------------------------------------------- RT3-12 / 13 FIND after APPLY, and what a sizing word answers
def test_analyse_after_the_rows_left_says_run_not_no_run(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    with pytest.raises(ValueError, match='No completed run in this session'):
        panel.analyse_last_run()
    do_run(host, tmp_path, recorded(14))
    host.rows = []; run_gate.clear(host)
    with pytest.raises(ValueError, match='no longer on screen'):
        panel.analyse_last_run()


def test_find_after_the_rows_left_says_run_not_run_longer(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14)); panel.analyse_last_run()
    host.rows = []
    with pytest.raises(ValueError, match='Press Run') as caught:
        panel.find_drive()
    assert rv.RUN_LONGER not in str(caught.value)


def test_a_sizing_word_names_its_demand(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project = project_of(.25, wind=3.)
    do_run(host, tmp_path, recorded(14)); panel.find_drive()
    run_id = panel.analysed_run[1]
    panel.az_motor.setCurrentIndex(panel.az_motor.findData(KBMS)); panel.el_motor.setCurrentIndex(panel.el_motor.findData(KBMS)); panel.gearbox.setCurrentIndex(panel.gearbox.findData(PLE5))
    panel.apply_design()
    record = da.active_record(host.project)
    assert record['sized_for'] == dict(run_id=run_id, conditions=rm.conditions_label(rm.build(project_of(.25, wind=3.))))
    assert f'DEMAND: RUN {run_id} (WIND 3.0 m/s' in da.demand_text(record)


def test_a_record_without_a_demand_says_so():
    record = da.design_record(KBMS, KBMS, PLE5, 1.25, None, source='test', ranked=dict(az='PASS', el='PASS'))
    assert da.demand_text(record) == 'DEMAND NOT RECORDED' == da.demand_text(None) == da.demand_text(dict(sized_for='x'))


def test_the_hud_line_keeps_its_ends_and_names_the_demand(monkeypatch):
    project = da.apply_to_project(project_of(), da.design_record(KBMS, KBMS, PLE5, 1.25, None, source='test', ranked=dict(az='PASS', el='PASS'), sized_for=dict(run_id='R1', conditions='WIND 3.0 m/s')))
    monkeypatch.setattr(da, 'record_verification', lambda record: dict(verified=True, ranked=dict(az='PASS', el='PASS'), state='VERIFIED', short=[]))
    line = da.hud_status(project)
    assert line.startswith('DRIVE DESIGN PASS · capacity ') and line.endswith('DEMAND: RUN R1 (WIND 3.0 m/s) · SIZING PASS — NOT VERIFIED BY RUN')


# ---------------------------------------------------------------- RT3-14 / 17 Close
def test_close_during_a_run_always_asks_and_says_what_is_lost(qt, monkeypatch):
    from marine_sat_sim.gui import main as gui_main
    asked = []
    monkeypatch.setattr(gui_main.QMessageBox, 'question', staticmethod(lambda *a, **k: asked.append(a) or gui_main.QMessageBox.StandardButton.Cancel))
    window = SimpleNamespace(controller=SimpleNamespace(state='RUNNING', ACTIVE={'RUNNING', 'PAUSED', 'STOPPING'}))
    assert gui_main.MainWindow.confirm_close_run(window) is False and 'not saved in the project file' in asked[0][2]
    window.controller.state = 'COMPLETED'; asked.clear()
    assert gui_main.MainWindow.confirm_close_run(window) is True and asked == []


def test_a_refused_close_changes_nothing():
    from marine_sat_sim.gui.main import MainWindow
    window = MagicMock(); window._closing_requested = False; window.confirm_close_run.return_value = False
    event = MagicMock()
    MainWindow.closeEvent(window, event)
    event.ignore.assert_called_once(); window.confirm_discard.assert_not_called(); window.controller.stop.assert_not_called()


def test_close_during_compare_asks_and_the_reason_names_the_cancel(qt, monkeypatch):
    """G-058 (U10b): the comparison is cancellable now; Close and the busy reason say so (this test pinned the old 'cannot be cancelled')."""
    from marine_sat_sim.gui import main as gui_main
    asked = []
    monkeypatch.setattr(gui_main.QMessageBox, 'question', staticmethod(lambda *a, **k: asked.append(a) or gui_main.QMessageBox.StandardButton.Ok))
    window = SimpleNamespace(drive_design_busy=lambda: True)
    assert gui_main.MainWindow.confirm_close_compare(window) is True and 'Closing cancels the comparison' in asked[0][2] and 'cannot be cancelled' not in asked[0][2]
    reason = gui_main.MainWindow.busy_reason(SimpleNamespace(controller=SimpleNamespace(state='READY', ACTIVE=set(), thread=None), drive_design_busy=lambda: True))
    assert 'or cancel it' in reason and 'CANCEL COMPARISON' in reason and 'cannot be cancelled' not in reason


# ---------------------------------------------------------------- RT3-15 a file whose record and ratio disagree
def test_a_file_with_a_record_and_another_ratio_is_refused():
    from marine_sat_sim.gui.project_check import check_display
    project = design_like_project()
    check_display(project)
    project.experiment_overrides = dict(project.experiment_overrides, **{'gearbox.ratio': 8.})
    with pytest.raises(ValueError, match=r'Project file refused: drive_design names gearbox .* ratio 12\.25, but the project runs ratio 8'):
        check_display(project)


# ---------------------------------------------------------------- RT3-16 no candidate verified, no best verified one
def test_find_does_not_call_an_unverified_candidate_best_verified(qt, tmp_path):
    host, panel = sized(qt, tmp_path)
    text = host.messages[-1][1]
    assert 'BEST VERIFIED CONFIGURATION: AZ NONE · EL NONE · TOP OF THE SIZING RANK: AZ ' in text and 'NO CANDIDATE VERIFIED' in text


# ---------------------------------------------------------------- RT3-18 / 19 the COMPARE panel
def test_the_compare_table_names_both_windows_and_a_short_end(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    project, result = comparison()
    panel._show_comparison(dict(result, run_path='HISTORICAL PATH'))
    text = panel.budget.toPlainText()
    assert 'pointing_error_rms_deg (whole run, start-up included)' in text and 'pointing_error_rms_deg (tracking window, RESULT)' in text
    assert ' · 0.4 s · ' in text.splitlines()[0] and result['table_window'].startswith('table = ')
    window = result['columns']['candidate']['record']['result']['rms_deg']
    assert f'{window:.3f}' in next(line for line in text.splitlines() if 'tracking window' in line)


# ---------------------------------------------------------------- RT3-20 the research label on every surface
def sensor_aided_project():
    project = project_of(30.)
    project.display = dict(project.display, advanced_mode=dict(mode='ADVANCED', spec=dict(estimator=dict(kind='SENSOR_AIDED_CF'))))
    return project


def test_the_channel_csv_carries_the_label():
    from marine_sat_sim.advanced.mode import MODEL_MODE
    fields = rc.export_fields(dict(model_mode=MODEL_MODE, advanced=dict(resolved=dict(estimator=dict(kind='SENSOR_AIDED_CF')))))
    assert fields['research_aid_label'] == 'RESEARCH / SYNTHETIC AID' == rc.row_extra({}, fields)[rc.EXPORT_EXTRA_COLUMNS.index('research_aid_label')]
    assert len(rc.row_extra({}, fields)) == len(rc.EXPORT_EXTRA_COLUMNS) and 'research_aid_label' not in rc.export_fields({})


def test_the_find_log_and_the_per_axis_line_carry_the_label(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project = sensor_aided_project()
    do_run(host, tmp_path, recorded(14))
    panel.analysed_run = panel.run_key()
    assert panel._demand_source().endswith('RESEARCH / SYNTHETIC AID')
    panel.per_axis = dict(az=None, el=None); panel._show_per_axis()
    assert panel.per_axis_label.text().endswith('RESEARCH / SYNTHETIC AID')
    host.project = project_of(30.); do_run(host, tmp_path, recorded(14)); panel.analysed_run = panel.run_key()
    assert 'RESEARCH' not in panel._demand_source()


# ---------------------------------------------------------------- RT3-21 / 22 experiments
def test_an_overlay_that_fails_leaves_the_plot_as_it_was():
    from marine_sat_sim.gui.experiments import ExperimentsWidget
    ws = MagicMock(); good, bad = SimpleNamespace(status='COMPLETED', label='a', seed=1), SimpleNamespace(status='COMPLETED', label='b', seed=2)
    ws.selected.return_value = [good, bad]; ws.channel.text.return_value = 'x'
    ws.store.rows.side_effect = [[dict(time_s=0., x=1.)], [dict(time_s=0., y=1.)]]
    with pytest.raises(ValueError, match='missing channel'):
        ExperimentsWidget.overlay(ws)
    ws.time_plot.clear.assert_not_called(); ws.time_plot.plot.assert_not_called()


def test_the_clone_wizard_does_not_call_the_frozen_project_current(qt):
    from PySide6.QtWidgets import QLabel
    from marine_sat_sim.gui.experiments import ExperimentWizard, experiment_from_project
    project = new_project().validate_project(True)
    definition, _ = experiment_from_project(project)
    words = lambda wizard: ' '.join(label.text() for label in wizard.findChildren(QLabel))
    assert 'Frozen copy from the cloned experiment, not the open project' in words(ExperimentWizard(project, None, definition.clone()))
    assert 'Frozen copy of current engineering project' in words(ExperimentWizard(project))


# ---------------------------------------------------------------- RT3-23 reasons
def test_a_validation_error_names_the_field_and_the_rule():
    from pydantic import BaseModel, ValidationError, field_validator
    from marine_sat_sim.gui.errors import explanation

    class Sample(BaseModel):
        Kt: float

        @field_validator('Kt')
        @classmethod
        def equal(cls, value):
            raise ValueError('Kt must equal Ke')
    with pytest.raises(ValidationError) as caught:
        Sample(Kt=1.)
    reason, _ = explanation(caught.value)
    assert 'format: Kt: Kt must equal Ke' in reason and len(reason) <= 350


def test_a_failed_library_run_gives_its_reason():
    from marine_sat_sim.gui.errors import explanation
    from marine_sat_sim.gui.parametric import ParametricDialog
    window = MagicMock(); window.host.active_run.state = 'NONE'
    ParametricDialog.done_run(window, dict(error="Traceback (most recent call last):\n  File x\nOSError: [Errno 22] folder is not writable\n"))
    reason, _ = explanation(window.host.report_error.call_args[0][1])
    assert 'folder is not writable' in reason and 'unexpected' not in reason and 'Traceback' not in reason


# ---------------------------------------------------------------- RT3-24 PID overrides on the strip
def test_a_pid_override_shows_on_the_strip_and_the_active_drive(qt):
    from marine_sat_sim.gui.drive_design import active_text
    project = project_of()
    assert rm.PID_OVERRIDDEN not in rm.summary_line(rm.build(project)) and 'PID OVERRIDDEN' not in active_text(project)
    project.experiment_overrides = dict(project.experiment_overrides, **{'pid.Kp': 1e12})
    assert rm.summary_line(rm.build(project)).startswith('HISTORICAL · DRIVE BASELINE · PID OVERRIDDEN · REQ') and 'PID OVERRIDDEN (pid.Kp)' in active_text(project)


# ---------------------------------------------------------------- open question 3: the summary of examples/phase3_user_flow.py
def test_the_flow_summary_names_the_record_row_and_adds_the_true_baseline(tmp_path):
    sys.path.insert(0, str(ROOT/'examples'))
    import phase3_user_flow as flow
    assert flow.EXPECTED_RMS == {14: 1.05, 15: 34.8, 20: 43.5}
    results = dict(v14=dict(main=dict(v=14, checks={}, steps=dict(failure_reason=dict(detail=dict(rms_window=1.05, fraction_within=.065, reason='COMMAND ERROR', status='NOT_MET'))), advanced={}), reopen={}))
    summary = flow.summarize(tmp_path, {key: {stage: dict(value, checks={}) for stage, value in stages.items()} for key, stages in results.items()})
    row = summary['table'][0]
    assert row['HISTORICAL (maxon record i=12.25)']['rms'] == 1.05 and 'historical' not in row
    assert row['HISTORICAL (true baseline i=10)']['rms'] == pytest.approx(37.2987, abs=1e-3) and row['HISTORICAL (true baseline i=10)']['within'] == 0.
    assert json.loads((tmp_path/'e2e_summary.json').read_text(encoding='utf-8'))['table'][0]['HISTORICAL (true baseline i=10)']['status'] == 'NOT_MET'

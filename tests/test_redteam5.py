"""Red team 5 (outputs/phase3_20261104/redteam5/REPORT.md): RT5-01 … RT5-04. One binding per manifest, checked as a matrix; the result report of a record the screen does not
believe; the manifest_id of a project's run record. Real gui/run_gate and drive_design functions, Qt offscreen; one ADVANCED run of 0.2 s. The real-window versions are
outputs/phase3_20261104/redteam5/fix/."""
import json
from copy import deepcopy
from types import SimpleNamespace

import pytest

from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application import run_verdict as rv
from marine_sat_sim.drive_design import apply as da
from marine_sat_sim.drive_design import run_context as rc
from test_redteam1_a import FIXTURE, GP42C, KBMS, PLE5, do_run, host_with_panel, project_of, recorded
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


def advanced(project, spec):
    project.display = dict(project.display, advanced_mode=dict(mode='ADVANCED', spec=spec))
    return project


def sealed(project, status='MET'):
    """The record a run of this project leaves: finalized, a result, sealed."""
    manifest = rm.build(project)
    return rm.seal_result(dict(rm.finalize(manifest, dict(run_id='RUN-5', run_state='COMPLETED', configuration={})), result=dict(status=status, requirement_label='0.25°')))


def last_run(record):
    from marine_sat_sim.gui import run_gate
    return run_gate._last_run(SimpleNamespace(project=SimpleNamespace(display={run_gate.LAST_RUN_KEY: record})))


# ---------------------------------------------------------------- RT5-01 the matrix: {record} × {ADVANCED selection} × {fixture / modified drive} × {clean / edited}
def make(record, selection, drive):
    project = design_like_project(30.) if record else project_of(30.)
    if drive == 'modified':
        project = installed(project, 'gearbox' if not record else 'az_motor', 'generic.gearbox.8' if not record else 'generic.motor.higher_k')
    if selection:
        advanced(project, dict(az=dict(motor=dict(record_id=RE40)), el={}))
    return project.validate_project(True)


def edit(record_copy, has_record, drive):
    """A hand edit of what the hash does not cover, in the field this cell holds outside it."""
    if has_record:
        record_copy['display_keys']['drive_design'].update(az_motor=RE40, el_motor=RE40)
    elif drive == 'modified':
        record_copy['bound_drive']['ratio'] = 12.
    else:
        record_copy['display_keys']['drive_design'] = dict(az_motor=KBMS, el_motor=KBMS, gearbox=PLE5, label='x', controller=dict(kp=1., ki=1., kd=1., lower=-1., upper=1.))
    return record_copy


CELLS = [(record, selection, drive) for record in (False, True) for selection in (False, True) for drive in ('fixture', 'modified')]


@pytest.mark.parametrize('record, selection, drive', CELLS)
def test_a_clean_record_is_believed(record, selection, drive):
    data = sealed(make(record, selection, drive))
    assert rm.run_record_problem(data) is None and rm.drive_record_problem(data) is None
    view = last_run(data)
    assert view['result']['status'] == 'MET' and 'drive_problem' not in view
    ran = rc.drive_of_run(data)
    assert ran is not None and (ran['record'] is not None) == record


@pytest.mark.parametrize('record, selection, drive', CELLS)
def test_an_edited_record_is_refused(record, selection, drive):
    data = edit(deepcopy(sealed(make(record, selection, drive))), record, drive)
    assert rm.drive_record_problem(data) and rc.drive_of_run(data) is None
    view = last_run(data)
    assert view['result']['status'] is None and view['drive_problem'] and view['run']['run_id'] == 'RUN-5'


@pytest.mark.parametrize('name, project', [
    ('A gear 8, AZ motor selected', lambda: advanced(installed(project_of(30.), 'gearbox', 'generic.gearbox.8'), dict(az=dict(motor=dict(record_id=RE40)), el={}))),
    ('B gear 8, both motors selected', lambda: advanced(installed(project_of(30.), 'gearbox', 'generic.gearbox.8'), dict(az=dict(motor=dict(record_id=RE40)), el=dict(motor=dict(record_id=RE40))))),
    ('C higher_k, EL motor selected', lambda: advanced(installed(project_of(30.), 'az_motor', 'generic.motor.higher_k'), dict(az={}, el=dict(motor=dict(record_id=RE40))))),
    ('F gear 8, AZ gear selected', lambda: advanced(installed(project_of(30.), 'gearbox', 'generic.gearbox.8'), dict(az=dict(gear=dict(record_id=GP42C)), el={}))),
    ('REVERT then Undo: maxon i=12.25 kept, AZ motor selected', lambda: advanced(real_gearbox(project_of(30.), '203115'), dict(az=dict(motor=dict(record_id=RE40)), el={})))])
def test_the_scenarios_of_the_report_are_legitimate_records(name, project):
    p = project().validate_project(True); data = sealed(p)
    assert data['drive']['source'] == 'ADVANCED' and data['drive']['modified'] == data['bound_drive']['label'] == da.modified_drive(p)['label']
    assert data['drive']['current_limit_A'] == da.modified_drive(p)['current_limit_A'] and rm.run_record_problem(data) is None
    assert last_run(data)['result']['status'] == 'MET' and rc.drive_of_run(data)['label'] == data['drive']['modified']
    assert f"KEPT AXES {data['drive']['modified']}" in rm.summary_line(data)


def test_both_gears_selected_with_one_ratio_is_not_read_as_an_edit():
    p = advanced(installed(project_of(30.), 'gearbox', 'generic.gearbox.8'), dict(az=dict(gear=dict(record_id=GP42C)), el=dict(gear=dict(record_id=GP42C)))).validate_project(True)
    data = sealed(p)
    assert data['drive']['ratio'] == 12.25 and data['bound_drive']['ratio'] == 8. and rm.run_record_problem(data) is None


@pytest.mark.parametrize('change', [
    lambda d: d['bound_drive'].update(label='DRIVE MODIFIED (AZ i=9 · EL i=9)'),
    lambda d: d['bound_drive']['axes']['el']['values'].update(current_limit=9.),
    lambda d: d['bound_drive']['axes']['el'].update(id='generic.motor.higher_k'),
    lambda d: d.update(bound_drive=None)])
def test_every_outside_field_of_a_modified_kept_axis_is_compared(change):
    data = deepcopy(sealed(make(False, True, 'modified'))); change(data)
    assert rm.run_record_problem(data) and rc.drive_of_run(data) is None


def test_a_record_beside_a_full_selection_is_held_in_the_hash():
    p = advanced(design_like_project(30.), dict(az=dict(motor=dict(record_id=RE40)), el=dict(motor=dict(record_id=RE40), gear=dict(record_id=PLE5)))).validate_project(True)
    data = sealed(p)
    assert data['drive']['record_parts']['gearbox'] == GP42C and rm.run_record_problem(data) is None
    edited = deepcopy(data); edited['display_keys']['drive_design']['gearbox'] = PLE5
    assert 'record gearbox' in rm.run_record_problem(edited)
    edited = deepcopy(data); edited['display_keys']['drive_design']['controller']['kp'] = 1.
    assert 'controller gains' in rm.run_record_problem(edited)


def test_the_binding_is_one_object():
    import inspect
    source = inspect.getsource(rm.build)
    assert source.count('_binding(') == 1 and '_drive(project, components, overrides, mode, spec, binding)' in source
    assert '_bound_drive(binding)' in source and '_numerics(project, binding)' in source


def test_numerics_read_the_binding_of_the_kept_axis():
    p = advanced(da.apply_to_project(real_gearbox(project_of(30.), '203115'), da.design_record(RE40, RE40, GP42C, 1.25, None, source='test')),
                 dict(az=dict(motor=dict(record_id=KBMS), drive=dict(supply_line_line_rms_V=480.)), el={})).validate_project(True)
    assert list(rm.build(p).numerics['dt_over_tau_e']) == ['el']


def test_the_panel_analyses_and_exports_scenario_a(qt, tmp_path):
    from marine_sat_sim.advanced.mode import AdvancedSpec
    from marine_sat_sim.drive_design import experiment as ex
    host, panel = host_with_panel(qt, tmp_path)
    host.project = advanced(installed(project_of(30.), 'gearbox', 'generic.gearbox.8'), dict(az=dict(motor=dict(record_id=RE40)), el={})).validate_project(True)
    host.project.duration_s = .2
    spec = ex.spec_from_project(host.project, .2)
    rows, _, meta = ex.run_spec_advanced(spec, None, AdvancedSpec.model_validate(dict(az=dict(motor=dict(record_id=RE40)), el={})), base_project=host.project)
    do_run(host, tmp_path, rows, configuration=meta['configuration'], advanced=meta['advanced'])
    host.controller.metadata = dict(meta, run_id=host.controller.metadata['run_id'])
    assert host.active_run.manifest['drive']['modified'] and rm.run_record_problem(host.active_run.manifest) is None
    panel.analyse_last_run()
    assert 'REFUSED' not in panel.budget.toPlainText() and panel.last_eval['evaluated_drive']['el_gearbox'] == 'generic.gearbox.8'
    meta_file = json.loads((panel.export()/'experiment_metadata.json').read_text(encoding='utf-8'))
    assert meta_file['el_gearbox']['ratio'] == 8. and meta_file['drive_design_status'].startswith('DRIVE MODIFIED')


# ---------------------------------------------------------------- RT5-03 the current limit of a kept axis
def test_the_kept_axis_reads_the_limit_of_its_installed_motor():
    p = advanced(installed(project_of(30.), 'az_motor', 'generic.motor.higher_k'), dict(az={}, el=dict(motor=dict(record_id=RE40)))).validate_project(True)
    final = rm.finalize(rm.build(p), dict(run_id='R', run_state='COMPLETED', configuration=dict(axes=[dict(motor=dict(kt_Nm_A=.3), gearbox=dict(ratio=10.))]*2,
                                                                                         actuator_limits=dict(current_limit_A=3.),
                                                                                         ), advanced=dict(resolved=dict(axes=dict(az={}, el=dict(motor=dict(record_id=RE40), drive=dict(I_lim=dict(value=4.15))))))))
    az = final['run']['resolved']['az']
    assert az['current_limit_source'] == rm.LIMIT_DRIVE and az['current_limit_A'] == 3. and final['run']['resolved']['el']['current_limit_source'] == rm.LIMIT_ADVANCED


# ---------------------------------------------------------------- RT5-02 the result report
def report_of(tmp_path, change=None):
    from marine_sat_sim.gui import run_gate
    folder = tmp_path/'runs'/'RUN-5'; folder.mkdir(parents=True)
    data = sealed(design_like_project(30.), status='MET')
    data = dict(data, run=dict(data['run'], run_folder=str(folder)))
    data = rm.seal_result(dict(data, result=rv.evaluate(recorded(14), data, dict(run_state='COMPLETED'))))
    if change:
        change(data)
    rm.write_sidecar(data, run_gate.sidecar_path(folder, 'RUN-5'))
    return run_gate.write_result_report(folder).read_text(encoding='utf-8'), data


def test_a_record_the_screen_refuses_writes_no_result_in_the_report(tmp_path):
    text, data = report_of(tmp_path, lambda d: d['display_keys']['drive_design'].update(az_motor=RE40))
    assert '- Result record: DRIVE NOT RECORDED (record az_motor' in text and 'nothing vouches for this result' in text
    assert rv.result_line(data['result']).split(' · ')[0] not in text.split('- Manifest')[1] and 'NOT RECORDED' in text.split('- Manifest')[1]


def test_a_believed_record_keeps_its_result_in_the_report(tmp_path):
    text, data = report_of(tmp_path)
    assert 'DRIVE NOT RECORDED' not in text and rv.result_line(data['result']) in text


# ---------------------------------------------------------------- RT5-04 the manifest_id of a project's run record
@pytest.mark.parametrize('change', [lambda d: d['requirement'].update(deg=5.), lambda d: d['environment']['wind'].update(speed_m_s=3.), lambda d: d['drive'].update(label='x')])
def test_a_hashed_field_edited_in_the_project_reads_altered(qt, change):
    from marine_sat_sim.gui import run_gate
    data = deepcopy(sealed(project_of(30.))); change(data)
    view = last_run(data)
    assert view['result']['status'] is None and view['record_altered'] and view['drive_problem'].startswith('manifest_id ')
    model = run_gate.strip_model(run_gate.ActiveRun(), dict(manifest_id=data['manifest_id']), [], view)
    assert model['status'] == run_gate.RECORD_ALTERED and model['kind'] == 'warn'
    messages = []
    run_gate.project_warnings(SimpleNamespace(project=SimpleNamespace(display={run_gate.LAST_RUN_KEY: data}, experiment_overrides={}), message=lambda level, text: messages.append(text)))
    assert messages and messages[0].startswith('RUN RECORD ALTERED: the record of run RUN-5')
    assert rc.drive_of_run(data) is None


def test_an_untouched_record_and_a_saved_and_reloaded_one_agree():
    data = sealed(project_of(30.))
    assert rm.run_record_problem(json.loads(json.dumps(data))) is None and not last_run(data).get('record_altered')


def test_a_dict_without_the_hashed_fields_is_not_checked():
    assert rm.run_record_problem(dict(manifest_id='m', run=dict(status='COMPLETED'))) is None

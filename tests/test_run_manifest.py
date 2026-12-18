"""Run manifest: the configuration record taken at RUN (application/run_manifest.py). Runs no solver."""
import json
import math
import os
import subprocess
import sys
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application.project import load_project, new_project, save_project
from marine_sat_sim.engineering.importer import import_project
from marine_sat_sim.gui import advanced as gui_advanced
from marine_sat_sim.gui.wind_status import applied_wind

ROOT = Path(__file__).resolve().parents[1]
DESIGN_FOLDER = ROOT / 'outputs' / 'master_20261031' / 'm1_drive'
GEAR_ONLY = {'az': {'gear': {'ratio': 8.0, 'ratio_reason': 'test'}}, 'el': {}}


@pytest.fixture
def project():
    return new_project()


@pytest.fixture
def design():
    path = DESIGN_FOLDER / 'design_project.json'
    if not path.exists():
        pytest.skip(f'real project fixture not present: {path}')
    return load_project(path)


def wind_of(project):
    return next(c for c in project.graph.components if c.type == 'wind')


def ocean_of(project):
    return next(c for c in project.graph.components if c.type == 'ocean')


def without_requirement(project):
    display = dict(project.display)
    display.pop('pointing_requirement_deg', None)
    project.display = display
    return project


# ---------------------------------------------------------------------------- identity
def test_same_project_gives_same_id(project):
    assert rm.build(project).manifest_id == rm.build(project).manifest_id
    assert rm.build(project).manifest_id == rm.build(project.model_copy(deep=True)).manifest_id
    assert len(rm.build(project).manifest_id) == 64


def test_save_and_reload_keeps_the_id(project, tmp_path):
    """The default duration is the int 20, the reloaded project holds the float 20.0: one configuration, one id."""
    save_project(project, tmp_path / 'p.json')
    assert rm.build(load_project(tmp_path / 'p.json')).manifest_id == rm.build(project).manifest_id


def test_design_project_save_and_reload_keeps_the_id(design, tmp_path):
    save_project(design, tmp_path / 'p.json')
    assert rm.build(load_project(tmp_path / 'p.json')).manifest_id == rm.build(design).manifest_id


def edit_requirement(p):
    p.display = dict(p.display, pointing_requirement_deg=.25)


def edit_wind_speed(p):
    wind_of(p).parameters['speed'] = 15.


def edit_wind_direction(p):
    p.experiment_overrides = dict(p.experiment_overrides, **{'scenario.wind_heading_rad': 2.356194490192345})


def edit_duration(p):
    p.duration_s = 40.


def edit_mode(p):
    gui_advanced.store(p, gui_advanced.ADVANCED, {})


def edit_ratio(p):
    p.experiment_overrides = dict(p.experiment_overrides, **{'gearbox.ratio': 12.25})


def edit_drive_record(p):
    p.display = dict(p.display, drive_design={'az_motor': 'synthetic.baseline.motor', 'el_motor': 'synthetic.baseline.motor',
                                              'gearbox': 'synthetic.baseline.gearbox', 'label': 'record'})


def edit_sea(p):
    ocean_of(p).parameters.update(hs_m=2.5, tp_s=9.)


def edit_seed(p):
    ocean_of(p).parameters['seed'] = 7


def edit_maneuver(p):
    p.experiment_overrides = dict(p.experiment_overrides, **{'scenario.maneuver.type': 1})


def edit_satellite(p):
    next(c for c in p.graph.components if c.type == 'satellite').parameters['longitude_deg'] = 10.


def edit_pid_override(p):
    p.experiment_overrides = dict(p.experiment_overrides, **{'pid.Kp': 70.})


@pytest.mark.parametrize('edit', [edit_requirement, edit_wind_speed, edit_wind_direction, edit_duration, edit_mode, edit_ratio,
                                  edit_drive_record, edit_sea, edit_seed, edit_maneuver, edit_satellite, edit_pid_override])
def test_configuration_change_changes_the_id(project, edit):
    before = rm.build(project).manifest_id
    edit(project)
    assert rm.build(project).manifest_id != before


def test_end_time_changes_duration_and_id(project):
    manifest = rm.build(project, end_time=7.5)
    assert manifest.environment['duration_s'] == 7.5
    assert manifest.manifest_id != rm.build(project).manifest_id


@pytest.mark.parametrize('bad', [0, -1., math.nan, math.inf, True, '4'])
def test_invalid_end_time_is_unknown_not_the_project_duration(project, bad):
    assert rm.build(project, end_time=bad).environment['duration_s'] is None


def test_controller_gains_of_the_design_change_the_id(design):
    """Same motors and gearbox, other gains: another physical run (apply.role_overrides binds them)."""
    before = rm.build(design).manifest_id
    record = deepcopy(design.display['drive_design'])
    record['controller']['kp'] = 40.
    design.display = dict(design.display, drive_design=record)
    assert rm.build(design).manifest_id != before


def test_presentation_does_not_change_the_id(project):
    before = rm.build(project).manifest_id
    project.display = dict(project.display, camera='ANTENNA TRACKING', overlays=False, radome_visible=False)
    project.plot_layout = ['pointing_error_deg']
    assert rm.build(project).manifest_id == before


def test_reapplying_the_same_design_later_keeps_the_id(design):
    before = rm.build(design).manifest_id
    design.display = dict(design.display, drive_design=dict(design.display['drive_design'], applied='2030-01-01T00:00:00+00:00'))
    assert rm.build(design).manifest_id == before


def test_stored_spec_in_historical_mode_is_not_part_of_the_configuration(project):
    """The run ignores it (gui/advanced.advanced_spec_for_run returns None), so the id must too."""
    before = rm.build(project).manifest_id
    gui_advanced.store(project, gui_advanced.HISTORICAL, GEAR_ONLY)
    manifest = rm.build(project)
    assert manifest.manifest_id == before and manifest.advanced_spec is None
    assert manifest.display_keys['advanced_mode']['mode'] == 'HISTORICAL'


def test_tampered_field_breaks_the_id(project):
    data = rm.build(project).to_dict()
    data['environment']['duration_s'] = 99.
    assert rm._manifest_id(data) != data['manifest_id']


# ---------------------------------------------------------------------------- read-only record
def test_build_does_not_touch_the_project_and_later_edits_do_not_reach_the_manifest(design):
    before = design.model_dump_json()
    manifest = rm.build(design)
    assert design.model_dump_json() == before
    snapshot = manifest.to_dict()
    design.display['drive_design']['controller']['kp'] = 1.
    design.display['drive_design']['label'] = 'edited'
    wind_of(design).parameters['speed'] = 1.
    assert manifest.to_dict() == snapshot


def test_manifest_is_frozen_and_to_dict_hands_out_a_copy(project):
    manifest = rm.build(project)
    with pytest.raises(AttributeError):
        manifest.model_mode = 'ADVANCED'
    manifest.to_dict()['drive']['label'] = 'edited'
    assert manifest.drive['label'] == rm.BASELINE_LABEL


def test_module_imports_without_qt():
    env = dict(os.environ, PYTHONPATH=str(ROOT / 'src'))
    code = ('import sys; import marine_sat_sim.application.run_manifest; '
            'sys.exit(1 if any(m.split(".")[0] in ("PySide6", "shiboken6") for m in sys.modules) else 0)')
    assert subprocess.run([sys.executable, '-X', 'utf8', '-c', code], env=env, timeout=120).returncode == 0


# ---------------------------------------------------------------------------- display absent
def test_project_without_display_builds():
    project = SimpleNamespace(graph=new_project().graph, experiment_overrides={}, duration_s=20.)
    manifest = rm.build(project)
    assert manifest.model_mode == 'HISTORICAL' and manifest.display_keys == {}
    assert manifest.requirement == {'deg': None, 'status': 'NOT_DEFINED', 'source': rm.NO_REQUIREMENT_SOURCE}
    assert manifest.drive['source'] == 'BASELINE' and manifest.environment['wind']['speed_m_s'] == 6.
    assert manifest.project_physics_digest is None


def test_display_none_builds_like_empty_display(project):
    assert rm.build(project.model_copy(update={'display': None})).manifest_id == rm.build(project.model_copy(update={'display': {}})).manifest_id


def test_bare_object_reports_unknown_and_invents_nothing():
    manifest = rm.build(SimpleNamespace())
    env = manifest.environment
    assert env['sea'] == {'preset': 'UNKNOWN', 'hs_m': None, 'tp_s': None, 'seed': None}
    assert env['wind'] == {'speed_m_s': None, 'from_deg': None} and env['duration_s'] is None
    assert manifest.drive['ratio'] is None
    assert rm.summary_line(manifest) == 'HISTORICAL · DRIVE BASELINE · REQ NOT DEFINED · WIND UNKNOWN · UNKNOWN · DURATION UNKNOWN'


# ---------------------------------------------------------------------------- requirement
@pytest.mark.parametrize('value', [None, 0, 0., -1., math.nan, math.inf, -math.inf, True, '0.25', [1.]])
def test_undefined_requirement(project, value):
    project.display = dict(project.display, pointing_requirement_deg=value)
    manifest = rm.build(project)
    assert manifest.requirement['status'] == 'NOT_DEFINED' and manifest.requirement['deg'] is None
    assert rm.requirement_label(manifest) == 'NOT DEFINED'
    assert 'NaN' not in manifest.to_json()


@pytest.mark.parametrize('value, label', [(.25, '0.25°'), (2, '2°'), (np.float64(.5), '0.5°')])
def test_defined_requirement(project, value, label):
    project.display = dict(project.display, pointing_requirement_deg=value)
    manifest = rm.build(project)
    assert manifest.requirement == {'deg': float(value), 'status': 'DEFINED', 'source': rm.REQUIREMENT_SOURCE}
    assert rm.requirement_label(manifest) == label


def test_record_value_never_becomes_the_requirement(design):
    """The real record stores 2.0: with no user requirement the run has none."""
    assert design.display['drive_design']['pointing_requirement_deg'] == 2.
    manifest = rm.build(without_requirement(design))
    assert manifest.requirement['status'] == 'NOT_DEFINED' and manifest.requirement['deg'] is None
    assert rm.requirement_label(manifest) == 'NOT DEFINED' and 'REQ NOT DEFINED' in rm.summary_line(manifest)
    assert manifest.drive['design_assumption_deg'] == 2.
    assert 'pointing_requirement_deg' not in manifest.display_keys
    assert 'pointing_requirement_deg' not in manifest.display_keys['drive_design']


def test_requirement_does_not_follow_the_record_when_it_differs(design):
    design.display = dict(design.display, pointing_requirement_deg=.25)
    manifest = rm.build(design)
    assert manifest.requirement['deg'] == .25 and manifest.drive['design_assumption_deg'] == 2.


@pytest.mark.parametrize('value', [None, {}, {'requirement': None}, {'requirement': {}}, 'text', {'requirement': {'status': 'DEFINED'}},
                                   {'requirement': {'status': 'DEFINED', 'deg': -1.}}])
def test_no_record_labels(value):
    assert rm.requirement_label(value) == 'NOT RECORDED'


# ---------------------------------------------------------------------------- summary and environment
def test_summary_line_format(project):
    project.display = dict(project.display, pointing_requirement_deg=.25)
    wind_of(project).parameters['speed'] = 15.
    assert rm.summary_line(rm.build(project)) == 'HISTORICAL · DRIVE BASELINE · REQ 0.25° · WIND 15.0 m/s FROM 225° · MODERATE · 20 s'


@pytest.mark.parametrize('value', [None, {}, 'text', {'drive': {}}])
def test_summary_line_without_a_record(value):
    assert rm.summary_line(value) == 'NOT RECORDED'


def test_summary_line_reads_a_sidecar_dict(project, tmp_path):
    manifest = rm.build(project)
    assert rm.summary_line(rm.read_sidecar(rm.write_sidecar(manifest, tmp_path / 'm.json'))) == rm.summary_line(manifest)


def test_wind_matches_the_conditions_status(project):
    """Same active wind as the toolbar: applied_wind reads the same fields."""
    wind_of(project).parameters['speed'] = 12.5
    project.experiment_overrides = {'scenario.wind_heading_rad': -1.}
    wind = rm.build(project).environment['wind']
    assert (wind['speed_m_s'], wind['from_deg']) == applied_wind(project)


def test_custom_sea_is_labelled_custom(project):
    ocean_of(project).parameters.update(hs_m=1.3, tp_s=8.)
    assert rm.build(project).environment['sea'] == {'preset': 'CUSTOM', 'hs_m': 1.3, 'tp_s': 8., 'seed': 42}


def test_maneuver_default_and_explicit(project):
    assert rm.build(project).environment['maneuver'] == {'type': 'STRAIGHT', 'parameters': {}}
    project.experiment_overrides = {'scenario.maneuver.type': 2, 'scenario.maneuver.change_rad': .5, 'gearbox.ratio': 12.}
    assert rm.build(project).environment['maneuver'] == {'type': 'STARBOARD', 'parameters': {'change_rad': .5}}


# ---------------------------------------------------------------------------- drive
def test_default_project_is_baseline(project):
    drive = rm.build(project).drive
    assert drive['source'] == 'BASELINE' and drive['label'] == rm.BASELINE_LABEL
    assert drive['az_motor'] == drive['el_motor'] == 'synthetic.baseline.motor' and drive['gearbox'] == 'synthetic.baseline.gearbox'
    assert drive['ratio'] == 10. and drive['per_axis_ratio'] == {'az': 10., 'el': 10.}
    assert drive['controller_source'] == rm.BASELINE_CONTROLLER and drive['controller_gains'] is None
    assert drive['design_assumption_deg'] is None


def test_pid_override_is_named_in_the_controller_source(project):
    project.experiment_overrides = {'pid.Kp': 70.}
    assert rm.build(project).drive['controller_source'] == rm.OVERRIDDEN_CONTROLLER


def test_real_design_project(design):
    """Values of outputs/master_20261031/m1_drive/design_project.json, loaded as the run start path loads it."""
    assert import_project(design).physics_identity
    manifest = rm.build(design)
    record = design.display['drive_design']
    assert manifest.model_mode == 'HISTORICAL' and manifest.advanced_spec is None
    assert manifest.requirement['deg'] == 2. and manifest.requirement['status'] == 'DEFINED'
    drive = manifest.drive
    assert drive['source'] == 'DRIVE_DESIGN' and drive['label'] == record['label']
    assert drive['az_motor'] == drive['el_motor'] == 'synthetic.baseline.motor' and drive['gearbox'] == 'manufacturer.maxon.203115'
    assert drive['ratio'] == 12.25 and drive['controller_source'] == rm.RECORD_CONTROLLER
    assert drive['controller_gains'] == {k: record['controller'][k] for k in ('kp', 'ki', 'kd', 'lower', 'upper')}
    env = manifest.environment
    assert env['sea'] == {'preset': 'MODERATE', 'hs_m': 1., 'tp_s': 7., 'seed': 42}
    assert env['wind']['speed_m_s'] == 20. and env['wind']['from_deg'] == pytest.approx(315.)
    assert env['maneuver']['type'] == 'STRAIGHT' and env['duration_s'] == 4.
    assert manifest.project_physics_digest is not None
    assert rm.summary_line(manifest) == 'HISTORICAL · DRIVE DESIGN · REQ 2° · WIND 20.0 m/s FROM 315° · MODERATE · 4 s'


def test_installed_gearbox_ratio_without_record_or_override(design):
    """After a revert the assembly still binds the installed gearbox (components/binding.apply_components)."""
    from marine_sat_sim.drive_design.apply import revert_project
    drive = rm.build(revert_project(design)).drive
    assert drive['source'] == 'BASELINE' and drive['gearbox'] == 'real.manufacturer.maxon.203115'
    assert drive['ratio'] == 12.25 and 'INSTALLED COMPONENTS' in drive['label'] and drive['label'] != rm.BASELINE_LABEL


def test_advanced_without_selection_reports_the_drive_that_runs(project):
    """AdvancedSpec() keeps every historical binding: the mode is ADVANCED, the drive is still the baseline."""
    gui_advanced.store(project, gui_advanced.ADVANCED, {})
    manifest = rm.build(project)
    assert manifest.model_mode == 'ADVANCED' and manifest.advanced_spec is not None and manifest.drive['source'] == 'BASELINE'
    assert manifest.advanced_spec == gui_advanced.advanced_spec_for_run(project)


def test_advanced_gear_on_one_axis_keeps_the_other_axis(design):
    gui_advanced.store(design, gui_advanced.ADVANCED, GEAR_ONLY)
    drive = rm.build(design).drive
    assert drive['source'] == 'ADVANCED' and drive['ratio'] is None and drive['per_axis_ratio'] == {'az': 8., 'el': 12.25}
    assert drive['gearbox'] == 'AZ USER ratio (no gearbox record) · EL manufacturer.maxon.203115'
    assert drive['label'].startswith('ADVANCED ENGINEERING MODE per-axis drivetrain: AZ synthetic.baseline.motor + USER ratio')
    assert drive['controller_source'] == rm.RECORD_CONTROLLER and drive['design_assumption_deg'] == 2.


def test_advanced_motor_selection(project):
    gui_advanced.store(project, gui_advanced.ADVANCED, {'az': {'motor': {'record_id': 'fixture'}}, 'el': {'motor': {'record_id': 'fixture'}}})
    manifest = rm.build(project)
    drive = manifest.drive
    assert drive['source'] == 'ADVANCED' and drive['az_motor'] == drive['el_motor'] == 'fixture'
    assert drive['gearbox'] == 'synthetic.baseline.gearbox' and drive['ratio'] == 10.
    assert 'DRIVE ADVANCED' in rm.summary_line(manifest) and manifest.model_mode in rm.summary_line(manifest)


def test_invalid_advanced_spec_is_kept_as_stored_with_unknown_drive(project):
    """The run start refuses this spec; the record states what was stored instead of raising or guessing."""
    spec = {'az': {'gear': {'record_id': 'no.such.gearbox'}}}
    project.display = dict(project.display, advanced_mode={'mode': 'ADVANCED', 'spec': spec})
    assert rm.build(project).drive['per_axis_ratio'] == {'az': None, 'el': 10.}
    project.display = dict(project.display, advanced_mode={'mode': 'ADVANCED', 'spec': {'unknown_field': 1}})
    manifest = rm.build(project)
    assert manifest.advanced_spec == {'unknown_field': 1} and manifest.drive['source'] == 'BASELINE'


@pytest.mark.parametrize('stored', [None, {}, {'mode': 'HISTORICAL'}, {'mode': 'ADVANCED'}, {'mode': 'OTHER'}, {'mode': 'ADVANCED', 'spec': None}])
def test_mode_reading_matches_the_gui_store(project, stored):
    if stored is not None:
        project.display = dict(project.display, advanced_mode=stored)
    assert rm.ADVANCED_KEY == gui_advanced.KEY
    assert rm.build(project).model_mode == gui_advanced.stored(project)['mode']


# ---------------------------------------------------------------------------- JSON and sidecar
@pytest.mark.parametrize('name', ['default', 'design'])
def test_json_round_trip(project, name, request):
    source = project if name == 'default' else request.getfixturevalue('design')
    manifest = rm.build(source)
    assert json.loads(manifest.to_json()) == manifest.to_dict()


def test_nan_inside_display_stays_strict_json(project):
    project.display = dict(project.display, pointing_requirement_deg=math.nan, drive_design={'az_motor': 'x', 'design_margin': math.nan})
    def forbid(token):
        raise AssertionError(token)
    json.loads(rm.build(project).to_json(), parse_constant=forbid)


def test_sidecar_round_trip(design, tmp_path):
    path = tmp_path / 'folder' / rm.SIDECAR_NAME
    manifest = rm.build(design)
    assert rm.write_sidecar(manifest, path) == path
    assert rm.read_sidecar(path) == manifest.to_dict()
    assert [p.name for p in path.parent.iterdir()] == [rm.SIDECAR_NAME]


def test_finalized_sidecar_round_trip(project, tmp_path):
    final = rm.finalize(rm.build(project), {'run_id': 'RUN-1', 'run_state': 'COMPLETED'}, run_folder=tmp_path)
    rm.write_sidecar(final, tmp_path / 'm.json')
    assert rm.read_sidecar(tmp_path / 'm.json') == final


def test_missing_sidecar_is_none(tmp_path):
    assert rm.read_sidecar(tmp_path / 'absent.json') is None
    assert rm.read_sidecar(None) is None
    assert rm.read_sidecar(tmp_path) is None


@pytest.mark.parametrize('content', [b'', b'{', b'[1, 2]', b'null', b'{"schema": "marinesat.run-manifest.v1"}', b'{"schema": "other"}',
                                     b'\xff\xfe\x00garbage', b'{"schema": "marinesat.run-manifest.v1", "manifest_id": NaN}'])
def test_corrupt_sidecar_is_none(tmp_path, content):
    path = tmp_path / 'm.json'
    path.write_bytes(content)
    assert rm.read_sidecar(path) is None


def test_truncated_or_edited_sidecar_is_none(project, tmp_path):
    path = rm.write_sidecar(rm.build(project), tmp_path / 'm.json')
    text = path.read_text(encoding='utf-8')
    path.write_text(text[:len(text)//2], encoding='utf-8')
    assert rm.read_sidecar(path) is None
    edited = json.loads(text)
    edited['requirement']['deg'] = 9.
    path.write_text(json.dumps(edited), encoding='utf-8')
    assert rm.read_sidecar(path) is None
    assert rm.requirement_label(rm.read_sidecar(path)) == rm.NOT_RECORDED


def test_failed_write_leaves_the_previous_file(project, tmp_path, monkeypatch):
    path = rm.write_sidecar(rm.build(project), tmp_path / 'm.json')
    before = path.read_bytes()
    def fail(*_):
        raise OSError('disk full')
    monkeypatch.setattr(rm.os, 'replace', fail)
    with pytest.raises(OSError):
        rm.write_sidecar(rm.build(project), path)
    assert path.read_bytes() == before and [p.name for p in tmp_path.iterdir()] == ['m.json']


# ---------------------------------------------------------------------------- finalize
def test_finalize_reads_real_import_metadata(design):
    """Fields written by EngineeringConfiguration.result_metadata (the keys a run's metadata.json carries)."""
    config = import_project(design)
    manifest = rm.build(design)
    info = dict(config.result_metadata(), run_id='RUN-1', timestamp_utc='2026-10-31T18:20:39.104547+00:00', run_state='COMPLETED', elapsed_wall_s=10.)
    final = rm.finalize(manifest, info, run_folder=Path('outputs') / 'RUN-1')
    run = final['run']
    assert final['manifest_id'] == manifest.manifest_id == rm._manifest_id(final)
    assert run['run_id'] == 'RUN-1' and run['run_folder'] == str(Path('outputs') / 'RUN-1') and run['status'] == 'COMPLETED'
    assert run['physics_identity'] == config.physics_identity
    assert run['legacy_fingerprint']['value'] == config.scientific_fingerprint and run['legacy_fingerprint']['label'] == 'PROJECT-ONLY'
    assert run['started_utc'] == info['timestamp_utc'] and run['ended_utc'] == '2026-10-31T18:20:49.104547+00:00'
    assert run['ended_utc_source'].startswith('DERIVED') and run['identities'] == {}


def test_finalize_reads_a_stored_run_record():
    folders = sorted((DESIGN_FOLDER / 'runs').glob('RUN-*'))
    if not folders:
        pytest.skip('stored run not present')
    metadata = json.loads((folders[0] / 'metadata.json').read_text(encoding='utf-8'))
    run = rm.finalize(rm.build(new_project()), metadata, run_folder=folders[0])['run']
    assert run['run_id'] == folders[0].name == metadata['run_id']
    assert run['status'] == metadata['run_state'] and run['physics_identity'] == metadata['identities']['physics_identity']
    assert run['ended_utc'] is not None


def test_finalize_run_fields_stay_out_of_the_hash(project):
    manifest = rm.build(project)
    first = rm.finalize(manifest, {'run_id': 'A', 'scientific_fingerprint': 'a', 'run_state': 'COMPLETED'})
    second = rm.finalize(manifest, {'run_id': 'B', 'scientific_fingerprint': 'b', 'run_state': 'ABORTED'})
    assert first['manifest_id'] == second['manifest_id'] == rm._manifest_id(first) == rm._manifest_id(second)
    assert first['run'] != second['run']


def test_finalize_advanced_fingerprint_only_for_advanced(project):
    info = {'identities': {'physics_identity': 'p', 'advanced': {'fingerprint': 'adv'}}}
    assert rm.finalize(rm.build(project), info)['run']['identities'] == {}
    gui_advanced.store(project, gui_advanced.ADVANCED, {})
    assert rm.finalize(rm.build(project), info)['run']['identities'] == {'advanced': {'fingerprint': 'adv'}}
    assert rm.finalize(rm.build(project), {})['run']['identities'] == {'advanced': {'fingerprint': None}}


def test_finalize_without_run_information_invents_nothing(project):
    run = rm.finalize(rm.build(project), None)['run']
    assert run['status'] == 'UNKNOWN' and run['legacy_fingerprint']['value'] is None
    assert all(run[k] is None for k in ('run_id', 'run_folder', 'started_utc', 'ended_utc', 'ended_utc_source', 'physics_identity'))


def test_finalize_prefers_a_recorded_end_time(project):
    info = {'timestamp_utc': '2026-01-01T00:00:00+00:00', 'elapsed_wall_s': 5., 'ended_utc': '2026-01-01T01:00:00+00:00'}
    run = rm.finalize(rm.build(project), info)['run']
    assert run['ended_utc'] == info['ended_utc'] and run['ended_utc_source'] == 'RECORDED'


def test_finalize_needs_a_manifest():
    with pytest.raises(TypeError):
        rm.finalize(None, {})

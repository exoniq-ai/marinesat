"""U8a (ADVANCED wind override in environment.wind, controller_law in run.resolved), G-051 (DIFFERENT DURATION) and G-052 (named run inputs).

Golden identity of existing records: tests/test_manifest_golden_u8a.py. This file checks the new content itself."""
import json
from copy import deepcopy
from pathlib import Path

import pytest

from marine_sat_sim.advanced import fingerprint as fp
from marine_sat_sim.advanced import run_record as rr
from marine_sat_sim.advanced import wind as gust_wind
from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application.project import new_project

ROOT = Path(__file__).resolve().parents[1]
GOLDEN = json.loads((ROOT / 'tests' / 'data' / 'manifest_golden_u8a.json').read_text(encoding='utf-8'))
LAB = json.loads((ROOT / 'tests' / 'data' / 'lab_golden.json').read_text(encoding='utf-8'))


def advanced(spec, mode='ADVANCED'):
    p = new_project()
    p.display = dict(p.display, advanced_mode=dict(mode=mode, spec=deepcopy(spec)))
    return p


def project_speed():
    return next(c for c in new_project().graph.components if c.type == 'wind').parameters['speed']


# ---------------------------------------------------------------------------- U8a: environment
def test_no_override_no_new_field():
    for p in (new_project(), advanced({}), advanced(LAB['advanced_spec']['full_mixed']['input']), advanced(dict(wind=dict(speed_m_s=30.)), mode='HISTORICAL')):
        wind = rm.build(p).environment['wind']
        assert set(wind) == {'speed_m_s', 'from_deg'}
    assert rm.build(advanced({})).manifest_id == LAB['manifest_ids']['advanced_default']['value']
    assert rm.build(advanced(dict(wind=dict(speed_m_s=30.)), mode='HISTORICAL')).manifest_id == LAB['manifest_ids']['historical_new_project']['value']


def test_override_speed_gust_and_class():
    manifest = rm.build(advanced(dict(wind=dict(speed_m_s=30., gust_gain=1., gust_seed=3))))
    wind = manifest.environment['wind']
    assert wind['speed_m_s'] == project_speed() and wind['effective_speed_m_s'] == 30. and wind['project_wind_ignored'] is True
    assert wind['validity_class'] == gust_wind.CLASS_SEVERE == gust_wind.validity_class(30.)
    assert wind['gust'] == dict(model=gust_wind.GUST_MODEL_ID, enabled=True, gain=1., seed=3, z_m=10., n_components=gust_wind.DEFAULT_COMPONENTS,
                                f_min_hz=gust_wind.F_MIN_HZ, f_max_hz=gust_wind.F_MAX_HZ)
    labels = manifest.conditions[rm.WIND_LABELS_KEY]                                   # the prose: outside the hash
    assert labels['validity_label'] == gust_wind.CLASS_LABELS['SEVERE'] and 'SAILOR' in labels['bound_provenance']
    assert labels['vessel_forward_speed'] == 'VESSEL FORWARD-SPEED CONTRIBUTION NOT MODELLED' and labels['stress_label'] == gust_wind.STRESS_LABEL
    assert labels['gust_model'] == gust_wind.GUST_MODEL_TEXT and rm.WIND_LABELS_KEY not in rm.build(new_project()).conditions


def _strings(value, path=''):
    """Every (path, string) inside a JSON value."""
    if isinstance(value, dict):
        return [item for key, inner in value.items() for item in _strings(inner, f'{path}.{key}')]
    if isinstance(value, list):
        return [item for index, inner in enumerate(value) for item in _strings(inner, f'{path}[{index}]')]
    return [(path, value)] if isinstance(value, str) else []


def test_hashed_wind_fields_hold_numbers_and_enum_keys_only():
    """S2-4: no prose, citation or derived float diagnostic inside an identity input."""
    wind = rm.build(advanced(dict(wind=dict(speed_m_s=30., gust_gain=1., gust_seed=3)))).environment['wind']
    override = {key: wind[key] for key in rm.WIND_OVERRIDE_KEYS}
    assert sorted(_strings(override)) == [('.gust.model', gust_wind.GUST_MODEL_ID), ('.validity_class', gust_wind.CLASS_SEVERE)]
    from marine_sat_sim.environment.wind.steady import SteadyWind
    base = SteadyWind(speed_mps=6., direction_rad=.7)
    dump = gust_wind.build(base, speed_m_s=30., gain=1., seed=3).model_dump()
    assert {path for path, _ in _strings(dump)} == {f'.{key}' for key, value in base.model_dump().items() if isinstance(value, str)} | {'.gust_model', '.validity_class'}
    assert not any(isinstance(value, (dict, list)) for value in dump.values()) and 'gust_variance_m2s2' not in dump
    meta = gust_wind.build(base, speed_m_s=30., gain=1., seed=3).metadata()
    assert meta['gust_variance_m2s2'] > 0 and meta['provenance'] == gust_wind.PROVENANCE and meta['provenance'] is not gust_wind.PROVENANCE


def _wind_identities(spec):
    """(manifest_id, ADVANCED fingerprint, configuration.wind, effective identity of the configuration) of an ADVANCED wind run, without running it."""
    from marine_sat_sim.advanced.drivetrain import apply_advanced
    from marine_sat_sim.advanced.fingerprint import advanced_identity
    from marine_sat_sim.advanced.mode import resolve
    from marine_sat_sim.drive_design.apply import configure
    from marine_sat_sim.engineering.compiler import compile_scenario
    from marine_sat_sim.engineering.importer import import_project
    p = advanced(spec)
    manifest = rm.build(p)
    config = configure(import_project(p), p)
    scenario = compile_scenario(config)
    resolved = resolve(manifest.advanced_spec, config.solver['dt_s'])
    apply_advanced(scenario, resolved, config.solver['dt_s'])
    configuration = json.loads(json.dumps(fp._jsonable(scenario.configuration())))
    return (manifest.manifest_id, advanced_identity(config, scenario, resolved)['fingerprint'], configuration['wind'],
            fp.effective_identity(dict(configuration=configuration, dt_s=config.solver['dt_s'])), manifest)


def test_editing_a_wind_label_or_citation_changes_no_id(monkeypatch):
    spec = dict(wind=dict(speed_m_s=30., gust_gain=1., gust_seed=3))
    before = _wind_identities(spec)
    edited = {key: f'EDITED {key}' for key in gust_wind.CLASS_LABELS}
    monkeypatch.setattr(gust_wind, 'CLASS_LABELS', edited)
    monkeypatch.setattr(gust_wind, 'CLASS_BOUND_PROVENANCE', {key: 'EDITED SOURCE' for key in gust_wind.CLASS_BOUND_PROVENANCE})
    for name in ('FORWARD_SPEED_LABEL', 'BOUND_SOURCE', 'STRESS_LABEL', 'GUST_MODEL_TEXT', 'IDENTITY_NOTE'):
        monkeypatch.setattr(gust_wind, name, f'EDITED {name}')
    monkeypatch.setattr(gust_wind, 'PROVENANCE', dict(gust_wind.PROVENANCE, verification='EDITED CITATION'))
    monkeypatch.setattr(gust_wind, 'REFERENCE_BOUNDS', dict(gust_wind.REFERENCE_BOUNDS, label='EDITED'))
    after = _wind_identities(spec)
    assert after[:4] == before[:4]                                              # manifest_id, ADVANCED fingerprint, configuration.wind, effective identity
    assert after[4].conditions[rm.WIND_LABELS_KEY]['validity_label'] == 'EDITED SEVERE' != before[4].conditions[rm.WIND_LABELS_KEY]['validity_label']
    assert 'EDITED SEVERE' in rm.summary_line(after[4])
    from marine_sat_sim.environment.wind.steady import SteadyWind
    assert gust_wind.build(SteadyWind(speed_mps=6., direction_rad=.7), speed_m_s=30.).metadata()['provenance']['verification'] == 'EDITED CITATION'


def test_a_record_with_labels_inside_its_hashed_wind_block_still_verifies_and_reads():
    """A record written while the labels were hashed (before S2-4) keeps its own id and its label on display."""
    data = rm.build(advanced(dict(wind=dict(speed_m_s=30., gust_gain=1., gust_seed=3)))).to_dict()
    data['conditions'].pop(rm.WIND_LABELS_KEY)
    data['environment']['wind'].update(validity_label='OLD LABEL', bound_provenance='OLD SOURCE')
    data['manifest_id'] = rm._manifest_id(data)
    assert rm.run_record_problem(data) is None and 'OLD LABEL' in rm.summary_line(data)


@pytest.mark.parametrize('speed,cls', [(None, gust_wind.CLASS_NORMAL), (15., gust_wind.CLASS_NORMAL), (41.2, gust_wind.CLASS_SEVERE), (45., gust_wind.CLASS_SURVIVAL)])
def test_effective_speed_and_validity_class(speed, cls):
    wind = rm.build(advanced(dict(wind=dict(speed_m_s=speed)))).environment['wind']
    assert wind['effective_speed_m_s'] == (project_speed() if speed is None else speed) and wind['validity_class'] == cls
    assert wind['project_wind_ignored'] is (speed is not None) and wind['gust']['enabled'] is False


def test_every_override_field_enters_the_hash():
    base = rm.build(advanced(dict(wind=dict(speed_m_s=30., gust_gain=1., gust_seed=3))))
    data = base.to_dict()
    for key in rm.WIND_OVERRIDE_KEYS:
        edited = deepcopy(data)
        edited['environment']['wind'][key] = 'edited'
        assert rm._manifest_id(edited) != base.manifest_id and rm.record_altered(edited)
    assert rm._manifest_id(data) == base.manifest_id
    other = {rm.build(advanced(dict(wind=w))).manifest_id for w in (dict(speed_m_s=30.), dict(speed_m_s=31.), dict(speed_m_s=30., gust_gain=1.),
                                                                     dict(speed_m_s=30., gust_gain=1., gust_seed=4), dict(gust_gain=1.))}
    assert len(other) == 5


def test_an_invalid_wind_override_adds_nothing_the_run_refuses_it():
    wind = rm.build(advanced(dict(wind=dict(speed_m_s=-1.)))).environment['wind']
    assert set(wind) == {'speed_m_s', 'from_deg'}


def test_the_summary_shows_the_speed_that_ran():
    record = rm.build(advanced(dict(wind=dict(speed_m_s=30., gust_gain=1., gust_seed=3))))
    line = rm.summary_line(record)
    assert f'WIND 30.0 m/s FROM' in line and f'ADVANCED WIND OVERRIDE (project {project_speed():.1f} m/s ignored)' in line
    assert 'GUST gain 1 seed 3' in line and gust_wind.CLASS_LABELS[gust_wind.CLASS_SEVERE] in line and gust_wind.STRESS_LABEL in line
    assert rm.conditions_label(record).startswith('WIND 30.0 m/s FROM')
    calm = rm.summary_line(rm.build(advanced(dict(wind=dict()))))
    assert f'WIND {project_speed():.1f} m/s' in calm and 'ignored' not in calm and 'GUST' not in calm and gust_wind.STRESS_LABEL not in calm
    assert rm.summary_line(new_project_manifest := rm.build(new_project())) == GOLDEN['cases']['historical']['summary_line']
    assert 'OVERRIDE' not in rm.conditions_label(new_project_manifest)


def test_a_library_run_drops_the_override_fields():
    """build_library runs the HISTORICAL path: the ADVANCED wind override of the open project did not run."""
    manifest = rm.build(advanced(dict(wind=dict(speed_m_s=30., gust_gain=1.))))
    environment = manifest.environment
    plain = rm._historical_environment(environment)
    assert set(plain['wind']) == {'speed_m_s', 'from_deg'} and plain['sea'] == environment['sea'] and 'effective_speed_m_s' in environment['wind']
    assert rm._historical_environment(rm.build(new_project()).environment) == rm.build(new_project()).environment
    assert rm.WIND_LABELS_KEY not in rm._without_wind_labels(manifest.conditions) and rm.WIND_LABELS_KEY in manifest.conditions
    assert rm._without_wind_labels(rm.build(new_project()).conditions) == rm.build(new_project()).conditions


def test_a_gust_record_and_a_steady_record_are_not_comparable():
    steady, gust = GOLDEN['cases']['advanced']['run_info'], GOLDEN['cases']['advanced_wind_aided']['run_info']
    result = fp.compare_effective_identity(steady, gust)
    assert result['verdict'] == result['comparison'] == fp.NOT_COMPARABLE
    assert 'configuration.wind.gust_seed' in result['only_in_candidate']
    plain = GOLDEN['cases']['historical']['run_info']
    override = GOLDEN['cases']['advanced_wind_override']['run_info']
    assert fp.compare_effective_identity(plain, override)['verdict'] == fp.NOT_COMPARABLE


# ---------------------------------------------------------------------------- U8a: controller_law
def _lab_spec(axes=('az',)):
    """The TRAVEL_AWARE_PID spec of tests/test_lab_identity.py with PASSTHROUGH_PID on `axes`."""
    spec = deepcopy(LAB['rows']['travel_aware_historical_binding']['spec'])
    for axis in axes:
        controller = spec[axis]['controller']
        controller.update(kind='LAB', law=dict(family='PASSTHROUGH_PID', params={}))
        controller.pop('gains', None), controller.pop('design', None)
    return spec


def test_controller_law_per_axis_is_read_from_the_run_metadata():
    from marine_sat_sim.advanced import controllers as LC
    from marine_sat_sim.advanced.mode import AdvancedSpec
    from marine_sat_sim.advanced.runner import run_spec_advanced
    from marine_sat_sim.drive_design import experiment as ex
    spec = _lab_spec(('az',))
    _, project, meta = run_spec_advanced(ex.scenario_spec('MODERATE', 10., 225., None, .1), None, AdvancedSpec.model_validate(spec))
    manifest = rm.build(advanced(spec))
    final = rm.finalize(manifest, json.loads(json.dumps(meta)))
    law = final['run']['resolved']['az']['controller_law']
    assert law['family'] == 'PASSTHROUGH_PID' and law['request']['family'] == 'PASSTHROUGH_PID' and law['status'] == LC.AVAILABLE
    assert law['inputs_record']['family'] == 'PASSTHROUGH_PID' and law['inputs_record'] == meta['advanced']['hook_labels']['az_controller_lab']
    assert law['diagnostic'] is False and law['level'] == meta['advanced']['controller_lab']['axes']['az']['level']
    assert final['run']['resolved']['el']['controller_law'] is None
    assert final['manifest_id'] == manifest.manifest_id == rm._manifest_id(final)


def test_records_without_a_lab_law_read_none():
    for name, case in GOLDEN['cases'].items():
        final = rm.finalize(case['manifest'], case['run_info'])
        assert [final['run']['resolved'][axis]['controller_law'] for axis in ('az', 'el')] == [None, None], name


# ---------------------------------------------------------------------------- G-052: named run inputs
def test_named_inputs_of_a_historical_run():
    case = GOLDEN['cases']['historical']
    info = case['run_info']
    inputs = rm.finalize(rm.build(new_project()), info)['run']['inputs']
    config = info['configuration']
    assert inputs['schema'] == rm.RUN_INPUTS_SCHEMA and inputs['source'] == rm.RUN_INPUTS_SOURCE
    assert inputs['sensors']['imu'] == config['imu'] and inputs['sensors']['encoders'] == config['encoders']
    assert inputs['sensors']['current_sensors'] == config['current_sensors'] and inputs['sensors']['run_seeds'] == info['seeds']
    assert inputs['sensors']['seeds'] == dict(imu=config['imu']['seed'], encoders=[e['seed'] for e in config['encoders']],
                                              current_sensors=[s['seed'] for s in config['current_sensors']])
    assert all(isinstance(seed, int) for seed in [inputs['sensors']['seeds']['imu'], *inputs['sensors']['seeds']['encoders']])
    assert inputs['solver'] == dict(method=info['solver'], solver_version=info['solver_version'], dt_s=info['dt_s'], duration_s=info['duration_s'],
                                    engine=None, substeps=None, integrator=dict(az='RK4', el='RK4'), integrator_source=rm.HISTORICAL_INTEGRATOR_SOURCE)
    assert inputs['heading']['sea_direction_rad'] == config['waves']['direction_rad'] and inputs['heading']['prescribed_maneuver'] == config.get('heading_maneuver')
    assert inputs['target'] == dict(satellite=config['satellite'], geodetic_rad_rad_m=config['geodetic_rad_rad_m'])
    assert inputs['wind'] == config['wind']


def test_named_inputs_of_an_advanced_run_name_the_resolved_integrators():
    case = GOLDEN['cases']['advanced_wind_aided']
    info = case['run_info']
    solver = rm.finalize(case['manifest'], info)['run']['inputs']['solver']
    axes = info['advanced']['resolved']['axes']
    assert solver['integrator'] == {axis: axes[axis]['integrator'] for axis in ('az', 'el')} and solver['integrator_source'].startswith('advanced.resolved')
    assert solver['engine'] == info['advanced']['resolved']['engine'] and solver['method'] == info['solver']
    assert rm.finalize(case['manifest'], info)['run']['inputs']['wind']['gust_seed'] == 7


def test_named_inputs_come_from_the_run_not_from_the_project_after_it():
    project = new_project()
    manifest = rm.build(project)
    info = deepcopy(GOLDEN['cases']['historical']['run_info'])
    before = rm.finalize(manifest, info)['run']['inputs']
    next(c for c in project.graph.components if c.type == 'satellite').parameters['longitude_deg'] = 1.
    project.experiment_overrides = dict(project.experiment_overrides, **{'scenario.heading_rad': 1.})
    assert rm.finalize(manifest, info)['run']['inputs'] == before
    info['configuration']['imu']['seed'] = 999
    assert rm.finalize(manifest, info)['run']['inputs']['sensors']['seeds']['imu'] == 999


@pytest.mark.parametrize('info', [None, {}, dict(run_id='RUN-1', run_state='COMPLETED'), 'text'])
def test_a_record_finalized_without_run_metadata_names_no_input(info):
    final = rm.finalize(rm.build(new_project()), info)
    assert final['run']['inputs'] is None


def test_an_unrecorded_integrator_is_not_invented():
    info = dict(GOLDEN['cases']['historical']['run_info'], solver='some other solver')
    solver = rm.finalize(rm.build(new_project()), info)['run']['inputs']['solver']
    assert solver['integrator'] == dict(az=None, el=None) and solver['integrator_source'] == rm.NOT_RECORDED


# ---------------------------------------------------------------------------- G-051: DIFFERENT DURATION
def _record(**over):
    return dict(dict(configuration=dict(axes=[dict(motor=dict(kt_Nm_A=.2))]), dt_s=.002, duration_s=20., run_id='RUN-A',
                     scientific_fingerprint='legacy', identities=dict(physics_identity='p' * 64)), **over)


def test_runs_of_different_length_compare_different_duration_and_keep_their_identity():
    a, b = _record(), _record(duration_s=40.)
    result = fp.compare_effective_identity(a, b)
    assert result['verdict'] == fp.EQUAL and '20.0 s vs 40.0 s' in result['note']                       # v1 unchanged
    assert result['comparison'] == fp.DIFFERENT_DURATION and result['comparison_schema'] == fp.COMPARISON_SCHEMA
    assert result['durations'] == dict(baseline=20., candidate=40.)
    assert fp.effective_identity(a) == fp.effective_identity(b)                                          # identity values unchanged
    assert fp.compare_effective_identity(a, _record(duration_s=20))['comparison'] == fp.EQUAL             # 20 and 20.0 are one length
    assert fp.compare_effective_identity(a, _record(duration_s=None))['comparison'] == fp.DIFFERENT_DURATION
    other = _record(duration_s=40., configuration=dict(axes=[dict(motor=dict(kt_Nm_A=.3))]))
    assert fp.compare_effective_identity(a, other)['comparison'] == fp.DIFFERENT                       # a different identity stays DIFFERENT


def test_physics_only_records_of_different_length():
    a, b = _record(), _record(duration_s=40.)
    a.pop('configuration'), b.pop('configuration')
    result = fp.compare_effective_identity(a, b)
    assert result['verdict'] == fp.PHYSICS_EQUAL and result['comparison'] == fp.PHYSICS_DIFFERENT_DURATION


RESULT_HEAD = ('time_s,pointing_error_deg,vessel_roll_rad,antenna_azimuth_rad,antenna_elevation_rad,target_azimuth_rad,target_elevation_rad,'
               'az_motor_current_A,el_motor_current_A,vessel_surge_m,vessel_sway_m,vessel_heave_m,vessel_pitch_rad,vessel_yaw_rad')


def _folder(root, name, data):
    folder = Path(root) / name
    folder.mkdir()
    (folder / 'results.csv').write_text(RESULT_HEAD + '\n0,0,0,0,0.2,0,0.2,0,0,0,0,0,0,0\n1,1,0,0.1,0.2,0,0.2,0,0,0,0,0,0,0\n', encoding='utf-8')
    (folder / 'metadata.json').write_text(json.dumps(dict(data, run_id=name, configuration_hash='abc')), encoding='utf-8')
    return folder


def test_stored_runs_of_different_length_are_not_an_equal_experiment(tmp_path):
    snapshot = new_project().model_dump(mode='json')
    diff = rr.compare_stored_runs(_folder(tmp_path, 'A', _record(project_snapshot=snapshot)), _folder(tmp_path, 'B', _record(project_snapshot=snapshot, duration_s=40.)))
    assert diff['effective_identity']['verdict'] == fp.EQUAL and diff['effective_identity']['comparison'] == fp.DIFFERENT_DURATION
    assert diff['experiments_equal'] is False
    text = rr.comparison_text(diff)
    assert 'EFFECTIVE IDENTITY: DIFFERENT DURATION' in text and 'EFFECTIVE IDENTITY: EQUAL' not in text
    assert f'configuration identity ({fp.EFFECTIVE_SCHEMA}): EQUAL; run length 20.0 s vs 40.0 s' in text
    assert 'Experiments equal (legacy fingerprint AND run identity): False' in text
    same = rr.compare_stored_runs(_folder(tmp_path, 'C', _record(project_snapshot=snapshot)), _folder(tmp_path, 'D', _record(project_snapshot=snapshot)))
    assert same['experiments_equal'] is True and 'EFFECTIVE IDENTITY: EQUAL' in rr.comparison_text(same)


def test_a_diff_written_before_the_comparison_field_reads_its_verdict():
    identity = fp.compare_effective_identity(_record(), _record(duration_s=40.))
    for key in ('comparison', 'comparison_schema', 'durations'):
        identity.pop(key)
    assert rr._identity_lines(identity)[0] == 'EFFECTIVE IDENTITY: EQUAL'


# ---------------------------------------------------------------------------- S2-5: the exported experiment states the wind that ran
def _wind_record(**wind):
    p = advanced(dict(wind=wind))
    return rm.finalize(rm.build(p), dict(run_id='RUN-W', run_state='COMPLETED'))


def _exported(manifest, open_project=None):
    from marine_sat_sim.drive_design import experiment as ex
    from marine_sat_sim.drive_design import run_context as rc
    view = rc.run_view_project(open_project or new_project(), manifest)
    return ex.metadata(ex.spec_from_project(view), view, None)


def test_the_export_reads_the_wind_override_from_the_run_manifest():
    from marine_sat_sim.drive_design import experiment as ex
    meta = _exported(_wind_record(speed_m_s=30., gust_gain=1., gust_seed=3))
    wind = meta['wind']
    assert wind['speed_m_s'] == 30. and wind['project_speed_m_s'] == project_speed() and wind['project_wind_ignored'] is True
    assert wind['gust']['seed'] == 3 and wind['gust']['gain'] == 1. and wind['validity_class'] == gust_wind.CLASS_SEVERE
    assert 'SteadyWind' not in wind['model'].split(' over ')[0] and wind['source'].startswith('run manifest')
    assert meta['wind_labels']['validity_label'] == gust_wind.CLASS_LABELS['SEVERE']
    steady = _exported(rm.finalize(rm.build(new_project()), dict(run_id='RUN-S', run_state='COMPLETED')))
    assert steady['wind'] == dict(speed_m_s=project_speed(), from_deg=steady['wind']['from_deg'], model=ex.STEADY_WIND_MODEL) and 'wind_labels' not in steady


def test_runs_that_differ_only_in_the_override_get_different_scenario_ids():
    ids = {_exported(_wind_record(**wind))['scenario_id'] for wind in (dict(speed_m_s=30., gust_gain=1., gust_seed=3), dict(speed_m_s=30., gust_gain=1., gust_seed=4),
                                                                       dict(speed_m_s=31., gust_gain=1., gust_seed=3), dict(speed_m_s=30.))}
    steady = _exported(rm.finalize(rm.build(new_project()), dict(run_id='RUN-S', run_state='COMPLETED')))['scenario_id']
    assert len(ids) == 4 and steady not in ids


def test_the_export_never_reads_the_open_project_wind():
    record = _wind_record(speed_m_s=30., gust_gain=1., gust_seed=3)
    edited = new_project()
    next(c for c in edited.graph.components if c.type == 'wind').parameters['speed'] = 2.
    edited.display = dict(edited.display, advanced_mode=dict(mode='ADVANCED', spec=dict(wind=dict(speed_m_s=12., gust_gain=0.))))
    assert _exported(record, edited)['wind'] == _exported(record)['wind']


def test_without_a_manifest_the_export_reads_the_wind_object_of_the_run_metadata():
    from marine_sat_sim.advanced.mode import AdvancedSpec
    from marine_sat_sim.advanced.runner import run_spec_advanced
    from marine_sat_sim.drive_design import experiment as ex
    _, project, meta = run_spec_advanced(ex.scenario_spec('MODERATE', 10., 225., None, .1), None,
                                         AdvancedSpec.model_validate(dict(wind=dict(speed_m_s=25., gust_gain=1., gust_seed=4))))
    meta = json.loads(json.dumps(meta))
    assert meta['advanced']['wind']['validity_label'] == gust_wind.CLASS_LABELS['SEVERE']           # the prose of the run: metadata, outside the identity
    exported = ex.metadata(ex.spec_from_project(project), project, None, run_metadata=meta)
    assert exported['wind']['speed_m_s'] == 25. == meta['configuration']['wind']['speed_mps'] and exported['wind']['gust']['seed'] == 4
    assert exported['wind']['source'] == ex.METADATA_WIND_SOURCE and exported['wind_labels']['validity_label'] == gust_wind.CLASS_LABELS['SEVERE']


def test_a_project_rebuilt_from_an_exported_view_does_not_claim_the_recorded_override():
    """compare() / run_spec rebuild a project from a spec: it runs the HISTORICAL path, the recorded override is no input of it."""
    from marine_sat_sim.drive_design import experiment as ex
    from marine_sat_sim.drive_design import run_context as rc
    view = rc.run_view_project(new_project(), _wind_record(speed_m_s=30., gust_gain=1., gust_seed=3))
    spec = ex.spec_from_project(view)
    rebuilt = ex.project_for_spec(spec)
    assert rc.RUN_WIND_KEY in view.display and rc.RUN_WIND_KEY not in rebuilt.display
    assert ex.metadata(spec, rebuilt, None)['wind']['model'] == ex.STEADY_WIND_MODEL


# ---------------------------------------------------------------------------- S2-3: a comparison column shows what every surface shows
def test_a_comparison_column_shows_the_display_result_and_seals_the_stored_one(monkeypatch):
    import csv
    from marine_sat_sim.application import run_verdict as rv
    from marine_sat_sim.drive_design import experiment as ex
    with (ROOT / 'tests' / 'data' / 'run_rows_14.csv').open(encoding='utf-8', newline='') as stream:
        rows = [{k: (v == 'True' if v in ('True', 'False') else float(v)) for k, v in row.items()} for row in csv.DictReader(stream)]
    p = new_project()
    p.display = dict(p.display, pointing_requirement_deg=.25)
    seen = {}

    def shown(result, rows_, record=None, partners=None):
        seen.update(rows=rows_, record=record)
        return dict(result, next_step='SHOWN BY display_result')
    monkeypatch.setattr(rv, 'display_result', shown)
    evaluation = ex.evaluate_run(rows, p, None, 1.)
    column = ex._column('BASELINE', rows, p, evaluation, ex.spec_from_project(p))
    assert 'NEXT: SHOWN BY display_result' in column['run_verdict']
    assert seen['rows'] is rows and seen['record']['manifest_id'] == column['manifest_id']
    assert column['record']['result'] == evaluation['run_result'] and column['record']['result'].get('next_step') != 'SHOWN BY display_result'
    assert rm.verified_result(column['record']) == evaluation['run_result']

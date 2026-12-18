"""Phase-2 S2: the effective identity of a sealed record, derived when it is read. Sealed folders are only read: seal_legacy_run hashes
them, so every test on real records proves sha256 before = after. Real records are skipped when the outputs folder is not present."""
import hashlib
import importlib.util
import json
import os
from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest

from marine_sat_sim.advanced import fingerprint as fp
from marine_sat_sim.advanced import run_record as rr
from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application.project import new_project
from marine_sat_sim.parametric.runs import file_hash

ROOT = Path(__file__).resolve().parents[1]
OUTPUTS = ROOT / 'outputs'
BASELINE = OUTPUTS / 'phase3_20261104' / 'baseline_gui' / 'runs' / 'RUN-20261104-153856-375ac855'           # HISTORICAL, kt 0.2, i 12.25
REPEAT = OUTPUTS / 'phase3_20261104' / 'baseline_gui' / 'headless_runs' / 'RUN-20261104-154633-da84693b'    # same configuration, rerun
DRIVE = OUTPUTS / 'phase2_20261101' / 'redteam_gui' / 'runs' / 'RUN-20261102-002041-fdc4ba11'               # ADVANCED, kt 2.37, i 5
GAINS = OUTPUTS / 'phase2_20261101' / 'redteam_gui_adv_clean3' / 'runs' / 'RUN-20261102-012343-d61334f2'    # ADVANCED, kp 313.67
REAL = (BASELINE, REPEAT, DRIVE, GAINS)
RESULT_HEAD = ('time_s,pointing_error_deg,vessel_roll_rad,antenna_azimuth_rad,antenna_elevation_rad,target_azimuth_rad,target_elevation_rad,'
               'az_motor_current_A,el_motor_current_A,vessel_surge_m,vessel_sway_m,vessel_heave_m,vessel_pitch_rad,vessel_yaw_rad')


def record(**over):
    """Shape of a stored GUI record, with both spellings of a number that real records carry."""
    base = dict(configuration=dict(axes=[dict(motor=dict(kt_Nm_A=.2), gearbox=dict(ratio=12.25))], pid=[dict(kp=82.31999999999996, kd=9.07)],
                                   waves=dict(hs_m=2.5, seed=42), current_sensors=[dict(range_A=20, seed=104)], imu=dict(gyro_bias=[0, 0, 0])),
                wave_components=dict(omega=[.5, .6], amplitudes=[.1, .2], phases=[1., 2.], direction_rad=0.),
                seeds=dict(ocean=42, sensor_fixture='SCENARIO_DEFAULT', note='explanation'), dt_s=.002, solver='Cummins Newmark .02 s + existing RK4 .002 s',
                duration_s=20., run_id='RUN-A', scientific_fingerprint='legacy', identities=dict(physics_identity='p' * 64))
    base.update(over)
    return base


def changed(path, value):
    data = record()
    node = data
    for key in path[:-1]:
        node = node[key]
    node[path[-1]] = value
    return data


def real_folders():
    if not all((folder / 'metadata.json').is_file() for folder in REAL):
        pytest.skip('stored runs not present')
    return REAL


def metadata(folder):
    return json.loads((folder / 'metadata.json').read_text(encoding='utf-8'))


def state(folders):
    """sha256, size and mtime of every file below the folders."""
    return {path: (file_hash(path), path.stat().st_size, path.stat().st_mtime_ns)
            for folder in folders for path in sorted(Path(folder).rglob('*')) if path.is_file()}


def assert_seal_holds(folder):
    manifest = json.loads((folder / 'evidence_manifest.json').read_text(encoding='utf-8'))
    assert file_hash(folder / 'evidence_manifest.json') == (folder / 'evidence_manifest.sha256').read_text(encoding='ascii').strip()
    assert manifest['outputs'], folder
    for name, expected in manifest['outputs'].items():
        assert file_hash(folder / name) == expected, name


# ---------------------------------------------------------------------------- the four kinds of record
def test_a_record_with_a_configuration_has_an_effective_identity():
    identity = fp.effective_identity(record())
    assert set(identity) == {'value', 'label', 'status'}
    assert identity['status'] == 'EFFECTIVE' and len(identity['value']) == 64
    assert identity['label'] == 'EFFECTIVE IDENTITY — DERIVED FROM SEALED RECORD (post-hoc)'


def test_a_configuration_without_identities_is_still_effective():
    data = record()
    data.pop('identities')
    assert fp.effective_identity(data) == fp.effective_identity(record())


def test_a_record_with_identities_only_reads_physics_identity_only():
    data = record()
    data.pop('configuration')
    assert fp.effective_identity(data) == dict(value='p' * 64, label='PHYSICS IDENTITY ONLY', status='PHYSICS_ONLY')


def test_a_record_with_neither_is_not_recoverable():
    data = record()
    data.pop('configuration'), data.pop('identities')
    assert fp.effective_identity(data) == dict(value=None, label='PROJECT-ONLY — NOT RECOVERABLE', status='NOT_RECOVERABLE')


def cyclic():
    data = {}
    data['configuration'] = dict(loop=data)
    return data


@pytest.mark.parametrize('broken', [None, [], 'text', 5, {}, dict(configuration=None), dict(configuration='x'), dict(configuration=[1]),
                                    dict(configuration={}), dict(configuration=dict(camera='only presentation')),
                                    dict(configuration=dict(a=float('nan'))), dict(configuration=dict(a=float('inf'))),
                                    dict(configuration=dict(a=10**400)), dict(configuration=dict(a=object())), dict(configuration=dict(a=b'x')),
                                    dict(identities='x'), dict(identities=dict(physics_identity=5)), dict(identities=dict(physics_identity='')),
                                    cyclic()], ids=lambda value: repr(value)[:30])
def test_a_broken_record_is_not_recoverable_and_never_raises(broken):
    assert fp.effective_identity(broken) == dict(value=None, label=fp.NOT_RECOVERABLE_LABEL, status=fp.NOT_RECOVERABLE)
    assert fp.identity_schema(broken) == []


def test_a_broken_configuration_falls_back_to_the_physics_identity():
    assert fp.effective_identity(record(configuration=dict(a=float('nan'))))['status'] == fp.PHYSICS_ONLY


@pytest.mark.parametrize('text', ['', '{', 'null', '[1]', '{"configuration": {"a": NaN}}', '[' * 100000],
                         ids=['empty', 'cut', 'null', 'list', 'nan', 'deep'])
def test_a_corrupt_metadata_file_is_not_recoverable(tmp_path, text):
    (tmp_path / 'metadata.json').write_text(text, encoding='utf-8')
    assert rr.stored_identity(tmp_path)['status'] == fp.NOT_RECOVERABLE


def test_a_missing_or_undecodable_metadata_file_is_not_recoverable(tmp_path):
    assert rr.stored_identity(tmp_path)['status'] == fp.NOT_RECOVERABLE
    (tmp_path / 'metadata.json').write_bytes(b'\xff\xfe\x00bad')
    assert rr.stored_identity(tmp_path)['status'] == fp.NOT_RECOVERABLE


# ---------------------------------------------------------------------------- what the identity sees
@pytest.mark.parametrize('path,value', [(('configuration', 'axes', 0, 'motor', 'kt_Nm_A'), 2.37), (('configuration', 'axes', 0, 'gearbox', 'ratio'), 5.),
                                        (('configuration', 'pid', 0, 'kp'), 60.), (('configuration', 'waves', 'hs_m'), 1.), (('configuration', 'current_sensors', 0, 'seed'), 105),
                                        (('wave_components', 'phases'), [1., 2.5]), (('wave_components', 'omega'), [.5, .7]), (('seeds', 'ocean'), 43), (('dt_s',), .004),
                                        (('solver',), 'other solver')], ids=lambda v: str(v)[:40])
def test_every_scientific_input_changes_the_identity(path, value):
    assert fp.effective_identity(changed(path, value))['value'] != fp.effective_identity(record())['value']


@pytest.mark.parametrize('key,first,second', [('random_seeds', dict(imu=101), dict(imu=102)), ('time_step_s', .002, .004)])
def test_the_oldest_record_field_names_count_too(key, first, second):
    assert fp.effective_identity(record(**{key: first}))['value'] != fp.effective_identity(record(**{key: second}))['value']


@pytest.mark.parametrize('key', ['camera', 'overlays', 'visual', 'visual_id', 'plot_layout', 'run_id', 'timestamp_utc', 'render_frame', 'render_geometry', 'color',
                                 'estimator_display_label', 'Visual Assets', 'Visual Vessel', 'Visual Ocean', 'note'])
def test_a_presentation_key_never_changes_the_identity_or_the_key_set(key):
    plain = record()
    for value in ('a', 'b'):
        data = deepcopy(plain)
        data['configuration'][key] = value
        data['configuration']['pid'][0][key] = value
        data['seeds'][key] = value
        assert fp.effective_identity(data) == fp.effective_identity(plain) and fp.identity_schema(data) == fp.identity_schema(plain)


def test_presentation_values_of_a_real_composition_block_do_not_change_the_identity():
    first, second = record(), record()
    first['configuration']['scientific_composition'] = {'Vessel': 'fixture', 'Visual Assets': 'visual.vessel.a', 'Visual Vessel': 'a', 'Visual Ocean': 'a'}
    second['configuration']['scientific_composition'] = {'Vessel': 'fixture', 'Visual Assets': 'visual.vessel.b', 'Visual Vessel': 'b', 'Visual Ocean': 'b'}
    assert fp.effective_identity(first) == fp.effective_identity(second)
    second['configuration']['scientific_composition']['Vessel'] = 'other'
    assert fp.effective_identity(first) != fp.effective_identity(second)


@pytest.mark.parametrize('key,value', [('run_id', 'RUN-B'), ('timestamp_utc', 'later'), ('render_frame', 'x'), ('render_geometry', 'x'), ('elapsed_wall_s', 9.),
                                       ('samples', 3), ('run_state', 'STOPPED'), ('scientific_fingerprint', 'other'), ('project_snapshot', dict(name='x')),
                                       ('duration_s', 40.), ('identities', dict(physics_identity='q' * 64))])
def test_fields_outside_the_identity_do_not_change_it(key, value):
    assert fp.effective_identity(record(**{key: value})) == fp.effective_identity(record())


def test_one_number_in_two_spellings_is_one_identity():
    assert fp.effective_identity(changed(('configuration', 'current_sensors', 0, 'range_A'), 20.0)) == fp.effective_identity(record())
    assert fp.effective_identity(changed(('configuration', 'imu', 'gyro_bias'), [0.0, -0.0, 0])) == fp.effective_identity(record())


def test_a_bool_is_not_a_number():
    assert fp.effective_identity(record(dt_s=True)) != fp.effective_identity(record(dt_s=1))


# ---------------------------------------------------------------------------- estimator / ADVANCED compatibility
def test_the_advanced_scrub_set_is_unchanged():
    """A key added here would change every future ADVANCED fingerprint: PHASE2_AIDED_FINGERPRINT (test_sensor_aid.py) is sealed."""
    assert fp.SCRUB_KEYS == {'presentation', 'camera', 'overlay', 'overlays', 'visual', 'visual_id', 'visual_ids', 'visual_asset', 'graph_position', 'graph_positions',
                             'position_px', 'plot_layout', 'run_id', 'timestamp_utc', 'render_frame', 'render_geometry', 'thumbnail', 'color', 'colour',
                             'estimator_display_label'}
    assert fp.SCRUB_KEYS < fp.EFFECTIVE_SCRUB_KEYS
    assert fp.scrub(dict(note=1, value=2)) == dict(note=1, value=2)


def test_the_estimator_display_label_is_scrubbed_and_its_physics_is_not():
    def advanced(label, tau_s):
        return record(configuration=dict(record()['configuration'], advanced_mode=dict(estimator=dict(kind='AIDED_CF', tau_s=tau_s),
                                                                                       hook_labels=dict(estimator_display_label=label))))
    assert fp.effective_identity(advanced('a', 5.)) == fp.effective_identity(advanced('b', 5.))
    assert fp.effective_identity(advanced('a', 5.)) != fp.effective_identity(advanced('a', 10.))


# ---------------------------------------------------------------------------- determinism
def test_the_same_record_twice_gives_the_same_identity_and_the_record_is_not_changed():
    data = record()
    before = deepcopy(data)
    assert fp.effective_identity(data) == fp.effective_identity(data) == fp.effective_identity(deepcopy(data))
    assert data == before


def test_the_key_order_of_a_record_does_not_matter():
    data = record()
    shuffled = {key: data[key] for key in reversed(list(data))}
    shuffled['configuration'] = {key: data['configuration'][key] for key in reversed(list(data['configuration']))}
    assert fp.effective_identity(shuffled) == fp.effective_identity(data)


def test_the_live_metadata_and_its_stored_json_have_one_identity():
    """finalize reads the controller's metadata; a replay reads the JSON file written from it."""
    live = record(configuration=dict(mount_position_m=(0., 0., 2), gain=np.float64(1.5), bias=np.array([0., 1.]), count=np.int64(3), flag=np.bool_(True)))
    stored = json.loads(json.dumps(fp._jsonable(live), allow_nan=False))
    assert fp.effective_identity(live) == fp.effective_identity(stored)
    assert fp.effective_identity(live)['status'] == fp.EFFECTIVE


# ---------------------------------------------------------------------------- comparison
def test_equal_records_compare_equal():
    result = fp.compare_effective_identity(record(), record(run_id='RUN-B'))
    assert result['verdict'] == 'EQUAL' and result['only_in_baseline'] == result['only_in_candidate'] == [] and result['note'] is None


def test_a_different_drive_with_the_same_legacy_fingerprint_compares_different():
    other = changed(('configuration', 'axes', 0, 'motor', 'kt_Nm_A'), 2.37)
    assert record()['scientific_fingerprint'] == other['scientific_fingerprint']
    assert fp.compare_effective_identity(record(), other)['verdict'] == 'DIFFERENT'


@pytest.mark.parametrize('mutate', [lambda d: d.pop('seeds'), lambda d: d['configuration'].pop('imu'), lambda d: d['configuration'].update(heading_maneuver=dict(type='STRAIGHT')),
                                    lambda d: d['configuration']['waves'].update(bins=128)], ids=['payload key', 'configuration key', 'added block', 'nested key'])
def test_records_with_different_key_sets_are_not_comparable(mutate):
    other = record()
    mutate(other)
    result = fp.compare_effective_identity(record(), other)
    assert result['verdict'] == 'NOT COMPARABLE (schema)' and result['only_in_baseline'] + result['only_in_candidate']
    assert result['baseline']['value'] != result['candidate']['value']


def test_a_list_length_is_data_not_schema():
    assert fp.compare_effective_identity(record(), changed(('wave_components', 'omega'), [.5, .6, .7]))['verdict'] == 'DIFFERENT'


def test_identity_kinds_are_never_compared_by_value():
    physics = record()
    physics.pop('configuration')
    assert fp.compare_effective_identity(record(), physics)['verdict'] == 'NOT COMPARABLE (schema)'


def test_physics_only_records_say_what_they_compared():
    first, second = record(), record(identities=dict(physics_identity='q' * 64))
    first.pop('configuration'), second.pop('configuration')
    assert fp.compare_effective_identity(first, first)['verdict'] == 'EQUAL (PHYSICS IDENTITY ONLY)'
    assert fp.compare_effective_identity(first, second)['verdict'] == 'DIFFERENT (PHYSICS IDENTITY ONLY)'


@pytest.mark.parametrize('other', [None, {}, 'text'])
def test_a_not_recoverable_record_is_never_equal_even_to_itself(other):
    result = fp.compare_effective_identity(other, other)
    assert result['verdict'] == 'NOT RECOVERABLE' and result['baseline']['value'] is None
    assert fp.compare_effective_identity(record(), other)['verdict'] == 'NOT RECOVERABLE'


def test_equal_identities_with_different_run_lengths_say_so():
    result = fp.compare_effective_identity(record(), record(duration_s=40.))
    assert result['verdict'] == 'EQUAL' and '20.0 s vs 40.0 s' in result['note']


# ---------------------------------------------------------------------------- run manifest
def test_finalize_carries_the_identity_outside_the_manifest_hash():
    manifest = rm.build(new_project())
    first = rm.finalize(manifest, record())
    second = rm.finalize(manifest, record(dt_s=.004))
    assert first['manifest_id'] == second['manifest_id'] == manifest.manifest_id == rm._manifest_id(first) == rm._manifest_id(second)
    assert first['run']['effective_identity'] == fp.effective_identity(record())
    assert first['run']['effective_identity'] != second['run']['effective_identity']


@pytest.mark.parametrize('info', [None, {}, 'text'])
def test_finalize_without_a_record_invents_no_identity(info):
    assert rm.finalize(rm.build(new_project()), info)['run']['effective_identity'] == fp.effective_identity(None)


def test_the_identity_survives_the_sidecar(tmp_path):
    path = rm.write_sidecar(rm.finalize(rm.build(new_project()), record()), tmp_path / 'manifest.json')
    assert rm.read_sidecar(path)['run']['effective_identity'] == fp.effective_identity(record())


# ---------------------------------------------------------------------------- stored run comparison
def run_folder(root, name, data):
    folder = Path(root) / name
    folder.mkdir()
    (folder / 'results.csv').write_text(RESULT_HEAD + '\n0,0,0,0,0.2,0,0.2,0,0,0,0,0,0,0\n1,1,0,0.1,0.2,0,0.2,0,0,0,0,0,0,0\n', encoding='utf-8')
    (folder / 'metadata.json').write_text(json.dumps(dict(data, run_id=name, configuration_hash='abc')), encoding='utf-8')
    return folder


def test_a_historical_pair_with_a_hidden_drive_change_is_not_an_equal_experiment(tmp_path):
    snapshot = new_project().model_dump(mode='json')
    first = run_folder(tmp_path, 'A', record(project_snapshot=snapshot))
    second = run_folder(tmp_path, 'B', dict(changed(('configuration', 'axes', 0, 'motor', 'kt_Nm_A'), 2.37), project_snapshot=snapshot))
    diff = rr.compare_stored_runs(first, second)
    assert diff['fingerprints_equal'] is True and diff['advanced_comparison']['differences'] == [] and diff['configuration_differences'] == []
    assert diff['effective_identity']['verdict'] == 'DIFFERENT' and diff['experiments_equal'] is False
    text = rr.comparison_text(diff)
    assert 'EFFECTIVE IDENTITY: DIFFERENT' in text and fp.EFFECTIVE_LABEL in text
    assert 'Experiments equal (legacy fingerprint AND run identity): False' in text
    assert 'No component parameter/definition differences in the PROJECT snapshot — but the run configuration DIFFERS' in text


def test_identical_records_stay_an_equal_experiment(tmp_path):
    data = record(project_snapshot=new_project().model_dump(mode='json'))
    diff = rr.compare_stored_runs(run_folder(tmp_path, 'A', data), run_folder(tmp_path, 'B', data))
    assert diff['effective_identity']['verdict'] == 'EQUAL' and diff['experiments_equal'] is True
    text = rr.comparison_text(diff)
    assert 'EFFECTIVE IDENTITY: EQUAL' in text and 'No component parameter/definition differences.' in text and 'but the run configuration DIFFERS' not in text


def test_a_schema_difference_is_not_an_equal_experiment_and_names_the_keys(tmp_path):
    other = record()
    other['configuration'].update(heading_maneuver=dict(type='STRAIGHT'))
    diff = rr.compare_stored_runs(run_folder(tmp_path, 'A', record()), run_folder(tmp_path, 'B', other))
    assert diff['experiments_equal'] is False
    text = rr.comparison_text(diff)
    assert 'EFFECTIVE IDENTITY: NOT COMPARABLE (schema)' in text and 'keys only in candidate: configuration.heading_maneuver' in text


def test_records_without_identity_inputs_keep_the_comparison_they_had(tmp_path):
    bare = dict(scientific_fingerprint='same', dt_s=.002, duration_s=1)
    diff = rr.compare_stored_runs(run_folder(tmp_path, 'A', bare), run_folder(tmp_path, 'B', bare))
    assert diff['effective_identity']['verdict'] == 'NOT RECOVERABLE' and diff['experiments_equal'] is True
    assert 'EFFECTIVE IDENTITY: NOT RECOVERABLE' in rr.comparison_text(diff) and 'PROJECT-ONLY — NOT RECOVERABLE' in rr.comparison_text(diff)


def test_comparison_text_reads_a_diff_without_the_new_key():
    diff = dict(configuration_differences=None, baseline_run_id='A', candidate_run_id='B', fingerprints_equal=True, rms_pointing_error_difference_deg=0.,
                max_pointing_error_difference_deg=0.)
    assert 'EFFECTIVE IDENTITY' not in rr.comparison_text(diff)


# ---------------------------------------------------------------------------- index
def index_tree(root):
    no_inputs = record()
    no_inputs.pop('configuration'), no_inputs.pop('identities')
    physics = record()
    physics.pop('configuration')
    for name, text in (('a', json.dumps(record())), ('b', json.dumps(physics)), ('c', json.dumps(no_inputs)), ('d', '{broken'),
                       ('nested/e', json.dumps(changed(('configuration', 'pid', 0, 'kp'), 60.)))):
        folder = root / name
        folder.mkdir(parents=True)
        (folder / 'metadata.json').write_text(text, encoding='utf-8')
    (root / 'a' / 'results.csv').write_text('sealed', encoding='utf-8')


def test_the_index_lists_every_record_and_writes_nothing(tmp_path):
    index_tree(tmp_path)
    before = state([tmp_path])
    index = rr.identity_index(tmp_path)
    assert state([tmp_path]) == before
    assert index['counts'] == dict(records=5, EFFECTIVE=2, PHYSICS_ONLY=1, NOT_RECOVERABLE=2, unreadable_metadata=1, denied_directories=0, other_skipped_directories=0,
                                   legacy_values_hiding_several_identities=1)
    by_path = {entry['path']: entry for entry in index['records']}
    assert set(by_path) == {'a/metadata.json', 'b/metadata.json', 'c/metadata.json', 'd/metadata.json', 'nested/e/metadata.json'}
    assert by_path['a/metadata.json']['value'] == fp.effective_identity(record())['value'] and by_path['a/metadata.json']['legacy_fingerprint'] == 'legacy'
    assert by_path['a/metadata.json']['schema'] == by_path['nested/e/metadata.json']['schema'] and by_path['b/metadata.json']['schema'] is None
    assert by_path['d/metadata.json']['status'] == fp.NOT_RECOVERABLE and by_path['d/metadata.json']['readable'] is False
    json.dumps(index, allow_nan=False)


def test_a_physics_identity_beside_an_effective_one_is_not_a_hidden_difference(tmp_path):
    physics = record()
    physics.pop('configuration')
    for name, data in (('a', record()), ('b', physics), ('c', record(run_id='RUN-C'))):
        (tmp_path / name).mkdir()
        (tmp_path / name / 'metadata.json').write_text(json.dumps(data), encoding='utf-8')
    assert rr.identity_index(tmp_path)['counts']['legacy_values_hiding_several_identities'] == 0


def test_the_index_skips_and_counts_a_refused_folder(tmp_path, monkeypatch):
    index_tree(tmp_path)
    (tmp_path / 'locked').mkdir()
    (tmp_path / 'gone').mkdir()
    real_scandir = os.scandir

    def scandir(path='.'):
        name = Path(path).name
        if name == 'locked':
            raise PermissionError(13, 'Access is denied', str(path))
        if name == 'gone':
            raise FileNotFoundError(2, 'No such file', str(path))
        return real_scandir(path)

    monkeypatch.setattr(os, 'scandir', scandir)
    index = rr.identity_index(tmp_path)
    assert index['counts']['denied_directories'] == 1 and index['denied_directories'] == ['locked']
    assert index['counts']['other_skipped_directories'] == 1 and index['other_skipped_directories'] == ['gone']
    assert index['counts']['records'] == 5


def test_an_empty_tree_has_every_count_key(tmp_path):
    counts = rr.identity_index(tmp_path)['counts']
    assert counts == dict(records=0, EFFECTIVE=0, PHYSICS_ONLY=0, NOT_RECOVERABLE=0, unreadable_metadata=0, denied_directories=0, other_skipped_directories=0,
                          legacy_values_hiding_several_identities=0)


def test_a_non_finite_duration_cannot_break_the_index_file(tmp_path):
    (tmp_path / 'metadata.json').write_text('{"duration_s": NaN, "run_id": 5, "configuration": {"a": 1}}', encoding='utf-8')
    index = rr.identity_index(tmp_path)
    assert index['records'][0]['duration_s'] is None and index['records'][0]['run_id'] is None
    json.dumps(index, allow_nan=False)


def script():
    spec = importlib.util.spec_from_file_location('historical_identity_index', ROOT / 'examples' / 'historical_identity_index.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_script_writes_one_file_outside_the_scanned_folders(tmp_path, capsys):
    records, out = tmp_path / 'records', tmp_path / 'index'
    records.mkdir(), out.mkdir()
    index_tree(records)
    before = state([records])
    script().main(['--root', str(records), '--out', str(out / 'index.json')])
    assert state([records]) == before
    assert [p.name for p in out.iterdir()] == ['index.json']
    assert json.loads((out / 'index.json').read_text(encoding='utf-8'))['counts']['records'] == 5
    assert '"records": 5' in capsys.readouterr().out


@pytest.mark.parametrize('inside', ['a/index.json', 'a/sub/index.json'])
def test_the_script_refuses_to_write_inside_a_run_folder(tmp_path, inside):
    index_tree(tmp_path)
    (tmp_path / 'a' / 'sub').mkdir()
    before = state([tmp_path])
    with pytest.raises(ValueError, match='inside a run folder'):
        script().write_index(dict(schema='x'), tmp_path / inside)
    assert state([tmp_path]) == before


def test_the_default_index_path_is_outside_every_run_folder():
    module = script()
    assert module.DEFAULT_OUT.name == 'historical_identity_index.json'
    if module.DEFAULT_OUT.parent.is_dir():
        assert not any((parent / 'metadata.json').exists() for parent in module.DEFAULT_OUT.parents)


# ---------------------------------------------------------------------------- real sealed records
def test_real_records_are_not_touched_and_their_seals_hold():
    folders = real_folders()
    before = state(folders)
    assert before
    for folder in folders:
        first, second = rr.stored_identity(folder), rr.stored_identity(folder)
        assert first == second and first['status'] == fp.EFFECTIVE
    rr.compare_stored_runs(BASELINE, DRIVE)
    rr.identity_index(BASELINE.parent)
    rr.identity_index(DRIVE.parent)
    assert state(folders) == before
    for folder in folders:
        assert_seal_holds(folder)


def test_real_records_with_the_same_legacy_fingerprint_and_different_drives_have_different_identities():
    real_folders()
    baseline, drive = metadata(BASELINE), metadata(DRIVE)
    assert baseline['scientific_fingerprint'] == drive['scientific_fingerprint']
    assert baseline['configuration']['axes'][0]['motor']['kt_Nm_A'] == .2 and drive['configuration']['axes'][0]['motor']['kt_Nm_A'] == 2.37
    assert baseline['configuration']['axes'][0]['gearbox']['ratio'] == 12.25 and drive['configuration']['axes'][0]['gearbox']['ratio'] == 5.
    result = fp.compare_effective_identity(baseline, drive)
    assert result['baseline']['value'] != result['candidate']['value']
    assert result['verdict'] == 'NOT COMPARABLE (schema)' and 'configuration.advanced_mode' in result['only_in_candidate']


def test_the_real_baseline_identity_carries_the_overridden_gain():
    real_folders()
    baseline = metadata(BASELINE)
    assert baseline['configuration']['pid'][0]['kp'] == pytest.approx(82.32)
    assert fp.effective_identity(baseline) != fp.effective_identity(changed_real(baseline, 60.))


def changed_real(data, kp):
    other = deepcopy(data)
    other['configuration']['pid'][0]['kp'] = kp
    return other


def test_real_records_of_one_schema_with_different_gains_compare_different():
    real_folders()
    first, second = metadata(DRIVE), metadata(GAINS)
    assert first['scientific_fingerprint'] == second['scientific_fingerprint']
    assert fp.compare_effective_identity(first, second)['verdict'] == 'DIFFERENT'


def test_a_real_rerun_compares_equal_and_has_the_same_results():
    real_folders()
    assert fp.compare_effective_identity(metadata(BASELINE), metadata(REPEAT))['verdict'] == 'EQUAL'
    assert file_hash(BASELINE / 'results.csv') == file_hash(REPEAT / 'results.csv')


def test_a_real_presentation_edit_does_not_change_the_identity():
    real_folders()
    baseline = metadata(BASELINE)
    edited = deepcopy(baseline)
    edited['configuration'].update(camera='Top', overlays=False, plot_layout=dict(a=1))
    edited.update(render_frame='other', render_geometry='other', timestamp_utc='later', run_id='RUN-OTHER')
    assert fp.effective_identity(edited) == fp.effective_identity(baseline)


def test_the_real_stored_comparison_never_calls_the_drive_pair_equal():
    real_folders()
    diff = rr.compare_stored_runs(BASELINE, DRIVE)
    assert diff['fingerprints_equal'] is True and diff['experiments_equal'] is False
    assert 'EFFECTIVE IDENTITY: NOT COMPARABLE (schema)' in rr.comparison_text(diff)

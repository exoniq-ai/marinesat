"""G-050: software / model version and source provenance (application/provenance.py), outside every identity hash; the replay check."""
import csv
import inspect
import json
import re
import tomllib
from pathlib import Path

import pytest

import marine_sat_sim
from marine_sat_sim.advanced import fingerprint as fp
from marine_sat_sim.application import provenance as pv
from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.replay import REQUIRED, Replay

ROOT = Path(__file__).resolve().parents[1]


# ---------------------------------------------------------------------------- the block
def test_the_package_version_is_the_one_authority_and_matches_pyproject():
    block = pv.current()
    version = tomllib.loads((ROOT / 'pyproject.toml').read_text(encoding='utf-8'))['project']['version']
    assert block['schema'] == pv.SCHEMA and block['software']['version'] == marine_sat_sim.__version__ == version
    assert block['version_strings'][0] == dict(name='package version', value=version, where='src/marine_sat_sim/__init__.py __version__ + pyproject.toml',
                                               kind='SOFTWARE', locked=False, role='AUTHORITY')
    assert block['source']['status'] == pv.COMPUTED and re.fullmatch('[0-9a-f]{64}', block['source']['sha256'])
    assert block['source']['files'] == len(pv.source_files()) > 200
    assert block['model_versions']['schemas']['run_manifest'] == rm.SCHEMA
    assert block['model_versions']['schemas']['identity_comparison'] == fp.COMPARISON_SCHEMA
    json.dumps(block, allow_nan=False)
    assert pv.current() == block and pv.current() is not block              # a fresh copy, same content


def test_the_mirrored_locked_version_literals_are_what_the_locked_code_writes():
    from marine_sat_sim.application.service import run_metadata
    from marine_sat_sim.experiments.models import ExperimentDefinition, RunRecord
    written = run_metadata(new_project())
    assert written['application_version'] == pv.RUN_METADATA_APPLICATION_VERSION
    assert written['physics_model_version'] == pv.RUN_METADATA_PHYSICS_MODEL_VERSION == pv.PHYSICS_MODEL_VERSION
    rows = {row['name']: row for row in pv.version_strings()}
    assert rows['experiment software_version']['value'] == ExperimentDefinition.model_fields['software_version'].default
    assert rows['experiment model_version']['value'] == RunRecord.model_fields['model_version'].default


def test_the_inconsistent_version_strings_are_named_not_hidden():
    rows = pv.version_strings()
    wrong = [row for row in rows if row['role'] == 'DISAGREES WITH THE AUTHORITY']
    note = pv.version_note(rows)
    if not wrong:
        assert note is None
        return
    assert note.startswith('VERSION STRINGS INCONSISTENT') and marine_sat_sim.__version__ in note
    assert all(f"{row['name']} {row['value']}" in note and row['locked'] for row in wrong)
    assert pv.current()['version_note'] == note
    agreeing = [dict(row, value=marine_sat_sim.__version__ if row['kind'] == 'SOFTWARE' else pv.PHYSICS_MODEL_VERSION, role='AGREES') for row in rows]
    assert pv.version_note(agreeing) is None


# ---------------------------------------------------------------------------- source tree hash
def _tree(root, files):
    for name, data in files.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    return root


def test_the_source_tree_hash_ignores_line_endings_and_non_source_files(tmp_path):
    lf = _tree(tmp_path / 'lf', {'a.py': b'x = 1\ny = 2\n', 'gui/v.qml': b'Item {}\n', 'data/x.json': b'{}', '__pycache__/a.cpython-312.pyc': b'\0'})
    crlf = _tree(tmp_path / 'crlf', {'a.py': b'x = 1\r\ny = 2\r\n', 'gui/v.qml': b'Item {}\r', 'data/x.json': b'[1]', 'notes.txt': b'other'})
    first, second = pv.source_tree_hash(lf), pv.source_tree_hash(crlf)
    assert first['status'] == pv.COMPUTED and first['files'] == 2 and first == second
    assert [name for name, _ in pv.source_files(lf)] == ['a.py', 'gui/v.qml']


@pytest.mark.parametrize('change', [lambda r: (r / 'a.py').write_bytes(b'x = 1\ny = 3\n'), lambda r: (r / 'a.py').rename(r / 'b.py'),
                                    lambda r: (r / 'c.py').write_bytes(b''), lambda r: (r / 'gui' / 'v.qml').unlink()],
                         ids=['byte', 'rename', 'added', 'removed'])
def test_any_source_change_changes_the_tree_hash(tmp_path, change):
    root = _tree(tmp_path, {'a.py': b'x = 1\ny = 2\n', 'gui/v.qml': b'Item {}\n'})
    before = pv.source_tree_hash(root)['sha256']
    change(root)
    assert pv.source_tree_hash(root)['sha256'] != before


def test_a_tree_without_sources_is_unavailable_not_invented(tmp_path):
    result = pv.source_tree_hash(tmp_path)
    assert result['status'] == pv.UNAVAILABLE and result['sha256'] is None and result['reason']
    assert pv.source_tree_hash(tmp_path / 'missing')['status'] == pv.UNAVAILABLE


# ---------------------------------------------------------------------------- outside every identity
def test_provenance_is_in_the_manifest_but_outside_its_hash(monkeypatch, tmp_path):
    manifest = rm.build(new_project())
    assert manifest.provenance == pv.current() and 'provenance' not in rm.ID_FIELDS
    monkeypatch.setattr(pv, 'current', lambda: dict(schema=pv.SCHEMA, software=dict(version='9.9.9'), source=dict(sha256='0' * 64)))
    other = rm.build(new_project())
    assert other.manifest_id == manifest.manifest_id and other.provenance['software']['version'] == '9.9.9'
    final = rm.finalize(manifest, {'run_id': 'RUN-1', 'run_state': 'COMPLETED'})
    edited = dict(final, provenance=dict(final['provenance'], software=dict(version='edited')))
    assert rm.run_record_problem(edited) is None and rm._manifest_id(edited) == final['manifest_id']
    assert rm.read_sidecar(rm.write_sidecar(final, tmp_path / 'm.json')) == final


def test_merge_metadata_stamps_an_advanced_run_without_touching_its_identities():
    from marine_sat_sim.advanced.runner import merge_metadata
    metadata = dict(configuration=dict(axes=[dict(motor=dict(kt_Nm_A=1.))]), dt_s=.002, identities=dict(physics_identity='p' * 64))
    merged = merge_metadata(dict(metadata), dict(model_mode='ADVANCED ENGINEERING MODE', solver='s', advanced={}, identity=dict(fingerprint='f' * 64)))
    assert merged['provenance']['schema'] == pv.SCHEMA and merged['identities']['advanced']['fingerprint'] == 'f' * 64
    unstamped = {key: value for key, value in merged.items() if key != 'provenance'}
    assert (fp.effective_identity(merged), fp.identity_schema(merged)) == (fp.effective_identity(unstamped), fp.identity_schema(unstamped))
    json.dumps(merged, allow_nan=False)


# ---------------------------------------------------------------------------- replay
def _with(block, **changes):
    out = json.loads(json.dumps(block))
    for path, value in changes.items():
        head, key = path.split('__')
        out[head][key] = value
    return out


def test_replay_check_statuses():
    now = pv.current()
    assert pv.replay_check({}, None, now)['status'] == pv.VERSION_UNKNOWN
    unknown = pv.replay_check({'run_id': 'old'}, {'manifest_id': 'x'}, now)
    assert unknown['status'] == pv.VERSION_UNKNOWN and unknown['warning'] and unknown['text'].startswith('VERSION UNKNOWN (record predates provenance)')
    same = pv.replay_check({'provenance': now}, None, now)
    assert same['status'] == pv.SAME and same['warning'] is False and same['differences'] == [] and same['where'] == 'run metadata'
    changed = pv.replay_check({'provenance': _with(now, source__sha256='a' * 64)}, None, now)
    assert changed['status'] == pv.SOURCE_CHANGED and changed['warning'] and changed['text'].startswith('SOURCE CHANGED SINCE RECORDING')
    assert changed['differences'] == [dict(field='source tree sha256', recorded='a' * 64, current=now['source']['sha256'])]
    version = pv.replay_check({'provenance': _with(now, software__version='0.0.1')}, None, now)
    assert version['status'] == pv.SOURCE_CHANGED and '0.0.1' in version['text']
    gone = pv.replay_check({'provenance': _with(now, source__sha256=None)}, None, now)
    assert gone['status'] == pv.NOT_COMPARABLE and gone['warning']
    assert pv.replay_check({'provenance': dict(now, schema='other')}, None, now)['status'] == pv.NOT_COMPARABLE
    runtime = pv.replay_check({'provenance': _with(now, runtime__numpy='1.0.0')}, None, now)
    assert runtime['status'] == pv.SAME and runtime['warning'] and 'numpy 1.0.0' in runtime['text']


def test_replay_check_reads_the_manifest_side_file_when_the_metadata_has_no_block():
    """A HISTORICAL run's metadata.json is written by the locked core: its provenance is in the run manifest side file."""
    now = pv.current()
    record = rm.finalize(rm.build(new_project()), {'run_id': 'RUN-1', 'run_state': 'COMPLETED'})
    check = pv.replay_check({'run_id': 'RUN-1'}, record, now)
    assert check['status'] == pv.SAME and check['where'] == 'run manifest side file'
    assert pv.replay_check({'provenance': _with(now, source__sha256='b' * 64)}, record, now)['status'] == pv.SOURCE_CHANGED   # metadata first


@pytest.mark.parametrize('broken', [None, 'text', [], {'provenance': 'text'}, {'provenance': {'schema': pv.SCHEMA, 'source': 'x', 'software': 3}}])
def test_a_damaged_record_never_raises(broken):
    check = pv.replay_check(broken, broken if isinstance(broken, dict) else None)
    assert check['status'] in (pv.VERSION_UNKNOWN, pv.NOT_COMPARABLE) and check['warning']
    assert pv.check_text(check).startswith('Replay provenance: ')


def _replay_folder(tmp_path, metadata):
    folder = tmp_path / 'RUN-1'
    folder.mkdir(parents=True)
    with (folder / 'results.csv').open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=REQUIRED)
        writer.writeheader()
        for t in (0., .02):
            writer.writerow({key: t if key == 'time_s' else 0. for key in REQUIRED})
    (folder / 'metadata.json').write_text(json.dumps(metadata), encoding='utf-8')
    return folder / 'results.csv'


def test_a_replay_is_loaded_whatever_its_provenance_and_says_what_it_is(tmp_path):
    old = Replay.load(_replay_folder(tmp_path / 'a', dict(run_id='RUN-1')))
    assert len(old.rows) == 2 and old.provenance_check()['status'] == pv.VERSION_UNKNOWN
    changed = Replay.load(_replay_folder(tmp_path / 'b', dict(run_id='RUN-1', provenance=_with(pv.current(), source__sha256='c' * 64))))
    assert len(changed.rows) == 2 and changed.provenance_check()['status'] == pv.SOURCE_CHANGED
    same = Replay.load(_replay_folder(tmp_path / 'c', dict(run_id='RUN-1', provenance=pv.current())))
    assert same.provenance_check()['status'] == pv.SAME


def test_the_gui_replay_posts_the_check_without_refusing():
    from marine_sat_sim.gui.main import MainWindow
    source = inspect.getsource(MainWindow.load_replay)
    assert 'replay_check(candidate.metadata,record[1])' in source and 'check_text(provenance)' in source
    assert source.index('replay_check(') > source.index("Replay loaded:") and source.index('replay_check(') < source.index('run_gate.replay_loaded')

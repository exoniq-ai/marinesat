"""SOFTWARE PROVENANCE — the one authority for the software version, the model / schema versions and the source tree a record was written
with (G-050). Qt-free and read-only. Everything here is OUTSIDE every identity hash: manifest_id, the legacy scientific fingerprint, the ADVANCED
fingerprint and the effective identity are computed exactly as before, so no existing record changes its id. A record is identified by its
configuration; provenance says which code produced it.

  current() -> dict                       block written beside a record: run manifest `provenance` (application/run_manifest.build) and the run
                                          metadata `provenance` of an ADVANCED run (advanced/runner.merge_metadata)
  replay_check(metadata, manifest=None)   recorded block (run metadata, else the run's manifest side file) against current(); never refuses a replay
  check_text(check)                       one warning line for the replay surfaces

BLOCK (schema 'marinesat.provenance.v1')
  software        package name and version = marine_sat_sim.__version__ (= pyproject.toml [project].version). THE software version.
  model_versions  physics model label (0.3.0, as the locked run metadata and experiment records write it) and the schema / contract names a record of
                  this code is written with.
  source          sha256 of the source tree (SOURCE TREE HASH below), file count, status COMPUTED | UNAVAILABLE (reason).
  runtime         python and numpy versions: row hashes depend on numpy's float path. Reported when they differ, never a status.
  version_strings every other version string the program writes, where, and whether it agrees with the authority.
  version_note    'VERSION STRINGS INCONSISTENT: …' while the locked writers (application/service.py run_metadata, experiments/models.py) state other
                  software versions. Those files are locked: the record names the inconsistency instead of fixing it.

SOURCE TREE HASH. Hashed: every *.py and *.qml file under the imported marine_sat_sim package directory (src/marine_sat_sim), __pycache__
excluded. Each file contributes the line '<POSIX path relative to the package>\\0<sha256 hex of its bytes with CRLF and lone CR turned into
LF>\\n'; the lines are sorted by path and the tree hash is the sha256 of their concatenation. Line endings of a checkout therefore do not change
it; any other byte, a renamed, added or removed file does. NOT hashed: tests, examples, data and asset files (png, json, audio, shaders, hlsl),
the virtual environment and third-party packages (runtime names python and numpy). Computed once per process, at first use: the code a process
runs is the code it imported.

REPLAY STATUS (replay_check)
  SAME SOURCE AS RECORDING            recorded tree hash = current tree hash
  SOURCE CHANGED SINCE RECORDING      the tree hash (or the software version) differs: the saved samples replay as recorded, a re-run may differ
  VERSION UNKNOWN (record predates provenance)   no block in the run metadata nor in the run's manifest side file
  SOURCE NOT COMPARABLE               a block exists but one of the two tree hashes is UNAVAILABLE or the block is damaged

CONSTANTS: none physical. Every string is a label or a schema name. The locked version literals below are mirrored, and
tests/test_provenance.py checks them against what the locked code writes.
"""
from __future__ import annotations

import functools
import hashlib
import platform
from pathlib import Path

SCHEMA = 'marinesat.provenance.v1'
PACKAGE_NAME = 'marine-sat-sim'
SOURCE_SUFFIXES = ('.py', '.qml')
SOURCE_METHOD = ('sha256 over sorted lines "<POSIX path relative to src/marine_sat_sim>\\0<sha256 of the file bytes, CRLF/CR -> LF>\\n" of every '
                 '*.py and *.qml file of the package, __pycache__ excluded; tests, examples, data, assets and third-party code not hashed')
COMPUTED, UNAVAILABLE = 'COMPUTED', 'UNAVAILABLE'
AUTHORITY = 'marine_sat_sim.__version__ (= pyproject.toml [project].version)'
NOTE = 'outside every identity hash (manifest_id, scientific fingerprint, ADVANCED fingerprint, effective identity)'

SAME = 'SAME SOURCE AS RECORDING'
SOURCE_CHANGED = 'SOURCE CHANGED SINCE RECORDING'
VERSION_UNKNOWN = 'VERSION UNKNOWN (record predates provenance)'
NOT_COMPARABLE = 'SOURCE NOT COMPARABLE'

# Version literals written by LOCKED code (mirrored; tests/test_provenance.py reads the locked code and fails when they drift).
RUN_METADATA_APPLICATION_VERSION = '0.4.0'          # application/service.py run_metadata: application_version
RUN_METADATA_PHYSICS_MODEL_VERSION = '0.3.0'        # application/service.py run_metadata: physics_model_version
PHYSICS_MODEL_VERSION = RUN_METADATA_PHYSICS_MODEL_VERSION


def package_version():
    from marine_sat_sim import __version__
    return __version__


def package_root():
    import marine_sat_sim
    return Path(marine_sat_sim.__file__).resolve().parent


def _normalised(data):
    return data.replace(b'\r\n', b'\n').replace(b'\r', b'\n')


def source_files(root=None):
    """Sorted (relative POSIX path, absolute path) of every hashed file."""
    root = package_root() if root is None else Path(root)
    found = ((path.relative_to(root).as_posix(), path) for path in root.rglob('*')
             if path.suffix in SOURCE_SUFFIXES and '__pycache__' not in path.parts and path.is_file())
    return sorted(found)


def source_tree_hash(root=None):
    """dict(sha256, files, status, method[, reason]) of the source tree under root (default: the imported package). Never raises."""
    try:
        files = source_files(root)
        lines = b''.join(name.encode('utf-8') + b'\0' + hashlib.sha256(_normalised(path.read_bytes())).hexdigest().encode('ascii') + b'\n'
                         for name, path in files)
    except (OSError, ValueError) as exc:
        return dict(sha256=None, files=None, status=UNAVAILABLE, method=SOURCE_METHOD, reason=f'{type(exc).__name__}: {exc}')
    if not files:
        return dict(sha256=None, files=0, status=UNAVAILABLE, method=SOURCE_METHOD, reason='no source file found (installed without sources)')
    return dict(sha256=hashlib.sha256(lines).hexdigest(), files=len(files), status=COMPUTED, method=SOURCE_METHOD)


@functools.lru_cache(maxsize=1)
def _process_source():
    return source_tree_hash()


def _experiment_versions():
    """(software_version, model_version) of the locked experiment records, read from their models; None when the module cannot be read."""
    try:
        from marine_sat_sim.experiments.models import ExperimentDefinition, RunRecord
        return ExperimentDefinition.model_fields['software_version'].default, RunRecord.model_fields['model_version'].default
    except (ImportError, AttributeError, KeyError):
        return None, None


def version_strings():
    """Every version string the program writes, where it is written and how it relates to the authority (package version)."""
    package = package_version()
    software, model = _experiment_versions()
    rows = [dict(name='package version', value=package, where='src/marine_sat_sim/__init__.py __version__ + pyproject.toml', kind='SOFTWARE',
                 locked=False, role='AUTHORITY'),
            dict(name='run metadata application_version', value=RUN_METADATA_APPLICATION_VERSION, where='application/service.py run_metadata (metadata.json)',
                 kind='SOFTWARE', locked=True),
            dict(name='experiment software_version', value=software, where='experiments/models.py ExperimentDefinition / RunRecord', kind='SOFTWARE', locked=True),
            dict(name='run metadata physics_model_version', value=RUN_METADATA_PHYSICS_MODEL_VERSION, where='application/service.py run_metadata (metadata.json)',
                 kind='MODEL', locked=True),
            dict(name='experiment model_version', value=model, where='experiments/models.py RunRecord', kind='MODEL', locked=True)]
    for row in rows[1:]:
        row['role'] = ('AGREES' if row['value'] == (package if row['kind'] == 'SOFTWARE' else PHYSICS_MODEL_VERSION)
                       else 'NOT READABLE' if row['value'] is None else 'DISAGREES WITH THE AUTHORITY')
    return rows


def version_note(rows=None):
    """'VERSION STRINGS INCONSISTENT: …' naming every software / model label that disagrees with the authority; None when they all agree."""
    rows = version_strings() if rows is None else rows
    wrong = [row for row in rows if row.get('role') == 'DISAGREES WITH THE AUTHORITY']
    if not wrong:
        return None
    named = ' · '.join(f"{row['name']} {row['value']} ({row['where']}{', locked' if row['locked'] else ''})" for row in wrong)
    return (f'VERSION STRINGS INCONSISTENT: the software version is {PACKAGE_NAME} {package_version()}, authority {AUTHORITY}; {named} label the same '
            'software with another number. Read this provenance block, not those fields.')


def _schemas():
    from marine_sat_sim.advanced import fingerprint, mode
    from marine_sat_sim.application import run_manifest
    from marine_sat_sim.engineering import identity
    return dict(run_manifest=run_manifest.SCHEMA, run_inputs=run_manifest.RUN_INPUTS_SCHEMA, advanced_spec=mode.SCHEMA, advanced_run=fingerprint.SCHEMA,
                effective_identity=fingerprint.EFFECTIVE_SCHEMA, identity_comparison=fingerprint.COMPARISON_SCHEMA,
                engineering_identity=f'{identity.SCHEMA} v{identity.VERSION}', advanced_numerics_contract='advanced-numerics-v1')


def current():
    """Fresh provenance block of this process (a private copy each call)."""
    import numpy as np
    rows = version_strings()
    return dict(schema=SCHEMA, software=dict(package=PACKAGE_NAME, version=package_version(), authority=AUTHORITY),
                model_versions=dict(physics_model_version=PHYSICS_MODEL_VERSION, schemas=_schemas()),
                source=dict(_process_source(), root='src/marine_sat_sim'), runtime=dict(python=platform.python_version(), numpy=np.__version__),
                version_strings=rows, version_note=version_note(rows), note=NOTE)


# ------------------------------------------------------------------------------------------------ replay
def _block(value):
    return value if isinstance(value, dict) else {}


def recorded_block(metadata, manifest=None):
    """(block, where) recorded for a run: its run metadata's, else its manifest side file's; (None, None) when neither holds one."""
    for value, where in ((_block(metadata).get('provenance'), 'run metadata'), (_block(manifest).get('provenance'), 'run manifest side file')):
        if isinstance(value, dict):
            return value, where
    return None, None


def _short(value):
    return str(value)[:12] if value else 'UNAVAILABLE'


def _differences(recorded, now):
    pairs = (('software version', _block(recorded.get('software')).get('version'), _block(now.get('software')).get('version')),
             ('source tree sha256', _block(recorded.get('source')).get('sha256'), _block(now.get('source')).get('sha256')),
             ('physics model version', _block(recorded.get('model_versions')).get('physics_model_version'),
              _block(now.get('model_versions')).get('physics_model_version')))
    schemas = (_block(_block(recorded.get('model_versions')).get('schemas')), _block(_block(now.get('model_versions')).get('schemas')))
    pairs += tuple((f'schema {key}', schemas[0].get(key), schemas[1].get(key)) for key in sorted(set(schemas[0]) | set(schemas[1])))
    return [dict(field=field, recorded=a, current=b) for field, a, b in pairs if a != b]


def replay_check(metadata, manifest=None, now=None):
    """dict(status, warning, text, where, differences, runtime_differences, recorded, current). Pure apart from current(); never raises on a
    damaged block and never refuses the replay."""
    now = current() if now is None else now
    recorded, where = recorded_block(metadata, manifest)
    base = dict(where=where, recorded=recorded, current=now, differences=[], runtime_differences=[])
    if recorded is None:
        return dict(base, status=VERSION_UNKNOWN, warning=True,
                    text=f'{VERSION_UNKNOWN}: no software version or source hash is recorded for this run; the saved samples are replayed as recorded')
    if recorded.get('schema') != SCHEMA:
        return dict(base, status=NOT_COMPARABLE, warning=True, text=f"{NOT_COMPARABLE}: provenance schema {recorded.get('schema')!r} is not {SCHEMA!r}")
    differences = _differences(recorded, now)
    runtime = [dict(field=key, recorded=_block(recorded.get('runtime')).get(key), current=_block(now.get('runtime')).get(key))
               for key in ('python', 'numpy') if _block(recorded.get('runtime')).get(key) != _block(now.get('runtime')).get(key)]
    base.update(differences=differences, runtime_differences=runtime)
    hashes = (_block(recorded.get('source')).get('sha256'), _block(now.get('source')).get('sha256'))
    versions = (_block(recorded.get('software')).get('version'), _block(now.get('software')).get('version'))
    runtime_text = ('; runtime ' + ', '.join(f"{d['field']} {d['recorded']} -> {d['current']}" for d in runtime)) if runtime else ''
    if not all(isinstance(value, str) and value for value in hashes):
        return dict(base, status=NOT_COMPARABLE, warning=True,
                    text=f'{NOT_COMPARABLE}: source tree hash recorded {_short(hashes[0])}, current {_short(hashes[1])}{runtime_text}')
    if hashes[0] != hashes[1] or versions[0] != versions[1]:
        return dict(base, status=SOURCE_CHANGED, warning=True,
                    text=(f'{SOURCE_CHANGED}: recorded with {PACKAGE_NAME} {versions[0]} source {_short(hashes[0])}, this program is {versions[1]} source '
                          f'{_short(hashes[1])}; the saved samples are replayed as recorded, a re-run may differ{runtime_text}'))
    return dict(base, status=SAME, warning=bool(runtime), text=f'{SAME} ({PACKAGE_NAME} {versions[1]} source {_short(hashes[1])}){runtime_text}')


def check_text(check):
    """'Replay provenance: SOURCE CHANGED SINCE RECORDING: …' (the line the replay surfaces show)."""
    return f"Replay provenance: {_block(check).get('text') or VERSION_UNKNOWN}"

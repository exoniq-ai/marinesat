"""ADVANCED ENGINEERING MODE — run identity (DESIGN §5.2), non-core.

advanced_identity(config, scenario, resolved) = sha256 of the canonical JSON (parametric.models.digest) of
    schema 'marinesat.advanced-run.v1', model_mode,
    base_physics_identity = config.physics_identity (sea, wind, manoeuvre, target, installed components, role overrides),
    effective = scrub(scenario.configuration())  (what actually ran: per-axis motor/drive/gear, rigid bodies incl. rotor J and
                multipliers, PID per axis, IMU/encoder/current-sensor parameters INCLUDING seeds, waves, wind, satellite,
                initial state, heading manoeuvre, advanced_mode block),
    advanced  = resolved.canonical()            (per-axis record + level + tagged values, drive model, integrator, encoder option,
                controller spec, estimator spec, numerics),
    hooks     = estimator / controller labels,
    solver    = dt, hydro dt (read from the scenario trajectory), engine, sub-steps, contract.
Stored as metadata['identities']['advanced'] (sealed by parametric.runs.seal_legacy_run). Old records without model_mode read as
HISTORICAL. The legacy scientific_fingerprint stays PROJECT-ONLY (label).

effective_identity(metadata) -> {value, label, status}  is the identity of an already sealed record, derived when it is read: nothing
is written, because seal_legacy_run hashes the run folder. value = sha256 of the canonical JSON (parametric.models.digest) of
    schema 'marinesat.effective-identity.v1',
    record = scrub(configuration) + wave_components + seeds + dt_s + solver, plus random_seeds / time_step_s, the names the oldest
             records use for the same two inputs; a field the record does not carry is left out, never defaulted.
Every number enters as a float (with -0.0 as 0.0): stored records spell one value both ways (range_A 20 and 20.0).
duration_s is outside the digest: compare_effective_identity reports it separately.
  status EFFECTIVE        usable configuration block     value = digest above
  status PHYSICS_ONLY     no usable configuration        value = identities.physics_identity
  status NOT_RECOVERABLE  neither, or a broken record    value = None. A broken record never raises.
compare_effective_identity(left, right) -> {verdict, ...}. Records with different key sets (identity_schema) are NOT COMPARABLE
(schema), whatever their values: a missing field cannot be told from an equal one.
  verdict     (effective-identity.v1) configuration only: equal identities with different durations stay EQUAL, with a note. Kept as
              it was, so no stored comparison and no identity value changes.
  comparison  (COMPARISON_SCHEMA 'marinesat.identity-comparison.v2', G-051) the run comparison a user reads: the verdict, except that
              EQUAL / EQUAL (PHYSICS IDENTITY ONLY) with different duration_s reads DIFFERENT DURATION (… PHYSICS IDENTITY ONLY). A run of
              another length is another experiment. durations = the two duration_s as read (float, None when not a finite number).
              advanced/run_record reads `comparison` (experiments_equal, comparison_text); a diff without it falls back to the verdict.

CONSTANTS
  | name                  | value                                 | status                                                    |
  | SCHEMA                | 'marinesat.advanced-run.v1'           | identity label                                            |
  | SCRUB_KEYS            | presentation-only key names (below)   | presentation-only: excluded from the identity. A change   |
  |                       |                                       | here would change every future ADVANCED fingerprint       |
  | EFFECTIVE_SCHEMA      | 'marinesat.effective-identity.v1'     | identity label                                            |
  | EFFECTIVE_SCRUB_KEYS  | SCRUB_KEYS + the keys added below     | presentation-only in stored records: effective identity   |
  |                       |                                       | only. estimator_display_label stays scrubbed by both sets |
"""
from __future__ import annotations
import numpy as np
from marine_sat_sim.parametric.models import digest
from .mode import MODEL_MODE

SCHEMA = 'marinesat.advanced-run.v1'
SCRUB_KEYS = frozenset({'presentation', 'camera', 'overlay', 'overlays', 'visual', 'visual_id', 'visual_ids', 'visual_asset',
                        'graph_position', 'graph_positions', 'position_px', 'plot_layout', 'run_id', 'timestamp_utc', 'render_frame',
                        'render_geometry', 'thumbnail', 'color', 'colour', 'estimator_display_label'})
LEGACY_NOTE = 'legacy scientific_fingerprint is PROJECT-ONLY (it ignores role overrides and the advanced spec); compare identities.advanced.fingerprint'

EFFECTIVE_SCHEMA = 'marinesat.effective-identity.v1'
EFFECTIVE_SCRUB_KEYS = SCRUB_KEYS | {'Visual Assets', 'Visual Vessel', 'Visual Ocean', 'note'}
RECORD_KEYS = ('wave_components', 'seeds', 'random_seeds', 'dt_s', 'time_step_s', 'solver')
EFFECTIVE, PHYSICS_ONLY, NOT_RECOVERABLE = 'EFFECTIVE', 'PHYSICS_ONLY', 'NOT_RECOVERABLE'
EFFECTIVE_LABEL = 'EFFECTIVE IDENTITY — DERIVED FROM SEALED RECORD (post-hoc)'
PHYSICS_ONLY_LABEL = 'PHYSICS IDENTITY ONLY'
NOT_RECOVERABLE_LABEL = 'PROJECT-ONLY — NOT RECOVERABLE'
EQUAL, DIFFERENT = 'EQUAL', 'DIFFERENT'
PHYSICS_EQUAL, PHYSICS_DIFFERENT = 'EQUAL (PHYSICS IDENTITY ONLY)', 'DIFFERENT (PHYSICS IDENTITY ONLY)'
NOT_COMPARABLE, NOT_RECOVERED = 'NOT COMPARABLE (schema)', 'NOT RECOVERABLE'
COMPARISON_SCHEMA = 'marinesat.identity-comparison.v2'
DIFFERENT_DURATION, PHYSICS_DIFFERENT_DURATION = 'DIFFERENT DURATION', 'DIFFERENT DURATION (PHYSICS IDENTITY ONLY)'
NOT_THE_SAME = frozenset({DIFFERENT, PHYSICS_DIFFERENT, NOT_COMPARABLE, DIFFERENT_DURATION, PHYSICS_DIFFERENT_DURATION})
_BROKEN_RECORD = (AttributeError, OverflowError, RecursionError, TypeError, ValueError)


def _jsonable(value):
    if isinstance(value, dict):
        return {str(k): _jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(v) for v in value]
    if isinstance(value, np.ndarray):
        return _jsonable(value.tolist())
    if isinstance(value, np.bool_):
        return bool(value)
    if isinstance(value, np.integer):
        return int(value)
    if isinstance(value, np.floating):
        return float(value)
    if hasattr(value, 'model_dump'):
        return _jsonable(value.model_dump(mode='json'))
    return value


def scrub(value, keys=SCRUB_KEYS):
    """Remove presentation-only keys (recursively). Physical keys are never removed."""
    if isinstance(value, dict):
        return {k: scrub(v, keys) for k, v in value.items() if k not in keys}
    if isinstance(value, list):
        return [scrub(v, keys) for v in value]
    return value


def payload(config, scenario, resolved, base_physics_identity=None):
    hooks = getattr(scenario, '_advanced_hooks', None)
    motion = getattr(scenario, 'motion', None)
    hydro_dt = float(np.diff(motion.trajectory.time[:2])[0]) if motion is not None and hasattr(motion, 'trajectory') else None
    base = config.physics_identity if config is not None else base_physics_identity
    return dict(schema=SCHEMA, model_mode=MODEL_MODE, base_physics_identity=base if base is not None else 'UNAVAILABLE',
                effective=scrub(_jsonable(scenario.configuration())), advanced=_jsonable(resolved.canonical()),
                hooks=dict(estimator=getattr(hooks, 'estimator_label', None), controller=getattr(hooks, 'controller_label', None)),
                solver=dict(dt_s=resolved.dt_s, hydro_dt_s=hydro_dt, engine=resolved.engine, substeps=resolved.substeps,
                            contract='advanced-numerics-v1'))


def advanced_identity(config, scenario, resolved, base_physics_identity=None):
    return dict(fingerprint=digest(payload(config, scenario, resolved, base_physics_identity)), payload_schema=SCHEMA, note=LEGACY_NOTE)


def model_mode(metadata):
    """Mode of a run record; records written before ADVANCED mode existed are HISTORICAL."""
    return (metadata or {}).get('model_mode', 'HISTORICAL')


def _floats(value):
    if isinstance(value, dict):
        return {k: _floats(v) for k, v in value.items()}
    if isinstance(value, list):
        return [_floats(v) for v in value]
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return float(value) + 0.                                               # + 0. turns -0.0 into 0.0
    return value


def _record(metadata):
    """Identity inputs of a record in their one canonical spelling; None without a usable configuration block."""
    if not isinstance(metadata, dict) or not isinstance(metadata.get('configuration'), dict):
        return None
    body = {key: metadata[key] for key in ('configuration', *RECORD_KEYS) if key in metadata}
    body = _floats(scrub(_jsonable(body), EFFECTIVE_SCRUB_KEYS))
    return body if body['configuration'] else None


def _effective(metadata):
    """(value, sorted key set), or (None, None) for a record that has no usable block or is broken."""
    try:
        body = _record(metadata)
        if body is None:
            return None, None
        keys = set(body)
        for name, block in body['configuration'].items():
            keys.add(f'configuration.{name}')
            if isinstance(block, dict):
                keys.update(f'configuration.{name}.{key}' for key in block)
        return digest(dict(schema=EFFECTIVE_SCHEMA, record=body)), sorted(keys)
    except _BROKEN_RECORD:
        return None, None


def effective_identity(metadata):
    """{value, label, status} of a stored run record. Pure: it reads only the dict it is given and never raises on a broken one."""
    value = _effective(metadata)[0]
    if value is not None:
        return dict(value=value, label=EFFECTIVE_LABEL, status=EFFECTIVE)
    identities = metadata.get('identities') if isinstance(metadata, dict) else None
    physics = identities.get('physics_identity') if isinstance(identities, dict) else None
    if isinstance(physics, str) and physics:
        return dict(value=physics, label=PHYSICS_ONLY_LABEL, status=PHYSICS_ONLY)
    return dict(value=None, label=NOT_RECOVERABLE_LABEL, status=NOT_RECOVERABLE)


def identity_schema(metadata):
    """Sorted key set the identity covers (two levels of configuration); [] unless the record has an EFFECTIVE identity."""
    return _effective(metadata)[1] or []


def _duration(metadata):
    value = metadata.get('duration_s') if isinstance(metadata, dict) else None
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value):
        return None
    return float(value) + 0.


def _comparison(verdict, durations):
    """identity-comparison.v2: an equal identity over runs of different length reads DIFFERENT DURATION."""
    if durations[0] == durations[1]:
        return verdict
    return {EQUAL: DIFFERENT_DURATION, PHYSICS_EQUAL: PHYSICS_DIFFERENT_DURATION}.get(verdict, verdict)


def compare_effective_identity(left, right):
    """verdict: EQUAL | DIFFERENT | NOT COMPARABLE (schema) | NOT RECOVERABLE, or the two (PHYSICS IDENTITY ONLY) forms. No value is
    compared across key sets or across identity kinds. Equal identities with different durations stay EQUAL, with a note.
    comparison (identity-comparison.v2): the verdict, with DIFFERENT DURATION in place of an equal identity over runs of different length."""
    a, b = effective_identity(left), effective_identity(right)
    keys_a, keys_b = set(identity_schema(left)), set(identity_schema(right))
    note = None
    if NOT_RECOVERABLE in (a['status'], b['status']):
        verdict = NOT_RECOVERED
    elif a['status'] != b['status'] or keys_a != keys_b:
        verdict = NOT_COMPARABLE
    elif a['status'] == PHYSICS_ONLY:
        verdict = PHYSICS_EQUAL if a['value'] == b['value'] else PHYSICS_DIFFERENT
    else:
        verdict = EQUAL if a['value'] == b['value'] else DIFFERENT
        durations = [m.get('duration_s') for m in (left, right)]
        if verdict == EQUAL and durations[0] != durations[1]:
            note = f'run lengths differ: {durations[0]} s vs {durations[1]} s (duration_s is not part of this identity)'
    durations = (_duration(left), _duration(right))
    return dict(verdict=verdict, baseline=a, candidate=b, only_in_baseline=sorted(keys_a - keys_b), only_in_candidate=sorted(keys_b - keys_a),
                note=note, comparison=_comparison(verdict, durations), comparison_schema=COMPARISON_SCHEMA,
                durations=dict(baseline=durations[0], candidate=durations[1]))

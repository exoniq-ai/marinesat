"""ADVANCED-aware stored-run comparison and run report (red-team round 2, D3). Non-core, Qt-free.

The core functions engineering/report.compare_stored_runs and write_run_report (PROTECTED, not edited) compare only the
legacy PROJECT-ONLY scientific_fingerprint and the identity envelope; both ignore the ADVANCED spec, so HISTORICAL vs
ADVANCED, AIDED_CF vs GROUND_TRUTH_DIAGNOSTIC or ε 0.1 vs 0.3 were displayed as "Fingerprints equal: True" with "No component
parameter/definition differences". This module wraps them:

* run_summary(metadata)            model_mode, estimator (kind, label, ε, GT flag), per-axis controller / drivetrain,
                                   advanced fingerprint (identities.advanced.fingerprint) — read from the record only.
* compare_stored_runs(a, b)        core result + 'advanced_comparison' (differences per field, advanced fingerprints) and
                                   'experiments_equal' (legacy fingerprint AND model_mode AND advanced fingerprint AND estimator /
                                   controller fields equal). The core keys are kept unchanged (no core value is altered).
                                   + 'effective_identity' (fingerprint.compare_effective_identity). A DIFFERENT or NOT COMPARABLE
                                   identity makes experiments_equal False; NOT RECOVERABLE leaves it to the fields above. The run
                                   comparison is its identity-comparison.v2 field: an equal identity over runs of different length
                                   reads DIFFERENT DURATION and is not an equal experiment (G-051).
* comparison_text(diff)            the text the GUI shows (never "no differences" when the ADVANCED configuration differs).
* write_run_report(folder)         core report.md; for an ADVANCED record an ADVANCED section is APPENDED. A HISTORICAL record
                                   (no model_mode key) gets the core report byte-identical (nothing appended).
* stored_identity(folder)          effective identity of a run folder; an unreadable or corrupt metadata.json is NOT RECOVERABLE.
* identity_index(root)             effective identity of every metadata.json under root. Reads only: writing the index is the
                                   caller's job (examples/historical_identity_index.py), outside the sealed run folders.

No constants. Labels only. SOFTWARE-VERIFIED, NOT PHYSICALLY VALIDATED.
"""
from __future__ import annotations

import json
import math
import os
from collections import Counter, defaultdict
from datetime import datetime, timezone
from pathlib import Path

from .fingerprint import (EFFECTIVE, EFFECTIVE_SCHEMA, NOT_RECOVERABLE, NOT_THE_SAME, PHYSICS_ONLY, compare_effective_identity, effective_identity,
                          identity_schema)
from .fingerprint import model_mode as _model_mode
from marine_sat_sim.parametric.models import digest

HISTORICAL = 'HISTORICAL'
HIST_ESTIMATOR = 'HISTORICAL_CF (core IMU complementary filter)'
HIST_CONTROLLER = 'HISTORICAL_PID (control/pid.py, unmodified)'
HIST_DRIVE = 'HISTORICAL BINDING (project drive)'
NO_ADV_FP = 'NONE (HISTORICAL record: no ADVANCED identity)'
LEGACY_FP_LABEL = 'legacy scientific fingerprint (PROJECT-ONLY: ignores model mode, estimator, controller and ADVANCED drivetrain)'
SECTION_TITLE = '## ADVANCED ENGINEERING MODE run identity'
FIELDS = ('model_mode', 'estimator_kind', 'estimator_label', 'accel_aid_error_fraction', 'estimator_is_ground_truth_diagnostic',
          'az_controller', 'el_controller', 'az_drivetrain', 'el_drivetrain', 'advanced_fingerprint')
METADATA_NAME = 'metadata.json'
INDEX_SCHEMA = 'marinesat.historical-identity-index.v1'


def _read(folder):
    return json.loads((Path(folder) / METADATA_NAME).read_text(encoding='utf-8'))


def _read_record(path):
    """The parsed file, or None when it cannot be read: a broken record is an identity status, not an exception."""
    try:
        return json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError, RecursionError, ValueError):
        return None


def stored_identity(folder):
    return effective_identity(_read_record(Path(folder) / METADATA_NAME))


def _controller_text(axis_block):
    c = (axis_block or {}).get('controller')
    if not c:
        return HIST_CONTROLLER
    parts = [str(c.get('kind', 'HISTORICAL_PID'))]
    if c.get('gains'):
        g = c['gains']; parts.append(f"gains USER kp {g.get('kp'):g} ki {g.get('ki'):g} kd {g.get('kd'):g} clamp [{g.get('lower'):g}, {g.get('upper'):g}]")
    elif c.get('design'):
        parts.append('DESIGNED FOR SELECTED DRIVE (design_axis)')
    else:
        parts.append('gains of the installed (historical) controller')
    if c.get('kind') == 'TRAVEL_AWARE_PID':
        parts.append(f"unwrap {c.get('az_unwrap')}, anti-windup {c.get('stop_aware_anti_windup')}")
    return ' · '.join(parts)


def _drivetrain_text(axis_block):
    b = axis_block or {}
    if b.get('fidelity', 'HISTORICAL BINDING') == 'HISTORICAL BINDING' and not b.get('motor'):
        return HIST_DRIVE
    motor = b.get('motor') or {}
    gear = b.get('gear') or {}
    mid = motor.get('record_id') or motor.get('id') or 'project motor'
    gid = gear.get('record_id') or gear.get('id') or 'project gear'
    ratio = gear.get('ratio')
    ratio = ratio.get('value') if isinstance(ratio, dict) else ratio
    return f"{mid} + {gid}" + (f" (i={ratio:g})" if isinstance(ratio, (int, float)) else '') + f" · fidelity {b.get('fidelity')} · {b.get('integrator')} · {b.get('drive_model')}"


def run_summary(metadata):
    """Scientific identity fields of a run record that the legacy fingerprint ignores."""
    m = metadata or {}
    mode = _model_mode(m)
    if mode == HISTORICAL or 'advanced' not in m:
        return dict(model_mode=mode, estimator_kind='HISTORICAL_CF', estimator_label=HIST_ESTIMATOR, accel_aid_error_fraction=None,
                    estimator_is_ground_truth_diagnostic=False, az_controller=HIST_CONTROLLER, el_controller=HIST_CONTROLLER,
                    az_drivetrain=HIST_DRIVE, el_drivetrain=HIST_DRIVE,
                    advanced_fingerprint=((m.get('identities') or {}).get('advanced') or {}).get('fingerprint') or NO_ADV_FP)
    adv = m.get('advanced') or {}
    res = adv.get('resolved') or {}
    est = res.get('estimator') or {}
    kind = est.get('kind', 'HISTORICAL_CF')
    axes = res.get('axes') or {}
    return dict(model_mode=mode, estimator_kind=kind, estimator_label=HIST_ESTIMATOR if kind == 'HISTORICAL_CF' else (adv.get('estimator_label') or kind),
                accel_aid_error_fraction=(est.get('accel_aid_error_fraction') if kind == 'AIDED_CF' and est.get('accel_aid') not in (None, 'NONE') else None),
                estimator_is_ground_truth_diagnostic=(kind == 'GROUND_TRUTH_DIAGNOSTIC'),
                az_controller=_controller_text(axes.get('az')), el_controller=_controller_text(axes.get('el')),
                az_drivetrain=_drivetrain_text(axes.get('az')), el_drivetrain=_drivetrain_text(axes.get('el')),
                advanced_fingerprint=((m.get('identities') or {}).get('advanced') or {}).get('fingerprint') or 'UNAVAILABLE (ADVANCED record without identity)')


def compare_summaries(left, right):
    a, b = run_summary(left), run_summary(right)
    diffs = [dict(field=f, baseline=a[f], candidate=b[f]) for f in FIELDS if a[f] != b[f]]
    return dict(baseline=a, candidate=b, differences=diffs, advanced_fingerprints_equal=a['advanced_fingerprint'] == b['advanced_fingerprint'])


def compare_stored_runs(baseline, candidate):
    """engineering.report.compare_stored_runs + the ADVANCED identity comparison (core keys unchanged)."""
    from marine_sat_sim.engineering.report import compare_stored_runs as core_compare
    diff = core_compare(baseline, candidate)
    left, right = _read(baseline), _read(candidate)
    adv = compare_summaries(left, right)
    identity = compare_effective_identity(left, right)
    diff['advanced_comparison'] = adv
    diff['effective_identity'] = identity
    diff['experiments_equal'] = bool(diff['fingerprints_equal']) and not adv['differences'] and _run_comparison(identity) not in NOT_THE_SAME
    return diff


def _run_comparison(identity):
    """identity-comparison.v2 reading (DIFFERENT DURATION for an equal identity over runs of different length); the v1 verdict for a diff
    written before the field existed."""
    return identity.get('comparison') or identity['verdict']


def _identity_lines(identity):
    comparison = _run_comparison(identity)
    lines = [f"EFFECTIVE IDENTITY: {comparison}"]
    if comparison != identity['verdict']:
        durations = identity.get('durations') or {}
        lines.append(f"  configuration identity ({EFFECTIVE_SCHEMA}): {identity['verdict']}; run length {durations.get('baseline')} s vs "
                     f"{durations.get('candidate')} s ({identity.get('comparison_schema')} compares duration_s)")
    for name, side in (('baseline ', identity['baseline']), ('candidate', identity['candidate'])):
        lines.append(f"  {name}: {side['label']} · {side['value'] or 'no value'}")
    for name, keys in (('baseline', identity['only_in_baseline']), ('candidate', identity['only_in_candidate'])):
        if keys:
            lines.append(f"  keys only in {name}: {', '.join(keys)}")
    if identity['note']:
        lines.append(f"  {identity['note']}")
    return lines + ['']


def comparison_text(diff):
    """Message-box text. The legacy fingerprint is labelled PROJECT-ONLY; ADVANCED differences are always listed."""
    from marine_sat_sim.components.bench import difference_text
    adv = diff.get('advanced_comparison') or {'differences': [], 'baseline': {}, 'candidate': {}}
    identity = diff.get('effective_identity')
    cd = diff['configuration_differences']
    if cd is None:
        head = 'Configuration snapshots unavailable'
    elif not cd and (adv['differences'] or (identity and _run_comparison(identity) in NOT_THE_SAME)):
        head = 'CONFIGURATION DIFFERENCES\nNo component parameter/definition differences in the PROJECT snapshot — but the run configuration DIFFERS (see RUN IDENTITY below).'
    else:
        head = difference_text(cd)
    lines = [head, '', 'RUN IDENTITY (model mode / estimator / controller / ADVANCED drivetrain / ADVANCED fingerprint)']
    if adv['differences']:
        lines.append('EXPERIMENTS DIFFER:')
        lines += [f"  {d['field']}: {d['baseline']} → {d['candidate']}" for d in adv['differences']]
    else:
        lines.append('  no difference in model mode, estimator, ε, controller, ADVANCED drivetrain or ADVANCED fingerprint')
    b = adv.get('baseline') or {}
    lines += [f"  baseline : {b.get('model_mode')} · {b.get('estimator_label')} · ADVANCED fingerprint {b.get('advanced_fingerprint')}",
              f"  candidate: {(adv.get('candidate') or {}).get('model_mode')} · {(adv.get('candidate') or {}).get('estimator_label')} · "
              f"ADVANCED fingerprint {(adv.get('candidate') or {}).get('advanced_fingerprint')}", '']
    lines += _identity_lines(identity) if identity else []
    lines += [f'Baseline {diff["baseline_run_id"]}\nCandidate {diff["candidate_run_id"]}',
              f'Experiments equal (legacy fingerprint AND run identity): {diff.get("experiments_equal", diff["fingerprints_equal"])}',
              f'Legacy fingerprints equal: {diff["fingerprints_equal"]} — {LEGACY_FP_LABEL}',
              f'RMS pointing difference: {diff["rms_pointing_error_difference_deg"]:.4f} deg',
              f'Max |error| difference: {diff["max_pointing_error_difference_deg"]:.4f} deg',
              'No winner score is computed.']
    return '\n'.join(lines)


def advanced_report_section(metadata):
    s = run_summary(metadata)
    eps = s['accel_aid_error_fraction']
    lines = ['', SECTION_TITLE, '',
             f"- Model mode: {s['model_mode']}",
             f"- Estimator: {s['estimator_label']}",
             f"- Acceleration-aid error ε: {eps:g} (ASSUMED AID ERROR — ideal truth-derived aid with a pure scale error; not a product spec)" if eps is not None
             else '- Acceleration-aid error ε: not applicable',
             f"- Ground-truth diagnostic estimator: {'YES — DIAGNOSTIC ONLY, NOT A SENSOR' if s['estimator_is_ground_truth_diagnostic'] else 'no'}",
             f"- AZ controller: {s['az_controller']}", f"- EL controller: {s['el_controller']}",
             f"- AZ drivetrain: {s['az_drivetrain']}", f"- EL drivetrain: {s['el_drivetrain']}",
             f"- ADVANCED fingerprint (identities.advanced): {s['advanced_fingerprint']}",
             f'- Note: the legacy scientific fingerprint above is PROJECT-ONLY; it does not identify this ADVANCED experiment.']
    return '\n'.join(lines) + '\n'


def write_run_report(folder):
    """Core report.md; ADVANCED records get the ADVANCED section appended (HISTORICAL records: byte-identical core output)."""
    from marine_sat_sim.engineering.report import write_run_report as core_write
    path = core_write(Path(folder))
    metadata = _read(folder)
    if 'model_mode' in metadata and _model_mode(metadata) != HISTORICAL:
        with open(path, 'a', encoding='utf-8') as fh:
            fh.write(advanced_report_section(metadata))
    return path


def _index_entry(root, path):
    metadata = _read_record(path)
    info = metadata if isinstance(metadata, dict) else {}
    text = {key: info[key] if isinstance(info.get(key), str) else None for key in ('run_id', 'run_state', 'scientific_fingerprint')}
    duration = info.get('duration_s')
    keys = identity_schema(metadata)
    return dict(effective_identity(metadata), path=path.relative_to(root).as_posix(), run_id=text['run_id'], run_state=text['run_state'],
                legacy_fingerprint=text['scientific_fingerprint'], readable=metadata is not None, schema=digest(keys) if keys else None,
                duration_s=duration if isinstance(duration, (int, float)) and not isinstance(duration, bool) and math.isfinite(duration) else None)


def identity_index(root):
    """Index dict of every metadata.json under root. Reads only. A folder the OS refuses is skipped and counted, never fatal."""
    root = Path(root)
    denied, other = [], []
    records = []

    def refused(error):
        (denied if isinstance(error, PermissionError) else other).append(os.path.relpath(error.filename or root, root).replace(os.sep, '/'))

    for folder, directories, files in os.walk(root, onerror=refused):
        directories.sort()
        if METADATA_NAME in files:
            records.append(_index_entry(root, Path(folder) / METADATA_NAME))
    behind_legacy = defaultdict(set)
    for record in records:
        if record['legacy_fingerprint'] and record['status'] == EFFECTIVE:    # a physics identity is another kind of value, not a hidden difference
            behind_legacy[record['legacy_fingerprint']].add(record['value'])
    statuses = Counter(record['status'] for record in records)
    return dict(schema=INDEX_SCHEMA, generated_utc=datetime.now(timezone.utc).isoformat(), root=root.as_posix(),
                counts=dict({status: statuses[status] for status in (EFFECTIVE, PHYSICS_ONLY, NOT_RECOVERABLE)}, records=len(records),
                            unreadable_metadata=sum(not record['readable'] for record in records), denied_directories=len(denied),
                            other_skipped_directories=len(other),
                            legacy_values_hiding_several_identities=sum(len(values) > 1 for values in behind_legacy.values())),
                denied_directories=sorted(denied), other_skipped_directories=sorted(other), records=records)

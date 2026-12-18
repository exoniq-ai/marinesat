"""RUN VERDICT — what a finished run did against the requirement captured at RUN. Qt-free and read-only.

The HUD lock state is INSTANT: it judges the last sample. A run that ends inside the tolerance reads as a lock even when most of it
was outside (14 m/s, 0.25°: last sample 0.14°, 6.5 % within). evaluate() judges the recorded run instead.

It defines NO criterion of its own. MET, the tracking window (t >= drive_design.demand.SETTLE_S, an ASSUMED start-up window), the
fraction within, the primary limit and the limiting axis are the ones of drive_design.experiment.tracking_verdict, the DRIVE DESIGN
headline: pointing error <= requirement on EVERY sample of the window.

Window. Before any requirement claim the window itself must exist (WINDOW_RULE, ASSUMED): End <= settle window -> NOT_EVALUATED; window
(End - settle) shorter than the sea peak period Tp of the manifest -> NOT_EVALUATED, WINDOW SHORTER THAN Tp, because it has not seen one wave
period (the same configuration read MET at 0.02 s and NOT MET at 0.5 s). No recorded Tp: the settle rule alone. End is the manifest's duration,
without one the last sample. A MET line always names its window. The rows of a recorded run (policy run_state given: every run that really happened) that
end before the settle window have no window either, whatever End the manifest asked for: only a caller without a run may use the fallback of
tracking_verdict. demand_problem() applies the same rules to a demand: a run that stopped early or has no window to judge sizes nothing.

Reason. A recorded limit keeps priority (the verdict's own order). When no limit explains the loss, the window is split by measured
geometry, with no threshold of its own: command_error = angle between the true target LOS and the LOS the controller was commanded
to; servo_error = angle between that commanded LOS and the antenna LOS. Both are true 3-D angles of the recorded az/el columns (the
true-target-to-antenna angle of the same formula reproduces pointing_error_deg). The source that names the reason is the larger RMS on the
samples of the window ABOVE the requirement: a whole-window RMS is dominated by samples that are inside the tolerance (14 m/s, 2 deg: all
237 exceeding samples are servo error at the start-up edge while the window reads command > servo). The text carries the whole-window numbers
when both agree, both pairs when they do not; `decomposition` and detail_text always hold both. No sample above the requirement: no diagnosis.
Equal, missing or non-finite columns leave it NOT ATTRIBUTED: never a guess. Nothing here changes a run.

  evaluate(rows, manifest, policy=None) -> dict    status MET | NOT_MET | NOT_DEFINED | NOT_EVALUATED, numbers, reason, next step
  result_line(result, ...) / detail_text(result)   display text
  merged_verdict(verdict, result)                  a tracking_verdict dict carrying this reason: DRIVE DESIGN shows the same diagnosis
  requirement_record(deg)                          manifest-shaped requirement for a caller holding a value and no manifest

The requirement is the manifest's (value at RUN), never the project's current value. rms_deg / p95_deg / max_deg use the same window
as MET; `full_run` repeats them including start-up and is labelled, so neither reading is mistaken for the other.

A run the historical solver cannot resolve (run_manifest.numerically_invalid) is no evidence: NOT EVALUATED, whatever its samples say, the numbers kept and labelled
INVALID SOLUTION (also with no requirement), and NEXT is what evaluates it: ADVANCED mode from a HISTORICAL run, a motor selection on the axis from an ADVANCED run, which
is in that mode already and kept the historical binding on that axis. The run itself and its fingerprint do not change. stored_result applies this to a result sealed
before the rule existed.

Fail closed: a sample without a finite pointing error, a missing record or a run that did not reach its end can never read MET
(tracking_verdict alone would count them as in tolerance: its column reader maps a missing value to 0 and NaN compares False).
A violation inside a partial run stays NOT_MET; only the positive claim needs the whole run.

Diagnostic runs (run_manifest.diagnostic_label, or the row flag estimator_is_ground_truth_diagnostic) carry DIAGNOSTIC_TEXT on every line: their
attitude is not a sensor's, so a MET of such a run is no sensor result (amber on the strip and the HUD).

Failure class (application/failure_class, DESIGN §4). A GATE with evidence in the window refuses MET whatever the pointing samples say: a
non-finite row or an unsolved MPC tick (NUMERICALLY LIMITED) and a wind outside the model validity (MODEL-VALIDITY LIMITED) read NOT EVALUATED;
KINEMATICALLY UNREACHABLE, SPEED-LIMITED and CONTINUOUS-TORQUE-LIMITED (THERMAL PROXY) read NOT MET, with the gate's NEXT. The class goes in
the extra key `failure_class`, carried only by a Controller Lab run that did not meet its requirement or a run with gate evidence (as
`research_aid` and `numerically_invalid`): every other result and its next_step are unchanged. shown_next_step() is the NEXT every surface shows:
the class's step where the verdict's would be FIND SUITABLE DRIVE and the drive is not the established cause. stored_result(record, result, rows)
applies the gates to a MET sealed before they existed, when the rows of that run are at hand.

Display (G-011 on every run). display_result(result, rows, record) is what the surfaces show; the stored result and its seal never change. With the rows
of the run: a NOT MET whose next_step is FIND SUITABLE DRIVE and whose loss is servo error with no actuator majority (or a gate) carries the class,
marked DISPLAY_ONLY, so NEXT reads RUN IDEAL UPPER BOUND (CONTROL-LIMITED / ACTUATOR AUTHORITY with a partner) instead of FIND; an actuator majority
(TRAVEL, PEAK-TORQUE, CURRENT, VOLTAGE) keeps FIND. A MET is judged by the gates. Without rows, an ADVANCED MET sealed before the gates existed (no
`violation_check`; every ADVANCED MET evaluated now carries it) is shown with SEALED_UNCHECKED, never as a bare MET.

policy   settle_s   tracking window start, default SETTLE_S
         run_state  state of the run, default COMPLETED; given = these rows are a recorded run

CONSTANTS: none physical. The only numbers are the default window (imported) and the percentile of the reported p95. WINDOW_RULE sets no number
of its own: it compares the window with the Tp of the manifest.
"""
from __future__ import annotations

import numpy as np

from marine_sat_sim.application import failure_class as fc
from marine_sat_sim.application.run_manifest import DEFINED, NOT_DEFINED_LABEL, NOT_RECORDED, diagnostic_label, numerically_invalid, requirement_label, research_aid_label
from marine_sat_sim.drive_design.demand import SETTLE_S
from marine_sat_sim.drive_design.experiment import met_rule_text, tracking_verdict

MET, NOT_MET, NOT_DEFINED, NOT_EVALUATED = 'MET', 'NOT_MET', 'NOT_DEFINED', 'NOT_EVALUATED'
COMPLETED = 'COMPLETED'
LOSS_PREFIX = 'POINTING LOSS — '
FIND_DRIVE = 'FIND SUITABLE DRIVE'
SET_REQUIREMENT = 'SET POINTING REQUIREMENT'
RUN_TO_END = 'RUN TO THE END'
RUN_LONGER = 'RUN LONGER'
WINDOW_SHORTER = 'WINDOW SHORTER THAN Tp'
NO_WINDOW = 'NO TRACKING WINDOW'
WINDOW_RULE = ('WINDOW RULE (ASSUMED): End ≤ settle window, or tracking window (End − settle) shorter than the sea peak period Tp of the manifest: '
               'NOT EVALUATED, no requirement claim. No Tp recorded: the settle rule alone')
DIAGNOSTIC_TEXT = 'DIAGNOSTIC — NOT A SENSOR'
REVIEW_ESTIMATOR = 'REVIEW ATTITUDE ESTIMATOR'
REVIEW_VISIBILITY = 'REVIEW TARGET VISIBILITY'
NO_BETTER_DRIVE = 'NO BETTER DRIVE IN THE LIBRARY'
ANALYSE_RUN = 'ANALYSE LAST RUN'
EVALUATE_ADVANCED = 'EVALUATE IN ADVANCED MODE'
SELECT_AXIS_MOTOR = 'SELECT A MOTOR FOR THE AXIS IN ADVANCED'
NUMERICALLY_INVALID = 'NUMERICALLY INVALID'
INVALID_SOLUTION = 'INVALID SOLUTION'
NEXT_BY_PRIMARY = dict(estimator=REVIEW_ESTIMATOR, visibility=REVIEW_VISIBILITY)    # any other NOT_MET: DRIVE DESIGN
GEOMETRY_COLUMNS = ('target_azimuth_rad', 'target_elevation_rad', 'command_target_azimuth_rad', 'command_target_elevation_rad',
                    'antenna_azimuth_rad', 'antenna_elevation_rad')
IN_PROGRESS_STATES = ('RUNNING', 'PAUSED', 'CAPTURED')
TRANSIENT_LIMITS = dict(current='CURRENT LIMIT', voltage='VOLTAGE LIMIT', travel='TRAVEL LIMIT')
SHORT_RUN_S = 10.    # presentation only: below this run length the reason line names the tracking window it was judged in
VIOLATION_CHECKED = 'VIOLATION GATES CHECKED (application/failure_class, DESIGN §4)'     # key violation_check of an ADVANCED MET evaluated with the gates
SEALED_UNCHECKED = 'RESULT SEALED BEFORE VIOLATION CHECK — REPLAY TO RE-CHECK'
DISPLAY_ONLY = 'DISPLAY ONLY — class derived from the rows of the run; not part of its sealed result'
_NO_REQUIREMENT = 'NO REQUIREMENT — NOT EVALUATED'
_STATUS_TEXT = {MET: 'MET', NOT_MET: 'NOT MET'}


def _requirement_deg(manifest):
    data = manifest.to_dict() if hasattr(manifest, 'to_dict') else manifest
    return float(data['requirement']['deg'])


def _pointing_samples(rows):
    """(t, error) arrays, or None + reason when a sample has no finite time / pointing error."""
    if not rows:
        return None, 'NO RECORDED SAMPLES'
    try:
        t = np.array([float(r['time_s']) for r in rows], float)
        err = np.array([float(r['pointing_error_deg']) for r in rows], float)
    except (KeyError, TypeError, ValueError):
        return None, 'POINTING ERROR NOT RECORDED'
    if not (np.isfinite(t).all() and np.isfinite(err).all()):
        return None, 'NON-FINITE POINTING ERROR'
    return (t, err), None


def _statistics(values):
    return dict(rms_deg=float(np.sqrt(np.mean(np.square(values)))), p95_deg=float(np.percentile(values, 95)), max_deg=float(np.max(values)))


def _window(t, settle_s):
    """The tracking window of tracking_verdict, including its fall-back for a run shorter than the settle window."""
    window = t >= settle_s
    return window if window.any() else np.ones(len(t), bool)


def _los(az, el):
    return np.stack((np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el)), axis=1)


def _angle_deg(a, b):
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(a, b), axis=1), np.sum(a*b, axis=1)))


def _rms(values):
    return float(np.sqrt(np.mean(np.square(values))))


def _error_block(values, total):
    rms = _rms(values)
    return dict(rms_deg=rms, p95_deg=float(np.percentile(values, 95)), share=rms**2/total if total > 0 else None)


def _exceeding(command, servo, err, requirement_deg):
    """RMS of both errors on the window samples above the requirement; None when no sample is above it."""
    if err is None or not requirement_deg:
        return None
    above = err > requirement_deg
    if not above.any():
        return None
    return dict(samples=int(above.sum()), command_rms_deg=_rms(command[above]), servo_rms_deg=_rms(servo[above]))


def decompose(rows, t, settle_s, err=None, requirement_deg=None):
    """command / servo error of the tracking window: RMS, P95, share of the summed squared RMS, and `exceeding`, their RMS on the samples above the
    requirement. `dominant` comes from those samples: none above it, no diagnosis. None without complete finite columns."""
    try:
        c = {key: np.array([float(r[key]) for r in rows], float) for key in GEOMETRY_COLUMNS}
    except (KeyError, TypeError, ValueError):
        return None
    if not all(np.isfinite(v).all() for v in c.values()):
        return None
    window = _window(t, settle_s)
    command_los = _los(c['command_target_azimuth_rad'], c['command_target_elevation_rad'])
    command = _angle_deg(_los(c['target_azimuth_rad'], c['target_elevation_rad']), command_los)[window]
    servo = _angle_deg(command_los, _los(c['antenna_azimuth_rad'], c['antenna_elevation_rad']))[window]
    total = float(np.mean(np.square(command)) + np.mean(np.square(servo)))
    blocks = dict(command=_error_block(command, total), servo=_error_block(servo, total))
    over = _exceeding(command, servo, None if err is None else err[window], requirement_deg)
    first, second = (over['command_rms_deg'], over['servo_rms_deg']) if over else (0., 0.)
    return dict(blocks, exceeding=over, dominant='command' if first > second else 'servo' if second > first else None)


def _ground_truth_run(rows):
    return any(float(r.get('estimator_is_ground_truth_diagnostic') or 0.) > 0 for r in rows)


def _diagnostic(manifest, rows):
    """Label of a run whose attitude is not a sensor's, else None."""
    return diagnostic_label(manifest) or (f'GROUND_TRUTH_DIAGNOSTIC — {DIAGNOSTIC_TEXT}' if _ground_truth_run(rows) else None)


def _attribution(parts, ground_truth):
    """(reason, next step) of the source dominant on the samples above the requirement. The ground-truth diagnostic has no estimator error to review.
    The numbers are the whole-window RMS while it agrees with those samples; where it does not, both pairs, or the text would contradict itself."""
    command, servo, over = parts['command']['rms_deg'], parts['servo']['rms_deg'], parts['exceeding']
    window_source = 'command' if command > servo else 'servo' if servo > command else None
    if window_source == parts['dominant']:
        where, tail = (command, servo), ''
    else:
        where = over['command_rms_deg'], over['servo_rms_deg']
        tail = f" ON {over['samples']} EXCEEDING SAMPLES (WINDOW RMS COMMAND {command:.2f}° / SERVO {servo:.2f}°)"
    if parts['dominant'] == 'servo':
        return f'SERVO ERROR {where[1]:.2f}° > COMMAND ERROR {where[0]:.2f}°{tail} (SERVO TRACKING ERROR)', FIND_DRIVE
    label, step = ('GROUND-TRUTH ATTITUDE RUN', ANALYSE_RUN) if ground_truth else ('ESTIMATOR-DRIVEN COMMAND', REVIEW_ESTIMATOR)
    return f'COMMAND ERROR {where[0]:.2f}° > SERVO ERROR {where[1]:.2f}°{tail} ({label})', step


def _transient(verdict, t, err, rows):
    """The first recorded limit, when it did not become the run's primary limit and the error peak follows it. Evidence only."""
    first = verdict['first_limit_event']
    if first is None or verdict['primary'] is not None or first['kind'] not in TRANSIENT_LIMITS:
        return None
    peak = int(np.argmax(err))
    if float(t[peak]) < first['t']:
        return None
    wind = any(float(r.get('wind_speed_mps') or 0.) > 0 for r in rows)
    return (f"{'WIND-ONSET' if wind else 'START-UP'} TRANSIENT: {TRANSIENT_LIMITS[first['kind']]} @{first['t']:.2f} s, "
            f'PEAK {float(err[peak]):.2f}° @{float(t[peak]):.2f} s')


def _base(label, status, run_state, settle_s):
    return dict(requirement_label=label, status=status, fraction_within=None, rms_deg=None, p95_deg=None, max_deg=None, first_exceed_t=None,
                primary_reason=None, limiting_axis=None, next_step=None, run_state=run_state, partial=run_state != COMPLETED, settle_s=float(settle_s),
                engineering_reason=None, last_sample_deg=None, samples=0, full_run=None, decomposition=None, transient=None, window_s=None,
                met_rule=met_rule_text(settle_s), window_rule=WINDOW_RULE, diagnostic=None)


def _short(reason):
    """'ACTUATOR SATURATION → TRAVEL LIMIT' | 'ESTIMATOR ERROR' | 'NOT ATTRIBUTED' from the verdict's own evidence text."""
    return (reason or '').removeprefix(LOSS_PREFIX).split(' (')[0] or None


def _environment_number(manifest, *path):
    value = manifest.to_dict() if hasattr(manifest, 'to_dict') else manifest
    for key in ('environment',) + path:
        value = value.get(key) if isinstance(value, dict) else None
    return None if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) else float(value)


def _window_refusal(t, manifest, settle_s):
    """Why this run has no window to judge (WINDOW_RULE): the reason, and whether any window exists. None = it has one."""
    end = _environment_number(manifest, 'duration_s') or float(t[-1])
    if end <= settle_s:
        return f'{NO_WINDOW} (END {end:g} s ≤ START-UP WINDOW {settle_s:g} s)', False
    tp = _environment_number(manifest, 'sea', 'tp_s')
    if tp and end - settle_s < tp:
        return f'{WINDOW_SHORTER} (WINDOW {end - settle_s:.3g} s < Tp {tp:g} s, ASSUMED RULE)', True
    return None


def _unsettled(t, settle_s):
    return f'{NO_WINDOW} (LAST SAMPLE {float(t[-1]):.3g} s < START-UP WINDOW {settle_s:g} s)'


def in_progress_text(state):
    return 'RUN PAUSED, NOT FINISHED' if state == 'PAUSED' else 'RUN IN PROGRESS, NOT FINISHED'


def invalid_next_step(manifest):
    """What evaluates a run the historical solver did not resolve: the mode, or in that mode the axis that kept the historical binding."""
    data = manifest.to_dict() if hasattr(manifest, 'to_dict') else manifest
    return SELECT_AXIS_MOTOR if isinstance(data, dict) and data.get('model_mode') == 'ADVANCED' else EVALUATE_ADVANCED


def demand_problem(result, rows, manifest, settle_s=SETTLE_S):
    """Why the samples of this run stand for no demand: a solution that is no evidence, a run that did not reach its end, or one the window rule does not
    accept. None = they can."""
    invalid = numerically_invalid(manifest)
    if invalid:
        return invalid
    state = (result or {}).get('run_state')
    if state and state != COMPLETED:
        return in_progress_text(state) if state in IN_PROGRESS_STATES else f'RUN {state} BEFORE ITS END'
    samples, problem = _pointing_samples(rows)
    if problem:
        return problem
    t, _ = samples
    if not (t >= settle_s).any():
        return _unsettled(t, settle_s)
    refusal = _window_refusal(t, manifest, settle_s)
    return refusal[0] if refusal else None


def evaluate(rows, manifest, policy=None):
    policy = dict(policy or {})
    settle_s = float(policy.get('settle_s', SETTLE_S))
    run_state = policy.get('run_state') or COMPLETED
    label = requirement_label(manifest)
    requirement = None if label in (NOT_RECORDED, NOT_DEFINED_LABEL) else _requirement_deg(manifest)
    result = _base(label, NOT_EVALUATED, run_state, settle_s)
    if research_aid_label(manifest):
        result['research_aid'] = research_aid_label(manifest)         # only a run with the simulated sensor aid carries the key: other results are unchanged
    invalid = numerically_invalid(manifest)
    if invalid:
        result['numerically_invalid'] = invalid                       # same: only such a run carries the key
    samples, problem = _pointing_samples(rows)
    if label == NOT_RECORDED:
        problem = NOT_RECORDED + ' (no run manifest)'
    if samples is not None:
        t, err = samples
        window = _window(t, settle_s)
        result.update(_statistics(err[window]), samples=len(rows), last_sample_deg=float(err[-1]), full_run=_statistics(err),
                      window_s=[float(settle_s) if (t >= settle_s).any() else float(t[0]), float(t[-1])],
                      decomposition=decompose(rows, t, settle_s, err, requirement), diagnostic=_diagnostic(manifest, rows))
    if problem:
        return dict(result, primary_reason=problem)
    if label == NOT_DEFINED_LABEL:
        # no requirement, no MET rule on any surface or record; a requirement would not make an invalid solution evaluable, so it is not the next step
        return dict(result, status=NOT_DEFINED, next_step=invalid_next_step(manifest) if invalid else SET_REQUIREMENT, met_rule=None, window_rule=None)
    if invalid:
        step = invalid_next_step(manifest)
        return dict(result, primary_reason=invalid, next_step=step, failure_class=fc.gate((), settle_s, invalid, step))
    refusal = (_unsettled(t, settle_s), False) if 'run_state' in policy and not (t >= settle_s).any() else _window_refusal(t, manifest, settle_s)
    if refusal is not None:
        reason, has_window = refusal
        numbers = {} if has_window else dict(rms_deg=None, p95_deg=None, max_deg=None, window_s=None, decomposition=None)
        return dict(result, **numbers, primary_reason=reason, next_step=RUN_LONGER)
    gate = fc.gate(rows, settle_s)          # one sample in the window refuses MET (DESIGN §4); NUMERIC / MODEL-VALIDITY: no claim at all
    if gate is not None and gate['verdict'] == NOT_EVALUATED:
        return dict(result, primary_reason=gate['reason'], next_step=gate['next_step'], failure_class=gate)
    verdict = tracking_verdict(rows, {}, requirement, settle_s)
    result.update(fraction_within=verdict['fraction_within'], engineering_reason=verdict['engineering_reason'],
                  transient=_transient(verdict, t, err, rows))
    result['full_run'] = dict(result['full_run'], fraction_within=float(np.mean(err <= requirement)))
    if verdict['met']:
        if gate is not None:           # every pointing sample within, and a recorded violation in the window: MET refused
            return dict(result, status=NOT_MET, primary_reason=gate['reason'], next_step=gate['next_step'], limiting_axis=gate['axis'],
                        failure_class=gate)
        if run_state != COMPLETED:     # no violation in the part that ran: says nothing about the part that did not
            text = in_progress_text(run_state) if run_state in IN_PROGRESS_STATES else f'RUN {run_state} BEFORE ITS END'
            return dict(result, primary_reason=f'{text} — NO MET CLAIM', next_step=RUN_TO_END)
        if _mode(manifest) == 'ADVANCED':  # only such a MET carries the key: a sealed ADVANCED MET without it predates the gates (display_result)
            return dict(result, status=MET, violation_check=VIOLATION_CHECKED)
        return dict(result, status=MET)
    exceeded = [event['t'] for event in verdict['events'] if event['kind'] == 'requirement']     # last = first one in the window
    reason, next_step = _short(verdict['engineering_reason']), NEXT_BY_PRIMARY.get(verdict['primary'], FIND_DRIVE)
    parts = result['decomposition']
    if verdict['primary'] is None and parts is not None and parts['dominant'] is not None:
        reason, next_step = _attribution(parts, _ground_truth_run(rows))
        result['engineering_reason'] = LOSS_PREFIX + reason
    out = dict(result, status=NOT_MET, first_exceed_t=exceeded[-1] if exceeded else None, primary_reason=reason,
               limiting_axis=verdict['limiting_axis'], next_step=next_step)
    if gate is not None:                   # the gate has precedence over the loss reason: its class and its NEXT
        out.update(next_step=gate['next_step'], failure_class=gate)
    elif fc.is_lab_run(manifest, rows):
        found = fc.classify(rows, requirement, settle_s, manifest=manifest, decomposition=parts, ground_truth=_ground_truth_run(rows),
                            partners=policy.get('partners'))
        if found is not None:
            out['failure_class'] = found
    return out


def requirement_record(deg):
    return dict(requirement=dict(deg=deg or None, status=DEFINED if deg else NOT_DEFINED))


def stored_result(record, result, rows=None):
    """A result sealed before the numerical rule existed keeps its seal, not its claim. rows = the samples of that run when they are at hand
    (replay, report): a MET sealed before the failure-class gates existed is judged by them too (fail closed: unreadable rows change nothing)."""
    if not isinstance(result, dict) or result.get('status') not in _STATUS_TEXT:
        return result
    invalid = numerically_invalid(record)
    if invalid:
        return dict(result, status=NOT_EVALUATED, primary_reason=invalid, next_step=invalid_next_step(record), numerically_invalid=invalid, fraction_within=None,
                    first_exceed_t=None, limiting_axis=None, engineering_reason=None)
    return gated_result(result, rows)


def gated_result(result, rows):
    """A MET judged by the failure-class gates on the rows of its run (a result sealed before the gates existed); any other result, or no
    readable rows, unchanged."""
    if not rows or not isinstance(result, dict) or result.get('status') != MET or 'failure_class' in result:
        return result
    try:
        gate = fc.gate(rows, result.get('settle_s', SETTLE_S))
    except (AttributeError, KeyError, TypeError, ValueError, IndexError):
        return result
    if gate is None:
        return result
    sealed = dict(gate, reason=f"{gate['reason']} (RESULT SEALED BEFORE THE FAILURE-CLASS RULE)")
    status = NOT_EVALUATED if gate['verdict'] == NOT_EVALUATED else NOT_MET
    refused = dict(result, status=status, primary_reason=sealed['reason'], next_step=gate['next_step'], limiting_axis=gate['axis'], failure_class=sealed)
    return dict(refused, fraction_within=None, engineering_reason=None) if status == NOT_EVALUATED else refused


def _mode(record):
    data = record.to_dict() if hasattr(record, 'to_dict') else record
    return data.get('model_mode') if isinstance(data, dict) else None


def rows_needed(result, record):
    """True when display_result would read the rows of the run (callers read a results file only then)."""
    if not isinstance(result, dict) or 'failure_class' in result:
        return False
    if result.get('status') == MET:
        return _mode(record) == 'ADVANCED' and not result.get('violation_check')
    return result.get('status') == NOT_MET and result.get('next_step') == FIND_DRIVE


def partner_pending(result):
    """True when the result's class is a servo loss a partner run found later could still separate (display_result with `partners`)."""
    failure = (result or {}).get('failure_class') if isinstance(result, dict) else None
    return isinstance(failure, dict) and failure.get('name') == fc.SERVO_NOT_SEPARATED


PARTNER_LATER = 'DISPLAY ONLY — separated by an IDEAL_UPPER_BOUND run found after this result was sealed'
FROM_SPLIT = 'DISPLAY ONLY — from the stored error split; the rows of the run were not reachable'


def _servo_loss(result):
    """The stored result names servo error as the loss and no recorded limit (run_verdict._attribution)."""
    return str(result.get('primary_reason') or '').startswith('SERVO ERROR') and ((result.get('decomposition') or {}).get('dominant') == 'servo')


def display_result(result, rows, record=None, partners=None):
    """What every surface shows for a result (module docstring, Display). A copy when something is added, the same object otherwise; the stored result is
    never changed. rows = the samples of that run, None when they cannot be reached; record = its manifest (requirement, mode, partner identity);
    partners = IDEAL_UPPER_BOUND candidate records or a callable returning them (gui/run_gate.partners_for), read only for a servo loss."""
    if not isinstance(result, dict):
        return result
    failure = result.get('failure_class')
    if isinstance(failure, dict):                      # sealed with the run (a lab run): a partner that exists now still separates a servo loss
        later = fc.with_partner(failure, record, partners)
        return result if later is failure else dict(result, failure_class=dict(later, derived=PARTNER_LATER))
    if result.get('status') == MET:
        if rows:
            return gated_result(result, rows)
        return dict(result, seal_note=SEALED_UNCHECKED) if _mode(record) == 'ADVANCED' and not result.get('violation_check') else result
    if result.get('status') != NOT_MET or result.get('next_step') != FIND_DRIVE:
        return result
    label = requirement_label(record) if record is not None else NOT_RECORDED
    if label in (NOT_RECORDED, NOT_DEFINED_LABEL):
        return result
    if not rows:                                       # the stored split still names a servo loss: FIND is not offered for it either
        found = fc.servo_from_split(result.get('decomposition'), record, partners) if _servo_loss(result) else None
        return result if found is None else dict(result, failure_class=dict(found, derived=FROM_SPLIT))
    try:
        found = fc.classify(rows, _requirement_deg(record), result.get('settle_s', SETTLE_S), manifest=record, decomposition=result.get('decomposition'),
                            ground_truth=_ground_truth_run(rows), partners=partners)
    except (AttributeError, KeyError, TypeError, ValueError, IndexError):
        return result
    if found is None:
        return result
    unknown = found['name'] == fc.UNKNOWN and fc.records_evidence(rows)      # rows with evidence columns that name no cause: no drive is offered
    if not (found['kind'] == fc.GATE or found['name'] in fc.SERVO_CLASSES or unknown):     # an actuator majority keeps FIND SUITABLE DRIVE
        return result
    return dict(result, failure_class=dict(found, derived=DISPLAY_ONLY))


def shown_next_step(result):
    """The NEXT every surface shows. A failure class whose drive is not the established cause replaces FIND SUITABLE DRIVE by its own step (a servo
    loss: the step that can separate it now, failure_class.servo_next); any other result shows its next_step unchanged."""
    if not isinstance(result, dict):
        return None
    step, failure = result.get('next_step'), result.get('failure_class')
    if isinstance(failure, dict) and step == FIND_DRIVE and failure.get('drive_cause') is not True and fc.next_of(failure):
        return fc.next_of(failure)
    return step


def merged_verdict(verdict, result):
    """tracking_verdict dict carrying the run diagnosis, so no second reason is on screen. A limit-attributed verdict stays as it is. A run this module
    did not evaluate reads NOT EVALUATED there too: the panel verdict falls back to the whole run and would still say MET or NOT MET."""
    if not isinstance(result, dict):
        return verdict
    tagged = dict(verdict, headline=f"{verdict['headline']} · {DIAGNOSTIC_TEXT}") if result.get('diagnostic') and verdict.get('headline') else verdict
    if result.get('numerically_invalid') and result.get('status') != NOT_EVALUATED and tagged.get('headline'):
        tagged = dict(tagged, headline=f"{tagged['headline']} · {result['numerically_invalid']}")
    if result.get('status') == NOT_EVALUATED and verdict.get('met') is not None:
        state = 'TRACKING REQUIREMENT NOT EVALUATED'
        headline = tagged['headline'].replace(verdict['state'], f"{state} — {result.get('primary_reason') or NOT_RECORDED}", 1)
        if result.get('window_s') is None:             # no window: the fallback numbers of the verdict name a window that holds no sample
            headline = ' · '.join(part for part in headline.split(' · ') if not part.startswith('pointing error ≤ '))
        return dict(tagged, met=None, state=state, engineering_reason=None, headline=headline)
    failure = result.get('failure_class')
    if result.get('status') == NOT_MET and verdict.get('met') is True and isinstance(failure, dict):     # a gate refused the MET of the samples
        state = 'TRACKING REQUIREMENT NOT MET'
        headline = tagged['headline'].replace(verdict['state'], f"{state} — {result.get('primary_reason') or failure.get('reason')}", 1)
        return dict(tagged, met=False, state=state, engineering_reason=LOSS_PREFIX + failure.get('display', failure.get('name', '')), headline=headline,
                    primary_text=result.get('primary_reason'), failure_class=failure, why=[failure.get('reason')] + list(verdict.get('why') or []))
    if verdict.get('primary') is not None or verdict.get('met') is not False:
        return tagged
    reason, old = result.get('primary_reason'), verdict.get('primary_text')
    if result.get('status') != NOT_MET or not reason or reason == _short(verdict.get('engineering_reason')):
        return tagged
    transient = [result['transient']] if result.get('transient') else []
    return dict(tagged, engineering_reason=result['engineering_reason'], primary_text=reason, why=transient + list(verdict.get('why') or []),
                headline=tagged['headline'].replace(f'PRIMARY LIMIT: {old}', f'PRIMARY CAUSE: {reason}'))


def _text_fields(result):
    fraction, rms = result.get('fraction_within'), result.get('rms_deg')
    return ([] if fraction is None else [f'{100*fraction:.1f} % WITHIN']) + ([] if rms is None else [f'RMS {rms:.2f}°'])


def result_line(result, heading='RESULT', with_next=True, with_reason=True):
    """RESULT: REQUIREMENT 0.25° NOT MET · 6.5 % WITHIN · RMS 1.05° · <reason> · NEXT: FIND SUITABLE DRIVE"""
    if not isinstance(result, dict) or result.get('status') is None:
        return f'{heading}: {NOT_RECORDED}'
    status = result.get('status')
    head = heading + (' (PARTIAL RUN)' if result.get('partial') else '')
    window = result.get('window_s')
    if status == NOT_DEFINED:
        invalid = result.get('numerically_invalid')
        parts = [_NO_REQUIREMENT] + ([f'{field} ({INVALID_SOLUTION})' for field in _text_fields(result)] + [invalid] if invalid else _text_fields(result))
    elif status in _STATUS_TEXT:
        parts = [f"REQUIREMENT {result.get('requirement_label')} {_STATUS_TEXT[status]}"] + _text_fields(result)
        if status == MET and window:           # always: a MET means nothing without the samples it covers
            parts.append(f'WINDOW {window[0]:g}–{window[1]:.1f} s')
        if status == MET and result.get('seal_note'):     # always, also on the HUD: no bare MET for a result its rows have not re-checked
            parts.append(result['seal_note'])
        if with_reason and result.get('primary_reason'):
            short = bool(window) and window[1] < SHORT_RUN_S
            parts.append(result['primary_reason'] + (f' (window {window[0]:g}–{window[1]:.1f} s)' if short else ''))
    else:
        parts = [f"NOT EVALUATED — {result.get('primary_reason') or NOT_RECORDED}"]
        if result.get('numerically_invalid'):
            parts += [f'{field} ({INVALID_SOLUTION})' for field in _text_fields(result)]
    failure = result.get('failure_class')
    reason_shown = status not in _STATUS_TEXT or with_reason
    if isinstance(failure, dict) and status != NOT_DEFINED and not (reason_shown and str(result.get('primary_reason') or '').startswith(failure.get('display') or '\0')):
        parts.append(fc.line(failure))         # also on the HUD: a NOT MET at 100 % WITHIN names its gate
    if result.get('diagnostic'):
        parts.append(DIAGNOSTIC_TEXT)
    if result.get('research_aid'):
        parts.append(result['research_aid'])
    step = shown_next_step(result)
    if with_next and step:
        parts.append(f"NEXT: {step}")
    return f'{head}: ' + ' · '.join(parts)


def _part(name, block):
    share = '' if block['share'] is None else f" · {100*block['share']:.0f} %"
    return f"{name} RMS {block['rms_deg']:.3f}° · P95 {block['p95_deg']:.3f}°{share}"


def detail_text(result):
    """Multi-line tooltip: both windows, the reason, and why this differs from the HUD."""
    if not isinstance(result, dict) or result.get('status') is None:
        return NOT_RECORDED
    def numbers(block):
        fraction = block.get('fraction_within')
        return ((f'{100*fraction:.1f} % within · ' if fraction is not None else '')
                + f"RMS {block['rms_deg']:.3f}° · P95 {block['p95_deg']:.3f}° · peak {block['max_deg']:.3f}°")
    lines = [result_line(result)]
    if result.get('numerically_invalid'):
        lines.append(f'{INVALID_SOLUTION}: the numbers below come from a solution the historical solver did not resolve. They are no evidence.')
    window = result.get('window_s')
    if result.get('rms_deg') is not None and window and window[0] >= result['settle_s']:
        lines.append(f"Tracking window t ≥ {result['settle_s']:g} s (ASSUMED): {numbers(result)}")
    elif result.get('rms_deg') is not None:           # the samples of the fallback: nothing exists at t ≥ settle, so no line may name that window
        lines.append(f"No sample at t ≥ {result['settle_s']:g} s (ASSUMED start-up window); all samples: {numbers(result)}")
    if result.get('full_run'):
        lines.append(f"Whole run including start-up: {numbers(result['full_run'])}")
    if result.get('first_exceed_t') is not None:
        lines.append(f"First exceedance in the window: t = {result['first_exceed_t']:.3f} s")
    if result.get('engineering_reason'):
        lines.append(result['engineering_reason'])
    parts = result.get('decomposition')
    if parts:
        lines.append(f"Error split in the window (share of summed RMS²): {_part('command', parts['command'])} · {_part('servo', parts['servo'])}")
    over = (parts or {}).get('exceeding')
    if over:
        lines.append(f"Error split on the {over['samples']} samples above the requirement (these set the source): "
                     f"command RMS {over['command_rms_deg']:.3f}° · servo RMS {over['servo_rms_deg']:.3f}°")
    if result.get('transient'):
        lines.append(result['transient'])
    if isinstance(result.get('failure_class'), dict):
        lines += fc.detail_lines(result['failure_class'])
    if result.get('limiting_axis'):
        lines.append(f"Limiting axis: {str(result['limiting_axis']).upper()}")
    if result.get('last_sample_deg') is not None:
        lines.append(f"Last sample {result['last_sample_deg']:.3f}°: the HUD shows this INSTANT state, not the run result")
    if result.get('diagnostic'):
        lines.append(f"{DIAGNOSTIC_TEXT}: {result['diagnostic']}")
    if result.get('research_aid'):
        lines.append(f"{result['research_aid']}: attitude from simulated GNSS sensors with ASSUMED corner parameters, not product data")
    lines.append((result.get('met_rule') if result.get('status') in _STATUS_TEXT else '') or '')     # no requirement: no MET rule to show
    lines.append(result.get('window_rule') or '')
    return '\n'.join(line for line in lines if line)

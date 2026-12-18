"""FAILURE CLASS — why a run did not meet its requirement, named from recorded evidence only (DESIGN §4). Qt-free, pure, read-only.

Every class carries its evidence: the column, the axis, the number of samples it was active on, the samples it was counted over (window or
exceeding samples), the fraction and the threshold. A class that needs a column the run did not record is never guessed: it is left out and
named in `not_evaluable`; when nothing explains the loss the class is UNKNOWN / INSUFFICIENT EVIDENCE.

Window = run_verdict's tracking window: samples with t >= settle_s (all samples when none is). Exceeding = window samples with
pointing_error_deg > requirement.

GATES, first match in this order; one window sample suffices and MET is refused (status: NUMERIC and MODEL-VALIDITY -> NOT EVALUATED, the
others -> NOT MET, also when every pointing sample is within the requirement):
  NUMERICALLY LIMITED         run_manifest.numerically_invalid (caller), a non-finite number in a window row, {a}_lab_mpc_unsolved > 0
  MODEL-VALIDITY LIMITED      mean wind speed of the row (wind_mean_speed_mps, else wind_speed_mps) in class SURVIVAL / OUTSIDE of
                              advanced/wind.validity_class. A law outside its domain has no recorded column yet: NOT EVALUABLE
  KINEMATICALLY UNREACHABLE   {a}_kinematic_unreachable = 1 on a sample whose command ran ({a}_command_valid = 1 when recorded: a held
                              value of a tick without a command is no evidence of that sample; advanced/control.py)
  SPEED-LIMITED               {a}_speed_exceeded: |motor speed| > speed_max of the bound motor (advanced/drivetrain.py)
  CONTINUOUS-TORQUE-LIMITED   {a}_thermal_exceeded: Level B RMS motor torque command > T_cont. THERMAL PROXY, there is no thermal model.
                              Not evaluable at Level A: there the drive clamps at I_cont (CURRENT-LIMITED)
MAJORITY classes on the exceeding samples: the class flagged on most of them, provided its count >= the unexplained samples (the rule of
drive_design.experiment.tracking_verdict); ties in this order:
  TRAVEL-LIMITED {a}_limit_hit > PEAK-TORQUE-LIMITED (Level B: |controller_{a}_command_Nm| > |{a}_motor_torque_command_Nm|, the clip at
  ±T_peak active; or |{a}_motor_torque_command_Nm| >= T_peak when the caller gives T_peak) > CURRENT-LIMITED {a}_current_limit_active
  > VOLTAGE-LIMITED {a}_voltage_saturated > ESTIMATOR-LIMITED attitude_command_error_deg > requirement (estimator_columns_valid samples)
  > VISIBILITY-LIMITED satellite_visible False (not a DESIGN §4 class: tracking_verdict knows it, and without it a target out of view
  would be read as a servo or control loss).
NO MAJORITY: the source of run_verdict.decompose on the exceeding samples.
  command -> ESTIMATOR-LIMITED (ground-truth diagnostic run: UNKNOWN, there is no estimator to blame)
  servo   -> the IDEAL_UPPER_BOUND partner run (manifest ID fields equal except controller and estimator; same sea and gust seeds, and the
             sensor seeds of run.inputs when both records carry them; find_partner):
             MET -> CONTROL-LIMITED, NEXT REVIEW CONTROLLER; NOT MET -> ACTUATOR AUTHORITY, NEXT FIND SUITABLE DRIVE;
             none -> SERVO ERROR — CAUSE NOT SEPARATED, NEXT RUN IDEAL UPPER BOUND
  neither / no geometry columns -> UNKNOWN / INSUFFICIENT EVIDENCE

drive_cause: True = a drive with more authority is the remedy (FIND SUITABLE DRIVE); False = the drive is not the cause (FIND says why and
offers no drive); None = not established (FIND says the drive is not shown to be the cause).

CONSTANTS: none physical. PEAK_RELATIVE_TOLERANCE is float headroom for comparing a recorded clipped value with T_peak (ASSUMED).
"""
from __future__ import annotations

import math
import numbers

import numpy as np

AXES = ('az', 'el')
GATE, MAJORITY, SOURCE, PARTNER, UNKNOWN_KIND = 'GATE', 'MAJORITY', 'SOURCE', 'PARTNER', 'UNKNOWN'
NOT_EVALUATED, NOT_MET, MET = 'NOT_EVALUATED', 'NOT_MET', 'MET'      # = application/run_verdict status strings

# ---------------------------------------------------------------- class names (user facing)
NUMERIC = 'NUMERICALLY LIMITED'
MODEL_VALIDITY = 'MODEL-VALIDITY LIMITED'
KINEMATIC = 'KINEMATICALLY UNREACHABLE'
SPEED = 'SPEED-LIMITED'
CONT_TORQUE = 'CONTINUOUS-TORQUE-LIMITED'
TRAVEL = 'TRAVEL-LIMITED'
PEAK_TORQUE = 'PEAK-TORQUE-LIMITED'
CURRENT = 'CURRENT-LIMITED'
VOLTAGE = 'VOLTAGE-LIMITED'
ESTIMATOR = 'ESTIMATOR-LIMITED'
VISIBILITY = 'VISIBILITY-LIMITED'
CONTROL = 'CONTROL-LIMITED'
ACTUATOR_AUTHORITY = 'ACTUATOR AUTHORITY'
SERVO_NOT_SEPARATED = 'SERVO ERROR — CAUSE NOT SEPARATED'
UNKNOWN = 'UNKNOWN / INSUFFICIENT EVIDENCE'
CLASSES = (NUMERIC, MODEL_VALIDITY, KINEMATIC, SPEED, CONT_TORQUE, TRAVEL, PEAK_TORQUE, CURRENT, VOLTAGE, ESTIMATOR, VISIBILITY, CONTROL,
           ACTUATOR_AUTHORITY, SERVO_NOT_SEPARATED, UNKNOWN)
GATE_ORDER = (NUMERIC, MODEL_VALIDITY, KINEMATIC, SPEED, CONT_TORQUE)
MAJORITY_ORDER = (TRAVEL, PEAK_TORQUE, CURRENT, VOLTAGE, ESTIMATOR, VISIBILITY)
SERVO_CLASSES = (SERVO_NOT_SEPARATED, CONTROL, ACTUATOR_AUTHORITY)       # servo error, no majority: what the IDEAL_UPPER_BOUND partner separates
THERMAL_PROXY = 'THERMAL PROXY — NO THERMAL MODEL'

# ---------------------------------------------------------------- next steps (texts equal to application/run_verdict where both exist)
FIND_DRIVE = 'FIND SUITABLE DRIVE'
REVIEW_ESTIMATOR = 'REVIEW ATTITUDE ESTIMATOR'
REVIEW_VISIBILITY = 'REVIEW TARGET VISIBILITY'
ANALYSE_RUN = 'ANALYSE LAST RUN'
REVIEW_CONTROLLER = 'REVIEW CONTROLLER'
RUN_IDEAL = 'RUN IDEAL UPPER BOUND'
REVIEW_NUMERICS = 'REVIEW NUMERICAL SETTINGS'
REVIEW_VALIDITY = 'REVIEW RUN CONDITIONS (MODEL VALIDITY)'
REVIEW_REACH = 'REVIEW TARGET AND TRAVEL RANGE'
REVIEW_TRAVEL = 'REVIEW TRAVEL AND COMMAND SHAPING'
IDEAL_NOT_INSTALLED = 'SERVO ERROR — CAUSE NOT SEPARATED · IDEAL UPPER BOUND NOT INSTALLED (controller vs actuator not separable yet)'
RERUN_ADVANCED = 'RE-RUN IN ADVANCED, THEN IDEAL UPPER BOUND'
LAB_NEXT_STEPS = (REVIEW_CONTROLLER, RUN_IDEAL, REVIEW_NUMERICS, REVIEW_VALIDITY, REVIEW_REACH, REVIEW_TRAVEL, IDEAL_NOT_INSTALLED, RERUN_ADVANCED)

NEXT = {NUMERIC: REVIEW_NUMERICS, MODEL_VALIDITY: REVIEW_VALIDITY, KINEMATIC: REVIEW_REACH, SPEED: FIND_DRIVE, CONT_TORQUE: FIND_DRIVE,
        TRAVEL: REVIEW_TRAVEL, PEAK_TORQUE: FIND_DRIVE, CURRENT: FIND_DRIVE, VOLTAGE: FIND_DRIVE, ESTIMATOR: REVIEW_ESTIMATOR,
        VISIBILITY: REVIEW_VISIBILITY, CONTROL: REVIEW_CONTROLLER, ACTUATOR_AUTHORITY: FIND_DRIVE, SERVO_NOT_SEPARATED: RUN_IDEAL,
        UNKNOWN: ANALYSE_RUN}
DRIVE_CAUSE = {NUMERIC: False, MODEL_VALIDITY: False, KINEMATIC: False, SPEED: True, CONT_TORQUE: True, TRAVEL: None, PEAK_TORQUE: True,
               CURRENT: True, VOLTAGE: True, ESTIMATOR: False, VISIBILITY: False, CONTROL: False, ACTUATOR_AUTHORITY: True,
               SERVO_NOT_SEPARATED: None, UNKNOWN: None}
NOT_THE_DRIVE = {
    NUMERIC: 'the solution is no evidence (numerics): its demand sizes nothing',
    MODEL_VALIDITY: 'the run lies outside the model validity: it carries no tracking claim and no demand to size for',
    KINEMATIC: 'the target lies outside the usable travel: no drive reaches it',
    ESTIMATOR: 'the commanded line of sight is wrong (attitude estimate): a stronger drive follows the wrong command',
    VISIBILITY: 'the target is not visible on most exceeding samples',
    CONTROL: 'the IDEAL UPPER BOUND run with the same drive met the requirement: the drive has the authority, the controller does not use it'}
NOT_ESTABLISHED = {
    TRAVEL: 'the joint reached its travel stop: a drive does not move the stop',
    SERVO_NOT_SEPARATED: 'servo error dominates, and without an IDEAL UPPER BOUND run control and actuator authority are not separated',
    UNKNOWN: 'no recorded evidence names the cause'}

DIAGNOSTIC_ONLY = 'DIAGNOSTIC ONLY — NOT DEPLOYABLE'
IDEAL_FAMILY = 'IDEAL_UPPER_BOUND'
GROUND_TRUTH_ESTIMATOR = 'GROUND_TRUTH_DIAGNOSTIC'
PEAK_RELATIVE_TOLERANCE = 1e-12          # ASSUMED float headroom: a clipped value read back against T_peak
SENSOR_SEEDS_NOTE = 'sensor seeds not recorded in both records (run.inputs): not compared'


# ================================================================ row reading
def _truthy(value):
    if isinstance(value, str):
        return value.strip().lower() in ('true', '1', '1.0')
    try:
        return bool(value) and not (isinstance(value, float) and math.isnan(value))
    except (TypeError, ValueError):
        return False


def _number(value):
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, numbers.Real):
        return None
    return float(value)


def _has(rows, key):
    return bool(rows) and key in rows[0]


def _flags(rows, key):
    return np.array([_truthy(r.get(key)) for r in rows], bool)


def _values(rows, key):
    """Column as floats; a missing or non-numeric value is NaN (no evidence either way)."""
    out = []
    for r in rows:
        v = _number(r.get(key))
        out.append(np.nan if v is None else v)
    return np.array(out, float)


def window_mask(rows, settle_s):
    """t >= settle_s, all samples when none is (run_verdict._window). None when a time is not a finite number."""
    t = _values(rows, 'time_s')
    if not len(t) or not np.isfinite(t).all():
        return None
    window = t >= float(settle_s)
    return window if window.any() else np.ones(len(t), bool)


def _evidence(column, active, scope, scope_name, threshold, axis=None):
    n, total = int((active & scope).sum()), int(scope.sum())
    return dict(column=column, axis=axis, samples=n, of=total, scope=scope_name, fraction=(n/total if total else None), threshold=threshold)


def evidence_text(item):
    return f"{short_evidence(item)} · threshold {item['threshold']}"


def short_evidence(item):
    """'AZ az_speed_exceeded on 120 of 1000 window samples (12.0 %)'."""
    where = f"{item['axis'].upper()} " if item.get('axis') else ''
    share = '' if item.get('fraction') is None else f" ({100*item['fraction']:.1f} %)"
    count = f"on {item['samples']} of {item['of']} {item['scope']} samples{share}" if item.get('of') is not None else 'recorded'
    return f"{where}{item['column']} {count}"


# ================================================================ gates
def _non_finite(rows, window):
    """(column, samples) of the first column with a non-finite number in the window, else None. Bools and text are no numbers."""
    picked = [r for r, w in zip(rows, window) if w]
    values = np.fromiter((v for r in picked for v in r.values() if isinstance(v, float)), float)
    if np.isfinite(values).all():
        return None
    for key in rows[0]:
        column = np.array([isinstance(r.get(key), float) and not math.isfinite(r[key]) for r in picked], bool)
        if column.any():
            return key, int(column.sum())
    return '(a row value)', 1


def _wind_class(speed):
    try:
        from marine_sat_sim.advanced.wind import validity_class, CLASS_SURVIVAL, CLASS_OUTSIDE
    except ImportError:
        return None, ()
    return validity_class(speed), (CLASS_SURVIVAL, CLASS_OUTSIDE)


def gates(rows, settle_s, numerically_invalid=None, numeric_next=None):
    """Every gate with evidence in the window, in GATE_ORDER (list of class dicts, possibly empty). Pure."""
    found = []
    if numerically_invalid:
        found.append(_gate(NUMERIC, [dict(column='run_manifest.numerics', axis=None, samples=None, of=None, scope='run', fraction=None,
                                          threshold=f'dt/τe > 1 under the historical RK4 ({numerically_invalid})')],
                           next_step=numeric_next, reason=numerically_invalid))
    if not rows:
        return found
    window = window_mask(rows, settle_s)
    if window is None:
        return found
    numeric = []
    bad = _non_finite(rows, window)
    if bad is not None:
        numeric.append(dict(column=bad[0], axis=None, samples=bad[1], of=int(window.sum()), scope='window', fraction=bad[1]/int(window.sum()),
                            threshold='non-finite value (NaN / inf)'))
    for key in rows[0]:
        if key.endswith('_mpc_unsolved'):
            numeric.append(_evidence(key, _values(rows, key) > 0, window, 'window', '> 0 (MPC fell back on that tick)',
                                     key.split('_')[0] if key.split('_')[0] in AXES else None))
    numeric = [e for e in numeric if e['samples']]
    if numeric and not numerically_invalid:
        found.append(_gate(NUMERIC, numeric, next_step=numeric_next or REVIEW_NUMERICS))
    speed_key = 'wind_mean_speed_mps' if _has(rows, 'wind_mean_speed_mps') else 'wind_speed_mps' if _has(rows, 'wind_speed_mps') else None
    if speed_key:
        speeds = _values(rows, speed_key)
        named = {s: _wind_class(s) for s in np.unique(speeds[window & np.isfinite(speeds)])}
        hit = sorted((s for s, (cls, refused) in named.items() if cls in refused), reverse=True)
        if hit:
            outside = np.isin(speeds, hit)
            found.append(_gate(MODEL_VALIDITY, [_evidence(speed_key, outside, window, 'window',
                                                          f'mean wind speed {hit[0]:g} m/s in class {named[hit[0]][0]} '
                                                          '(advanced/wind.validity_class; reference bounds, not MarineSat evidence)')]))
    kinematic = []
    for a in AXES:
        key = f'{a}_kinematic_unreachable'
        if _has(rows, key):
            active = _values(rows, key) == 1.
            if _has(rows, f'{a}_command_valid'):
                active &= _values(rows, f'{a}_command_valid') == 1.
            kinematic.append(_evidence(key, active, window, 'window', '= 1 (no equivalent of the target inside the usable travel; command ran on that tick)', a))
    _add(found, KINEMATIC, kinematic)
    _add(found, SPEED, [_evidence(f'{a}_speed_exceeded', _flags(rows, f'{a}_speed_exceeded'), window, 'window',
                                  '|motor speed| > speed_max of the bound motor', a) for a in AXES if _has(rows, f'{a}_speed_exceeded')])
    _add(found, CONT_TORQUE, [_evidence(f'{a}_thermal_exceeded', _flags(rows, f'{a}_thermal_exceeded'), window, 'window',
                                        f'RMS motor torque command over the thermal window > T_cont ({THERMAL_PROXY})', a)
                              for a in AXES if _has(rows, f'{a}_thermal_exceeded')])
    return found


def _add(found, name, evidence):
    active = [e for e in evidence if e['samples']]
    if active:
        found.append(_gate(name, active))


def _gate(name, evidence, next_step=None, reason=None):
    verdict = NOT_EVALUATED if name in (NUMERIC, MODEL_VALIDITY) else NOT_MET
    first = evidence[0]
    tail = 'NO TRACKING CLAIM' if verdict == NOT_EVALUATED else 'MET REFUSED'
    reason = reason or (f"{display_name(name)}: {short_evidence(first)}" + (f' (+{len(evidence) - 1} more)' if len(evidence) > 1 else ''))
    return _class(name, GATE, evidence, next_step=next_step, verdict=verdict, reason=f'{reason} — {tail}',
                  axis=next((e['axis'] for e in evidence if e.get('axis')), None))


def gate(rows, settle_s, numerically_invalid=None, numeric_next=None):
    """The first gate (GATE_ORDER) with evidence in the window, else None."""
    found = gates(rows, settle_s, numerically_invalid, numeric_next)
    return found[0] if found else None


# ================================================================ class record
def display_name(name):
    return f'{name} ({THERMAL_PROXY})' if name == CONT_TORQUE else name


def _class(name, kind, evidence, next_step=None, verdict=NOT_MET, reason=None, axis=None, **extra):
    out = dict(name=name, display=display_name(name), kind=kind, verdict=verdict, next_step=next_step or NEXT[name], drive_cause=DRIVE_CAUSE[name],
               evidence=list(evidence), reason=reason, axis=axis, rule='DESIGN §4 (application/failure_class.py)')
    if name == CONT_TORQUE:
        out['label'] = THERMAL_PROXY
    out.update(extra)
    return out


def ideal_installed():
    """True when the IDEAL_UPPER_BOUND law can run (advanced/controllers registry: AVAILABLE and its module installed)."""
    try:
        from marine_sat_sim.advanced.controllers import executable
    except ImportError:
        return False
    return bool(executable(IDEAL_FAMILY))


def servo_next(model_mode):
    """The step that separates a servo loss now: nothing while IDEAL_UPPER_BOUND is not installed; an ADVANCED run gets its partner run;
    any other run first has to run in ADVANCED (a HISTORICAL record can never match an ADVANCED partner: partner_identity compares the mode)."""
    if not ideal_installed():
        return IDEAL_NOT_INSTALLED
    return RUN_IDEAL if model_mode == 'ADVANCED' else RERUN_ADVANCED


def next_of(fc):
    """The NEXT a class shows now: SERVO NOT SEPARATED follows the registry and the run's mode (a class sealed earlier is re-read), any other
    class its stored step."""
    if not isinstance(fc, dict):
        return None
    return servo_next(fc.get('model_mode')) if fc.get('name') == SERVO_NOT_SEPARATED else fc.get('next_step')


EVIDENCE_COLUMNS = ('target_azimuth_rad', 'command_target_azimuth_rad', 'antenna_azimuth_rad', 'az_limit_hit', 'el_limit_hit', 'az_current_limit_active',
                    'el_current_limit_active', 'az_voltage_saturated', 'el_voltage_saturated', 'az_motor_torque_command_Nm', 'el_motor_torque_command_Nm',
                    'attitude_command_error_deg', 'satellite_visible')


def records_evidence(rows):
    """True when the rows carry any column a class reads: an UNKNOWN from such rows is a finding (no recorded evidence names the cause), from rows
    without any of them it is a record that holds pointing error only."""
    return bool(rows) and any(key in rows[0] for key in EVIDENCE_COLUMNS)


def line(fc):
    """'CLASS SPEED-LIMITED' — the short tag every result line carries."""
    return f"CLASS {fc.get('display') or fc.get('name')}"


def detail_lines(fc):
    """Tooltip / report lines: the class, its evidence, what is not evaluable, the partner, why the drive is not the cause."""
    lines = [f"FAILURE CLASS: {fc.get('display') or fc.get('name')} ({fc.get('kind')}; {fc.get('rule')}) · NEXT {next_of(fc)}"]
    lines += [f'  evidence: {evidence_text(e)}' for e in fc.get('evidence') or ()]
    if fc.get('not_evaluable'):
        lines.append('  not evaluable (column not recorded): ' + ' · '.join(fc['not_evaluable']))
    if fc.get('partner'):
        lines.append(f"  partner: {fc['partner']}")
    if fc.get('derived'):
        lines.append(f"  {fc['derived']}")
    why = drive_note(fc)
    if why:
        lines.append(f'  {why}')
    return lines


def drive_note(fc):
    """What FIND SUITABLE DRIVE says about this class: None when a drive is the remedy."""
    if not isinstance(fc, dict) or fc.get('drive_cause') is True:
        return None
    name = fc.get('name')
    if fc.get('drive_cause') is False:
        return f"THE DRIVE IS NOT THE CAUSE ({display_name(name)}): {NOT_THE_DRIVE.get(name, 'the evidence names another cause')}"
    return f"THE DRIVE IS NOT SHOWN TO BE THE CAUSE ({display_name(name)}): {NOT_ESTABLISHED.get(name, 'no evidence names the drive')}"


# ================================================================ majority classes
def _majority(rows, exceeding, requirement_deg, t_peak=None):
    """(name, evidence, not_evaluable) of the majority class on the exceeding samples, or (None, evidence of every class, not_evaluable)."""
    flags, evidence, missing = {}, {}, []

    def axis_flags(name, key, threshold, active_of=None):
        items, any_flag = [], np.zeros(len(rows), bool)
        for a in AXES:
            column = key.format(a)
            if not _has(rows, column):
                continue
            active = _flags(rows, column) if active_of is None else active_of(a)
            any_flag |= active
            items.append(_evidence(column, active, exceeding, 'exceeding', threshold, a))
        if items:
            flags[name], evidence[name] = any_flag, items
        else:
            missing.append(f"{name} ({key.format('{az|el}')})")

    axis_flags(TRAVEL, '{}_limit_hit', 'travel stop reached (recorded limit-hit flag)')

    def peak(a):
        tau = np.abs(_values(rows, f'{a}_motor_torque_command_Nm'))
        active = np.zeros(len(rows), bool)
        if _has(rows, f'controller_{a}_command_Nm'):
            active |= np.abs(_values(rows, f'controller_{a}_command_Nm')) > tau
        limit = (t_peak or {}).get(a)
        if limit:
            active |= tau >= float(limit)*(1. - PEAK_RELATIVE_TOLERANCE)
        return active
    peak_ok = [a for a in AXES if _has(rows, f'{a}_motor_torque_command_Nm') and (_has(rows, f'controller_{a}_command_Nm') or (t_peak or {}).get(a))]
    if peak_ok:
        items, any_flag = [], np.zeros(len(rows), bool)
        for a in peak_ok:
            active = peak(a); any_flag |= active
            items.append(_evidence(f'{a}_motor_torque_command_Nm', active, exceeding, 'exceeding',
                                   '|controller command| > |clipped torque command| (clip at ±T_peak active)', a))
        flags[PEAK_TORQUE], evidence[PEAK_TORQUE] = any_flag, items
    else:
        missing.append(f'{PEAK_TORQUE} (Level B {{az|el}}_motor_torque_command_Nm with controller_{{az|el}}_command_Nm)')
    axis_flags(CURRENT, '{}_current_limit_active', 'current limiter active (recorded flag)')
    axis_flags(VOLTAGE, '{}_voltage_saturated', 'bus-voltage saturation (recorded flag)')
    if _has(rows, 'attitude_command_error_deg') and requirement_deg:
        valid = _flags(rows, 'estimator_columns_valid') if _has(rows, 'estimator_columns_valid') else np.ones(len(rows), bool)
        error = np.where(valid, np.nan_to_num(_values(rows, 'attitude_command_error_deg'), nan=0.), 0.)
        active = error > float(requirement_deg)
        flags[ESTIMATOR] = active
        evidence[ESTIMATOR] = [_evidence('attitude_command_error_deg', active, exceeding, 'exceeding',
                                         f'> requirement {float(requirement_deg):g}° (estimator_columns_valid samples)')]
    else:
        missing.append(f'{ESTIMATOR} (attitude_command_error_deg: ADVANCED estimator-vs-truth columns)')
    if _has(rows, 'satellite_visible'):
        active = ~_flags(rows, 'satellite_visible')
        flags[VISIBILITY], evidence[VISIBILITY] = active, [_evidence('satellite_visible', active, exceeding, 'exceeding', 'False (target not visible)')]
    counts = {name: int((f & exceeding).sum()) for name, f in flags.items()}
    flagged = np.any(np.vstack(list(flags.values())), axis=0) if flags else np.zeros(len(rows), bool)
    unexplained = int((exceeding & ~flagged).sum())
    ranked = sorted((n for n in counts if counts[n] > 0), key=lambda n: (-counts[n], MAJORITY_ORDER.index(n)))
    name = ranked[0] if ranked and counts[ranked[0]] >= unexplained else None
    return name, evidence, missing, counts, unexplained


# ================================================================ IDEAL_UPPER_BOUND partner
def _view(manifest):
    if hasattr(manifest, 'to_dict'):
        return manifest.to_dict()
    return manifest if isinstance(manifest, dict) else {}


def _spec(manifest):
    data = _view(manifest)
    spec = data.get('advanced_spec') if data.get('model_mode') == 'ADVANCED' else None
    return spec if isinstance(spec, dict) else None


def law_families(manifest):
    """{axis: Controller Lab family or None} of the recorded ADVANCED spec."""
    spec = _spec(manifest) or {}
    out = {}
    for a in AXES:
        controller = (spec.get(a) or {}).get('controller') if isinstance(spec.get(a), dict) else None
        law = controller.get('law') if isinstance(controller, dict) and controller.get('kind') == 'LAB' else None
        out[a] = law.get('family') if isinstance(law, dict) else None
    return out


def is_lab_run(manifest, rows=None):
    """True when an axis ran a Controller Lab law: the recorded spec says so, else the rows carry {a}_lab_* columns."""
    if any(law_families(manifest).values()):
        return True
    return bool(rows) and any(key.startswith(('az_lab_', 'el_lab_')) for key in rows[0])


def estimator_kind(manifest):
    estimator = (_spec(manifest) or {}).get('estimator')
    return estimator.get('kind') if isinstance(estimator, dict) else None


def is_ideal_upper_bound(manifest):
    """Every axis runs IDEAL_UPPER_BOUND with the GROUND_TRUTH_DIAGNOSTIC estimator (DESIGN §4: the full-information bound)."""
    return all(f == IDEAL_FAMILY for f in law_families(manifest).values()) and estimator_kind(manifest) == GROUND_TRUTH_ESTIMATOR


def _axis_without_controller(axis):
    """The axis block without the controller, but with its command shaping (az_unwrap, stop-aware anti-windup; defaults OFF / False) kept:
    a partner that shapes the command differently is not the same run (DESIGN §3 holds az_unwrap constant)."""
    out = {k: v for k, v in axis.items() if k != 'controller'}
    c = axis.get('controller') if isinstance(axis.get('controller'), dict) else {}
    out['command_shaping'] = dict(az_unwrap=c.get('az_unwrap') or 'OFF', stop_aware_anti_windup=bool(c.get('stop_aware_anti_windup')))
    return out


def partner_identity(manifest):
    """The manifest ID fields with the controller and the estimator taken out: what a run and its IDEAL_UPPER_BOUND partner share."""
    data = _view(manifest)
    drive = {k: v for k, v in (data.get('drive') or {}).items() if k not in ('controller_source', 'controller_gains')}
    spec = data.get('advanced_spec')
    if isinstance(spec, dict):
        spec = {k: (_axis_without_controller(v) if k in AXES and isinstance(v, dict) else v) for k, v in spec.items() if k != 'estimator'}
    return dict(schema=data.get('schema'), model_mode=data.get('model_mode'), requirement=data.get('requirement'), drive=drive,
                environment=data.get('environment'), advanced_spec=spec, project_physics_digest=data.get('project_physics_digest'))


def seeds(manifest):
    """Seeds the record names: sea (environment.sea.seed), gust (advanced_spec.wind.gust_seed when a wind override is set) and, for a finalized
    record, the sensor seeds of run.inputs (run_manifest RUN_INPUTS_SCHEMA: imu, encoders, current sensors, run seeds)."""
    data = _view(manifest)
    out = dict(sea=((data.get('environment') or {}).get('sea') or {}).get('seed'))
    wind = (_spec(manifest) or {}).get('wind')
    if isinstance(wind, dict):
        out['gust'] = wind.get('gust_seed')
    sensors = sensor_seeds(data)
    if sensors is not None:
        out['sensors'] = sensors
    return out


def sensor_seeds(manifest):
    """dict(seeds, run_seeds) of run.inputs.sensors, None when the record names none (built, not finalized, or older than the field)."""
    run = _view(manifest).get('run')
    inputs = run.get('inputs') if isinstance(run, dict) else None
    sensors = inputs.get('sensors') if isinstance(inputs, dict) else None
    if not isinstance(sensors, dict) or (sensors.get('seeds') is None and sensors.get('run_seeds') is None):
        return None
    return dict(seeds=sensors.get('seeds'), run_seeds=sensors.get('run_seeds'))


def _canonical(value):
    if isinstance(value, dict):
        return {k: _canonical(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_canonical(v) for v in value]
    if isinstance(value, int) and not isinstance(value, bool):
        return float(value)
    return value


def partner_problem(manifest, candidate):
    """Why `candidate` is not the IDEAL_UPPER_BOUND partner of `manifest`; None = it is."""
    if not is_ideal_upper_bound(candidate):
        return f'not an {IDEAL_FAMILY} run with the {GROUND_TRUTH_ESTIMATOR} estimator on every axis'
    if is_ideal_upper_bound(manifest):
        return 'the run itself is the ideal upper bound'
    own, other = seeds(manifest), seeds(candidate)
    if own.get('sea') is None:
        return 'sea seed not recorded: same seeds cannot be shown'
    for key in ('sea', 'gust'):
        if own.get(key) != other.get(key):
            return f'{key} seeds differ ({own.get(key)} vs {other.get(key)})'
    if 'sensors' in own and 'sensors' in other and _canonical(own['sensors']) != _canonical(other['sensors']):
        return 'sensor seeds differ (run.inputs.sensors)'
    mine, theirs = _canonical(partner_identity(manifest)), _canonical(partner_identity(candidate))
    for key in mine:
        if mine[key] != theirs.get(key):
            return f'{key} differs'
    return None


def find_partner(manifest, candidates):
    """(record, result, problems) of the first sealed, completed IDEAL_UPPER_BOUND partner among `candidates` (run records: manifest dict +
    run block + sealed result); (None, None, problems) when there is none. A record whose digest or configuration does not vouch for itself
    is no partner. `candidates` may be a callable returning them (read only when a servo loss needs a partner)."""
    from marine_sat_sim.application import run_manifest
    problems = []
    if callable(candidates):
        candidates = candidates()
    for candidate in candidates or ():
        data = _view(candidate)
        problem = partner_problem(manifest, data)
        if problem is None and run_manifest.run_record_problem(data):
            problem = 'record does not vouch for itself (' + run_manifest.run_record_problem(data) + ')'
        result = run_manifest.verified_result(data) if problem is None else None
        if problem is None and result is None:
            problem = 'result not sealed (NOT RECORDED)'
        if problem is None and ((data.get('run') or {}).get('status') != 'COMPLETED'):
            problem = 'run not completed'
        if problem is None and result.get('status') not in (MET, NOT_MET):
            problem = f"partner result {result.get('status')}: no verdict to separate with"
        if problem is None:
            return data, result, problems
        problems.append(f"{((data.get('run') or {}).get('run_id')) or data.get('manifest_id') or '?'}: {problem}")
    return None, None, problems


# ================================================================ classification
def _mode(manifest):
    return _view(manifest).get('model_mode') if manifest is not None else None


def servo_class(evidence, manifest, partners, **extra):
    """Servo error dominates the exceeding samples and no flag explains them: the IDEAL_UPPER_BOUND partner separates CONTROL from ACTUATOR AUTHORITY,
    without one the class is SERVO NOT SEPARATED with the step that can separate it now (servo_next)."""
    record, result, problems = find_partner(manifest, partners) if manifest is not None else (None, None, [])
    if record is None:
        note = 'no IDEAL_UPPER_BOUND run with the same configuration, drive and seeds' + (f" ({'; '.join(problems)})" if problems else '')
        return _class(SERVO_NOT_SEPARATED, SOURCE, evidence, next_step=servo_next(_mode(manifest)),
                      reason=f'{SERVO_NOT_SEPARATED}: servo error dominates the exceeding samples', partner=note, model_mode=_mode(manifest), **extra)
    run_id = (record.get('run') or {}).get('run_id')
    partner = (f"{IDEAL_FAMILY} run {run_id} ({DIAGNOSTIC_ONLY}; manifest {str(record.get('manifest_id'))[:12]}) read {result['status']}; "
               f"same configuration except controller and estimator, same sea/gust seeds; "
               + ('same sensor seeds (run.inputs)' if 'sensors' in seeds(manifest) and 'sensors' in seeds(record) else SENSOR_SEEDS_NOTE))
    name = CONTROL if result['status'] == MET else ACTUATOR_AUTHORITY
    return _class(name, PARTNER, evidence, reason=f'{name}: servo error dominates; {partner}', partner=partner, partner_run_id=run_id,
                  model_mode=_mode(manifest), **extra)


_CLASS_KEYS = ('name', 'display', 'kind', 'verdict', 'next_step', 'drive_cause', 'evidence', 'reason', 'axis', 'rule', 'partner', 'partner_run_id',
               'model_mode', 'label', 'derived')


def with_partner(found, manifest, partners):
    """A SERVO NOT SEPARATED class (sealed with a run, or derived) resolved by an IDEAL_UPPER_BOUND partner that exists now; the class itself when
    none does or it is another class."""
    if not isinstance(found, dict) or found.get('name') != SERVO_NOT_SEPARATED or manifest is None or not partners:
        return found
    later = servo_class(found.get('evidence') or [], manifest, partners, **{k: v for k, v in found.items() if k not in _CLASS_KEYS})
    return later if later['name'] != SERVO_NOT_SEPARATED else found


def servo_from_split(decomposition, manifest, partners=None):
    """The servo class from a stored error split alone (the rows are out of reach): only when the split names servo error on the exceeding samples.
    The flags of the rows cannot be re-read, so PEAK-TORQUE (not a verdict flag) stays not evaluable."""
    over = (decomposition or {}).get('exceeding')
    if (decomposition or {}).get('dominant') != 'servo' or not over:
        return None
    evidence = [dict(column='command / servo error split (stored result)', axis=None, samples=over.get('samples'), of=over.get('samples'), scope='exceeding',
                     fraction=None, threshold=f"servo RMS {over['servo_rms_deg']:.3f}° vs command RMS {over['command_rms_deg']:.3f}°")]
    return servo_class(evidence, manifest, partners, not_evaluable=[f'{PEAK_TORQUE} (rows not reachable: only the stored verdict flags are known)'])


def classify(rows, requirement_deg, settle_s, *, manifest=None, decomposition=None, ground_truth=False, partners=None,
             numerically_invalid=None, numeric_next=None, t_peak=None):
    """The failure class of a run (dict), or None when there is no failure to classify (no gate and no exceeding window sample).
    decomposition = run_verdict.decompose of the run (its `dominant` on the exceeding samples); partners = run records to search for the
    IDEAL_UPPER_BOUND partner; t_peak = {axis: N m} when known (else the clip evidence of the rows)."""
    found = gate(rows, settle_s, numerically_invalid, numeric_next)
    if found is not None:
        return found
    window = window_mask(rows, settle_s) if rows else None
    if window is None or not requirement_deg:
        return None
    error = _values(rows, 'pointing_error_deg')
    exceeding = window & (error > float(requirement_deg))
    if not exceeding.any():
        return None
    name, evidence, missing, counts, unexplained = _majority(rows, exceeding, requirement_deg, t_peak)
    extra = dict(not_evaluable=missing, counts=counts, unexplained=unexplained, exceeding_samples=int(exceeding.sum()))
    if name is not None:
        items = [e for e in evidence[name] if e['samples']]
        return _class(name, MAJORITY, items, reason=f'{name}: ' + short_evidence(items[0]), axis=items[0].get('axis'), **extra)
    over = (decomposition or {}).get('exceeding')
    dominant = (decomposition or {}).get('dominant')
    source = [] if not over else [dict(column='command / servo error split (run_verdict.decompose)', axis=None, samples=over['samples'],
                                       of=int(exceeding.sum()), scope='exceeding', fraction=None,
                                       threshold=f"servo RMS {over['servo_rms_deg']:.3f}° vs command RMS {over['command_rms_deg']:.3f}°")]
    if dominant == 'command':
        if ground_truth:
            return _class(UNKNOWN, UNKNOWN_KIND, source, reason=f'{UNKNOWN}: command error on a ground-truth attitude run (no estimator to blame)', **extra)
        return _class(ESTIMATOR, SOURCE, source, reason=f'{ESTIMATOR}: command error dominates the exceeding samples', **extra)
    if dominant == 'servo':
        return servo_class(source, manifest, partners, **extra)
    missing_geometry = decomposition is None
    return _class(UNKNOWN, UNKNOWN_KIND, source,
                  reason=f"{UNKNOWN}: " + ('no flag explains most exceeding samples and the geometry columns of the error split are not recorded'
                                           if missing_geometry else 'no flag explains most exceeding samples and command and servo error are equal'),
                  **extra)

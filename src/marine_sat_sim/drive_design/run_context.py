"""Run context for the DRIVE DESIGN layer (Phase-2 review fix S1-2): which model, estimator and drivetrain produced the
analysed rows. Qt-free; used by gui/drive_design.py (ANALYSE LAST RUN / EXPORT EXPERIMENT), gui/viewport.py (HUD capacity
line) and drive_design/experiment.py (export / metadata).

Before this module the DRIVE DESIGN path always evaluated the rows against the HISTORICAL design record (da.active_record),
also for an ADVANCED ENGINEERING MODE run whose per-axis motor / gear selection differs from that record. Now:
  * HISTORICAL run (no run metadata, or model_mode absent / not ADVANCED): unchanged — experiment.evaluate_run and
    apply.capacity are called exactly as before (HISTORICAL path byte-identical).
  * ADVANCED run: the per-axis drivetrain that RAN is rebuilt from the run metadata (metadata['advanced']['resolved'],
    written by advanced/runner.advanced_metadata) — resolved motor values (VERIFIED / DERIVED / ASSUMED / USER tags kept in
    MotorSpec.status), resolved drive current limit and bus, resolved gear ratio — and, for an axis whose motor / gear kept
    the HISTORICAL BINDING, the design record (or the baseline fixture) exactly like the historical path. The motor
    torque constant / resistance and the gear ratio are cross-checked against metadata['configuration'] (the bound
    scenario objects). REQUIRED / AVAILABLE / MARGIN / PRIMARY LIMIT are then computed per axis for that drivetrain.
  * If the drivetrain cannot be established from the available data (no resolved block, unknown record, configuration
    mismatch, ADVANCED rows without metadata) the analysis / export is REFUSED with the stated reason (AdvancedRunRefused);
    it never falls back to the design record silently.

WHICH DRIVE RAN. drive_of_run(manifest) is the only reader for a run on record: the manifest's `drive` block, its display_keys record and its bound_drive values, nothing the
project holds now. The fields outside the hash must agree with the hashed block (run_manifest.drive_record_problem). It reads the catalogue with the sourced gearbox values
(products.binding_values), like every GUI and report surface. None = DRIVE NOT RECORDED: an old record of a modified drive, a Component Library run (its parts are no
catalogue specs), a record naming unknown parts or fields that disagree with the hash. The callers below take it as `ran`; ran=None is the path of a caller without a run identity (headless compare, a host reporting no runs), which reads
the project it is given. UNRECORDED stands for a run with no such record: HISTORICAL rows are refused by the panel, and an ADVANCED axis that kept the
historical binding is refused here, because nothing says what that axis ran.

CONSTANTS: none of its own — row-ratio comparison uses experiment.ratio_matches (labelled float tolerance, RATIO_FLOAT_ULPS). Otherwise labels only (GT_LABEL is the contract text of advanced/estimator.py; the fixture-damping values in
DAMPING_NOTE are READ from the fixture objects / products.py at call time, never typed).
"""
from __future__ import annotations

import dataclasses
import math

GT_LABEL = 'DIAGNOSTIC ONLY — NOT A SENSOR'
RESEARCH_AID_LABEL = 'RESEARCH / SYNTHETIC AID'      # = application/run_manifest.RESEARCH_AID_LABEL (that module imports this package)
HISTORICAL = 'HISTORICAL'
AXES = ('az', 'el')
EXPORT_EXTRA_COLUMNS = ['model_mode', 'estimator_kind', 'estimator_is_ground_truth_diagnostic', 'research_aid_label', 'estimator_diagnostic_label']
DRIVE_NOT_RECORDED = 'DRIVE NOT RECORDED'
UNRECORDED = dict(record=None, az=None, el=None, gearbox=None, label=DRIVE_NOT_RECORDED, status=DRIVE_NOT_RECORDED, controller=dict(status=DRIVE_NOT_RECORDED))
EFFICIENCY_NOTE = ('gear efficiency: the catalogue value (when known) is applied in the sizing (conservative); the ADVANCED simulation itself '
                   'runs the gear lossless (ASSUMED, advanced/mode.py) — available torque is otherwise a lossless upper bound')


class AdvancedRunRefused(ValueError):
    """The ADVANCED drivetrain of a run cannot be established: analysis / export refused with this reason."""


def _model_mode():
    from marine_sat_sim.advanced.mode import MODEL_MODE
    return MODEL_MODE


# ------------------------------------------------------------------------------------------------ context
def is_advanced_run(metadata, rows=None):
    """True for an ADVANCED ENGINEERING MODE run (metadata model_mode, or the numeric row flag advanced_engineering_mode)."""
    if (metadata or {}).get('model_mode') == _model_mode():
        return True
    return bool(rows) and bool(rows[-1].get('advanced_engineering_mode'))


def estimator_info(metadata, rows=None):
    """{'kind', 'label', 'ground_truth_diagnostic', 'diagnostic_label'} of the run's attitude estimator (labels from the run
    metadata; the ground-truth flag also from the numeric row column estimator_is_ground_truth_diagnostic)."""
    adv = (metadata or {}).get('advanced') or {}
    est = ((adv.get('resolved') or {}).get('estimator')) or None
    if not is_advanced_run(metadata, rows):
        kind = 'HISTORICAL_CF'; label = 'HISTORICAL_CF (core IMU complementary filter; HISTORICAL run)'
    elif est is None:
        kind = 'HISTORICAL_CF'; label = adv.get('estimator_label') or 'HISTORICAL_CF (historical binding kept)'
    else:
        kind = est.get('kind') or 'UNKNOWN'; label = (adv.get('hook_labels') or {}).get('estimator_display_label') or adv.get('estimator_label') or kind
    gt = kind == 'GROUND_TRUTH_DIAGNOSTIC' or 'GROUND_TRUTH' in str(label)
    if rows and any(r.get('estimator_is_ground_truth_diagnostic') for r in rows[-1:]):
        gt = True
    if gt and GT_LABEL not in label:
        label = f'{label} — {GT_LABEL}'
    display = (adv.get('hook_labels') or {}).get('estimator_display_label')       # the ideal truth-derived aid: not a sensor either
    return dict(kind=kind, label=label, ground_truth_diagnostic=bool(gt), diagnostic_label=GT_LABEL if gt else display or None)


def run_context(metadata, rows=None):
    """Labels of the run for the DRIVE DESIGN text / export: model_mode, estimator, controller, per-axis fidelity."""
    adv = (metadata or {}).get('advanced') or {}
    advanced = is_advanced_run(metadata, rows)
    est = estimator_info(metadata, rows)
    return dict(model_mode=_model_mode() if advanced else HISTORICAL, advanced_engineering_mode=advanced,
                estimator_kind=est['kind'], estimator_label=est['label'], estimator_is_ground_truth_diagnostic=est['ground_truth_diagnostic'],
                estimator_diagnostic_label=est['diagnostic_label'],
                controller_label=adv.get('controller_label') if advanced else 'HISTORICAL PID (record / fixture gains)',
                per_axis=adv.get('per_axis') if advanced else None, solver=(metadata or {}).get('solver'),
                metadata_available=bool(metadata))


def context_lines(ctx):
    """Header lines of ANALYSE LAST RUN."""
    lines = [f"MODEL MODE: {ctx['model_mode']}", f"ESTIMATOR: {ctx['estimator_label']}"]
    if ctx['estimator_is_ground_truth_diagnostic']:
        lines.append(f'GROUND TRUTH ATTITUDE — {GT_LABEL}: counterfactual run, never a design result')
    if ctx['advanced_engineering_mode']:
        lines.append(f"CONTROLLER: {ctx['controller_label']}")
    return lines


# ------------------------------------------------------------------------------------------------ fixture damping (S2-7)
def damping_note():
    """Label of the fixture-motor damping difference between the two binding paths (values READ, not typed)."""
    from marine_sat_sim.advanced.motor_models import fixture_motor_values
    from .products import BASELINE_MOTOR
    b_fixture = fixture_motor_values()['B']['value']
    b_role = BASELINE_MOTOR.role_override()['B']
    return (f'FIXTURE MOTOR DAMPING: the HISTORICAL drive-design path binds a design-record motor with B = {b_role:g} N m s '
            f'(products.MotorSpec.role_override; drive_design BASELINE_MOTOR, sizing only — B does not enter sizing.evaluate), while the '
            f'scenario fixture motor and the ADVANCED "fixture" motor re-binding use B = {b_fixture:g} N m s (scenarios/scenario.py MotorParameters). '
            'A USER-type record (fixture motor + real gearbox) therefore differs between HISTORICAL and ADVANCED in this one value '
            '(review S2-7: ≤ 0.26° in the first second; estimated effect on the tracking-loss speed ≲ 0.1 m/s). Labelled, not changed.')


def uses_fixture_motor(record=None, metadata=None):
    """True when a motor that RAN is the synthetic fixture motor (ADVANCED: per-axis selection, else the record's motor)."""
    axes = (((metadata or {}).get('advanced') or {}).get('resolved') or {}).get('axes') or {}
    ids = set()
    for a in AXES:
        m = (axes.get(a) or {}).get('motor')
        if m:
            ids.add(m.get('record_id'))
        elif record:
            ids.add(record.get(f'{a}_motor'))
    return bool(ids & {'synthetic.baseline.motor', 'fixture'})


# ------------------------------------------------------------------------------------------------ drivetrain that ran
def _v(values, key):
    item = (values or {}).get(key)
    return None if not isinstance(item, dict) else item.get('value')


def _motor_from_resolved(m, drive):
    from .products import MotorSpec
    values = m.get('values') or {}
    speed = _v(drive, 'speed_max') if drive and _v(drive, 'speed_max') is not None else _v(values, 'speed_max')
    status = {k: (v.get('status') if isinstance(v, dict) else None) for k, v in values.items()}
    if drive:
        status.update({f'drive.{k}': v.get('status') for k, v in drive.items() if isinstance(v, dict)})
    return MotorSpec(id=m.get('record_id') or 'UNKNOWN', manufacturer='', model=f"{m.get('name') or m.get('record_id')} [ADVANCED resolved, LEVEL {m.get('level')}]",
                     source='ADVANCED run metadata (advanced.resolved.axes.*.motor)', K=_v(values, 'K'), R=_v(values, 'R'), L=_v(values, 'L'),
                     J=_v(values, 'J'), I_cont=_v(drive, 'I_lim') if drive and _v(drive, 'I_lim') is not None else _v(values, 'I_cont'),
                     I_peak=_v(values, 'I_peak'), V_bus=_v(drive, 'V_bus') if drive and _v(drive, 'V_bus') is not None else _v(values, 'V_bus'),
                     speed_max=speed, T_cont=_v(values, 'T_cont'), T_peak=_v(values, 'T_peak'), mass_kg=None, envelope_mm=None,
                     adapter=m.get('adapter') or 'UNKNOWN', notes=list(m.get('notes') or []), status=status)


def _gear_from_resolved(g, gearboxes):
    from .products import GearboxSpec
    ratio = _v(g, 'ratio')
    if ratio is None:
        raise AdvancedRunRefused('ADVANCED gear selection without a resolved ratio in the run metadata')
    rid = g.get('record_id')
    if rid and rid in gearboxes:
        return dataclasses.replace(gearboxes[rid], ratio=float(ratio))
    return GearboxSpec(id=rid or 'advanced.user.ratio', manufacturer='', model=f"{g.get('name') or 'USER ratio'} [ADVANCED resolved]",
                       source='ADVANCED run metadata (advanced.resolved.axes.*.gear)', ratio=float(ratio), T_cont=None, T_peak=None,
                       n_in_max=None, efficiency=None, mass_kg=None, backlash=None,
                       notes=['no catalogue gearbox record: ratings UNKNOWN'], status=dict(T_cont='UNKNOWN', T_peak='UNKNOWN', efficiency='UNKNOWN'))


def _run_controller(data, drive):
    """What the run bound, for a drive without a record: the source and the gains of run.resolved."""
    resolved = (data.get('run') or {}).get('resolved') if isinstance(data.get('run'), dict) else None
    gains = {a: ((resolved or {}).get(a) or {}).get('controller_gains') for a in AXES}
    return dict(source=drive.get('controller_source'), gains=gains if all(gains.values()) else None, status='run.resolved (what the solver bound); gains None = NOT RECORDED')


def drive_of_run(manifest):
    """{'record', 'az', 'el', 'gearbox', 'label', 'status', 'controller'} of the HISTORICAL binding of a run, from its manifest alone (module docstring). None = DRIVE
    NOT RECORDED."""
    from marine_sat_sim.application import run_manifest as rm
    from .products import binding_values
    data = manifest.to_dict() if hasattr(manifest, 'to_dict') else manifest
    drive = data.get('drive') if isinstance(data, dict) else None
    if not isinstance(drive, dict) or drive.get('source') == rm.LIBRARY or rm.run_record_problem(data):
        return None
    with binding_values():
        return _recorded_drive(data, drive)


def _recorded_drive(data, drive):
    from .apply import (BASELINE_DRIVE_LABEL, BASELINE_GEARBOX_DEFINITION, BASELINE_MOTOR_DEFINITION, KEY, _installed_gearbox, _installed_motor, catalogue, record_status)
    from .products import BASELINE_GEARBOX, BASELINE_MOTOR
    controller = _run_controller(data, drive)
    record = (data.get('display_keys') or {}).get(KEY)
    if isinstance(record, dict) and record:
        motors, gearboxes = catalogue()
        if record.get('az_motor') not in motors or record.get('el_motor') not in motors or record.get('gearbox') not in gearboxes:
            return None
        full = dict(record, pointing_requirement_deg=drive.get('design_assumption_deg'))      # the record copy of the manifest keeps this value in the drive block
        return dict(record=full, az=motors[record['az_motor']], el=motors[record['el_motor']], gearbox=gearboxes[record['gearbox']], label=record.get('label') or 'UNKNOWN',
                    status=record_status(full), controller=controller)
    bound = data.get('bound_drive')
    if isinstance(bound, dict):
        try:
            return dict(record=None, az=_installed_motor(bound['axes']['az']), el=_installed_motor(bound['axes']['el']), gearbox=_installed_gearbox(bound['gearbox'], float(bound['ratio'])),
                        label=bound['label'], status=bound['label'], controller=controller)
        except (KeyError, TypeError, ValueError):
            return None
    fixture = 'bound_drive' in data or ('modified' not in drive and drive.get('az_motor') in (BASELINE_MOTOR.id, BASELINE_MOTOR_DEFINITION)
                                        and drive.get('el_motor') in (BASELINE_MOTOR.id, BASELINE_MOTOR_DEFINITION)
                                        and drive.get('gearbox') in (BASELINE_GEARBOX.id, BASELINE_GEARBOX_DEFINITION) and drive.get('ratio') == BASELINE_GEARBOX.ratio)
    if not fixture:
        return None
    return dict(record=None, az=BASELINE_MOTOR, el=BASELINE_MOTOR, gearbox=BASELINE_GEARBOX, label=BASELINE_DRIVE_LABEL, status=BASELINE_DRIVE_LABEL, controller=controller)


def advanced_drivetrain(metadata, record=None, rows=None, project=None, ran=None):
    """Per-axis {'motor': MotorSpec, 'gearbox': GearboxSpec, 'ratio', 'motor_source', 'gear_source', 'solver'} of an ADVANCED
    run. An axis that kept the historical binding reads `ran` (drive_of_run), else `record`, else what `project` binds without a record. Raises AdvancedRunRefused
    (stated reason) when it cannot be established from the available data."""
    from .apply import catalogue, drive_name, unrecorded_specs
    from .products import BASELINE_MOTOR, BASELINE_GEARBOX
    if not metadata:
        raise AdvancedRunRefused('ADVANCED ENGINEERING MODE rows without run metadata: the per-axis drivetrain that ran is unknown '
                                 '(load the run folder with its metadata.json, or run again)')
    resolved = ((metadata.get('advanced') or {}).get('resolved') or {})
    axes = resolved.get('axes')
    if not axes:
        raise AdvancedRunRefused('ADVANCED run metadata carries no resolved per-axis specification (advanced.resolved.axes)')
    motors, gearboxes = catalogue()
    changed_since = 'the project drive changed since the run: run again'
    if ran is not None:
        hist_motor = {'az': ran['az'], 'el': ran['el']}; hist_gear = ran['gearbox']; hist_label = ran['label']
        changed_since = 'the run record and the run metadata disagree: these files do not belong to one run'
    elif record:
        missing = [record[k] for k in ('az_motor', 'el_motor', 'gearbox') if record.get(k) not in (motors if k != 'gearbox' else gearboxes)]
        if missing:
            raise AdvancedRunRefused(f'design record refers to unknown catalogue entries {missing}')
        hist_motor = {'az': motors[record['az_motor']], 'el': motors[record['el_motor']]}; hist_gear = gearboxes[record['gearbox']]
        hist_label = f"design record '{record.get('label', '')}'"
    elif project is not None:
        am, em, hist_gear = unrecorded_specs(project)
        hist_motor = {'az': am, 'el': em}; hist_label = drive_name(project)
    else:
        hist_motor = {'az': BASELINE_MOTOR, 'el': BASELINE_MOTOR}; hist_gear = BASELINE_GEARBOX
        hist_label = 'BASELINE / SYNTHETIC RESEARCH CONFIGURATION'
    config_axes = ((metadata.get('configuration') or {}).get('axes')) or []
    out = {}
    for j, a in enumerate(AXES):
        ax = axes.get(a) or {}
        if ax.get('motor'):
            motor = _motor_from_resolved(ax['motor'], ax.get('drive') or {}); msrc = 'ADVANCED per-axis motor selection (run metadata)'; solver = 'ADVANCED'
        else:
            motor = hist_motor[a]; msrc = f'HISTORICAL BINDING kept ({hist_label})'; solver = 'HISTORICAL'
        if ax.get('gear'):
            gear = _gear_from_resolved(ax['gear'], gearboxes); gsrc = 'ADVANCED per-axis gear selection (run metadata)'
        else:
            gear = hist_gear; gsrc = f'HISTORICAL BINDING kept ({hist_label}, shared ratio)'
        if motor is None or gear is None:
            raise AdvancedRunRefused(f'{a.upper()}: {DRIVE_NOT_RECORDED}: this axis kept the historical binding and no run record says which drive that was')
        if j < len(config_axes):                                         # cross-check against the bound scenario objects
            cm = (config_axes[j] or {}).get('motor') or {}; cg = (config_axes[j] or {}).get('gearbox') or {}
            if cg.get('ratio') is not None and abs(float(cg['ratio']) - float(gear.ratio)) > 1e-9 * max(1., abs(float(gear.ratio))):
                raise AdvancedRunRefused(f'{a.upper()}: the gear ratio that ran ({float(cg["ratio"]):g}, run configuration) differs from the evaluated '
                                         f'gearbox {gear.id} (ratio {gear.ratio:g}; {gsrc}) — {changed_since}')
            if motor.K and cm.get('kt_Nm_A') is not None and abs(float(cm['kt_Nm_A']) - float(motor.K)) > 1e-9 * max(1., abs(float(motor.K))):
                raise AdvancedRunRefused(f'{a.upper()}: the motor torque constant that ran ({float(cm["kt_Nm_A"]):g} N m/A, run configuration) differs from '
                                         f'the evaluated motor {motor.id} (K {motor.K:g}; {msrc}) — {changed_since}')
        out[a] = dict(motor=motor, gearbox=gear, ratio=float(gear.ratio), motor_source=msrc, gear_source=gsrc, solver=solver,
                      fidelity=((metadata.get('advanced') or {}).get('per_axis') or {}).get(a))
    return out


def ratio_from_rows_axis(rows, axis, min_angle_rad=.05):
    """Gear ratio of ONE axis from the rows (median motor position / joint angle, not rounded); None when not derivable."""
    from .experiment import ratio_from_rows
    keep = ('az_motor_position_rad', 'antenna_azimuth_rad') if axis == 'az' else ('el_motor_position_rad', 'antenna_elevation_rad')
    return ratio_from_rows([{k: r.get(k) for k in keep} for r in rows], min_angle_rad)


def _capacity_from(drv, label):
    from .sizing import continuous_capacity
    out = dict(label=label, ratio=None, per_axis_ratio={})
    for a in AXES:
        m, g = drv[a]['motor'], drv[a]['gearbox']
        v, _ = continuous_capacity(m, g)
        out[f'{a}_available_Nm'] = v; out[f'{a}_current_limit_A'] = m.I_cont; out['per_axis_ratio'][a] = g.ratio
        out[f'{a}_simulated_Nm'] = m.K*m.I_cont*g.ratio if (m.K and m.I_cont) else None                  # the simulated gear is lossless
        out[f'{a}_rated_basis'] = (None if g.id in ('synthetic.baseline.gearbox', 'direct.drive') or g.efficiency is None
                                   else 'gearbox rating' if g.T_cont and v == g.T_cont
                                   else 'catalog max. efficiency' if 'MAX. efficiency' in str(g.status.get('efficiency')) else 'catalog efficiency')
        out[f'{a}_efficiency_known'] = g.efficiency is not None
    ratios = set(out['per_axis_ratio'].values())
    out['ratio'] = ratios.pop() if len(ratios) == 1 else None
    return out


def capacity_text(cap):
    """'SIMULATED … (lossless gear) · RATED … (catalog max. efficiency)' for the capacity dict of an ADVANCED run (_capacity_from): both numbers, named.
    The simulated gear is lossless; the rated number applies the catalog efficiency / gearbox rating and is UNKNOWN when the catalog has none."""
    from .apply import _pair_text
    simulated = {a: cap.get(f'{a}_simulated_Nm') for a in AXES}
    if any(v is None for v in simulated.values()):
        return 'SIMULATED UNKNOWN (motor Kt / current limit not in the record)'
    text = _pair_text('SIMULATED', simulated, 'lossless gear')
    if not all(cap.get(f'{a}_efficiency_known') for a in AXES):
        return text + ' · RATED UNKNOWN (gearbox efficiency not in the catalog)'
    bases = {cap.get(f'{a}_rated_basis') for a in AXES}
    if None in bases or any(cap.get(f'{a}_available_Nm') is None for a in AXES):
        return text
    return text + ' · ' + _pair_text('RATED', {a: cap[f'{a}_available_Nm'] for a in AXES}, bases.pop() if len(bases) == 1 else 'catalog max. efficiency / gearbox rating')


def drive_label(drv):
    return ('ADVANCED ENGINEERING MODE per-axis drivetrain (run metadata): '
            + ' · '.join(f"{a.upper()} {drv[a]['motor'].id} + {drv[a]['gearbox'].id} (i={drv[a]['ratio']:g})" for a in AXES))


def capacity_for_run(project, metadata=None, rows=None, ran=None):
    """HUD / export capacity. HISTORICAL run (or no metadata): the drive of `ran`, else apply.capacity(project) unchanged. ADVANCED run: per-axis
    capacity of the drivetrain that ran; {'refused': reason, 'label': ...} when it cannot be established."""
    from .apply import capacity, capacity_of, active_record
    if not is_advanced_run(metadata, rows):
        if ran is None:
            return capacity(project)
        return dict(refused=DRIVE_NOT_RECORDED, label=DRIVE_NOT_RECORDED) if ran['az'] is None else capacity_of(ran['az'], ran['el'], ran['gearbox'], ran['label'])
    try:
        drv = advanced_drivetrain(metadata, active_record(project), rows, project=project, ran=ran)
    except AdvancedRunRefused as exc:
        return dict(refused=str(exc), label='ADVANCED drivetrain UNKNOWN')
    cap = _capacity_from(drv, drive_label(drv)); cap['model_mode'] = _model_mode()
    return cap


def hud_capacity(project, metadata=None):
    """(capacity dict for the HUD 'AZ TORQUE x / y' line, drive label override or None, note or None).
    HISTORICAL: (apply.capacity(project), None, None) — unchanged. ADVANCED: the per-axis capacity of the drivetrain that ran
    (label = drive_label); refused: ({}, label, 'ADVANCED DRIVE CAPACITY UNKNOWN — <reason>') so no wrong number is shown."""
    cap = capacity_for_run(project, metadata)
    if not is_advanced_run(metadata):
        return cap, None, None
    if cap.get('refused'):
        return {}, cap['label'], 'ADVANCED DRIVE CAPACITY UNKNOWN — ' + cap['refused']
    if any(cap.get(f'{a}_available_Nm') is None or cap.get(f'{a}_current_limit_A') is None for a in AXES):
        return {}, cap['label'], 'ADVANCED DRIVE CAPACITY UNKNOWN — available torque / current limit not established for every axis'
    return cap, cap['label'], None


def evaluate_for_run(rows, project, record=None, metadata=None, design_margin=1.0, settle_s=None, pointing_requirement_deg=None, ran=None):
    """experiment.evaluate_run for the drivetrain that produced `rows`. HISTORICAL run: the unchanged historical call.
    ADVANCED run: per-axis demand (per-axis ratio), sizing.evaluate per axis with the motor / gear that ran
    (solver='ADVANCED' on axes with an ADVANCED motor), and the same tracking verdict. ran = drive_of_run of the run's manifest. Raises AdvancedRunRefused."""
    from . import experiment as ex
    from .experiment import ratio_matches as _ratio_matches
    from .demand import axis_demand, tracking_metrics, wind_torque_bound, SETTLE_S
    from .sizing import evaluate, torque_budget, why_failed, why_works
    from .mechanical_fit import assess
    settle = SETTLE_S if settle_s is None else settle_s
    ctx = run_context(metadata, rows)
    if not ctx['advanced_engineering_mode']:
        ev = ex.evaluate_run(rows, project, record, design_margin, settle, pointing_requirement_deg=pointing_requirement_deg, ran=ran)
        ev['run_context'] = ctx
        return ev
    record = record if ran is None else ran['record']
    drv = advanced_drivetrain(metadata, record, rows, project=project, ran=ran)
    warnings = []
    for a in AXES:
        rr = ratio_from_rows_axis(rows, a)
        if rr is not None and not _ratio_matches(rr, drv[a]['ratio']):      # labelled float tolerance (experiment.RATIO_FLOAT_ULPS)
            raise AdvancedRunRefused(f'{a.upper()}: rows were produced with gear ratio {rr:g} (motor position / joint angle) but the ADVANCED '
                                     f"drivetrain in the run metadata has {drv[a]['ratio']:g} — rows and metadata belong to different runs")
    d = {a: axis_demand(rows, a, drv[a]['ratio'], settle) for a in AXES}
    d['tracking'] = tracking_metrics(rows)
    ev = {a: evaluate(drv[a]['motor'], drv[a]['gearbox'], d[a], design_margin, a, solver=drv[a]['solver']) for a in AXES}
    for a in AXES:
        ev[a]['motor_source'] = drv[a]['motor_source']; ev[a]['gear_source'] = drv[a]['gear_source']
        ev[a]['mechanical_fit'] = assess(drv[a]['motor'], drv[a]['gearbox'])['verdict']       # per-axis selection: no graph attachment evaluated
        if drv[a]['solver'] == 'ADVANCED':
            ev[a]['reflected_inertia_status'] = 'J_rotor dynamically bound in the ADVANCED run (advanced.rotor_binding)'
            ev[a]['dynamic_mass_coupling'] = 'ADVANCED ENGINEERING MODE: rotor inertia (J_rotor + verified J_gear,in) dynamically bound per axis'
    label = drive_label(drv)
    cap = _capacity_from(drv, label)
    wind_speed = float(rows[-1].get('wind_speed_mps', 0.)) if rows else 0.
    ok = all(e['result'] in ('PASS', 'MARGINAL') for e in ev.values()) and d['tracking']['saturation_fraction'] < .05
    out = dict(demand=d, evaluation=ev, budget={a: torque_budget(d[a], ev[a], a) for a in AXES}, tracking=d['tracking'],
               wind_bound=wind_torque_bound(wind_speed), capacity=cap, ratio=cap['ratio'] if cap['ratio'] is not None else drv['az']['ratio'],
               ratio_source='ADVANCED run metadata per axis (' + ', '.join(f"{a.upper()} {drv[a]['ratio']:g}" for a in AXES) + '; cross-checked with the rows)',
               ratio_warning=None, evaluated_drive=dict(az_motor=drv['az']['motor'].id, el_motor=drv['el']['motor'].id,
                                                        az_gearbox=drv['az']['gearbox'].id, el_gearbox=drv['el']['gearbox'].id,
                                                        gearbox=drv['az']['gearbox'].id, label=label),
               why=why_works(ev, d['tracking']) if ok else why_failed(d, ev, d['tracking']), warnings=warnings,
               notes=[EFFICIENCY_NOTE] + ([damping_note()] if uses_fixture_motor(record, metadata) else []))
    req = ex._display_requirement(project) if pointing_requirement_deg is None else (float(pointing_requirement_deg) or None)
    out['verdict'] = ex.tracking_verdict(rows, out, req, settle, motors=(drv['az']['motor'], drv['el']['motor']))
    hist_axes = [a.upper() for a in AXES if 'HISTORICAL BINDING' in drv[a]['motor_source'] or 'HISTORICAL BINDING' in drv[a]['gear_source']]
    out['drive_status'] = ('ADVANCED ENGINEERING MODE drivetrain (per axis, from the run metadata) · '
                           + (f"design record used only for the HISTORICAL-BINDING parts of {'/'.join(hist_axes)}: "
                              + (ex._record_status(record) if record else ran['status'] if ran else 'BASELINE / SYNTHETIC RESEARCH CONFIGURATION') if hist_axes
                              else 'the design record was NOT used by this run (every axis ran its ADVANCED motor and gear selection)'))
    out['run_context'] = ctx
    return out


# ------------------------------------------------------------------------------------------------ export / metadata
def export_fields(metadata, rows=None):
    """Fields every DRIVE DESIGN export carries (experiment_metadata.json; CSV columns EXPORT_EXTRA_COLUMNS)."""
    ctx = run_context(metadata, rows)
    aid = dict(research_aid_label=RESEARCH_AID_LABEL) if ctx['estimator_kind'] in ('SENSOR_AIDED_CF', 'REALISTIC_AIDED_EKF') else {}
    return dict(aid, model_mode=ctx['model_mode'], advanced_engineering_mode=ctx['advanced_engineering_mode'],
                estimator_kind=ctx['estimator_kind'], estimator_label=ctx['estimator_label'],
                estimator_is_ground_truth_diagnostic=ctx['estimator_is_ground_truth_diagnostic'],
                estimator_diagnostic_label=ctx['estimator_diagnostic_label'], controller_label=ctx['controller_label'],
                per_axis_fidelity=ctx['per_axis'], solver=ctx['solver'])


def rotor_binding_text(metadata):
    """Truthful rotor-inertia binding text of an ADVANCED run (replaces the historical 'J_rotor NOT dynamically bound')."""
    binding = ((metadata or {}).get('advanced') or {}).get('rotor_binding') or {}
    parts = []
    for a in AXES:
        b = binding.get(a) or {}
        j = (b.get('J_axial_kg_m2') or {}).get('value') if isinstance(b.get('J_axial_kg_m2'), dict) else None
        if j is None:
            parts.append(f'{a.upper()} historical binding (rotor rigid body of the built scenario kept)')
        else:
            parts.append(f"{a.upper()} J_axial {j:g} kg m² [{b['J_axial_kg_m2'].get('status')}] × multiplier {b.get('coordinate_multiplier'):g} "
                         f"→ reflected {b.get('reflected_axial_kg_m2'):g} kg m²")
    return 'ADVANCED ENGINEERING MODE: rotor inertia dynamically bound per axis (advanced.rotor_binding) — ' + '; '.join(parts)


def row_extra(r, fields):
    """Per-row values of EXPORT_EXTRA_COLUMNS (ground-truth flag from the row when present)."""
    gt = r.get('estimator_is_ground_truth_diagnostic')
    gt = fields['estimator_is_ground_truth_diagnostic'] if gt is None else bool(gt) or fields['estimator_is_ground_truth_diagnostic']
    return [fields['model_mode'], fields['estimator_kind'], int(bool(gt)), fields.get('research_aid_label') or '', GT_LABEL if gt else fields['estimator_diagnostic_label'] or '']


def run_view_project(project, manifest):
    """Copy of `project` holding the conditions the manifest recorded for that run: sea, wind, maneuver, End, requirement, ADVANCED spec, heading, target, so
    spec_from_project and metadata describe the run, not what the user edited afterwards. Its installed parts stay today's: a drive is never read from it. That is
    drive_of_run."""
    from copy import deepcopy
    from marine_sat_sim.application.maneuvers import PREFIX, TYPES
    from marine_sat_sim.application.run_manifest import ADVANCED_KEY, REQUIREMENT_KEY
    from marine_sat_sim.visualization.wind_instrument import toward_rad
    from .apply import KEY
    view = deepcopy(project)
    keys = (REQUIREMENT_KEY, KEY, ADVANCED_KEY)
    view.display = dict({k: v for k, v in view.display.items() if k not in keys}, **deepcopy(manifest.get('display_keys') or {}))
    environment = manifest.get('environment') or {}
    sea, wind = environment.get('sea') or {}, environment.get('wind') or {}
    parts = {c.type: c for c in view.graph.components}
    recorded = dict(hs_m=sea.get('hs_m'), tp_s=sea.get('tp_s'), seed=sea.get('seed'))
    conditions = manifest.get('conditions') or {}
    parts['ocean'].parameters = dict(parts['ocean'].parameters, **(conditions.get('ocean') or {}), **{k: v for k, v in recorded.items() if v is not None and k not in (conditions.get('ocean') or {})})
    if conditions.get('satellite_longitude_deg') is not None:
        parts['satellite'].parameters = dict(parts['satellite'].parameters, longitude_deg=conditions['satellite_longitude_deg'])
    if wind.get('speed_m_s') is not None:
        parts['wind'].parameters = dict(parts['wind'].parameters, speed=wind['speed_m_s'])
    held = conditions.get('overrides') if isinstance(conditions.get('overrides'), dict) else view.experiment_overrides      # older record: gui/drive_design.export marks them NOT RECORDED
    overrides = {k: v for k, v in held.items() if not k.startswith(PREFIX)}
    maneuver = environment.get('maneuver') or {}
    if maneuver.get('type') in TYPES and (maneuver['type'] != TYPES[0] or maneuver.get('parameters')):
        overrides[PREFIX + 'type'] = TYPES.index(maneuver['type'])
        overrides.update({PREFIX + k: v for k, v in (maneuver.get('parameters') or {}).items()})
    if wind.get('from_deg') is not None:
        toward = toward_rad(wind['from_deg'])
        overrides['scenario.wind_heading_rad'] = float(toward - 2*math.pi if toward > math.pi else toward)
    overrides.pop('gearbox.ratio', None)
    ratio = (manifest.get('drive') or {}).get('ratio')
    if ratio is not None:
        overrides['gearbox.ratio'] = float(ratio)
    view.experiment_overrides = overrides
    if environment.get('duration_s') is not None:
        view.duration_s = float(environment['duration_s'])
    override = recorded_wind_override(manifest)
    if override is not None:                       # the speed that ran is not the project speed held above: experiment.metadata reads this
        view.display[RUN_WIND_KEY] = override
    return view


RUN_WIND_KEY = 'run_wind_override'                 # display key of a run_view_project only (never saved): the wind override of the run's manifest


def recorded_wind_override(manifest):
    """The ADVANCED wind override a run's manifest recorded: environment.wind (effective speed, gust, class key, project_wind_ignored) + its labels
    (conditions.wind_override_labels), labelled with its source. None when the run had no override (or the manifest is no record)."""
    from copy import deepcopy
    from marine_sat_sim.application.run_manifest import WIND_LABELS_KEY, WIND_OVERRIDE_KEYS
    data = manifest.to_dict() if hasattr(manifest, 'to_dict') else manifest
    wind = ((data or {}).get('environment') or {}).get('wind') if isinstance(data, dict) else None
    if not isinstance(wind, dict) or 'effective_speed_m_s' not in wind:
        return None
    labels = ((data.get('conditions') or {}).get(WIND_LABELS_KEY) or {}) if isinstance(data.get('conditions'), dict) else {}
    return dict({key: deepcopy(wind[key]) for key in WIND_OVERRIDE_KEYS if key in wind}, project_speed_m_s=wind.get('speed_m_s'),
                validity_label=labels.get('validity_label') or wind.get('validity_label'), labels=deepcopy(labels) or None,
                source='run manifest (environment.wind; conditions.wind_override_labels)')


def finite_or_blank(v):
    """Availability value for the CSV: a number, or '' (UNKNOWN is never written as 0)."""
    return '' if v is None or (isinstance(v, float) and not math.isfinite(v)) else v


__all__ = ['AdvancedRunRefused', 'is_advanced_run', 'estimator_info', 'run_context', 'context_lines', 'damping_note', 'uses_fixture_motor', 'drive_of_run', 'DRIVE_NOT_RECORDED', 'UNRECORDED',
           'advanced_drivetrain', 'capacity_for_run', 'capacity_text', 'hud_capacity', 'evaluate_for_run', 'export_fields', 'rotor_binding_text', 'drive_label', 'run_view_project',
           'EXPORT_EXTRA_COLUMNS', 'GT_LABEL', 'RUN_WIND_KEY', 'recorded_wind_override']

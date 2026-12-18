"""ADVANCED ENGINEERING MODE panel (dock) and its pure helpers for main.py / viewport.py.

HISTORICAL is the default and the untouched code path. ADVANCED is an explicit, labelled selection whose AdvancedSpec
(advanced/mode.py) is stored JSON-serialisable in project.display['advanced_mode'] (saved / reopened with the project).
The importer drops project.display, so the spec reaches the physics worker ONLY through
advanced/runner.AdvancedSimulationController.start_configuration(config, advanced=advanced_spec_for_run(project)).

Pure helpers (no Qt; importable headless and tested in tests/test_phase2_advanced_gui.py):
  stored(project) / store(project, mode, spec)   persistence of {'schema', 'mode', 'spec'}
  advanced_spec_for_run(project)                  the spec JSON dict when ADVANCED is selected, else None
  resolve_summary(spec, dt)                       every resolved number with its tag (advanced.mode.resolve), or the refusal
  run_block_reason(project)                       None, or why Run is refused in ADVANCED (resolve failed)
  hud_lines(row, metadata)                        ADVANCED banner + per-axis fidelity + travel margins + estimator for the HUD

CONSTANTS: none physical. STORE_SCHEMA / BANNER / labels are presentation; every number shown comes from resolve().
"""
from __future__ import annotations
import math

from marine_sat_sim.advanced.estimator import EstimatorSpec
from marine_sat_sim.advanced.mode import AdvancedSpec, MODEL_MODE, ROW_CODES, AXES, resolve, solver_method

KEY = 'advanced_mode'
STORE_SCHEMA = 'marinesat.gui.advanced-mode.v1'
HISTORICAL, ADVANCED = 'HISTORICAL', 'ADVANCED'
BANNER = ('ADVANCED ENGINEERING MODE — NOT THE HISTORICAL BASELINE · explicitly selected · every number tagged '
          'VERIFIED / DERIVED / ASSUMED / USER OVERRIDE · results are not comparable with frozen historical outputs')
DIAGNOSTIC_LABEL = 'DIAGNOSTIC ONLY — NOT A SENSOR'
THERMAL_PROXY_LABEL = 'THERMAL PROXY (RMS torque > T_cont; no thermal model)'   # review S2-10: user-facing name of *_thermal_exceeded
TAGS = ('VERIFIED', 'DERIVED', 'ASSUMED', 'USER OVERRIDE', 'USER INPUT', 'FIXTURE', 'UNKNOWN', 'USER SELECTION', 'DIAGNOSTIC')
M0, SENSOR_AIDED = 'M0', 'SENSOR_AIDED_CF'          # estimator choices of the panel: AIDED_CF without any aid / the simulated GNSS aid (advanced/sensor_aid.py)
AID_CORNER_NAMES = ('OPT', 'MID', 'PESS')            # the labelled synthetic corners of advanced/sensor_aid.AID_CORNERS
STORED_AID = 'STORED'                                # an aid of the stored spec that is none of the corners (a sweep cell, a heading arm): kept as it is
RESEARCH_TAG = 'RESEARCH / SYNTHETIC AID'            # = the first words of advanced/sensor_aid.RESEARCH_LABEL (locked by tests/test_redteam1_b.py)
M0_TEXT = 'M0 · AIDED_CF without any acceleration aid, accelerometer start: the tilt reads no truth'
SENSOR_LIMITS = ('LIMITS: the result depends on the fixture gyro bias being 0 (a real gyro would penalise a long tau); the OPT / MID / PESS profiles are '
                 'synthetic bounds, not product data (MID takes the unverified MTi-680G record value for sigma_v).')
DEFAULT_DT_S = .002          # the only solver step assert_runnable accepts (engineering/validation.py); used when no project dt is given


def aid_lines(aid):
    """One line per number of a simulated GNSS aid: value, tag and source (SensorAidSpec.provenance); nothing here is a product value."""
    from marine_sat_sim.advanced.sensor_aid import SensorAidSpec
    spec = SensorAidSpec.model_validate(aid); v, h = spec.velocity, spec.heading
    values = dict(aid_rate_hz=f'{v.rate_hz:g} Hz', aid_noise_std_m_s=f'{v.noise_std_m_s:g} m/s', aid_delay_s=f'{v.delay_s*1e3:g} ms',
                  aid_omega_a_rad_s=f'{v.omega_a_rad_s:g} rad/s', aid_gauss_markov=f'{v.gm_std_m_s:g} m/s @ {v.gm_tau_s:g} s' if v.gm_std_m_s else 'off',
                  aid_band_hz='off' if v.band_hz is None else f'{v.band_hz:g} Hz', aid_seed=str(spec.seed), aid_yaw='exact yaw',
                  heading_rate_hz='' if h is None else f'{h.rate_hz:g} Hz', heading_bias_deg='' if h is None else f'{h.bias_deg:g} deg',
                  heading_noise_std_deg='' if h is None else f'{h.noise_std_deg:g} deg', heading_tau_s='' if h is None else f'{h.tau_s:g} s',
                  heading_delay_s='' if h is None else f'{h.delay_s*1e3:g} ms')
    return [f"{key.replace('aid_', '').replace('_', ' ')}: {values.get(key, '')} — {tag} · {source}" for key, (tag, source) in spec.provenance().items()]


# ------------------------------------------------------------------------------------------------ persistence
def _spec_json(spec):
    return AdvancedSpec.model_validate(spec if spec is not None else {}).model_dump(mode='json')


def stored(project):
    """{'schema', 'mode', 'spec'} from project.display (HISTORICAL with an empty spec when absent)."""
    raw = (getattr(project, 'display', None) or {}).get(KEY) or {}
    mode = raw.get('mode', HISTORICAL)
    return dict(schema=STORE_SCHEMA, mode=mode if mode in (HISTORICAL, ADVANCED) else HISTORICAL, spec=_spec_json(raw.get('spec')))


def store(project, mode, spec):
    """Validate (AdvancedSpec, extra='forbid') and store JSON in project.display['advanced_mode']; returns the stored dict."""
    if mode not in (HISTORICAL, ADVANCED):
        raise ValueError(f'unknown mode {mode!r}')
    value = dict(schema=STORE_SCHEMA, mode=mode, spec=_spec_json(spec))
    project.display = dict(project.display or {}, **{KEY: value})
    return value


def advanced_spec_for_run(project):
    """The AdvancedSpec JSON dict to pass to AdvancedSimulationController.start_configuration(config, advanced=...) when
    ADVANCED ENGINEERING MODE is selected; None in HISTORICAL (parent controller path, byte-identical)."""
    s = stored(project)
    return s['spec'] if s['mode'] == ADVANCED else None


def project_dt(project):
    return float(getattr(project, 'dt_s', DEFAULT_DT_S) or DEFAULT_DT_S)


def run_block_reason(project):
    """None when Run may start; otherwise the reason (ADVANCED only: the spec does not resolve — fail closed)."""
    spec = advanced_spec_for_run(project)
    if spec is None:
        return None
    try:
        resolve(spec, project_dt(project))
    except Exception as exc:             # resolve fails closed with ValueError / pydantic ValidationError
        reason = f'ADVANCED ENGINEERING MODE refused: {_reason(exc)}'
        return reason + bus_guidance(spec) if 'bus voltage UNKNOWN' in reason else reason
    full = _spec_json(spec)
    for a in AXES:
        why = law_block_reason(((full[a].get('controller') or {}).get('law') or {}).get('family'), (full.get('estimator') or {}).get('kind'))
        if why:
            return f'ADVANCED ENGINEERING MODE refused: {a.upper()} {why}'
    return None


def bus_guidance(spec):
    """Where the operator supplies a missing drive supply: the axes whose selected motor needs one and the field to fill. Nothing is assumed:
    the product record carries no supply value, so the number is a USER INPUT."""
    spec = _spec_json(spec); need = {}
    for a in AXES:
        drive = spec[a].get('drive') or {}
        kind = needs_bus(((spec[a].get('motor') or {}).get('record_id')))
        if kind and drive.get('bus_voltage_V') is None and drive.get('supply_line_line_rms_V') is None:
            need[a] = kind
    if not need:
        return ''
    fields = ' / '.join(f"{a.upper()}: {'SUPPLY U_ll rms (PMSM)' if kind == 'U_ll' else 'DC BUS V'}" for a, kind in need.items())
    from marine_sat_sim.drive_design.apply import bus_note
    note = bus_note({f'{a}_motor': (spec[a].get('motor') or {}).get('record_id') for a in need})
    return (f' → ENTER the drive supply in the ADVANCED ENGINEERING MODE panel (DRIVETRAIN / CONTROLLER → bus; {fields}): USER INPUT, '
            f"the product record has no supply value and none is assumed.{' ' + note + '.' if note else ''} Or select HISTORICAL.")


def _reason(exc):
    text = str(exc).strip().splitlines()
    return ' '.join(x.strip() for x in text if x.strip())[:400] or repr(exc)


# ------------------------------------------------------------------------------------------------ resolve summary
def _fmt_value(v):
    if isinstance(v, float):
        return f'{v:.6g}'
    return str(v)


def fmt_tag(name, item):
    """'name = value [STATUS] formula · inputs · source · note' for one tag() dict of advanced/motor_models."""
    if not isinstance(item, dict) or 'status' not in item:
        return f'{name} = {_fmt_value(item)}'
    extra = []
    if item.get('formula'):
        extra.append(item['formula'])
    if item.get('inputs'):
        extra.append('inputs ' + ', '.join(f"{k}={_fmt_value(v['value'] if isinstance(v, dict) and 'value' in v else v)}"
                                           + (f" [{v['status']}]" if isinstance(v, dict) and 'status' in v else '') for k, v in item['inputs'].items()))
    if item.get('note'):
        extra.append(item['note'])
    if item.get('source'):
        extra.append('source: ' + str(item['source']))
    value = 'UNKNOWN' if item.get('value') is None and item['status'] == 'UNKNOWN' else _fmt_value(item.get('value'))
    return f"{name} = {value} [{item['status']}]" + (' · ' + ' · '.join(extra) if extra else '')


def resolve_summary(spec, dt_s=DEFAULT_DT_S, record=None):
    """{'ok', 'error', 'lines', 'resolved', 'gain_warnings'}: every number of the resolved spec with its tag, or the refusal reason.
    `record` = applied DRIVE DESIGN record (None = synthetic baseline): the drive the HISTORICAL-binding gains were designed for."""
    try:
        r = resolve(spec, dt_s)
    except Exception as exc:
        return dict(ok=False, error=_reason(exc), lines=[f'REFUSED (fail closed): {_reason(exc)}'], resolved=None, gain_warnings={})
    warn = gain_mismatch(spec, record)
    lines = [f'{MODEL_MODE} · dt {dt_s:g} s · {solver_method(r)}']
    lines += [f'!!! {a.upper()} {PREVIOUS_GAINS_WARNING}: {w}' for a, w in warn.items() if w]
    for a in AXES:
        ax = r.axes[a]; A = a.upper()
        if ax.motor is None:
            lines.append(f'{A} MOTOR / DRIVE: HISTORICAL BINDING kept (built scenario: fixture or applied DRIVE DESIGN role override) · integrator RK4 · CORE_BARRIER')
        else:
            m = ax.motor
            lines.append(f'{A} MOTOR: {m.name} [{m.adapter}] · fidelity {ax.level} ({_level_text(ax.level)}) · integrator {ax.integrator} · drive {ax.drive_model}'
                         + (f' · dt/τe {ax.dt_over_tau_e:.3g} [DERIVED dt/(L/R)]' if ax.dt_over_tau_e else ''))
            for k, v in m.values.items():
                lines.append('    ' + fmt_tag(k, v))
            for note in m.notes:
                lines.append('    note: ' + note)
            for k in ('V_bus', 'I_lim', 'speed_max', 'thermal_window_s'):
                if ax.drive.get(k) is not None:
                    lines.append('    drive ' + fmt_tag(k, ax.drive[k]))
            if ax.drive.get('thermal_window_s') is not None:
                lines.append(f'    {THERMAL_PROXY_LABEL} (row flag {a}_thermal_exceeded; key name kept for compatibility)')
            if m.record_id in ('synthetic.baseline.motor', 'fixture'):
                from marine_sat_sim.drive_design.run_context import damping_note
                lines.append('    note: ' + damping_note())
            if ax.drive.get('speed_policy'):
                lines.append('    drive speed policy: ' + ax.drive['speed_policy'])
        if ax.gear is None:
            lines.append(f'{A} GEAR: HISTORICAL BINDING kept (shared ratio of the built scenario)')
        else:
            lines.append(f"{A} GEAR: {ax.gear.get('name')}")
            for k in ('ratio', 'input_inertia_kg_m2', 'efficiency'):
                lines.append('    ' + fmt_tag(k, ax.gear[k]))
        if ax.encoder is None:
            lines.append(f'{A} ENCODER: HISTORICAL BINDING kept (fixture counts)')
        else:
            lines.append(f"{A} ENCODER: {ax.encoder.get('name') or 'fixture counts'}")
            for k in ('counts', 'noise_std_rad', 'mounting'):
                if ax.encoder.get(k) is not None:
                    lines.append('    ' + fmt_tag(k, ax.encoder[k]))
        if ax.controller is None:
            lines.append(f'{A} CONTROLLER: HISTORICAL BINDING kept (control/pid.py with the built gains)'
                         + (f' — {PREVIOUS_GAINS_WARNING}' if warn.get(a) else ''))
        else:
            tail = (f' — {DESIGNED_LABEL}' if ax.controller.design is not None
                    else (f' — {PREVIOUS_GAINS_WARNING}' if warn.get(a) else ''))
            lines.append(f'{A} CONTROLLER: {ax.controller.label()}{tail}')
            for k, (status, text) in ax.controller.provenance().items():
                lines.append(f'    {k} [{status}] {text}')
    est = r.estimator
    if est is None:
        lines.append('ESTIMATOR: HISTORICAL BINDING kept (HISTORICAL_CF, sensors/imu.py)')
    else:
        lines.append(f'ESTIMATOR: {est.display_label()}' + (f' — {DIAGNOSTIC_LABEL}' if DIAGNOSTIC_LABEL not in est.label() and est.kind == 'GROUND_TRUTH_DIAGNOSTIC' else ''))
        for k, (status, text) in est.provenance().items():
            lines.append(f'    {k} [{status}] {text}')
    lines.append(f'NUMERICS: request {r.spec.numerics.integrator} · engine {r.engine} · sub-steps {r.substeps}')
    return dict(ok=True, error=None, lines=lines, resolved=r, gain_warnings=warn)


# ------------------------------------------------------------------------------------------------ controller gains vs drive (D5)
DESIGNED_LABEL = 'DESIGNED FOR SELECTED DRIVE (design_axis)'
PREVIOUS_GAINS_WARNING = 'CONTROLLER GAINS FROM PREVIOUS DRIVE — not designed for the selected drivetrain'
_FIXTURE_IDS = ('fixture', 'synthetic.baseline.motor')


def record_drive(record):
    """Per-axis drive the HISTORICAL-binding PID gains were designed for: the applied DRIVE DESIGN record, else the
    synthetic baseline (fixture motor + baseline gearbox). {axis: dict(motor=id, gear=id, ratio=float, label)}."""
    from marine_sat_sim.drive_design.products import BASELINE_MOTOR, BASELINE_GEARBOX
    if record:
        from marine_sat_sim.drive_design.apply import catalogue
        _, gears = catalogue(); g = gears.get(record.get('gearbox'))
        ratio = float(g.ratio) if g is not None else None
        return {a: dict(motor=record.get(f'{a}_motor'), gear=record.get('gearbox'), ratio=ratio,
                        label=f"{record.get(f'{a}_motor')} + {record.get('gearbox')} (applied DRIVE DESIGN record)") for a in AXES}
    return {a: dict(motor=BASELINE_MOTOR.id, gear=BASELINE_GEARBOX.id, ratio=float(BASELINE_GEARBOX.ratio),
                    label=f'{BASELINE_MOTOR.id} + {BASELINE_GEARBOX.id} (synthetic baseline)') for a in AXES}


def _norm_motor(mid):
    return 'synthetic.baseline.motor' if mid in _FIXTURE_IDS else mid


def drive_differs(axis_spec, designed_for):
    """Reason text when the per-axis ADVANCED drive selection differs from `designed_for` (record_drive()[axis]), else None.
    Only a selected motor / gear counts (HISTORICAL BINDING keeps the built drive)."""
    ax = axis_spec or {}; out = []
    motor = (ax.get('motor') or {}).get('record_id')
    if motor is not None and _norm_motor(motor) != _norm_motor(designed_for.get('motor')):
        out.append(f"motor {motor} ≠ {designed_for.get('motor')}")
    gear = ax.get('gear')
    if gear:
        if gear.get('record_id') is not None and gear.get('ratio') is None:
            if gear['record_id'] != designed_for.get('gear'):
                out.append(f"gear {gear['record_id']} ≠ {designed_for.get('gear')}")
        else:
            from marine_sat_sim.drive_design.experiment import ratio_matches
            r = gear.get('ratio')
            if r is None or designed_for.get('ratio') is None or not ratio_matches(float(r), float(designed_for['ratio'])):
                out.append(f"ratio {r} ≠ {designed_for.get('ratio')}")
    return '; '.join(out) or None


def _lab_designs_itself(controller):
    """A Lab law designs its gains from its params, except PASSTHROUGH_PID without params.gains (it runs the installed PID)."""
    if controller.get('kind') != 'LAB':
        return False
    law = controller.get('law') or {}
    return not (law.get('family') == 'PASSTHROUGH_PID' and (law.get('params') or {}).get('gains') is None)


def _keeps_built_gains(axis_spec):
    c = (axis_spec or {}).get('controller') or {}
    return c.get('gains') is None and c.get('design') is None  and not _lab_designs_itself(c)


def gain_mismatch(spec, record=None):
    """{axis: None | reason} — reason when the axis selects a drive different from the one the HISTORICAL-binding gains
    were designed for AND its controller keeps those gains (no explicit gains, no design request)."""
    spec = _spec_json(spec); drv = record_drive(record); out = {}
    for a in AXES:
        why = drive_differs(spec[a], drv[a])
        out[a] = (f"{why} (gains designed for {drv[a]['label']})" if why and _keeps_built_gains(spec[a]) else None)
    return out


def _drive_signature(axis_spec):
    ax = axis_spec or {}
    return json_key((ax.get('motor') or {}).get('record_id'), ax.get('gear'))


def json_key(*values):
    import json
    return json.dumps(values, sort_keys=True, default=str)


def default_design_on_drive_change(previous, edited, record=None):
    """(spec, axes) — for every axis whose motor / gear selection CHANGED in this edit to a drive different from the one the
    built gains were designed for, and whose controller keeps the built gains, request control.design_axis (controller
    'design': {} with the selected kind). An axis whose drive did not change is left as the user set it, so unticking
    'design gains' afterwards is an explicit choice to keep the previous drive's gains (then gain_mismatch warns)."""
    prev, new = _spec_json(previous), _spec_json(edited); drv = record_drive(record); changed = []
    for a in AXES:
        if _drive_signature(prev[a]) == _drive_signature(new[a]):
            continue
        if drive_differs(new[a], drv[a]) and _keeps_built_gains(new[a]) and (new[a].get('controller') or {}).get('kind') != 'LAB':   # LAB refuses a design request: gain_mismatch warns
            c = dict(new[a].get('controller') or {'kind': 'HISTORICAL_PID'}); c['design'] = {}
            new[a] = dict(new[a], controller=c); changed.append(a)
    return _spec_json(new), changed


# ------------------------------------------------------------------------------------------------ preserve unedited fields (D8)
_EST_WIDGET_KEYS = ('kind', 'tau_s', 'accel_aid_error_fraction')
_CTRL_WIDGET_KEYS = ('kind', 'design', 'az_unwrap', 'stop_aware_anti_windup')


def merge_unedited(previous, edited):
    """The widget spec `edited` with the fields the panel has no widget for carried over from `previous` when the
    corresponding selection is unchanged: estimator ki / accel_aid / init / ideal_command_columns (same kind); motor
    overrides (same record); drive thermal window (same motor); gear ratio override / inertia (same record); encoder noise
    (same record); controller gains / keep-out / hysteresis (same kind, no design request ticked)."""
    prev, new = _spec_json(previous), _spec_json(edited)
    pe, ne = prev.get('estimator'), new.get('estimator')
    if pe and ne and pe.get('kind') == ne.get('kind'):
        new['estimator'] = dict(pe, **{k: ne[k] for k in _EST_WIDGET_KEYS if k in ne})
    for a in AXES:
        pa, na = prev[a], dict(new[a])
        pm, nm = pa.get('motor'), na.get('motor')
        if pm and nm and pm.get('record_id') == nm.get('record_id'):
            na['motor'] = dict(nm, overrides=pm.get('overrides') or nm.get('overrides') or {})
            if pa.get('drive', {}).get('thermal_window_s') is not None and na.get('drive', {}).get('thermal_window_s') is None:
                na['drive'] = dict(na.get('drive') or {}, thermal_window_s=pa['drive']['thermal_window_s'])
        pg, ng = pa.get('gear'), na.get('gear')
        if pg and ng and pg.get('record_id') is not None and pg.get('record_id') == ng.get('record_id'):
            na['gear'] = dict(pg, **{k: v for k, v in ng.items() if k == 'record_id'})
        elif pg and ng and pg.get('record_id') is None and ng.get('record_id') is None:
            na['gear'] = dict(pg, **{k: ng[k] for k in ('ratio', 'ratio_reason') if k in ng})
        pn, nn = pa.get('encoder'), na.get('encoder')
        if pn and nn and pn.get('record_id') == nn.get('record_id'):
            na['encoder'] = dict(nn, **{k: pn[k] for k in ('noise_std_rad', 'noise_reason') if pn.get(k) is not None})
        pc, nc = pa.get('controller'), na.get('controller')
        if pc and nc and pc.get('kind') == nc.get('kind') and nc.get('design') is None:
            keep = {k: v for k, v in pc.items() if k not in _CTRL_WIDGET_KEYS and k != 'design'}
            na['controller'] = dict(nc, **keep)
        elif pc and pc.get('gains') is not None and nc is None and pc.get('kind') == 'HISTORICAL_PID':
            na['controller'] = dict(pc)             # explicit HISTORICAL_PID gains have no widget: keep them
        new[a] = na
    return _spec_json(new)


def _level_text(level):
    from marine_sat_sim.advanced.motor_models import LEVEL_TEXT
    return LEVEL_TEXT.get(level, 'historical binding kept')


# ------------------------------------------------------------------------------------------------ HUD
_INV = {k: {v: n for n, v in m.items()} for k, m in ROW_CODES.items()}


def is_advanced(row, metadata):
    return bool((metadata or {}).get('model_mode') == MODEL_MODE or (row or {}).get('advanced_engineering_mode'))


_UNKNOWN_RECORD = object()


def _axis_spec_from_resolved(axis):
    """Spec-shaped per-axis dict (motor record, gear record / ratio, controller) from metadata['advanced']['resolved']['axes'][a]."""
    axis = axis or {}; out = {}
    m = axis.get('motor')
    if m:
        out['motor'] = dict(record_id=m.get('record_id'))
    g = axis.get('gear')
    if g:
        ratio = g.get('ratio'); ratio = ratio.get('value') if isinstance(ratio, dict) else ratio
        out['gear'] = dict(record_id=g.get('record_id'), ratio=None if g.get('record_id') else ratio)
    if axis.get('controller'):
        out['controller'] = axis['controller']
    return out


def run_gain_warnings(metadata, record=_UNKNOWN_RECORD):
    """{axis: reason or None} for an ADVANCED run record: an axis that ran a selected motor / gear with the built
    (HISTORICAL-binding) gains. `record` = DRIVE DESIGN record active at run start (None = synthetic baseline); when it is
    not known every such axis is flagged (the gains were never designed for the selected drive by design_axis)."""
    axes = (((metadata or {}).get('advanced') or {}).get('resolved') or {}).get('axes') or {}
    out = {}
    for a in AXES:
        ax = _axis_spec_from_resolved(axes.get(a))
        if not (ax.get('motor') or ax.get('gear')) or not _keeps_built_gains(ax):
            out[a] = None; continue
        if record is _UNKNOWN_RECORD:
            out[a] = 'selected drivetrain run with the built gains (design record at run start not known)'; continue
        drv = record_drive(record)[a]; why = drive_differs(ax, drv)
        out[a] = f"{why} (gains designed for {drv['label']})" if why else None
    return out


def hud_lines(row, metadata, record=_UNKNOWN_RECORD):
    """HUD lines of an ADVANCED run (empty list for a HISTORICAL run): banner, per-axis fidelity / integrator / drive model
    (run metadata, else the numeric row codes of mode.ROW_CODES), instantaneous travel margins (az/el_travel_margin_rad of
    advanced/control.py hooks; 'held' when *_command_valid = 0) and the estimator kind (DIAGNOSTIC label for ground truth)."""
    row = row or {}; metadata = metadata or {}
    if not is_advanced(row, metadata):
        return []
    adv = metadata.get('advanced') or {}
    lines = [BANNER.split(' · ')[0]]
    per = adv.get('per_axis') or {}
    parts = []
    for a in AXES:
        p = per.get(a)
        if p:
            fid, integ, drive = p.get('fidelity'), p.get('integrator'), p.get('drive_model')
        else:
            code = lambda kind: _INV[kind].get(int(row[f'{a}_{kind}_code'])) if f'{a}_{kind}_code' in row else None
            fid, integ, drive = code('fidelity'), code('integrator'), code('drive_model')
        parts.append(f"{a.upper()} {fid or '—'} · {integ or '—'} · {drive or '—'}")
    lines.append('FIDELITY  ' + '   |   '.join(parts))
    margins = []
    for a in AXES:
        key = f'{a}_travel_margin_rad'
        if key in row:
            held = row.get(f'{a}_command_valid', 1.) == 0.
            margins.append(f"{a.upper()} {math.degrees(float(row[key])):.2f}°" + (' (held)' if held else '')
                           + (' KINEMATICALLY UNREACHABLE' if row.get(f'{a}_kinematic_unreachable') == 1. else ''))
    if margins:
        lines.append('TRAVEL MARGIN  ' + ' · '.join(margins))
    est = (adv.get('hook_labels') or {}).get('estimator_display_label') or adv.get('estimator_label') or ((adv.get('hook_labels') or {}).get('estimator_kind'))
    gt = row.get('estimator_is_ground_truth_diagnostic') == 1. or (est and 'GROUND_TRUTH' in str(est))
    text = 'ESTIMATOR  ' + (str(est) if est else 'HISTORICAL_CF (historical binding)')
    if gt and DIAGNOSTIC_LABEL not in text:
        text += f' — {DIAGNOSTIC_LABEL}'
    if 'attitude_command_error_deg' in row and row.get('estimator_columns_valid', 1.) == 1.:
        text += f" · command error vs truth {float(row['attitude_command_error_deg']):.3f}°"
    lines.append(text)
    for a, w in _cached_gain_warnings(metadata, record).items():
        if w:
            lines.append(f'{a.upper()} {PREVIOUS_GAINS_WARNING}')
    return lines


_GAIN_CACHE = {'key': None, 'refs': None, 'value': None}


def _cached_gain_warnings(metadata, record):
    """run_gain_warnings() is constant for one run (metadata + record captured at run start) but needs the product
    catalogue (~80 ms measured on a real record); hud_lines runs every presented frame, so it is evaluated once per
    (metadata, record) object pair. The objects are held, so an id can never be reused while cached."""
    key = (id(metadata), id(record))
    if _GAIN_CACHE['key'] != key or _GAIN_CACHE['refs'] is None or _GAIN_CACHE['refs'][0] is not metadata or _GAIN_CACHE['refs'][1] is not record:
        _GAIN_CACHE.update(key=key, refs=(metadata, record), value=run_gain_warnings(metadata, record))
    return _GAIN_CACHE['value']


def hud_alert(row, metadata, record=_UNKNOWN_RECORD):
    """True when the HUD must show the ADVANCED lines in red (ground-truth diagnostic run, or gains from a previous drive)."""
    return any(DIAGNOSTIC_LABEL in line or PREVIOUS_GAINS_WARNING in line for line in hud_lines(row, metadata, record))


# ------------------------------------------------------------------------------------------------ choices (pure)
def motor_choices():
    """[(label, record_id or None)] : HISTORICAL (keep binding), fixture, then the verified library motors with their level."""
    from marine_sat_sim.advanced import motor_models as mm
    out = [('HISTORICAL BINDING (keep built motor)', None), ('Synthetic fixture motor (FIXTURE, LEVEL A)', 'fixture')]
    motors, _ = mm.library()
    for mid, m in motors.items():
        if mid == 'synthetic.baseline.motor':
            continue
        out.append((f'{m.manufacturer} {m.model}', mid))
    return out


def fidelity_label(record_id):
    """'LEVEL A full electrical … · missing …' for a motor choice (fixture / None handled)."""
    from marine_sat_sim.advanced import motor_models as mm
    if record_id is None:
        return 'HISTORICAL BINDING (built scenario motor)'
    if record_id == 'fixture':
        return mm.LEVEL_TEXT['A'] + ' · FIXTURE values (synthetic research fixture)'
    level, missing = mm.classify(record_id)
    return mm.LEVEL_TEXT[level] + (f" · missing: {', '.join(missing)}" if missing else '')


def needs_bus(record_id):
    """'U_ll' (PMSM: supply line-line rms REQUIRED), 'V_bus' (record has none), or None (record / ASSUMED nominal available)."""
    from marine_sat_sim.advanced import motor_models as mm
    if record_id in (None, 'fixture'):
        return None
    m = mm.adapt(record_id)
    if m.level == 'B':
        return None
    if m.v('V_bus') is not None:
        return None
    return 'U_ll' if m.adapter == 'PMSM_DC_EQUIVALENT' else 'V_bus'


def gear_choices():
    from marine_sat_sim.advanced import motor_models as mm
    _, gears = mm.library()
    out = [('HISTORICAL BINDING (built shared ratio)', None)]
    out += [(f'{g.manufacturer} {g.model} (i={g.ratio:g})', gid) for gid, g in gears.items()]
    out.append(('USER RATIO (no gearbox record)', 'USER'))
    return out


def encoder_choices():
    """[(label, record_id or None, bit options or None, fixed counts or None)]."""
    from marine_sat_sim.advanced import motor_models as mm
    from marine_sat_sim.advanced.mode import _bit_options
    out = [('HISTORICAL BINDING (fixture counts)', None, None, None)]
    for rid, rec in mm.records().items():
        if rec.component_type != 'ENCODER':
            continue
        counts, _ = mm._raw(rec, 'positions_per_revolution')
        opts = None if counts is not None else _bit_options(rec)
        level = 'LEVEL C reference only' if (counts is None and opts is None) else ('VERIFIED counts' if counts is not None else 'ordered variant required')
        out.append((f'{rec.manufacturer} {rec.model} · {level}', rid, sorted(opts) if opts else None, int(counts) if counts is not None else None))
    return out



# ------------------------------------------------------------------------------------------------ Controller Lab / estimator / wind (pure)
NO_LAW = '__NO_LAW__'
NO_LAW_TEXT = 'NONE — controller kind above'
GROUND_TRUTH = 'GROUND_TRUTH_DIAGNOSTIC'
WIND_MAIN_NOTE = ('The main wind bar keeps its 0-20 m/s NORMAL envelope. Above 20 m/s the documented way is this override '
                  '(refused above the highest reference bound, with its source).')
PENDING_TEXT, APPLIED_TEXT, ACTIVE_TEXT = 'PENDING (edited, NOT applied)', 'APPLIED (stored, runs next)', 'ACTIVE IN LAST RUN (from the run record)'
NO_RUN = 'NONE — no run recorded'


def law_rows():
    """Registry rows (advanced/controllers.describe): name, state, reason, executable, diagnostic. Read at call time: never cached."""
    from marine_sat_sim.advanced.controllers import describe
    return describe()


def law_text(row):
    """'FAMILY — STATE' (+ the diagnostic label) of one registry row."""
    from marine_sat_sim.advanced.controllers import DIAGNOSTIC_LABEL as LAW_DIAGNOSTIC
    return f"{row['name']} — {row['state']}" + (f' — {LAW_DIAGNOSTIC}' if row['diagnostic'] else '')


def law_block_reason(family, estimator_kind):
    """None, or why a law selection is refused: not an executable family, or a DIAGNOSTIC family without the GROUND_TRUTH_DIAGNOSTIC estimator
    (the law refuses at design otherwise). family None = no law."""
    if family is None:
        return None
    from marine_sat_sim.advanced.controllers import DIAGNOSTIC_LABEL as LAW_DIAGNOSTIC, FAMILIES, executable, is_diagnostic, state
    if family not in FAMILIES:
        return f'unknown controller family {family}'
    if not executable(family):
        return f'{family} is {state(family)} and cannot be selected: {FAMILIES[family].reason}'
    if is_diagnostic(family) and estimator_kind != GROUND_TRUTH:
        return (f'{family} ({LAW_DIAGNOSTIC}) is defined with the {GROUND_TRUTH} estimator; the selected estimator is '
                f"{estimator_kind or 'HISTORICAL_CF'}, so the law refuses to run: set the ATTITUDE ESTIMATOR to {GROUND_TRUTH}")
    return None


def law_provenance(law):
    """Lines 'name: value [LABEL] note' for one law dict {family, params, reference}: every key the user typed is USER, the command-filter defaults
    are ASSUMED / DERIVED, the family's own defaults are resolved at install and recorded in the run record (inputs_record)."""
    ref = law.get('reference') or {}
    zeta = ref.get('zeta_f', 1.0)
    out = [f"w_f: {'DERIVED at install (controllers/reference.py)' if ref.get('w_f_rad_s') is None else format(ref['w_f_rad_s'], 'g') + ' rad/s [USER]'}",
           f"zeta_f: {zeta:g} [{'DEFAULT · ASSUMED critically damped' if zeta == 1.0 else 'USER'}]",
           f"rate filter: {'DERIVED at install' if ref.get('rate_filter_s') is None else format(ref['rate_filter_s'], 'g') + ' s [USER]'}"]
    out += [f'{k}: {v} [USER]' for k, v in (law.get('params') or {}).items()]
    out.append('other family parameters: DEFAULT of the family, resolved at install and recorded in the run record')
    return out


def wind_badge(speed_m_s, vcrit_mps=None):
    """{'lines', 'refused', 'reason', 'class'} of an ADVANCED wind override speed: class label + bound provenance, the stress label above 20 m/s,
    the forward-speed note and the tracking region (NOT DETERMINED without a known Vcrit). Above 56.6 m/s the override is refused with the bound's source."""
    from marine_sat_sim.advanced import wind as W
    cls = W.validity_class(speed_m_s)
    lines = [W.validity_label(speed_m_s), 'BOUND: ' + W.bound_provenance(speed_m_s)]
    if speed_m_s > W.NORMAL_MAX_MPS:
        lines.append(W.STRESS_LABEL)
    lines += [W.FORWARD_SPEED_LABEL, 'TRACKING REGION: ' + W.tracking_region(speed_m_s, vcrit_mps)]
    refused = cls == W.CLASS_OUTSIDE
    reason = f'wind speed {speed_m_s:g} m/s is {W.CLASS_LABELS[cls]}; bound source: {W.BOUND_SOURCE}' if refused else None
    return {'lines': lines, 'refused': refused, 'reason': reason, 'class': cls}


def estimator_truth_use(est):
    """One line of what an EstimatorSpec takes from the simulated truth (EstimatorSpec.truth_use). Display only: never stored, never in an identity."""
    t = est.truth_use()
    return f"TILT: {t['tilt']} · YAW: {t['yaw']} · LOS: {t['los']} · {t['status']}"


def choice_estimator(choice):
    """The EstimatorSpec a panel estimator choice stands for (defaults), used for the truth-use text of the choice."""
    from marine_sat_sim.advanced import estimator as E
    from marine_sat_sim.advanced.sensor_aid import aid_corner
    if choice == 'REALISTIC_AIDED_EKF':
        return E.realistic_aided_spec()
    if choice == SENSOR_AIDED:
        return E.sensor_aided_spec(aid_corner('MID'))
    if choice == M0:
        return E.EstimatorSpec(kind='AIDED_CF', accel_aid='NONE', init='ACCELEROMETER')
    return E.EstimatorSpec(kind=choice)


def lab_state(spec):
    """{'az': law dict | None, 'el': ..., 'wind': dict | None} of a stored spec: the Controller Lab law of each LAB axis and the wind override."""
    spec = _spec_json(spec); out = {}
    for a in AXES:
        c = spec[a].get('controller') or {}
        out[a] = c.get('law') if c.get('kind') == 'LAB' and c.get('law') else None
    out['wind'] = spec.get('wind')
    return out


def _law_or_kind(axis_spec):
    c = (axis_spec or {}).get('controller') or {}
    law = c.get('law')
    return law.get('family') if c.get('kind') == 'LAB' and isinstance(law, dict) else c.get('kind', 'HISTORICAL_PID')


def wind_text(wind):
    """Wind override of a stored AdvancedWindSpec dict (None = the project wind of the main bar)."""
    if not wind:
        return 'project wind (main bar)'
    speed = wind.get('speed_m_s')
    where = 'project speed' if speed is None else f'{speed:g} m/s [{wind_badge(speed)["class"]}]'
    return f"OVERRIDE {where} · gust gain {wind.get('gust_gain', 0):g} · seed {wind.get('gust_seed', 0)}"


def applied_summary(mode, spec):
    """One line of the stored (applied) selection: mode, per-axis law or controller kind, estimator kind, wind override."""
    spec = _spec_json(spec)
    est = (spec.get('estimator') or {}).get('kind', 'HISTORICAL_CF')
    return f'{mode} · ' + ' · '.join(f'{a.upper()} {_law_or_kind(spec[a])}' for a in AXES) + f' · estimator {est} · wind {wind_text(spec.get("wind"))}'


def active_summary(record):
    """One line of what the LAST RUN used, read from its manifest/record (never from widgets); NO_RUN without a record."""
    data = record.to_dict() if hasattr(record, 'to_dict') else record
    if not isinstance(data, dict) or not data:
        return NO_RUN
    run_id = (data.get('run') or {}).get('run_id') or data.get('manifest_id')
    head = f'RUN {run_id} · ' if run_id else ''
    if data.get('model_mode') != 'ADVANCED' or not isinstance(data.get('advanced_spec'), dict):
        return head + 'HISTORICAL run (frozen path): no ADVANCED law, estimator or wind override'
    spec = data['advanced_spec']
    wind = ((data.get('environment') or {}).get('wind')) or {}
    if 'effective_speed_m_s' in wind:
        gust = wind.get('gust') or {}
        wtext = f"OVERRIDE {wind['effective_speed_m_s']:g} m/s [{wind.get('validity_class')}] · gust gain {gust.get('gain', 0):g} · seed {gust.get('seed', 0)}"
    else:
        wtext = 'project wind' + (f" {wind['speed_m_s']:g} m/s" if wind.get('speed_m_s') is not None else '')
    est = (spec.get('estimator') or {}).get('kind', 'HISTORICAL_CF')
    return head + ' · '.join(f'{a.upper()} {_law_or_kind(spec.get(a))}' for a in AXES) + f' · estimator {est} · wind {wtext}'


LAB_WARNING_FLAGS = ('NOT MET', 'NOT ENFORCEABLE', 'EXCEEDS', 'WIDENED')


def law_design_lines(metadata, rows=None):
    """Lines of the law design warnings (MIN ZETA NOT MET, REACHING CONDITION NOT ENFORCEABLE, STA LIMIT CYCLE EXCEEDS REQUIREMENT, BOUNDARY LAYER
    WIDENED) of every Lab axis, from metadata.advanced.controller_lab.axes.<a>.outputs_record (min_zeta_met / achieved_zeta also from
    advanced.hook_labels when the record does not carry them), and the chattering metric {a}_lab_du_reversals_per_s of the rows. Display only."""
    advanced = (metadata or {}).get('advanced') or {}
    axes = ((advanced.get('controller_lab') or {}).get('axes')) or {}
    labels = advanced.get('hook_labels') or {}
    out = []
    for a in AXES:
        axis = axes.get(a)
        if not isinstance(axis, dict):
            continue
        rec = axis.get('outputs_record') if isinstance(axis.get('outputs_record'), dict) else {}
        hooked = labels.get(f'{a}_controller_lab') if isinstance(labels.get(f'{a}_controller_lab'), dict) else {}
        warnings = [str(w) for w in (rec.get('warnings') or []) if any(flag in str(w) for flag in LAB_WARNING_FLAGS)]
        label = rec.get('zeta_label')
        if isinstance(label, str) and 'NOT MET' in label and not any(label in w or w in label for w in warnings):
            warnings.append(label)
        met = rec['min_zeta_met'] if 'min_zeta_met' in rec else hooked.get('min_zeta_met')
        if met is False and not any('MIN ZETA NOT MET' in w for w in warnings):
            zeta = rec['achieved_zeta'] if 'achieved_zeta' in rec else hooked.get('achieved_zeta')
            warnings.append('MIN ZETA NOT MET' + (f': achieved zeta {zeta:.3f}' if isinstance(zeta, (int, float)) else ''))
        out += [f"{a.upper()} {axis.get('family', 'LAB')} DESIGN WARNING: {w}" for w in warnings]
        column = f'{a}_lab_du_reversals_per_s'
        if column in (axis.get('columns') or ()):
            values = [r[column] for r in (rows or ()) if isinstance(r, dict) and isinstance(r.get(column), (int, float))]
            out.append(f'{a.upper()} CHATTERING: du reversals/s mean {sum(values)/len(values):.3g}, max {max(values):.3g} (no threshold applied)' if values
                       else f'{a.upper()} CHATTERING: not evaluated (rows not available)')
    return out


def run_result_lines(result, rows, record, metadata=None):
    """Lines of a finished run: the result through run_verdict.display_result, the failure class with its evidence and next step, and the MPC label
    (mpc.run_label) for an axis whose law is MPC. result None = NOT RECORDED."""
    from marine_sat_sim.application import run_verdict, failure_class as fc
    if not isinstance(result, dict):
        return ['LAST RUN RESULT: NOT RECORDED']
    shown = run_verdict.display_result(result, rows or None, record)
    lines = [run_verdict.result_line(shown)]
    lines += law_design_lines(metadata, rows)
    failure = shown.get('failure_class') if isinstance(shown, dict) else None
    if isinstance(failure, dict):
        lines += fc.detail_lines(failure)
        step = run_verdict.shown_next_step(shown)
        if step and step != fc.next_of(failure):
            lines.append(f'NEXT: {step}')
    if record is not None:
        from marine_sat_sim.advanced.controllers import mpc
        for a, family in fc.law_families(record).items():
            if family == 'MPC':
                label = mpc.run_label(rows, a) if rows else None
                lines.append(f"{a.upper()} MPC: " + (label or ('every tick solved' if rows else 'rows not available (label not evaluated)')))
    return lines


# ------------------------------------------------------------------------------------------------ Qt panel
try:
    from PySide6.QtCore import Qt, QTimer
    from PySide6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel, QComboBox, QDoubleSpinBox, QCheckBox,
                                   QGroupBox, QPlainTextEdit, QLineEdit, QSpinBox, QPushButton)
    from .numbers import DecimalSpinBox, announce
    QT_AVAILABLE = True
except ImportError:                      # headless use of the pure helpers above (viewport / main import with Qt present)
    QT_AVAILABLE = False
    QWidget = object


if QT_AVAILABLE:
    class _RateSpinBox(DecimalSpinBox):
        """Rate filter time constant: -1 is the DERIVED sentinel, every other negative value is rejected (not read as DERIVED)."""
        def _typed(self, text):
            value, reason = super()._typed(text)
            if value is not None and -1. < value < 0.:
                return None, f'{self._body(text)} is not a rate filter time constant: use 0 or more, or -1 for DERIVED'
            return value, reason


class AdvancedModePanel(QWidget):
    """'ADVANCED ENGINEERING MODE' dock content. Every change validates the spec, stores it in project.display and refreshes
    the resolve summary; Run is refused (run_block_reason) while ADVANCED does not resolve."""

    def __init__(self, main):
        super().__init__(); self.main = main; self.pending_error = None; self._syncing = False
        root = QVBoxLayout(self); root.setContentsMargins(6, 6, 6, 6); root.setSpacing(6)
        self.banner = QLabel(BANNER); self.banner.setObjectName('advancedBanner'); self.banner.setWordWrap(True)
        self.banner.setStyleSheet('background: #5a3a00; color: #ffcf80; font-weight: bold; padding: 4px;'); root.addWidget(self.banner)
        top = QHBoxLayout(); top.addWidget(QLabel('MODE'))
        self.mode = QComboBox(); self.mode.setObjectName('advancedModeToggle')
        self.mode.addItem('HISTORICAL (default · frozen baseline path)', HISTORICAL); self.mode.addItem('ADVANCED ENGINEERING MODE', ADVANCED)
        top.addWidget(self.mode, 1); root.addLayout(top)
        top = QHBoxLayout(); top.addWidget(QLabel('NUMERICS'))               # its own row: both pairs side by side are wider than the dock
        self.numerics = QComboBox(); self.numerics.setObjectName('numericsIntegrator')
        for n in ('AUTO', 'RK4', 'ETD1'):
            self.numerics.addItem(n, n)
        self.numerics.setToolTip('AUTO: RK4 iff dt ≤ τe, else ETD1 (per axis). RK4 with dt/τe > 1 is refused (numerically invalid).')
        top.addWidget(self.numerics, 1); root.addLayout(top)
        self._build_lab_status(root)
        # estimator
        est = QGroupBox('ATTITUDE ESTIMATOR'); g = QGridLayout(est)
        self.estimator = QComboBox(); self.estimator.setObjectName('estimatorKind')
        self.estimator.addItem('HISTORICAL_CF (sensors/imu.py)', 'HISTORICAL_CF'); self.estimator.addItem('AIDED_CF (quaternion, acceleration-aided)', 'AIDED_CF')
        self.estimator.addItem(f'GROUND_TRUTH_DIAGNOSTIC — {DIAGNOSTIC_LABEL}', 'GROUND_TRUTH_DIAGNOSTIC')
        self.estimator.addItem('M0 — AIDED_CF, no acceleration aid (tilt reads no truth)', M0)
        self.estimator.addItem(f'SENSOR_AIDED_CF — {RESEARCH_TAG} (simulated GNSS velocity aid)', SENSOR_AIDED)
        self.estimator.addItem(f'REALISTIC_AIDED_EKF — {RESEARCH_TAG} (error-state EKF, simulated GNSS velocity + heading)', 'REALISTIC_AIDED_EKF')
        for i in range(self.estimator.count()):           # truth use of every choice (EstimatorSpec.truth_use): display only
            self.estimator.setItemData(i, _safe(lambda: estimator_truth_use(choice_estimator(self.estimator.itemData(i))), 'truth use not available'),
                                       Qt.ItemDataRole.ToolTipRole)
        self.truth_use = QLabel(''); self.truth_use.setObjectName('estimatorTruthUse'); self.truth_use.setWordWrap(True)
        self.aid_corner = QComboBox(); self.aid_corner.setObjectName('estimatorAidCorner')
        for name in AID_CORNER_NAMES:
            self.aid_corner.addItem(f'{name} · synthetic corner', name)
        self.aid_corner.setToolTip('Labelled synthetic corner of advanced/sensor_aid.py: ASSUMED — NO DATA, swept; not a product profile')
        self.aid_seed = QSpinBox(); self.aid_seed.setObjectName('estimatorAidSeed'); self.aid_seed.setRange(0, 2**31 - 1)
        self.aid_seed.setToolTip('Noise seed of the simulated receiver (SYNTHETIC)')
        self.aid_info = QLabel(''); self.aid_info.setObjectName('estimatorAidInfo'); self.aid_info.setWordWrap(True)
        self.tau = DecimalSpinBox(); self.tau.setObjectName('estimatorTau'); self.tau.setRange(.05, 120.); self.tau.setDecimals(2); self.tau.setSuffix(' s')
        self.aid_error = DecimalSpinBox(); self.aid_error.setObjectName('estimatorAidError'); self.aid_error.setRange(-1., 10.); self.aid_error.setDecimals(3)
        self.aid_error.setToolTip('ASSUMED AID ERROR — represents GNSS/INS-derived acceleration quality; not a product spec')
        from marine_sat_sim.advanced.estimator import DEFAULT_TAU_S, DEFAULT_ACCEL_AID_ERROR
        self.tau.setValue(DEFAULT_TAU_S); self.aid_error.setValue(DEFAULT_ACCEL_AID_ERROR)
        announce(main, self.tau, 'estimator tau'); announce(main, self.aid_error, 'estimator aid error')
        self.estimator_warning = QLabel(''); self.estimator_warning.setObjectName('estimatorWarning'); self.estimator_warning.setWordWrap(True)
        g.addWidget(QLabel('kind'), 0, 0); g.addWidget(self.estimator, 0, 1, 1, 3)
        g.addWidget(QLabel('τ (ASSUMED)'), 1, 0); g.addWidget(self.tau, 1, 1, 1, 3)
        g.addWidget(QLabel('assumed aid error ε (ASSUMED)'), 2, 0); g.addWidget(self.aid_error, 2, 1, 1, 3)          # one pair per row: the dock is narrow
        g.addWidget(self.estimator_warning, 3, 0, 1, 4)
        g.addWidget(self.truth_use, 7, 0, 1, 4)
        g.addWidget(QLabel('aid corner'), 4, 0); g.addWidget(self.aid_corner, 4, 1, 1, 3)
        g.addWidget(QLabel('aid seed'), 5, 0); g.addWidget(self.aid_seed, 5, 1, 1, 3)
        g.addWidget(self.aid_info, 6, 0, 1, 4); root.addWidget(est); self.estimator_group = est
        # axes
        self.axis = {}
        for a in AXES:
            box = QGroupBox(f'{a.upper()} DRIVETRAIN / CONTROLLER'); grid = QGridLayout(box); w = {}
            w['motor'] = QComboBox(); w['motor'].setObjectName(f'{a}MotorAdv')
            for label, rid in motor_choices():
                w['motor'].addItem(label, _box(rid))
            w['fidelity'] = QComboBox(); w['fidelity'].setObjectName(f'{a}Fidelity')
            for f in ('AUTO', 'A', 'A-QS', 'B'):
                w['fidelity'].addItem(f, f)
            w['fidelity_label'] = QLabel(''); w['fidelity_label'].setObjectName(f'{a}FidelityLabel'); w['fidelity_label'].setWordWrap(True)
            w['bus_mode'] = QComboBox(); w['bus_mode'].setObjectName(f'{a}BusMode')
            w['bus_mode'].addItem('AUTO (record value / ASSUMED nominal)', _KEEP); w['bus_mode'].addItem('DC BUS V (USER)', 'V_bus')
            w['bus_mode'].addItem('SUPPLY U_ll rms (USER, PMSM → V = √3·U_ll)', 'U_ll')
            w['bus_value'] = DecimalSpinBox(); w['bus_value'].setObjectName(f'{a}BusValue'); w['bus_value'].setRange(0., 2000.); w['bus_value'].setDecimals(1); w['bus_value'].setSuffix(' V')
            announce(main, w['bus_value'], f'{a.upper()} bus value')
            w['bus_hint'] = QLabel(''); w['bus_hint'].setObjectName(f'{a}BusHint'); w['bus_hint'].setWordWrap(True)
            w['gear'] = QComboBox(); w['gear'].setObjectName(f'{a}Gear')
            for label, gid in gear_choices():
                w['gear'].addItem(label, _box(gid))
            w['ratio'] = DecimalSpinBox(); w['ratio'].setObjectName(f'{a}Ratio'); w['ratio'].setRange(0., 1000.); w['ratio'].setDecimals(3)
            announce(main, w['ratio'], f'{a.upper()} gear ratio')
            w['ratio_reason'] = QLineEdit(); w['ratio_reason'].setObjectName(f'{a}RatioReason'); w['ratio_reason'].setPlaceholderText('reason for the USER ratio')
            w['encoder'] = QComboBox(); w['encoder'].setObjectName(f'{a}Encoder')
            for label, rid, opts, counts in encoder_choices():
                w['encoder'].addItem(label, _box(rid)); w['encoder'].setItemData(w['encoder'].count() - 1, opts, Qt.ItemDataRole.UserRole + 1)
            w['bits'] = QComboBox(); w['bits'].setObjectName(f'{a}EncoderBits')
            w['mount'] = QComboBox(); w['mount'].setObjectName(f'{a}EncoderMount'); w['mount'].addItem('JOINT', 'JOINT'); w['mount'].addItem('MOTOR_SHAFT', 'MOTOR_SHAFT')
            w['controller'] = QComboBox(); w['controller'].setObjectName(f'{a}Controller')
            w['controller'].addItem('HISTORICAL_PID (control/pid.py, unmodified)', 'HISTORICAL_PID')
            w['controller'].addItem('TRAVEL_AWARE_PID (' + ('AZ unwrap + ' if a == 'az' else '') + 'stop-aware anti-windup)', 'TRAVEL_AWARE_PID')
            w['design'] = QCheckBox('design gains (linear per-axis design, ASSUMED targets)'); w['design'].setObjectName(f'{a}Design')
            self._build_law_widgets(a, w)
            rows = [('motor', 'motor'), ('fidelity', 'fidelity'), (None, 'fidelity_label'), ('bus', 'bus_mode'), ('bus value', 'bus_value'), (None, 'bus_hint'),
                    ('gear', 'gear'), ('ratio (USER)', 'ratio'), ('ratio reason', 'ratio_reason'), ('encoder', 'encoder'), ('ordered variant (bits)', 'bits'),
                    ('mounting', 'mount'), ('controller', 'controller'), (None, 'design'), ('LAB law', 'law'), (None, 'law_state'),
                    ('law params (JSON)', 'law_params'), ('w_f (0 = DERIVED)', 'ref_wf'), ('zeta_f', 'ref_zeta'), ('rate filter (-1 = DERIVED)', 'ref_rate'),
                    (None, 'law_prov')]
            for r, (label, key) in enumerate(rows):
                if label:
                    grid.addWidget(QLabel(label), r, 0); grid.addWidget(w[key], r, 1)
                else:
                    grid.addWidget(w[key], r, 0, 1, 2)
            self.axis[a] = w; root.addWidget(box)
        self._build_wind_group(root)
        self.run_result = QPlainTextEdit(); self.run_result.setObjectName('advancedRunResult'); self.run_result.setReadOnly(True); self.run_result.setMaximumHeight(110)
        self.run_result.setPlainText('LAST RUN RESULT: NOT RECORDED'); root.addWidget(self.run_result)
        self._last_key = None; self._timer = QTimer(self); self._timer.setInterval(1500); self._timer.timeout.connect(self.refresh_last_run); self._timer.start()
        self.gain_warning = QLabel(''); self.gain_warning.setObjectName('advancedGainWarning'); self.gain_warning.setWordWrap(True)
        self.gain_warning.setStyleSheet('background: #5a0000; color: #ff8a80; font-weight: bold; padding: 4px;'); root.addWidget(self.gain_warning)
        self.run_status = QLabel(''); self.run_status.setObjectName('advancedRunStatus'); self.run_status.setWordWrap(True); root.addWidget(self.run_status)
        self.summary = QPlainTextEdit(); self.summary.setObjectName('advancedResolve'); self.summary.setReadOnly(True); self.summary.setMinimumHeight(160)
        root.addWidget(self.summary, 1)
        for box in self.findChildren(QComboBox):   # a long record name must not widen the panel past its dock (clipped values at the right edge)
            box.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon); box.setMinimumContentsLength(8)
        for label in self.findChildren(QLabel):
            label.setWordWrap(True)
        for w in self.axis.values():               # a check box cannot wrap: the long wording moves to its tooltip
            w['design'].setToolTip(w['design'].text()); w['design'].setText('design gains')
        self.sync_from_project()
        for w in self.axis.values():           # ordered-variant list follows the encoder choice (connected before the store slot)
            w['encoder'].currentIndexChanged.connect(lambda *_, w=w: None if self._syncing else self._fill_bits(w))
        for widget in self._inputs():
            for sig in ('currentIndexChanged', 'valueChanged', 'toggled', 'editingFinished'):
                if hasattr(widget, sig):
                    getattr(widget, sig).connect(lambda *_: self._changed()); break

    def _inputs(self):
        out = [self.mode, self.numerics, self.estimator, self.tau, self.aid_error, self.aid_corner, self.aid_seed,
               self.wind_on, self.wind_speed, self.wind_gain, self.wind_seed]
        for w in self.axis.values():
            out += [w[k] for k in ('motor', 'fidelity', 'bus_mode', 'bus_value', 'gear', 'ratio', 'ratio_reason', 'encoder', 'bits', 'mount', 'controller', 'design',
                                   'law', 'law_params', 'ref_wf', 'ref_zeta', 'ref_rate')]
        return out

    # ---------------------------------------------------------------- spec <-> widgets
    def current_spec(self, applying=False):
        """AdvancedSpec JSON from the widgets (raises when the selection is inconsistent). The Lab law and wind override of the widgets enter only with
        applying=True (APPLY); otherwise they are the stored (applied) ones, so an edit stays PENDING until it is applied."""
        spec = dict(numerics=dict(integrator=self.numerics.currentData()))
        kind = self.estimator.currentData()
        if kind != 'HISTORICAL_CF':
            est = dict(kind=kind)
            if kind == 'AIDED_CF':
                est.update(tau_s=float(self.tau.value()), accel_aid_error_fraction=float(self.aid_error.value()))
            elif kind == M0:
                est = dict(kind='AIDED_CF', tau_s=float(self.tau.value()), accel_aid='NONE', init='ACCELEROMETER')
            elif kind == SENSOR_AIDED:
                est = dict(kind=kind, tau_s=float(self.tau.value()), accel_aid='NONE', init='ACCELEROMETER', aid=self._aid_json())
            elif kind == 'REALISTIC_AIDED_EKF':
                from marine_sat_sim.advanced.estimator import realistic_aided_spec
                est = realistic_aided_spec().model_dump(mode='json')
            spec['estimator'] = est
        for a, w in self.axis.items():
            ax = {}
            rid = _unbox(w['motor'].currentData())
            if rid is not None:
                ax['motor'] = dict(record_id=rid, fidelity=w['fidelity'].currentData())
                bus = _unbox(w['bus_mode'].currentData())
                if bus == 'V_bus':
                    ax['drive'] = dict(bus_voltage_V=float(w['bus_value'].value()))
                elif bus == 'U_ll':
                    ax['drive'] = dict(supply_line_line_rms_V=float(w['bus_value'].value()))
            gid = _unbox(w['gear'].currentData())
            if gid == 'USER':
                ax['gear'] = dict(ratio=float(w['ratio'].value()), ratio_reason=w['ratio_reason'].text().strip() or None)
            elif gid is not None:
                ax['gear'] = dict(record_id=gid)
            eid = _unbox(w['encoder'].currentData())
            if eid is not None or w['mount'].currentData() != 'JOINT':
                enc = dict(record_id=eid, mounting=w['mount'].currentData())
                if w['bits'].isEnabled() and _unbox(w['bits'].currentData()) is not None:
                    enc['resolution_bits'] = int(w['bits'].currentData())
                ax['encoder'] = enc
            ctrl = w['controller'].currentData(); design = w['design'].isChecked()
            if ctrl == 'TRAVEL_AWARE_PID':
                c = dict(kind=ctrl, stop_aware_anti_windup=True)
                if a == 'az':
                    c['az_unwrap'] = 'TRAVEL_AWARE'
                if design:
                    c['design'] = {}
                ax['controller'] = c
            elif design:
                ax['controller'] = dict(kind='HISTORICAL_PID', design={})
            spec[a] = ax
        # D8: fields without a widget (AIDED ki / accel_aid / init, overrides, gains …) are kept from the stored spec
        applied = stored(self.main.project)['spec']
        merged = self._with_lab(merge_unedited(applied, spec), applied, applying)
        return self._estimator_fixed(merged, kind, spec.get('estimator'))

    def _with_lab(self, merged, applied, applying):
        """`merged` with the Lab law per axis and the wind override of the widgets (applying) or of the stored spec (otherwise)."""
        state = self.lab_widget_state() if applying else lab_state(applied)
        out = dict(merged)
        for a in AXES:
            ax = dict(out[a]); law = state[a]
            old = (applied[a].get('controller') or {})
            if law is not None:
                base = {k: v for k, v in old.items() if k not in ('az_unwrap', 'stop_aware_anti_windup')} if old.get('kind') == 'LAB' else {}
                cur = ax.get('controller') or {}        # command shaping is inherited from the axis's controller selection, not forced (DESIGN §3)
                shaping = {k: cur[k] for k in ('stop_aware_anti_windup', 'az_unwrap') if cur.get(k) is not None and (k != 'az_unwrap' or a == 'az')}
                ax['controller'] = dict(base, kind='LAB', gains=None, design=None, law=law, **shaping)
            elif (ax.get('controller') or {}).get('kind') == 'LAB':
                ax.pop('controller')                        # the law was set to NONE: the controller kind of the box above applies
            out[a] = ax
        if state['wind'] is None:
            out.pop('wind', None)
        else:
            out['wind'] = state['wind']
        return _spec_json(out)

    def lab_widget_state(self):
        """{'az': law dict | None, 'el': ..., 'wind': dict | None} of the Lab widgets (raises on invalid JSON params)."""
        import json
        out = {}
        for a, w in self.axis.items():
            family = w['law'].currentData()
            if family in (None, NO_LAW):
                out[a] = None; continue
            text = w['law_params'].text().strip()
            params = json.loads(text) if text else {}
            if not isinstance(params, dict):
                raise ValueError(f'{a.upper()} law params must be a JSON object')
            wf, rate = float(w['ref_wf'].value()), float(w['ref_rate'].value())
            out[a] = dict(family=family, params=params, reference=dict(w_f_rad_s=wf if wf > 0 else None, zeta_f=float(w['ref_zeta'].value()),
                                                                       rate_filter_s=rate if rate >= 0 else None))
        out['wind'] = (dict(speed_m_s=float(self.wind_speed.value()), gust_gain=float(self.wind_gain.value()), gust_seed=int(self.wind_seed.value()),
                                    z_m=float(((stored(self.main.project)['spec'].get('wind')) or {}).get('z_m', 10.)))
                       if self.wind_on.isChecked() else None)
        return out

    def _aid_json(self):
        """The aid of the SENSOR_AIDED_CF choice: the labelled corner with the chosen seed, or the stored aid as it is (STORED)."""
        corner = self.aid_corner.currentData()
        if corner == STORED_AID:
            kept = (stored(self.main.project)['spec'].get('estimator') or {}).get('aid')
            if kept is None:
                raise ValueError('no stored aid to keep')
            return kept
        from marine_sat_sim.advanced.sensor_aid import aid_corner
        return aid_corner(corner, seed=int(self.aid_seed.value())).model_dump(mode='json')

    @staticmethod
    def _estimator_fixed(merged, kind, chosen):
        """merge_unedited carries the fields of the stored estimator of the same kind: M0 and AIDED_CF are one kind, so the aid choice (accel_aid / init)
        and the SENSOR_AIDED_CF aid come from the widgets, not from the previous selection."""
        est = merged.get('estimator')
        if not est:
            return merged
        est = dict(est)
        if kind in (M0, SENSOR_AIDED):
            est.update(accel_aid='NONE', init='ACCELEROMETER')
        if kind == SENSOR_AIDED:
            est['aid'] = chosen['aid']
        elif kind == 'AIDED_CF' and est.get('accel_aid') == 'NONE':
            from marine_sat_sim.advanced.estimator import EstimatorSpec
            est.update(accel_aid=EstimatorSpec.model_fields['accel_aid'].default, init=EstimatorSpec.model_fields['init'].default)
        if kind != SENSOR_AIDED:
            est.pop('aid', None)
        return _spec_json(dict(merged, estimator=est))

    def sync_from_project(self):
        s = stored(self.main.project); spec = s['spec']; self._syncing = True
        try:
            self._set(self.mode, s['mode']); self._set(self.numerics, spec['numerics']['integrator'])
            est = spec.get('estimator') or {}
            kind = est.get('kind', 'HISTORICAL_CF')
            self._set(self.estimator, M0 if kind == 'AIDED_CF' and est.get('accel_aid') == 'NONE' else kind)
            if kind in ('AIDED_CF', SENSOR_AIDED):
                self.tau.setValue(float(est['tau_s']))
            if kind == 'AIDED_CF':
                self.aid_error.setValue(float(est['accel_aid_error_fraction']))
            if kind == SENSOR_AIDED:
                self._show_stored_aid(est['aid'])
            for a, w in self.axis.items():
                ax = spec[a]; motor = ax.get('motor') or {}
                self._set(w['motor'], motor.get('record_id')); self._set(w['fidelity'], motor.get('fidelity', 'AUTO'))
                drive = ax.get('drive') or {}
                if drive.get('bus_voltage_V') is not None:
                    self._set(w['bus_mode'], 'V_bus'); w['bus_value'].setValue(float(drive['bus_voltage_V']))
                elif drive.get('supply_line_line_rms_V') is not None:
                    self._set(w['bus_mode'], 'U_ll'); w['bus_value'].setValue(float(drive['supply_line_line_rms_V']))
                else:
                    self._set(w['bus_mode'], None)
                gear = ax.get('gear')
                if gear is None:
                    self._set(w['gear'], None)
                elif gear.get('record_id') is None:
                    self._set(w['gear'], 'USER'); w['ratio'].setValue(float(gear['ratio'])); w['ratio_reason'].setText(gear.get('ratio_reason') or '')
                else:
                    self._set(w['gear'], gear['record_id'])
                enc = ax.get('encoder') or {}
                self._set(w['encoder'], enc.get('record_id')); self._fill_bits(w)
                if enc.get('resolution_bits') is not None:
                    self._set(w['bits'], enc['resolution_bits'])
                self._set(w['mount'], enc.get('mounting', 'JOINT'))
                ctrl = ax.get('controller') or {}
                self._set(w['controller'], ctrl.get('kind', 'HISTORICAL_PID') if ctrl.get('kind') != 'LAB' else
                          ('TRAVEL_AWARE_PID' if ctrl.get('az_unwrap') == 'TRAVEL_AWARE' or ctrl.get('stop_aware_anti_windup') else 'HISTORICAL_PID')); w['design'].setChecked(ctrl.get('design') is not None)
            self._sync_lab(spec)
        finally:
            self._syncing = False
        self.pending_error = None; self._refresh()

    def _show_stored_aid(self, aid):
        """Corner and seed of the stored aid; an aid that is none of the corners (a sweep cell, a heading arm) is shown as STORED and kept."""
        from marine_sat_sim.advanced.sensor_aid import aid_corner
        corner = aid.get('corner')
        plain = corner in AID_CORNER_NAMES and aid.get('heading') is None and aid_corner(corner, seed=aid['seed']).model_dump(mode='json') == aid
        index = self.aid_corner.findData(STORED_AID)
        if not plain and index < 0:
            self.aid_corner.addItem('STORED · aid of the project file (kept as it is)', STORED_AID)
        elif plain and index >= 0:
            self.aid_corner.removeItem(index)
        self._set(self.aid_corner, corner if plain else STORED_AID); self.aid_seed.setValue(int(aid['seed']))

    def review_estimator(self):
        """NEXT: REVIEW ATTITUDE ESTIMATOR. The estimator selection comes into view and takes the focus; in HISTORICAL mode the message says what
        has to be switched, because the estimator choice is stored but not used there."""
        self.estimator_group.show()
        scroll = self.main.advanced_dock.widget() if hasattr(self.main, 'advanced_dock') else None
        if hasattr(scroll, 'ensureWidgetVisible'):
            scroll.ensureWidgetVisible(self.estimator)
        self.estimator.setFocus()
        text = ('The estimator choice is in view. ' + (f'It acts in ADVANCED ENGINEERING MODE: set MODE to ADVANCED ENGINEERING MODE, choose M0 or '
                f'SENSOR_AIDED_CF ({RESEARCH_TAG}), then run again; the HISTORICAL run used the frozen HISTORICAL_CF estimator and the result is not '
                'comparable with HISTORICAL outputs.' if self.mode.currentData() != ADVANCED else 'Choose another estimator and run again.'))
        self.main.message('INFO', 'REVIEW ATTITUDE ESTIMATOR · ' + text)
        return text

    @staticmethod
    def _set(box, data):
        idx = box.findData(_box(data))
        if idx >= 0:
            box.setCurrentIndex(idx)

    def _fill_bits(self, w):
        opts = w['encoder'].itemData(w['encoder'].currentIndex(), Qt.ItemDataRole.UserRole + 1)
        w['bits'].blockSignals(True); w['bits'].clear()
        if opts:
            w['bits'].addItem('choose the ordered variant', _KEEP)
            for b in opts:
                w['bits'].addItem(f'{b} bit ({2**b} counts) · VERIFIED option set', b)
        w['bits'].setEnabled(bool(opts)); w['bits'].blockSignals(False)

    # ---------------------------------------------------------------- Controller Lab / wind / pending-applied-active
    def _build_lab_status(self, root):
        box = QGroupBox('CONFIGURATION · PENDING / APPLIED / ACTIVE'); v = QVBoxLayout(box)
        self.lab_pending = QLabel(''); self.lab_pending.setObjectName('labPending')
        self.lab_applied = QLabel(''); self.lab_applied.setObjectName('labApplied')
        self.lab_active = QLabel(f'{ACTIVE_TEXT}: {NO_RUN}'); self.lab_active.setObjectName('labActive')
        self.lab_refusal = QLabel(''); self.lab_refusal.setObjectName('labRefusal'); self.lab_refusal.setStyleSheet('color: #ff8a80; font-weight: bold;')
        self.lab_apply = QPushButton('APPLY LAB LAW / WIND SELECTION'); self.lab_apply.setObjectName('labApply'); self.lab_apply.clicked.connect(self.apply_lab)
        self.lab_apply.setToolTip('The Controller Lab law and the wind override stay PENDING until applied; the other boxes store as they are edited.')
        for label in (self.lab_pending, self.lab_applied, self.lab_active, self.lab_refusal):
            label.setWordWrap(True); v.addWidget(label)
        v.addWidget(self.lab_apply); root.addWidget(box)

    def _build_law_widgets(self, a, w):
        w['law'] = QComboBox(); w['law'].setObjectName(f'{a}Law')
        w['law_state'] = QLabel(''); w['law_state'].setObjectName(f'{a}LawState'); w['law_state'].setWordWrap(True)
        w['law_params'] = QLineEdit(); w['law_params'].setObjectName(f'{a}LawParams')
        w['law_params'].setPlaceholderText('JSON object of family parameters (empty = family defaults)')
        w['ref_wf'] = DecimalSpinBox(); w['ref_wf'].setObjectName(f'{a}RefWf'); w['ref_wf'].setRange(0., 1000.); w['ref_wf'].setDecimals(3)
        w['ref_wf'].setSpecialValueText('DERIVED'); w['ref_wf'].setToolTip('Command filter natural frequency, rad/s. DERIVED at install unless set (USER).')
        w['ref_zeta'] = DecimalSpinBox(); w['ref_zeta'].setObjectName(f'{a}RefZeta'); w['ref_zeta'].setRange(.01, 10.); w['ref_zeta'].setDecimals(3)
        w['ref_zeta'].setValue(1.0); w['ref_zeta'].setToolTip('Command filter damping ratio: DEFAULT 1.0 (ASSUMED critically damped).')
        w['ref_rate'] = _RateSpinBox(); w['ref_rate'].setObjectName(f'{a}RefRate'); w['ref_rate'].setRange(-1., 10.); w['ref_rate'].setDecimals(4)
        w['ref_rate'].setSpecialValueText('DERIVED'); w['ref_rate'].setValue(-1.); w['ref_rate'].setToolTip('Rate filter time constant, s. DERIVED at install unless set (USER).')
        w['law_prov'] = QLabel(''); w['law_prov'].setObjectName(f'{a}LawProvenance'); w['law_prov'].setWordWrap(True)
        self._fill_laws(w)

    def _fill_laws(self, w):
        """Every registry family, its effective state in the item text and its reason as tooltip; only an executable family is enabled."""
        box = w['law']; keep = box.currentData(); box.blockSignals(True); box.clear()
        box.addItem(NO_LAW_TEXT, NO_LAW)
        for row in law_rows():
            box.addItem(law_text(row), row['name']); i = box.count() - 1
            box.setItemData(i, f"{row['state']}: {row['reason']}", Qt.ItemDataRole.ToolTipRole)
            if not row['executable']:
                box.model().item(i).setEnabled(False)
        idx = box.findData(keep) if keep is not None else 0
        box.setCurrentIndex(idx if idx >= 0 and box.model().item(idx).isEnabled() else 0); box.blockSignals(False)

    def reload_registry(self):
        """Read the controller registry again (a family installed after the panel was built becomes selectable)."""
        for w in self.axis.values():
            self._fill_laws(w)
        self._refresh()

    def _build_wind_group(self, root):
        box = QGroupBox('ADVANCED WIND OVERRIDE (the way above 20 m/s)'); g = QGridLayout(box)
        self.wind_on = QCheckBox('override the project wind'); self.wind_on.setObjectName('windOverride')
        self.wind_speed = DecimalSpinBox(); self.wind_speed.setObjectName('windSpeed'); self.wind_speed.setRange(0., 200.); self.wind_speed.setDecimals(2)
        self.wind_speed.setSuffix(' m/s'); self.wind_speed.setValue(20.)
        self.wind_speed.setToolTip('Mean speed at the antenna. Refused above 56.6 m/s (highest reference bound); the class badge names the bound and its source.')
        self.wind_gain = DecimalSpinBox(); self.wind_gain.setObjectName('windGain'); self.wind_gain.setRange(0., 10.); self.wind_gain.setDecimals(3)
        self.wind_gain.setToolTip('Gust gain (0 = no gust; 1 = the spectrum as it is). Froya longitudinal single-point spectrum.')
        self.wind_seed = QSpinBox(); self.wind_seed.setObjectName('windSeed'); self.wind_seed.setRange(0, 2**31 - 1); self.wind_seed.setToolTip('Gust phase seed')
        announce(self.main, self.wind_speed, 'wind override speed'); announce(self.main, self.wind_gain, 'wind gust gain')
        self.wind_note = QLabel(WIND_MAIN_NOTE); self.wind_note.setObjectName('windNote'); self.wind_note.setWordWrap(True)
        self.wind_badge = QLabel(''); self.wind_badge.setObjectName('windBadge'); self.wind_badge.setWordWrap(True)
        g.addWidget(self.wind_note, 0, 0, 1, 2); g.addWidget(self.wind_on, 1, 0, 1, 2)
        g.addWidget(QLabel('mean speed'), 2, 0); g.addWidget(self.wind_speed, 2, 1)
        g.addWidget(QLabel('gust gain'), 3, 0); g.addWidget(self.wind_gain, 3, 1)
        g.addWidget(QLabel('gust seed'), 4, 0); g.addWidget(self.wind_seed, 4, 1)
        g.addWidget(self.wind_badge, 5, 0, 1, 2); root.addWidget(box)

    def _sync_lab(self, spec):
        import json
        lab = lab_state(spec)
        for a, w in self.axis.items():
            law = lab[a]
            self._set(w['law'], law['family'] if law else NO_LAW)
            w['law_params'].setText(json.dumps(law['params']) if law and law['params'] else '')
            ref = (law or {}).get('reference') or {}
            w['ref_wf'].setValue(ref.get('w_f_rad_s') or 0.); w['ref_zeta'].setValue(ref.get('zeta_f', 1.0))
            w['ref_rate'].setValue(-1. if ref.get('rate_filter_s') is None else float(ref['rate_filter_s']))
        wind = lab['wind']
        self.wind_on.setChecked(bool(wind))
        if wind:
            self.wind_speed.setValue(float(wind['speed_m_s'] if wind.get('speed_m_s') is not None else 20.))
            self.wind_gain.setValue(float(wind['gust_gain'])); self.wind_seed.setValue(int(wind['gust_seed']))

    def lab_refusal_reason(self, widget):
        """None, or why the pending Lab law / wind selection cannot be applied (shown before APPLY): a non-executable family, a DIAGNOSTIC family
        without the GROUND_TRUTH_DIAGNOSTIC estimator, a wind speed above the reference bound, or a spec that does not validate."""
        kind = self.estimator.currentData()
        for a in AXES:
            law = widget[a]
            why = law_block_reason(law['family'], kind) if law else None
            if why:
                return f'{a.upper()} {why}'
        if widget['wind'] is not None:
            badge = wind_badge(widget['wind']['speed_m_s'])
            if badge['refused']:
                return badge['reason']
        try:
            self.current_spec(applying=True)
        except Exception as exc:
            return _reason(exc)
        return None

    def apply_lab(self):
        """APPLY: store the Lab law and wind override of the widgets (PENDING -> APPLIED) when nothing refuses them."""
        require = getattr(self.main, 'require_editable', None)
        try:
            if require is not None:
                require()
        except ValueError as exc:
            self.sync_from_project(); self.main.message('WARNING', f'ADVANCED ENGINEERING MODE selection not changed: {exc}')
            return False
        try:
            widget = self.lab_widget_state()
            reason = self.lab_refusal_reason(widget)
        except Exception as exc:
            reason = _reason(exc)
        if reason:
            self.lab_refusal.setText(f'NOT APPLIED — {reason}')
            self.main.message('WARNING', f'ADVANCED ENGINEERING MODE Lab selection not applied: {reason}')
            return False
        spec = self.current_spec(applying=True)
        store(self.main.project, self.mode.currentData(), spec); self.main.mark_dirty()
        self.pending_error = None; self._refresh()
        return True

    def _refresh_lab(self):
        s = stored(self.main.project); applied = lab_state(s['spec'])
        rows = {r['name']: r for r in law_rows()}; kind = self.estimator.currentData()
        for a, w in self.axis.items():
            fam = w['law'].currentData(); fam = None if fam == NO_LAW else fam
            row = rows.get(fam); diagnostic = bool(row and row['diagnostic'])
            from marine_sat_sim.advanced.controllers import DIAGNOSTIC_LABEL as LAW_DIAGNOSTIC
            text = ''
            if row:
                text = f"{row['state']} — {row['reason']}"
                if diagnostic:
                    text = f'{LAW_DIAGNOSTIC}\n' + text
                why = law_block_reason(fam, kind)
                if why:
                    text += f'\nREFUSED BEFORE APPLY: {why}'
            w['law_state'].setText(text); w['law_state'].setVisible(bool(text))
            w['law_state'].setStyleSheet('color: #ff5252; font-weight: bold;' if diagnostic or (row and law_block_reason(fam, kind)) else 'color: #ffcf80;')
            w['law'].setStyleSheet('color: #ff5252; font-weight: bold;' if diagnostic else '')
            for k in ('law_params', 'ref_wf', 'ref_zeta', 'ref_rate'):
                w[k].setEnabled(fam is not None)
            w['controller'].setEnabled(fam is None); w['design'].setEnabled(fam is None)
            try:
                prov = '\n'.join(law_provenance(self.lab_widget_state()[a])) if fam is not None else ''
            except Exception as exc:
                prov = f'law params invalid: {_reason(exc)}'
            w['law_prov'].setText(prov); w['law_prov'].setVisible(bool(prov))
        on = self.wind_on.isChecked()
        for x in (self.wind_speed, self.wind_gain, self.wind_seed):
            x.setEnabled(on)
        if on:
            badge = wind_badge(float(self.wind_speed.value()))
            self.wind_badge.setText('\n'.join(badge['lines']) + (f"\nREFUSED — {badge['reason']}" if badge['refused'] else ''))
            self.wind_badge.setStyleSheet('color: #ff5252; font-weight: bold;' if badge['refused'] else 'color: #ffcf80;')
        else:
            self.wind_badge.setText('PROJECT WIND of the main bar (NORMAL envelope <= 20 m/s); no override'); self.wind_badge.setStyleSheet('')
        try:
            widget = self.lab_widget_state(); err = None
        except Exception as exc:
            widget, err = None, _reason(exc)
        diffs = []
        if widget is not None:
            for a in AXES:
                if widget[a] != applied[a]:
                    old, new = (applied[a] or {}).get('family'), (widget[a] or {}).get('family')
                    diffs.append(f"{a.upper()} law {old or 'none'} -> {new or 'none'}" + (' (parameters)' if old == new else ''))
            if widget['wind'] != applied['wind']:
                diffs.append(f"wind {wind_text(applied['wind'])} -> {wind_text(widget['wind'])}")
        elif err:
            diffs.append(err)
        refusal = (self.lab_refusal_reason(widget) if widget is not None else err) if diffs else None
        extra = [self.pending_error] if self.pending_error else []
        self.lab_pending.setText(f'{PENDING_TEXT}: ' + (' | '.join(diffs + extra) if diffs or extra else 'none (the widgets equal the applied selection)'))
        self.lab_pending.setStyleSheet('color: #ffb74d; font-weight: bold;' if diffs or extra else '')
        self.lab_applied.setText(f'{APPLIED_TEXT}: ' + applied_summary(s['mode'], s['spec']))
        self.lab_refusal.setText(f'CANNOT APPLY — {refusal}' if refusal else ''); self.lab_refusal.setVisible(bool(refusal))
        self.lab_apply.setEnabled(bool(diffs) and not refusal)
        self.refresh_last_run(force=True)

    def _last_run(self):
        run = getattr(self.main, 'active_run', None)
        record = getattr(run, 'manifest', None) if run is not None else None
        if record is None and getattr(run, 'state', None) != 'REPLAY':      # a replay without a side file is not the project's last run (RT6-10)
            record = (getattr(self.main.project, 'display', None) or {}).get('last_run_manifest')
        result = getattr(run, 'result', None) if run is not None else None
        if result is None and isinstance(record, dict):
            result = record.get('result')
        rows = getattr(getattr(self.main, 'data_model', None), 'rows', None)
        return run, record, result, rows if isinstance(rows, (list, tuple)) else None

    def _run_metadata(self, run):
        """Metadata of the run on screen: the replay's when a replay is shown, else the controller's (the last run)."""
        source = getattr(self.main, 'replay', None) if getattr(run, 'state', None) == 'REPLAY' else getattr(self.main, 'controller', None)
        metadata = getattr(source, 'metadata', None)
        return metadata if isinstance(metadata, dict) else None

    def refresh_last_run(self, force=False):
        """ACTIVE IN LAST RUN and the result block, from the run's manifest/record and result (never from the widgets). main.py may call it when a run
        ends; a 1.5 s timer calls it too and does nothing while the run, its record and its result are the same objects."""
        run, record, result, rows = self._last_run()
        key = (id(run), getattr(run, 'state', None), id(record), id(result), len(rows or ()))
        if not force and key == self._last_key:
            return
        self._last_key = key
        if getattr(run, 'state', None) == 'REPLAY' and record is None:
            self.lab_active.setText(f'{ACTIVE_TEXT}: REPLAY on screen — no side file, the record of this run is NOT RECORDED')
            self.lab_active.setToolTip(self.lab_active.text())
            self.run_result.setPlainText('LAST RUN RESULT: NOT RECORDED (the replay on screen has no side file; the last run of the project is not shown against its rows)')
            return
        self.lab_active.setText(f'{ACTIVE_TEXT}: ' + _safe(lambda: active_summary(record), lambda exc: f'record not readable: {_reason(exc)}'))
        self.lab_active.setToolTip(self.lab_active.text())
        self.run_result.setPlainText('\n'.join(_safe(lambda: run_result_lines(result, rows, record, self._run_metadata(run)), lambda exc: [f'LAST RUN RESULT: not shown — {_reason(exc)}'])))

    def pending_edits(self):
        return [f'advanced: {self.pending_error}'] if self.pending_error else []

    def set_editable(self, editable, reason):
        """main.set_locked: the MODE of a run or a replay on screen is fixed, with the reason (the other boxes refuse a change in _changed)."""
        if not self.mode.toolTip().startswith('Disabled: '):
            self.mode.setProperty('enabledTip', self.mode.toolTip())
        self.mode.setEnabled(bool(editable))
        self.mode.setToolTip((self.mode.property('enabledTip') or '') if editable else f'Disabled: {reason}')

    def apply_pending(self):
        """A valid selection is stored as it is made, so what is pending here cannot be applied: the gate shows why."""
        if self.pending_error:
            raise ValueError(self.pending_error)

    def _changed(self):
        if self._syncing:
            return
        require = getattr(self.main, 'require_editable', None)
        try:
            if require is not None:
                require()
        except ValueError as exc:                 # a run or a replay is on screen: the boxes go back to what is stored
            self.sync_from_project(); self.main.message('WARNING', f'ADVANCED ENGINEERING MODE selection not changed: {exc}')
            return
        try:
            previous = stored(self.main.project)['spec']
            spec, designed = default_design_on_drive_change(previous, self.current_spec(), self._record())   # D5
            if designed:
                self._syncing = True
                try:
                    for a in designed:
                        self.axis[a]['design'].setChecked(True)
                finally:
                    self._syncing = False
            self.pending_error = None
            store(self.main.project, self.mode.currentData(), spec); self.main.mark_dirty()
        except Exception as exc:
            self.pending_error = f'ADVANCED ENGINEERING MODE selection invalid: {_reason(exc)}'
            # the MODE always follows the toggle (the last valid spec is kept), so HISTORICAL selected here is HISTORICAL at Run
            store(self.main.project, self.mode.currentData(), stored(self.main.project)['spec']); self.main.mark_dirty()
        self._refresh()

    def _ideal_aid(self):
        """True when the selected AIDED_CF carries the ideal truth-derived acceleration aid (EstimatorSpec.display_label wording)."""
        from marine_sat_sim.advanced.estimator import EstimatorSpec, IDEAL_AID_LABEL
        return IDEAL_AID_LABEL in EstimatorSpec.model_validate(self.current_spec().get('estimator') or {}).display_label()

    def _record(self):
        """DRIVE DESIGN record whose gains the HISTORICAL binding installs (None = synthetic baseline)."""
        from marine_sat_sim.drive_design.apply import active_record
        return _safe(lambda: active_record(self.main.project), None)

    # ---------------------------------------------------------------- presentation
    def run_block_reason(self):
        """Reason Run is refused (ADVANCED only), else None. main.py calls this before starting a run and from its periodic
        update_controls; the resolve() result is cached per stored spec (resolve costs ~10 ms)."""
        if self.mode.currentData() == ADVANCED and self.pending_error:
            return self.pending_error
        import json
        key = json.dumps([(getattr(self.main.project, 'display', None) or {}).get(KEY), project_dt(self.main.project)], sort_keys=True, default=str)
        if getattr(self, '_gate_cache', (None,))[0] != key:
            self._gate_cache = (key, run_block_reason(self.main.project))
        return self._gate_cache[1]

    def _refresh(self):
        advanced = self.mode.currentData() == ADVANCED
        self.banner.setVisible(advanced)
        choice = self.estimator.currentData()
        gt = choice == 'GROUND_TRUTH_DIAGNOSTIC'
        ideal = choice == 'AIDED_CF' and _safe(self._ideal_aid, False)
        sensor, m0 = choice == SENSOR_AIDED, choice == M0
        from marine_sat_sim.advanced.sensor_aid import RESEARCH_LABEL
        self.estimator_warning.setText(f'GROUND TRUTH ATTITUDE — {DIAGNOSTIC_LABEL} · counterfactual for analysis, never a design result' if gt
                                       else RESEARCH_LABEL if sensor else M0_TEXT if m0
                                       else (('IDEAL TRUTH-DERIVED AID — DIAGNOSTIC / NOT A SENSOR · ' if ideal else '')
                                             + 'ASSUMED AID ERROR — represents GNSS/INS-derived acceleration quality; not a product spec'
                                             if choice == 'AIDED_CF' else ''))
        self.estimator_warning.setStyleSheet('color: #ff5252; font-weight: bold;' if gt or ideal else 'color: #ffcf80;')
        self.estimator.setStyleSheet('color: #ff5252; font-weight: bold;' if gt or ideal else 'color: #ffcf80; font-weight: bold;' if sensor else '')
        aided = choice == 'AIDED_CF'
        self.tau.setEnabled(aided or m0 or sensor); self.aid_error.setEnabled(aided)
        self.aid_corner.setEnabled(sensor); self.aid_seed.setEnabled(sensor and self.aid_corner.currentData() != STORED_AID)
        info = ''
        if sensor:
            aid = _safe(lambda: self._aid_json(), None)
            info = (f'{RESEARCH_TAG}\n' + '\n'.join(aid_lines(aid)) + '\n' + SENSOR_LIMITS) if aid else ''
        self.aid_info.setText(info); self.aid_info.setVisible(bool(info))
        for a, w in self.axis.items():
            rid = _unbox(w['motor'].currentData())
            w['fidelity_label'].setText(_safe(lambda: fidelity_label(rid), lambda exc: f'UNAVAILABLE: {_reason(exc)}'))
            need = _safe(lambda: needs_bus(rid), None)
            w['fidelity'].setEnabled(rid is not None); w['bus_mode'].setEnabled(rid is not None)
            w['bus_value'].setEnabled(rid is not None and _unbox(w['bus_mode'].currentData()) is not None)
            w['bus_hint'].setText({'U_ll': 'BUS REQUIRED: the datasheet gives no bus — enter the drive supply U_ll rms (USER INPUT, V = √3·U_ll DERIVED)',
                                   'V_bus': 'BUS REQUIRED: no voltage in the record — enter the DC bus (USER INPUT)'}.get(need, ''))
            w['bus_hint'].setStyleSheet('color: #ffb74d;' if need else '')
            user = _unbox(w['gear'].currentData()) == 'USER'
            w['ratio'].setEnabled(user); w['ratio_reason'].setEnabled(user)
        for widget in self._inputs():
            if widget is not self.mode:
                widget.setProperty('advancedInactive', not advanced)
        if not advanced:
            self.run_status.setText('HISTORICAL MODE · the run uses the frozen historical code path (the ADVANCED selection below is stored but NOT used)')
            self.run_status.setStyleSheet('')
        else:
            reason = self.run_block_reason()
            self.run_status.setText(f'RUN REFUSED — {reason}' if reason else 'RUN ALLOWED · ADVANCED ENGINEERING MODE resolves (every number tagged below)')
            self.run_status.setStyleSheet('color: #ff8a80; font-weight: bold;' if reason else 'color: #65d69a;')
        est_spec = _safe(lambda: self.current_spec().get('estimator'), None)
        self.truth_use.setText('TRUTH USE (display only, not part of the run identity) · ' + _safe(lambda: estimator_truth_use(
            EstimatorSpec.model_validate(est_spec) if est_spec else choice_estimator('HISTORICAL_CF')), lambda exc: f'not available: {_reason(exc)}'))
        self._refresh_lab()
        record = self._record()
        try:
            spec = self.current_spec()
            warn = gain_mismatch(spec, record)
            text = '\n'.join(f'{a.upper()} {PREVIOUS_GAINS_WARNING}: {w}. Tick "design gains" ({DESIGNED_LABEL}) or enter gains.'
                             for a, w in warn.items() if w)
            self.gain_warning.setText(text); self.gain_warning.setVisible(bool(text))
            summary = resolve_summary(spec, project_dt(self.main.project), record)
            self.summary.setPlainText('\n'.join(summary['lines']))
        except Exception as exc:
            self.gain_warning.setText(''); self.gain_warning.setVisible(False)
            self.summary.setPlainText(f'REFUSED (fail closed): {_reason(exc)}')


_KEEP = '__HISTORICAL_BINDING__'        # combo-box item data for "keep the historical binding" (never None in a QComboBox)


def _box(value):
    return _KEEP if value is None else value


def _unbox(value):
    return None if value == _KEEP else value


def _safe(fn, default):
    """fn() or, on error, default(exc) / default (presentation only; the refusal itself comes from resolve())."""
    try:
        return fn()
    except Exception as exc:
        return default(exc) if callable(default) else default

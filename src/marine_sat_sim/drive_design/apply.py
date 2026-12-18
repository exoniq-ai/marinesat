"""Applying a drive design to a project / run — explicit user action only (never automatic).

A DESIGN RECORD lives in project.display['drive_design'] (saved with the project):
    {'az_motor': <motor id>, 'el_motor': <motor id>, 'gearbox': <gearbox id>, 'design_margin': 1.25,
     'controller': {...}, 'applied': ISO time, 'source': 'FIND SUITABLE DRIVE'}
Physics path (protected mechanisms only):
  * motors   -> EngineeringConfiguration.role_overrides['az_motor' / 'el_motor'] (DC-equivalent ELECTRICAL values
                 R, L, Kt, Ke, limits; physical validity checked by MotorParameters; the legacy fixture range does
                 not apply here). J_rotor is accepted by the override but NOT dynamically bound: the role override
                 edits the DCMotor only, while the rotor inertia is a rigid body of the protected mechanism
                 (antenna/coupled_plant.py) which keeps the fixture value 0.002 kg m² in EVERY run, headless and
                 GUI alike (deliberately not rebuilt in the headless path either, so both paths stay comparable).
                 The datasheet reflected inertia J·i² is reported, not simulated.
  * gearbox  -> project.experiment_overrides['gearbox.ratio'] (5-20; shared by both axes — the protected
                 binding has ONE gearbox instance)  + the real gearbox product installed in the catalog
                 when it is a model-bound library product (visual + binding)
  * controller -> role_overrides['controller'] (linear design on the simulated plant: rigid body + back-EMF,
                 electrical lag and derivative filter checked by computed poles, 100 Hz sampling NOT modelled;
                 stiffness target ASSUMED — see sizing.controller_design)
Visual path: assembly_nodes() built from a visual-only copy of the engineering assembly whose motor
definitions carry the candidate's name/provenance; semantic seats, fasteners and cable anchors apply.
Housing mass is NOT coupled dynamically (DYNAMIC MASS COUPLING NOT IMPLEMENTED).

BASELINE IS A STATEMENT ABOUT VALUES. Without a record the run binds the installed definitions (components/binding.apply_components) with the experiment
overrides on top, and a catalog Install, an Undo or a parameter edit changes them with no record involved. modified_drive() compares those values with the
fixture: equal = the baseline, different = 'DRIVE MODIFIED (AZ i=8 · EL i=8)', with the specs of the parts that really run (capacity, HUD, evaluation).
revert_project drops the record only (the installed gearbox stays bound); true_baseline() is the fixture gear as well: REVERT TO BASELINE and the BASELINE
column of COMPARE run it.
"""
from __future__ import annotations
import datetime as _dt
from dataclasses import replace as replace_spec
from .products import library_candidates, BASELINE_MOTOR, BASELINE_GEARBOX
from .sizing import controller_design

KEY = 'drive_design'
BASELINE_GEARBOX_DEFINITION = 'generic.gearbox.10'
BASELINE_MOTOR_DEFINITION = 'generic.motor.baseline'
DRIVE_ROLES = ('az_motor', 'el_motor', 'gearbox')          # the roles a record overrides: a catalog change of one of them does not reach a run
MOTOR_KEYS = ('R', 'L', 'Kt', 'Ke', 'J_rotor', 'B', 'voltage_limit', 'current_limit', 'speed_limit')
MOTOR_OVERRIDES = (('R', ('R',)), ('L', ('L',)), ('B', ('B',)), ('K', ('Kt', 'Ke')))     # experiments/compiler.apply_system_overrides
BASELINE_DRIVE_LABEL = 'BASELINE / SYNTHETIC RESEARCH CONFIGURATION'
PID_OVERRIDDEN = 'PID OVERRIDDEN'
OVERRIDES_IGNORED = 'OVERRIDES IGNORED'
INSTALLED_SOURCE = 'installed component definition'


def catalogue():
    motors, gearboxes = library_candidates()
    return {m.id: m for m in motors}, {g.id: g for g in gearboxes}


STATUS = ('VISUAL/SELECTION ACTIVE · motor electrical parameters bound via role overrides · J_rotor NOT dynamically bound '
          '(fixture rotor 0.002 kg m² retained; datasheet value reported only) · gearbox ratio bound (shared) · housing mass NOT coupled')


def design_record(az_motor, el_motor, gearbox, design_margin=1.0, pointing_requirement_deg=None, source='FIND SUITABLE DRIVE', effective_inertia=None,
                  ranked=None, sized_for=None):
    """`effective_inertia`: optional (J_az, J_el) recorded effective inertia of the analysed run for the controller
    design (fixture rotor included); otherwise the fixture mass matrix at the candidate ratio is used (labelled).
    `ranked`: {'az': result, 'el': result} of this exact pair in the FIND SUITABLE DRIVE ranking the user applied it
    from, or None when the pair was never evaluated. A pair that is unranked, evaluates UNVERIFIED (UNKNOWN rating,
    fixture motor + real gearbox, numerically invalid) or FAIL is still applicable (explicit user action, no
    confirmation dialog) but its status starts with 'UNVERIFIED DESIGN — <reasons>' / 'DESIGN FAILS EVALUATION — <reasons>'
    and record['verification'] carries the reasons (see verification()).
    `sized_for`: {'run_id', 'conditions'} of the run whose demand that ranking answered (demand_text)."""
    motors, gearboxes = catalogue()
    am, em, g = motors[az_motor], motors[el_motor], gearboxes[gearbox]
    if not (am.executable and em.executable and g.executable):
        raise ValueError('Design is not executable under the protected binding (UNKNOWN electrical data or ratio outside 5–20)')
    ctrl = controller_design(am, em, g, effective_inertia=effective_inertia)
    check = verification(dict(az_motor=az_motor, el_motor=em.id, gearbox=gearbox), ranked=ranked, ranked_known=True)
    return dict(az_motor=az_motor, el_motor=em.id, gearbox=gearbox, design_margin=float(design_margin), controller=ctrl,
                pointing_requirement_deg=pointing_requirement_deg, applied=_dt.datetime.now(_dt.timezone.utc).isoformat(timespec='seconds'), source=source,
                adapter={'az_motor': am.adapter, 'el_motor': em.adapter},
                provenance={'az_motor': am.source, 'el_motor': em.source, 'gearbox': g.source},
                label=f'AZ {am.manufacturer} {am.model} · EL {em.manufacturer} {em.model} · {g.manufacturer} {g.model}',
                status=(check['prefix'] + '; '.join(check['reasons']) + ' · ' + STATUS) if check['prefix'] else STATUS,
                rotor_inertia_binding='NOT dynamically bound (fixture rotor 0.002 kg m² in every run; datasheet J reported only)',
                numerical_validity=_numerical_validity(am, em), ranked=ranked, verification=check,
                mechanical_fit=_mechanical_fit(am, em, g), sized_for=sized_for)


UNVERIFIED_PREFIX = 'UNVERIFIED DESIGN — '
FAILS_PREFIX = 'DESIGN FAILS EVALUATION — '
_SHORT = {'gearbox continuous torque rating UNKNOWN': 'gearbox torque rating UNKNOWN',
          'gearbox efficiency UNKNOWN (not applied; available torque is an upper bound)': 'gearbox efficiency UNKNOWN',
          'motor peak current/torque UNKNOWN': 'motor peak rating UNKNOWN'}


def verification(record, ranked=None, ranked_known=False):
    """Why an applied design is (not) a verified design. Evidence only:
      * UNKNOWN ratings of the pair (sizing.rating_unknowns: the same rules evaluate() uses);
      * the synthetic fixture motor combined with a real gearbox (or a real motor with the fixture gear): never ranked by
        construction (sizing.rank excludes the mix), the fixture is not a product;
      * NUMERICALLY INVALID UNDER HISTORICAL SOLVER (dt/τe > 1, sizing.numerical_validity);
      * the FIND SUITABLE DRIVE result of this exact pair: `ranked` {'az','el'} -> result; None = never evaluated (unranked).
        For a record saved before this field existed (`ranked_known` False and no 'ranked' key) the reason says the record
        carries no evaluation.
    Returns {'verified', 'state' ('VERIFIED'|'UNVERIFIED'|'FAIL'), 'prefix', 'reasons', 'short', 'ranked'}."""
    from .sizing import rating_unknowns, numerical_validity
    motors, gearboxes = catalogue()
    reasons, short = [], []
    def add(long, brief):
        if long not in reasons:
            reasons.append(long)
        if brief not in short:
            short.append(brief)
    try:
        am, em, g = motors[record['az_motor']], motors[record['el_motor']], gearboxes[record['gearbox']]
    except KeyError as exc:
        add(f'component {exc.args[0]!r} not in the verified library', 'component not in library')
        return dict(verified=False, state='UNVERIFIED', prefix=UNVERIFIED_PREFIX, reasons=reasons, short=short, ranked=ranked)
    for axis, m in (('AZ', am), ('EL', em)):
        for u in rating_unknowns(m, g):
            brief = _SHORT.get(u, u)
            add((f'{axis} ' if u.startswith('motor') else '') + u, (f'{axis} ' if u.startswith('motor') else '') + brief)
        if (m.id == BASELINE_MOTOR.id) != (g.id == BASELINE_GEARBOX.id):
            add('synthetic fixture motor combined with a real gearbox (fixture is not a product; this mix is never ranked)'
                if m.id == BASELINE_MOTOR.id else 'real motor combined with the synthetic fixture gear (never ranked)',
                'fixture motor + real gearbox' if m.id == BASELINE_MOTOR.id else 'real motor + fixture gear')
        v = numerical_validity(m)
        if v['valid'] is False:
            add(f"{axis} {v['label']}", f"{axis} numerically invalid (dt/τe {v['dt_over_tau_e']:.2f})")
    if not ranked_known and 'ranked' not in record:
        add('no FIND SUITABLE DRIVE evaluation stored with this design (unranked)', 'unranked')
    else:
        ranked = ranked if ranked_known else record.get('ranked')
        if not ranked:
            add('never evaluated by FIND SUITABLE DRIVE (unranked)', 'unranked')
        else:
            bad = {a: r for a, r in ranked.items() if r not in ('PASS', 'MARGINAL')}
            if bad:
                text = ' / '.join(f'{a.upper()} {r}' for a, r in sorted(ranked.items()))
                add(f'FIND SUITABLE DRIVE result {text}', f'evaluated {text}')
    if not reasons:
        return dict(verified=True, state='VERIFIED', prefix='', reasons=[], short=[], ranked=ranked)
    fails = bool(ranked) and any(r == 'FAIL' for r in (ranked or {}).values())
    return dict(verified=False, state='FAIL' if fails else 'UNVERIFIED', prefix=FAILS_PREFIX if fails else UNVERIFIED_PREFIX,
                reasons=reasons, short=short, ranked=ranked)


def record_verification(record):
    """verification() of a stored record (recomputed: a project saved by an older version gets the same labels)."""
    return verification(record, record.get('ranked'), ranked_known='ranked' in record)


def record_status(record):
    """Status text of a stored record; an unverified / failing design always starts with its prefix and reasons, also when
    the record was saved before the verification field existed (e.g. outputs/master_20261031/m1_drive/design_project.json)."""
    status = record.get('status', STATUS)
    check = record_verification(record)
    if check['verified'] or status.startswith(check['prefix']):
        return status
    return check['prefix'] + '; '.join(check['reasons']) + ' · ' + status


def capacity_basis(project):
    """Per axis: which bound sets the continuous capacity of apply.capacity() (same formula) and its label.
    'current-limited' = K·I_lim·N(·η), 'gearbox-rating-limited' = gearbox T_cont; '(lossless-gear upper bound)' when η is UNKNOWN."""
    from .sizing import continuous_capacity
    am, em, g = installed_specs(project); eta = g.efficiency if g.efficiency is not None else 1.
    out = {}
    for axis, m in (('az', am), ('el', em)):
        value, bound = continuous_capacity(m, g)
        out[axis] = dict(value_Nm=value, current_limited_Nm=m.K*m.I_cont*g.ratio*eta, K=m.K, I_lim=m.I_cont, ratio=g.ratio, efficiency=g.efficiency,
                         basis=dict(gearbox='gearbox-rating-limited', voltage='voltage-limited').get(bound, 'current-limited'),
                         formula=dict(gearbox='gearbox T_cont', voltage='K·(V_bus/R)·N·η').get(bound, 'K·I_lim·N·η' if g.efficiency is not None else 'K·I_lim·N'),
                         upper_bound=g.efficiency is None)
    return out


def capacity_labels(project, ran=None):
    """Both joint-torque capacities of the installed drive, or of `ran` (run_context.drive_of_run), named: SIMULATED = what the run's current barrier allows
    (K·I_lim·N, the simulated gear is lossless); RATED = the same with the catalog MAX. efficiency and gearbox rating (sizing; needs binding values).
    'SIMULATED 7.35 N m (lossless gear) · RATED 5.95 N m (catalog max. efficiency)'; RATED UNKNOWN when the catalog has no efficiency."""
    from .products import binding_values
    from .sizing import continuous_capacity
    record = active_record(project) if ran is None else ran['record']
    specs = (lambda: installed_specs(project)) if ran is None else (lambda: recorded_specs(record)) if record else (lambda: (ran['az'], ran['el'], ran['gearbox']))
    am, em, g = specs()
    simulated = {a: m.K*m.I_cont*g.ratio for a, m in (('az', am), ('el', em))}
    text = _pair_text('SIMULATED', simulated, 'lossless gear')
    if not record and (g.id == BASELINE_GEARBOX.id or g.source == INSTALLED_SOURCE):      # the fixture or a generic gear is the model: no second number
        return text
    with binding_values():
        am, em, g = specs()
        if g.efficiency is None:
            return text + ' · RATED UNKNOWN (gearbox efficiency not in the catalog)'
        if g.T_cont is None and g.id != BASELINE_GEARBOX.id:
            return text + ' · RATED UNKNOWN (gearbox torque rating not in the catalog)'
        found = {a: continuous_capacity(m, g) for a, m in (('az', am), ('el', em))}
        bounds = {bound for _, bound in found.values()}
        basis = ('gearbox rating' if 'gearbox' in bounds else 'bus voltage' if 'voltage' in bounds
                 else 'catalog max. efficiency' if 'MAX. efficiency' in str(g.status.get('efficiency')) else 'catalog efficiency')
    return text + ' · ' + _pair_text('RATED', {a: value for a, (value, _) in found.items()}, basis)


def _pair_text(name, values, basis):
    if abs(values['az'] - values['el']) < 5e-3:
        return f"{name} {values['az']:.2f} N m ({basis})"
    return f"{name} AZ {values['az']:.2f} / EL {values['el']:.2f} N m ({basis})"


def sizing_only(worst):
    """A sizing result says the catalogue numbers fit a demand; only a run says the requirement is met."""
    return f'SIZING {worst} — NOT VERIFIED BY RUN'


def demand_text(record):
    """Which demand a sizing word answers: 'DEMAND: RUN 20261105-1 (WIND 3.0 m/s FROM 225° · MODERATE · 8 s)', else DEMAND NOT RECORDED."""
    sized = (record or {}).get('sized_for')
    if not isinstance(sized, dict) or not sized.get('run_id') or not sized.get('conditions'):
        return 'DEMAND NOT RECORDED'
    return f"DEMAND: RUN {sized['run_id']} ({sized['conditions']})"


def bus_note(record):
    """Why one motor runs in HISTORICAL and is refused by ADVANCED with 'bus voltage UNKNOWN'. Both paths limit the voltage (DCMotor.applied_voltage
    clips at voltage_limit_V; the role override sets it to MotorSpec.V_bus, the design controller limits its output to it). HISTORICAL takes the
    catalogue's ASSUMED value; ADVANCED accepts no assumed supply. None for a motor whose bus is not assumed."""
    if not record:
        return None
    motors, _ = catalogue()
    assumed = [m for m in (motors.get(record.get('az_motor')), motors.get(record.get('el_motor'))) if m is not None and 'ASSUMED' in str(m.status.get('V_bus'))]
    if not assumed:
        return None
    return (f"BUS {min(m.V_bus for m in assumed):.0f} V ASSUMED ({assumed[0].status['V_bus']}): HISTORICAL clips the voltage at this assumed value; "
            'ADVANCED takes no assumed supply and reads bus voltage UNKNOWN until the supply is a USER INPUT')


def hud_status(project, run_note=None):
    """One-line HUD text for the active drive, e.g.
    'DRIVE UNVERIFIED · gearbox torque rating UNKNOWN · capacity 7.35 N m (current-limited)'.
    run_note = what a finished run of this configuration said (gui/run_gate.drive_run_note). A sizing PASS is not a run result: without a note
    the line says so, and with one the sizing word no longer stands next to it as a verdict."""
    basis = capacity_basis(project); record = active_record(project)
    a, e = basis['az'], basis['el']
    label = a['basis'] if a['basis'] == e['basis'] else f"AZ {a['basis']} / EL {e['basis']}"
    label += ', lossless-gear upper bound' if (a['upper_bound'] and record) else ''
    cap = (f"capacity {a['value_Nm']:.2f} N m ({label})" if abs(a['value_Nm'] - e['value_Nm']) < 5e-3
           else f"capacity AZ {a['value_Nm']:.2f} / EL {e['value_Nm']:.2f} N m ({label})")
    note = override_note(project)
    if not record:
        changed = modified_drive(project)
        return f"{changed['label']} · {cap} · {capacity_labels(project)}{note}" if changed else f'DRIVE BASELINE · synthetic research fixture · {cap}{note}'
    check = record_verification(record)
    fit = mechanical_fit_line(record).split(' (')[0].split(' · ')[-1]       # e.g. 'MECHANICAL FIT UNKNOWN'
    if check['verified']:
        r = check['ranked'] or {}
        worst = max(r.values(), key=lambda x: ('PASS', 'MARGINAL').index(x)) if r else 'PASS'
        if run_note:
            return f'SIZED {worst} · {run_note} · {demand_text(record)} · {cap} · {fit} · {capacity_labels(project)}{note}'
        return f'DRIVE DESIGN {worst} · {cap} · {fit} · {capacity_labels(project)}{note} · {demand_text(record)} · {sizing_only(worst)}'
    return f"DRIVE {check['state']} · " + ' · '.join(check['short']) + f' · {cap} · {fit} · {capacity_labels(project)}{note}'


def sized_wording(line):
    """The HUD words of a sizing PASS / MARGINAL while the mechanical fit is unknown: the result carries it, it is not a separate clause later in the line."""
    from .mechanical_fit import FIT_UNKNOWN
    for worst in ('PASS', 'MARGINAL'):
        head = f'DRIVE DESIGN {worst} · '
        if line.startswith(head) and f' · {FIT_UNKNOWN}' in line:
            return f'SIZING {worst} — {FIT_UNKNOWN} · ' + line[len(head):].replace(f' · {FIT_UNKNOWN}', '', 1)
    return line


def _mechanical_fit(am, em, g):
    """§34/§35 honesty labels (no physics): applying a design SEMANTICALLY ATTACHES it; mechanical fit stays UNKNOWN."""
    from .mechanical_fit import record_assessment
    return record_assessment(am, em, g)


def mechanical_fit_line(record):
    """'MECHANICAL FIT UNKNOWN · …' for a record (recomputed for legacy records without the field)."""
    from .mechanical_fit import short_label, FIT_UNKNOWN
    fit = (record or {}).get('mechanical_fit')
    if not fit:
        try:
            motors, gearboxes = catalogue()
            fit = _mechanical_fit(motors[record['az_motor']], motors[record['el_motor']], gearboxes[record['gearbox']])
        except Exception:
            return FIT_UNKNOWN
    return short_label(fit['el'] if fit['el']['unknown'] else fit['az'])


def _numerical_validity(am, em):
    """Guard label per axis (no physics change): dt/τe > 1 under the historical RK4 -> NUMERICALLY INVALID UNDER HISTORICAL SOLVER."""
    from .sizing import numerical_validity
    out = {axis: numerical_validity(m) for axis, m in (('az', am), ('el', em))}
    out['historical_solver_valid'] = all(v['valid'] is not False for v in (out['az'], out['el']))
    return out


def role_overrides(record):
    motors, gearboxes = catalogue()
    am, em = motors[record['az_motor']], motors[record['el_motor']]
    return dict(az_motor=am.role_override(), el_motor=em.role_override(),
                controller={k: record['controller'][k] for k in ('kp', 'ki', 'kd', 'lower', 'upper')})


def apply_to_project(project, record):
    """Store the design and set the shared gearbox ratio override (explicit user action)."""
    _, gearboxes = catalogue(); g = gearboxes[record['gearbox']]
    project.display = dict(project.display, **{KEY: record})
    overrides = dict(project.experiment_overrides); overrides['gearbox.ratio'] = float(g.ratio)
    project.experiment_overrides = overrides
    return project


def revert_project(project):
    display = dict(project.display); display.pop(KEY, None); project.display = display
    overrides = dict(project.experiment_overrides); overrides.pop('gearbox.ratio', None); project.experiment_overrides = overrides
    return project


def true_baseline(project):
    """Copy of `project` with the baseline drive: no record, no ratio override, the fixture gearbox. A motor installed from the catalog stays: modified_drive of
    the result says so, nothing here calls it the baseline."""
    from copy import deepcopy
    from marine_sat_sim.components.catalog import assembly_for, generic_catalog
    from marine_sat_sim.components.service import replace
    out = revert_project(deepcopy(project))
    gearbox = next((c.id for c in out.graph.components if c.type == 'gearbox'), None)
    assembly = assembly_for(out)
    if gearbox is None or assembly.instances[gearbox].definition_id == BASELINE_GEARBOX_DEFINITION:
        return out
    definition = assembly.definitions.get(BASELINE_GEARBOX_DEFINITION) or generic_catalog().definitions[BASELINE_GEARBOX_DEFINITION]
    return replace(out, gearbox, definition, 'REVERT TO BASELINE', acknowledge=True)


def active_record(project):
    return (project.display or {}).get(KEY)


def pid_overrides(project):
    """The pid.* experiment overrides of a drive without a record: they change the gains of the fixture PID."""
    if active_record(project):
        return []
    return sorted(key for key in getattr(project, 'experiment_overrides', None) or {} if key.startswith('pid.'))


def ignored_overrides(project):
    """Experiment overrides a design record binds over: its role overrides replace the motors and the controller after build_scenario (engineering/compiler), so these never
    reach a run. A file can hold them; nothing in the GUI writes them under a record."""
    display = getattr(project, 'display', None)
    if not (isinstance(display, dict) and display.get(KEY)):
        return []
    return sorted(key for key in getattr(project, 'experiment_overrides', None) or {} if key.startswith(('pid.', 'az_motor.', 'el_motor.')))


def override_note(project):
    """' · PID OVERRIDDEN' / ' · OVERRIDES IGNORED: pid.Kp, az_motor.K' for a drive line, '' with neither."""
    ignored = ignored_overrides(project)
    return f" · {OVERRIDES_IGNORED}: {', '.join(ignored)}" if ignored else f' · {PID_OVERRIDDEN}' if pid_overrides(project) else ''


def _baseline_values():
    from marine_sat_sim.components.catalog import generic_catalog
    return generic_catalog().definitions[BASELINE_MOTOR_DEFINITION].parameter_set.values()


def _bound_values(project, components):
    """Per axis the motor values and the shared ratio a run without a record binds: the installed definitions, the experiment overrides on top. A project without
    an engineering assembly runs the fixture (service.build_scenario applies no component)."""
    overrides = getattr(project, 'experiment_overrides', None) or {}
    assembly = getattr(project, 'engineering', None)
    types = {c.type: c.id for c in components}
    fixture = _baseline_values()

    def definition(role):
        return None if assembly is None else assembly.definitions[assembly.instances[types[role]].definition_id]
    gear = definition('gearbox')
    ratio = float(overrides.get('gearbox.ratio', BASELINE_GEARBOX.ratio if gear is None else gear.parameter_set.values()['ratio']))
    axes = {}
    for axis in ('az', 'el'):
        motor = definition(f'{axis}_motor')
        values = dict(fixture if motor is None else motor.parameter_set.values())
        for key, targets in MOTOR_OVERRIDES:
            if f'{axis}_motor.{key}' in overrides:
                values.update({target: overrides[f'{axis}_motor.{key}'] for target in targets})
        axes[axis] = dict(id=BASELINE_MOTOR_DEFINITION if motor is None else motor.id, values={key: values.get(key) for key in MOTOR_KEYS})
    return dict(axes=axes, ratio=ratio, gearbox=BASELINE_GEARBOX_DEFINITION if gear is None else gear.id)


def modified_drive(project):
    """None while a run without a record binds the baseline fixture values, else what it does bind: label, per-axis ratio and current limit, the definitions.
    A project without the drive roles has nothing to compare: None."""
    components = getattr(getattr(project, 'graph', None), 'components', None) or ()
    if not all(any(c.type == role for c in components) for role in DRIVE_ROLES):
        return None
    bound = _bound_values(project, components)
    fixture = _baseline_values()
    changed = [axis for axis in ('az', 'el') if any(bound['axes'][axis]['values'][key] != fixture.get(key) for key in MOTOR_KEYS)]
    if bound['ratio'] == BASELINE_GEARBOX.ratio and not changed:
        return None
    parts = ' · '.join(f"{axis.upper()} i={bound['ratio']:g}" + (f" {bound['axes'][axis]['id']}" if axis in changed else '') for axis in ('az', 'el'))
    return dict(bound, label=f'DRIVE MODIFIED ({parts})', current_limit_A={axis: bound['axes'][axis]['values']['current_limit'] for axis in ('az', 'el')})


def _installed_motor(axis):
    v = axis['values']
    return replace_spec(BASELINE_MOTOR, id=axis['id'], manufacturer='', model=f"Installed motor {axis['id']}", source=INSTALLED_SOURCE,
                        K=v['Kt'], R=v['R'], L=v['L'], J=v['J_rotor'], I_cont=v['current_limit'], V_bus=v['voltage_limit'], speed_max=v['speed_limit'],
                        T_cont=v['Kt']*v['current_limit'], notes=[], status={})


def _installed_gearbox(identity, ratio):
    product = catalogue()[1].get(identity.removeprefix('real.'))
    if product is not None and product.ratio == ratio:
        return product
    return replace_spec(BASELINE_GEARBOX, id=identity, manufacturer='', model=f'Installed gearbox {identity}', source=INSTALLED_SOURCE, ratio=ratio, notes=[])


def binding_specs(record, changed):
    """(az_motor, el_motor, gearbox) specs of the historical binding: the record's parts, else the fixture, else the parts modified_drive found (`changed`)."""
    if record:
        return recorded_specs(record)
    if changed is None:
        return BASELINE_MOTOR, BASELINE_MOTOR, BASELINE_GEARBOX
    return _installed_motor(changed['axes']['az']), _installed_motor(changed['axes']['el']), _installed_gearbox(changed['gearbox'], changed['ratio'])


def unrecorded_specs(project):
    """(az_motor, el_motor, gearbox) specs of a run without a record: the fixture, or the parts modified_drive found."""
    return binding_specs(None, modified_drive(project))


def configure(config, project):
    """Run-time hook (GUI start path): add the design's role overrides to the EngineeringConfiguration."""
    record = active_record(project)
    if not record:
        return config
    from marine_sat_sim.engineering.importer import set_role_override
    for role, values in role_overrides(record).items():
        config = set_role_override(config, role, values)
    return config


def apply_to_scenario(scenario, record):
    """Headless path: the same protected physics edit applied after build_scenario (electrical parameters, limits,
    controller). The rotor rigid body is deliberately NOT rebuilt here either (fixture 0.002 kg m² retained), so
    headless and GUI runs stay comparable; see the module docstring."""
    from marine_sat_sim.engineering.compiler import _apply_role_overrides
    _apply_role_overrides(scenario, role_overrides(record))
    return scenario


def recorded_specs(record):
    """(az_motor, el_motor, gearbox) specs a design record names."""
    motors, gearboxes = catalogue()
    return motors[record['az_motor']], motors[record['el_motor']], gearboxes[record['gearbox']]


def installed_specs(project):
    """(az_motor, el_motor, gearbox) specs currently active: design record, else what is installed (unrecorded_specs)."""
    record = active_record(project)
    return recorded_specs(record) if record else unrecorded_specs(project)


def capacity_of(am, em, g, label):
    """Continuous available joint torque per axis and current limits of these specs."""
    from .sizing import continuous_capacity
    return dict(az_available_Nm=continuous_capacity(am, g)[0], el_available_Nm=continuous_capacity(em, g)[0], az_current_limit_A=am.I_cont, el_current_limit_A=em.I_cont,
                ratio=g.ratio, label=label)


def capacity(project):
    """capacity_of the active drive (for the HUD)."""
    am, em, g = installed_specs(project)
    return capacity_of(am, em, g, (active_record(project) or {}).get('label') or drive_name(project))


def drive_name(project):
    """Name of a drive without a record."""
    changed = modified_drive(project)
    return changed['label'] if changed else BASELINE_DRIVE_LABEL


def visual_assembly(project):
    """Visual-only copy of the engineering assembly with the candidate motor definitions (presentation)."""
    from copy import deepcopy
    from marine_sat_sim.components.catalog import assembly_for
    record = active_record(project); a = assembly_for(project)
    if not record:
        return a
    motors, gearboxes = catalogue(); a = deepcopy(a)
    types = {c.type: c.id for c in project.graph.components}
    for role in ('az_motor', 'el_motor'):
        inst = a.instances[types[role]]; d = deepcopy(a.definitions[inst.definition_id]); m = motors[record[role]]
        d.name = f'{m.manufacturer} {m.model}'; d.manufacturer = m.manufacturer; d.model_number = m.model
        d.description = f'DRIVE DESIGN candidate · {m.adapter} · representative housing (official envelope UNKNOWN); ' + d.description
        new_id = f'design.{role}.{m.id}'; d.id = new_id; a.definitions[new_id] = d; inst.definition_id = new_id
    return a

"""THE capability / evidence rule of a component (gap G-030): one function, `capability()`, called by every surface.

Before this module two surfaces decided "executable" independently and disagreed on four maxon motors (148866 / 148867 / 148877 /
608148): the library (application.component_extension.eligibility, catalog install path) called them outside the safe binding range,
DRIVE DESIGN (drive_design.products.MotorSpec.executable, role-override path) bound them. Which one is right (evidence:
outputs/phase2_20261101/docs/DESIGN.md §2.2-2.3, outputs/master_20261031/audit/A4_components.md §5):
  * The catalog path installs through the protected components.binding.validate_definition and its "initial safe fixture binding
    range" (R 1–10 Ω, L 0.02–0.2 H, Kt/Ke 0.1–0.4, J_rotor 5e-4–4e-3 kg m², B 0–0.02, 12–48 V, 0.5–6 A, 10–60 rad/s, ratio 5–20).
    ONE part of it is physics-of-the-solver: L ≥ 0.02 H with R ≤ 10 Ω is exactly τe = L/R ≥ dt = 2 ms. The HISTORICAL engine
    integrates the armature with explicit RK4 (stable on the negative real axis only for |λ|·dt ≤ 2.785, λ ≈ −R/L); the maxon records
    have dt/τe 3.8–9.6, i.e. a HISTORICAL run of them is numerically invalid (kept bounded only by the core current barrier, ≈10 %
    current error against a stiff reference). Every other bound is a fixture bracket around the synthetic motor, NOT a physical limit.
  * DRIVE DESIGN's test (every DC-model input present and > 0) is the correct BINDING rule of the role-override path (MotorParameters
    accepts any positive values with Kt = Ke) but wrong as "executable": it ignored the solver.
  => The stricter, justified rule is kept and made explicit here: under the HISTORICAL solver a motor with dt/τe > 1 is not EXECUTABLE
     (MODEL-BOUND, "ADVANCED ENGINEERING MODE only", where ETD1 resolves it); the fixture brackets are reported as what they are —
     the reason the locked catalog path cannot install the product — never as physics.

STATES (one per product, same on every surface)
  EXECUTABLE          a binding path accepts every executable input, each input is VERIFIED or DERIVED (none ASSUMED / UNKNOWN) and
                      the solver resolves it (HISTORICAL: dt/τe ≤ 1). A run of it is a run of the product's data (within `model_limits`).
  MODEL-BOUND         a binding path accepts every input, but the run is conditional: an input is ASSUMED, or the HISTORICAL solver does
                      not resolve it (ADVANCED only). `reasons` says which.
  PARTIALLY VERIFIED  some executable inputs are established, at least one is UNKNOWN (or the slot check needs UNKNOWN data): no path binds it.
  REFERENCE ONLY      no executable input established, no executable model for the family, the model rejects the values, or the value
                      lies outside what the locked binding can represent (gear ratio outside 5–20): analytic / reference use only.
PER-FIELD PROVENANCE  VERIFIED (datasheet value, exact unit conversion) · DERIVED (formula on datasheet values, stated) · ASSUMED (not
                      in the source; a stated assumption, a substitute, or a user / run value) · UNKNOWN (not in the source; never filled)
                      · FIXTURE (synthetic research fixture: the model's own value, not a product property).
A margin computed from an ASSUMED field is ASSUMED-DEPENDENT (sizing.evaluate, every surface that shows it).

Callers: application.component_extension.eligibility (library surface: result['capability'], reason text), drive_design.products
(MotorSpec.executable = drive_design_bindable, GearboxSpec.executable = ratio_bindable), drive_design.sizing.evaluate (row fields
motor_capability / gearbox_capability / capability_reasons, ASSUMED-DEPENDENT margins), gui/integrated_catalog (card text).
"""
from __future__ import annotations
import copy
import functools
import math

EXECUTABLE = 'EXECUTABLE'
MODEL_BOUND = 'MODEL-BOUND'
PARTIALLY_VERIFIED = 'PARTIALLY VERIFIED'
REFERENCE_ONLY = 'REFERENCE ONLY'
STATES = (EXECUTABLE, MODEL_BOUND, PARTIALLY_VERIFIED, REFERENCE_ONLY)

VERIFIED, DERIVED, ASSUMED, UNKNOWN, FIXTURE, USER = 'VERIFIED', 'DERIVED', 'ASSUMED', 'UNKNOWN', 'FIXTURE', 'USER'
PROVENANCE = (VERIFIED, DERIVED, ASSUMED, UNKNOWN, FIXTURE, USER)
ASSUMED_DEPENDENT = 'ASSUMED-DEPENDENT'
SOLVERS = ('HISTORICAL', 'ADVANCED')

MOTOR_INPUTS = ('K', 'R', 'L', 'J', 'I_cont', 'V_bus', 'speed_max')        # what the DRIVE DESIGN role override binds (DCMotor + limiter)
MOTOR_RATINGS = ('I_peak', 'T_cont', 'T_peak', 'mass_kg')                  # sizing / reporting only
GEARBOX_INPUTS = ('ratio',)                                                # the only gear value the executable (lossless) gear binds
GEARBOX_RATINGS = ('T_cont', 'T_peak', 'n_in_max', 'efficiency', 'mass_kg')
UNITS = dict(K='N m/A', R='ohm', L='H', J='kg m²', I_cont='A', V_bus='V', speed_max='rad/s', I_peak='A', T_cont='N m', T_peak='N m',
             mass_kg='kg', ratio='1', n_in_max='rad/s', efficiency='1')
NAMES = dict(K='torque constant', R='resistance', L='inductance', J='rotor inertia', I_cont='continuous current', V_bus='bus voltage',
             speed_max='speed limit', I_peak='peak current', T_cont='continuous torque', T_peak='peak torque', mass_kg='mass', ratio='gear ratio',
             n_in_max='max input speed', efficiency='efficiency')

# Library adapters (drive_design.products): fields whose value is not a plain datasheet number. Everything else present is VERIFIED.
_MOTOR_RULES = {
    'DIRECT': dict(V_bus=(ASSUMED, 'datasheet nominal voltage taken as the drive bus voltage (the bus is a drive property; '
                                   'no motor datasheet states it)')),
    'PMSM_DC_EQUIVALENT': dict(
        K=(DERIVED, 'K = Kt [N m/Arms] with i = I_rms (power-invariant DC equivalent of the 3-phase machine)'),
        R=(DERIVED, 'R = 1.5 · R_line-line (power-invariant DC equivalent)'),
        L=(DERIVED, 'L = 1.5 · L_line-line (power-invariant DC equivalent)'),
        V_bus=(ASSUMED, 'V = √3 · 480 Vac (drive_design.products.pmsm_equivalent_bus): 480 Vac drive input (KM_SG_00073 RevH p.32/38); '
                        'power-invariant DC equivalent V_bus,eq = √3·U_ll,rms,max with U_ll,rms,max = V_dc/√2 (linear SVPWM) and V_dc = √2·480 '
                        '(unloaded rectified peak); the drive bus is not specified by the motor document'),
        speed_max=(ASSUMED, 'rated-power speed used as speed limit; max speed not in KM_SG_00073 RevH')),
    'TORQUE_ONLY': {},
}
_UNKNOWN_NOTES = dict(I_peak='permissible peak not in the source (a stall current is not a permissible peak)',
                      L='terminal inductance not in the library record', T_peak='peak torque not in the source')


# ------------------------------------------------------------------------------------------------ binding rules (the only copies)
def drive_design_bindable(spec):
    """Binding rule of the DRIVE DESIGN role-override path (MotorParameters physical validity): every DC-model input known and > 0."""
    return all(v is not None and v > 0 for v in (spec.K, spec.R, spec.L, spec.J, spec.I_cont, spec.V_bus, spec.speed_max))


@functools.lru_cache(maxsize=1)
def _ratio_range():
    from marine_sat_sim.application.component_extension import GEARBOX_RANGE
    lo, hi, _ = GEARBOX_RANGE['ratio']
    return float(lo), float(hi)


def ratio_bindable(ratio):
    """Gear ratio accepted by the protected binding (catalog path and the gearbox.ratio system override alike): 5–20, a fixture bracket."""
    lo, hi = _ratio_range()
    return ratio is not None and lo <= float(ratio) <= hi


def numerics(spec, solver='HISTORICAL'):
    """dt/τe of a motor under the HISTORICAL explicit RK4 (advanced.metrics, the same guard sizing uses) and what the solver makes of it."""
    from marine_sat_sim.advanced.metrics import historical_numerical_validity
    v = dict(historical_numerical_validity(spec))
    v['solver'] = solver
    v['resolved'] = v['valid'] is not False or solver == 'ADVANCED'
    return v


# ------------------------------------------------------------------------------------------------ library lookup (static evidence files)
@functools.lru_cache(maxsize=1)
def _records():
    from marine_sat_sim.application.component_extension import real_records
    return real_records()


@functools.lru_cache(maxsize=64)
def _catalog_cached(record_id):
    record = _records().get(record_id)
    return None if record is None else _catalog(record)


def clear_cache():
    _records.cache_clear(); _catalog_cached.cache_clear(); _MEMO.clear()


def _catalog(record, info=None):
    """Catalog install path facts (application.component_extension): class, reason, and each fixture-range violation classified."""
    from marine_sat_sim.application import component_extension as ce
    info = info if info is not None else ce.classify(record)
    checks = info.get('range_checks')
    if checks is None:
        checks = ce.range_check(record, info.get('inputs') or {})
    numerical, brackets = [], []
    values = {c['key']: c['value'] for c in checks}
    stiff = False
    if values.get('L') and values.get('R'):
        from marine_sat_sim.advanced.metrics import historical_dt
        stiff = values['L']/values['R'] < historical_dt()          # τe < dt: the explicit-RK4 condition the L/R bounds stand for
    for c in checks:
        if c['inside']:
            continue
        text = f"{c['key']} = {c['value']:.4g} {c['unit']} (range {c['lo']:g}–{c['hi']:g})"
        # L below its bound / R above its bound is the τe ≥ dt part of the range — numerical only when τe really is < dt;
        # every other bound is a fixture bracket
        if stiff and ((c['key'] == 'L' and c['value'] < c['lo']) or (c['key'] == 'R' and c['value'] > c['hi'])):
            numerical.append(text)
        else:
            brackets.append(text)
    return dict(path='CATALOG INSTALL (components.binding, protected "initial safe fixture binding range")', bindable=info['cls'] == 'A',
                cls=info['cls'], label=info['label'], reason=info['reason'], missing=list(info.get('missing') or []),
                numerical_limit=numerical, fixture_brackets=brackets)


def _catalog_text(cat):
    if cat is None or cat['bindable']:
        return None
    parts = []
    if cat['missing']:
        parts.append('no verified value for ' + ', '.join(cat['missing']) + ' (the catalog path accepts no assumed or substitute value)')
    if cat['numerical_limit']:
        parts.append('numerical (the τe = L/R ≥ dt part of its range): ' + ', '.join(cat['numerical_limit']))
    if cat['fixture_brackets']:
        parts.append('outside fixture brackets, NOT physics: ' + ', '.join(cat['fixture_brackets']))
    return 'catalog install path refuses it (' + ('; '.join(parts) if parts else cat['label']) + ')'


# ------------------------------------------------------------------------------------------------ per-field provenance
def _field(value, provenance, note='', unit=None, key=None):
    return dict(value=None if value is None else float(value), unit=unit or UNITS.get(key, ''), provenance=provenance, note=note)


def _same(a, b):
    return a is not None and b is not None and math.isclose(float(a), float(b), rel_tol=1e-12, abs_tol=0.)


def _status_word(text):
    """Provenance of a free status string (ADVANCED-resolved specs and other non-library specs)."""
    t = str(text or '').upper()
    for word, prov in (('UNKNOWN', UNKNOWN), ('ASSUMED', ASSUMED), ('USER', ASSUMED), ('DERIVED', DERIVED), ('FIXTURE', FIXTURE),
                       ('VERIFIED', VERIFIED), ('MODELLED', VERIFIED)):
        if t.startswith(word):
            return prov
    return ASSUMED          # a value whose origin cannot be read is never presented as verified


def _is_fixture(spec):
    from .apply import INSTALLED_SOURCE
    return (getattr(spec, 'adapter', None) == 'SYNTHETIC' or spec.source == INSTALLED_SOURCE
            or spec.id in ('synthetic.baseline.motor', 'synthetic.baseline.gearbox', 'direct.drive'))


def _user_bus(spec):
    """True only for an explicit USER bus entry (products.with_user_bus); the default bus of every library motor stays ASSUMED."""
    from .products import USER_BUS_STATUS
    return isinstance(spec.status, dict) and spec.status.get('V_bus') == USER_BUS_STATUS and spec.V_bus is not None and spec.V_bus > 0


def _motor_fields(spec, record):
    from .products import motor_from_record
    lib = motor_from_record(record, spec.id) if record is not None else None
    rules = _MOTOR_RULES.get(lib.adapter if lib is not None else spec.adapter, {})
    out = {}
    for f in MOTOR_INPUTS + MOTOR_RATINGS:
        v = getattr(spec, f)
        if v is None:
            out[f] = _field(None, UNKNOWN, _UNKNOWN_NOTES.get(f, 'not in the readable source; never filled'), key=f)
        elif _is_fixture(spec):
            out[f] = _field(v, FIXTURE, 'synthetic research fixture value (not a product property)', key=f)
        elif f == 'V_bus' and _user_bus(spec):
            out[f] = _field(v, USER, 'bus voltage entered explicitly by the user (drive property)', key=f)
        elif lib is not None and not _same(v, getattr(lib, f)):
            out[f] = _field(v, ASSUMED, 'differs from the library record (user / run value)', key=f)
        elif lib is not None:
            prov, note = rules.get(f, (VERIFIED, 'datasheet value (exact unit conversion)'))
            out[f] = _field(v, prov, note, key=f)
        else:
            status = spec.status.get(f) if isinstance(spec.status, dict) else None
            out[f] = _field(v, _status_word(status), str(status or 'origin not recorded'), key=f)
    return out


def _gearbox_fields(spec, record):
    from .products import gearbox_from_record, bindings_active
    lib = gearbox_from_record(record, spec.id, bindings_active()) if record is not None else None
    out = {}
    for f in GEARBOX_INPUTS + GEARBOX_RATINGS:
        v = getattr(spec, f)
        status = str(spec.status.get(f, '')) if isinstance(spec.status, dict) else ''
        if v is None:
            out[f] = _field(None, UNKNOWN, 'not in the readable source; never filled', key=f)
        elif _is_fixture(spec):
            out[f] = _field(v, FIXTURE, 'synthetic fixture / architecture option (not a product)', key=f)
        elif lib is not None and not _same(v, getattr(lib, f)):
            out[f] = _field(v, ASSUMED, 'differs from the library record (user / run value)', key=f)
        elif lib is not None:
            note = 'datasheet value (exact unit conversion)'
            if 'bindings record' in status:
                note = status
            if f == 'efficiency' and 'upper bound' in status:
                note = status
            out[f] = _field(v, VERIFIED, note, key=f)
        else:
            out[f] = _field(v, _status_word(status) if status else ASSUMED, status or 'origin not recorded', key=f)
    return out


# ------------------------------------------------------------------------------------------------ the function
_MEMO = {}


def capability(item, solver='HISTORICAL', eligibility_info=None):
    """THE capability / evidence result of one component. `item`: a library record (component_extension.real_records), a MotorSpec /
    GearboxSpec (drive_design.products) or a library id. `solver`: 'HISTORICAL' (default) or 'ADVANCED'. `eligibility_info`: the
    already computed catalog classification of `item` (component_extension.classify), to avoid recomputing it.
    Returns dict(id, family, state, fields {name: dict(value, unit, provenance, note)}, assumed, unknown, reasons (why it is not
    EXECUTABLE; [] iff EXECUTABLE), paths {drive_design, catalog}, numerics, model_limits, solver, summary)."""
    if solver not in SOLVERS:
        raise ValueError(f'solver must be one of {SOLVERS}')
    from .products import MotorSpec, GearboxSpec
    if isinstance(item, str):
        record = _records().get(item)
        if record is None:
            from .products import library_candidates
            motors, gearboxes = library_candidates()
            spec = next((s for s in motors + gearboxes if s.id == item), None)
            if spec is None:
                raise KeyError(item)
            return capability(spec, solver)
        item = record
    if isinstance(item, (MotorSpec, GearboxSpec)):
        key = _spec_key(item, solver)
        if key not in _MEMO:
            if len(_MEMO) > 512:
                _MEMO.clear()
            record = _records().get(item.id)
            catalog = _catalog_cached(item.id) if record is not None else None
            _MEMO[key] = (_motor if isinstance(item, MotorSpec) else _gearbox)(item, record, solver, catalog)
        return copy.deepcopy(_MEMO[key])
    record = item
    t = record.component_type
    if t == 'MOTOR':
        from .products import motor_from_record
        return _motor(motor_from_record(record, record.component_id), record, solver, _catalog(record, eligibility_info))
    if t == 'GEARBOX':
        from .products import gearbox_from_record, bindings_active
        return _gearbox(gearbox_from_record(record, record.component_id, bindings_active()), record, solver, _catalog(record, eligibility_info))
    return _other(record, solver, eligibility_info)


def _spec_key(spec, solver):
    from .products import MotorSpec, bindings_active
    fields = MOTOR_INPUTS + MOTOR_RATINGS if isinstance(spec, MotorSpec) else GEARBOX_INPUTS + GEARBOX_RATINGS
    return (type(spec).__name__, spec.id, solver, spec.adapter if isinstance(spec, MotorSpec) else None, spec.source, bindings_active(),
            tuple(getattr(spec, f) for f in fields), repr(sorted((str(k), str(v)) for k, v in (spec.status or {}).items())))


def _summary(state, reasons, catalog_text=None):
    text = state + (': ' + '; '.join(reasons) if reasons else '')
    return text + (f' · {catalog_text}' if catalog_text else '')


def _motor(spec, record, solver, catalog):
    fields = _motor_fields(spec, record)
    inputs = {k: fields[k] for k in MOTOR_INPUTS}
    unknown = [k for k, f in inputs.items() if f['provenance'] == UNKNOWN]
    assumed = [k for k, f in fields.items() if f['provenance'] == ASSUMED]
    assumed_inputs = [k for k in assumed if k in MOTOR_INPUTS]
    bindable = drive_design_bindable(spec)
    num = numerics(spec, solver) if bindable else dict(valid=None, dt_over_tau_e=None, tau_e_s=None, solver=solver, resolved=None,
                                                         label='τe not evaluable (motor not bindable)')
    fixture = _is_fixture(spec)
    reasons = []
    if unknown:
        reasons.append('UNKNOWN executable input' + ('s' if len(unknown) > 1 else '') + ': '
                       + ', '.join(f'{k} ({NAMES[k]})' for k in unknown) + ' — not in the readable source, never filled')
    for k in assumed_inputs:
        reasons.append(f"{k} ASSUMED: {fields[k]['note']}")
    if bindable and num['valid'] is False and solver == 'HISTORICAL':
        reasons.append(num['label'])
    if bindable and not assumed_inputs and not unknown and num['resolved']:
        state = EXECUTABLE
    elif bindable:
        state = MODEL_BOUND
    elif any(f['provenance'] != UNKNOWN for f in inputs.values()):
        state = PARTIALLY_VERIFIED
    else:
        state = REFERENCE_ONLY
    limits = ['B (viscous damping) bound 0 in DRIVE DESIGN: no-load losses NOT modelled',
              'peak current not reachable in simulation: the drive limiter clamps at I_cont',
              'thermal model NOT IMPLEMENTED']
    if solver == 'HISTORICAL' and not fixture:
        limits.insert(0, 'J_rotor NOT dynamically bound under HISTORICAL (fixture rotor 0.002 kg m² in every run; datasheet J reported only)')
    paths = dict(drive_design=dict(path='DRIVE DESIGN role overrides (MotorParameters physical validity: every value > 0, Kt = Ke)',
                                   bindable=bindable,
                                   reason=None if bindable else 'UNKNOWN: ' + ', '.join(unknown)),
                 catalog=catalog)
    return dict(id=spec.id, family='MOTOR', name=f'{spec.manufacturer} {spec.model}'.strip(), kind='SYNTHETIC FIXTURE' if fixture else 'PRODUCT',
                state=state, fields=fields, assumed=assumed, unknown=unknown, reasons=reasons, paths=paths, numerics=num,
                model_limits=limits, solver=solver, summary=_summary(state, reasons, _catalog_text(catalog)))


def _gearbox(spec, record, solver, catalog):
    fields = _gearbox_fields(spec, record)
    ratio = fields['ratio']
    bindable = ratio['value'] is not None and ratio_bindable(ratio['value'])
    lo, hi = _ratio_range()
    reasons = []
    if ratio['provenance'] == UNKNOWN:
        state = REFERENCE_ONLY; reasons.append('gear ratio UNKNOWN')
    elif not bindable:
        state = REFERENCE_ONLY
        reasons.append(f"gear ratio {ratio['value']:g} outside the protected binding range {lo:g}–{hi:g} (a fixture bracket of the locked "
                       'core, not physics): analytic sizing only')
    elif ratio['provenance'] == ASSUMED:
        state = MODEL_BOUND; reasons.append(f"ratio ASSUMED: {ratio['note']}")
    else:
        state = EXECUTABLE
    assumed = [k for k, f in fields.items() if f['provenance'] == ASSUMED]
    unknown = [k for k in GEARBOX_INPUTS if fields[k]['provenance'] == UNKNOWN]
    paths = dict(drive_design=dict(path='DRIVE DESIGN gearbox.ratio system override (5–20) + catalog install of the product', bindable=bindable,
                                   reason=None if bindable else reasons[0]),
                 catalog=catalog)
    return dict(id=spec.id, family='GEARBOX', name=f'{spec.manufacturer} {spec.model}'.strip(), kind='SYNTHETIC FIXTURE' if _is_fixture(spec) else 'PRODUCT',
                state=state, fields=fields, assumed=assumed, unknown=unknown, reasons=reasons, paths=paths,
                numerics=dict(valid=None, solver=solver, resolved=True, label='no electrical state'),
                model_limits=['lossless ideal gear in the run: efficiency, backlash, torsional stiffness NOT modelled (efficiency enters sizing only)'],
                solver=solver, summary=_summary(state, reasons, _catalog_text(catalog)))


def _other(record, solver, info):
    """Families DRIVE DESIGN does not bind: the catalog install path is the only binding path, so its facts decide."""
    from marine_sat_sim.application import component_extension as ce
    info = info if info is not None else ce.classify(record)
    cls = info['cls']; fields = {}
    for k, e in (info.get('inputs') or {}).items():
        status = e.get('status')
        if status == 'MODEL SETTING' and not e.get('inputs'):
            prov = FIXTURE                                     # MarineSat model setting, not a product property
        elif status == 'MODEL SETTING':
            prov = DERIVED                                     # set-point taken from a datasheet row by a stated formula
        else:
            prov = {'VERIFIED': VERIFIED, 'DERIVED': DERIVED}.get(status, ASSUMED)
        fields[k] = dict(value=e.get('value'), unit=e.get('unit', ''), provenance=prov, note=e.get('note') or e.get('formula') or '')
    for k in info.get('missing') or []:
        fields[k] = dict(value=None, unit='', provenance=UNKNOWN, note='not in the readable source; never filled')
    assumed = [k for k, f in fields.items() if f['provenance'] == ASSUMED]
    unknown = list(info.get('missing') or [])
    if cls == 'A':
        state = MODEL_BOUND if assumed else EXECUTABLE
        reasons = [f"{k} ASSUMED: {fields[k]['note']}" for k in assumed]
    elif cls == 'B':
        state = PARTIALLY_VERIFIED; reasons = [info['reason']]
    else:
        state = REFERENCE_ONLY; reasons = [info['reason']]
    catalog = dict(path='CATALOG INSTALL (components.binding)', bindable=cls == 'A', cls=cls, label=info['label'], reason=info['reason'],
                   missing=unknown, numerical_limit=[], fixture_brackets=list(info.get('range_violations') or []))
    return dict(id=record.component_id, family=record.component_type, name=f'{record.manufacturer or ""} {record.model}'.strip(),
                kind='PRODUCT', state=state, fields=fields, assumed=assumed, unknown=unknown, reasons=reasons,
                paths=dict(drive_design=None, catalog=catalog), numerics=dict(valid=None, solver=solver, resolved=True, label='not a motor'),
                model_limits=[], solver=solver, summary=_summary(state, reasons))


def state_counts(records=None, solver='HISTORICAL'):
    """{state: count} over the real library (the numbers a report quotes)."""
    records = records if records is not None else _records()
    counts = {s: 0 for s in STATES}
    for record in records.values():
        counts[capability(record, solver)['state']] += 1
    return counts


def field_line(cap):
    """'K VERIFIED · R VERIFIED · V_bus ASSUMED …' for a card or a tooltip."""
    return ' · '.join(f"{k} {f['provenance']}" for k, f in cap['fields'].items())

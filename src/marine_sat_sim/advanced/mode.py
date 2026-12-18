"""ADVANCED ENGINEERING MODE — specification and resolution (fail closed, every number tagged).

AdvancedSpec composes, per axis (az, el): motor (library record or 'fixture') + fidelity request, drive model and bus,
gear (record / ratio, verified inertia only), encoder (record + ordered option, mounting, noise) and controller
(Agent E's AxisControlSpec); plus the attitude estimator (Agent E's EstimatorSpec) and the numerics.
A field left None keeps the HISTORICAL binding of the built scenario for that aspect, so AdvancedSpec() with every
hook at its default reproduces the historical rows bit-exactly (tests/test_advanced_core.py T1).

resolve(spec, dt) -> ResolvedAdvanced: every number is tagged VERIFIED / DERIVED(formula, inputs) / ASSUMED / USER OVERRIDE /
FIXTURE; UNKNOWN refuses unless the fidelity level explicitly allows it with a label (encoder noise UNKNOWN -> 0 labelled
'noise NOT MODELLED'; B UNKNOWN -> 0 labelled lossless).

CONSTANTS
  | name                    | value                      | status                                             |
  | SCHEMA                  | 'marinesat.advanced-spec.v1' | presentation/identity label                      |
  | MODEL_MODE              | 'ADVANCED ENGINEERING MODE'  | label (contract)                                 |
  | (no physical constants: all values come from records, the fixture, or USER input)                         |
"""
from __future__ import annotations
import math
from dataclasses import dataclass, field
from typing import Literal, Optional
from pydantic import BaseModel, ConfigDict, Field, model_serializer, model_validator

from . import motor_models as mm

SCHEMA = 'marinesat.advanced-spec.v1'
MODEL_MODE = 'ADVANCED ENGINEERING MODE'
AXES = ('az', 'el')
# Numeric row codes (telemetry rows are numeric only; the text labels live in run metadata). Presentation mapping.
ROW_CODES = dict(fidelity={'HISTORICAL BINDING': 0, 'A': 1, 'A-QS': 2, 'B': 3},
                 integrator={'RK4': 0, 'ETD1': 1, 'QS': 2, 'TORQUE': 3},
                 drive_model={'CORE_BARRIER': 0, 'CURRENT_CLAMP': 1, 'TORQUE_SOURCE': 2})

# ---------------------------------------------------------------------------- Agent E's spec classes (degrade cleanly)
try:                                                       # pragma: no cover - depends on Agent E's module
    from .estimator import EstimatorSpec                   # type: ignore
    ESTIMATOR_MODULE = True
except ImportError:
    ESTIMATOR_MODULE = False

    class EstimatorSpec(BaseModel):
        """Placeholder used only while advanced/estimator.py (Agent E) is absent: HISTORICAL_CF only."""
        model_config = ConfigDict(extra='forbid')
        kind: Literal['HISTORICAL_CF'] = 'HISTORICAL_CF'
try:                                                       # pragma: no cover
    from .control import AxisControlSpec                   # type: ignore
    CONTROL_MODULE = True
except ImportError:
    CONTROL_MODULE = False

    class AxisControlSpec(BaseModel):
        """Placeholder used only while advanced/control.py (Agent E) is absent: HISTORICAL_PID with optional explicit gains."""
        model_config = ConfigDict(extra='forbid')
        kind: Literal['HISTORICAL_PID'] = 'HISTORICAL_PID'
        gains: dict | None = None


class _M(BaseModel):
    model_config = ConfigDict(extra='forbid')


class Override(_M):
    value: float
    reason: str = Field(min_length=1)


class MotorSelection(_M):
    record_id: str                                         # library motor id, or 'fixture'
    fidelity: Literal['AUTO', 'A', 'A-QS', 'B', 'C'] = 'AUTO'
    overrides: dict[str, Override] = Field(default_factory=dict)   # key in MotorModel.values -> USER OVERRIDE


class DriveSpec(_M):
    model: Literal['AUTO', 'CORE_BARRIER', 'CURRENT_CLAMP', 'TORQUE_SOURCE'] = 'AUTO'
    bus_voltage_V: float | None = Field(default=None, gt=0)            # USER: DC(-equivalent) bus seen by the DC model
    supply_line_line_rms_V: float | None = Field(default=None, gt=0)   # USER: PMSM supply U_ll -> V_eq = √3·U_ll (DERIVED)
    thermal_window_s: float | None = Field(default=None, gt=0)         # LEVEL B thermal flag window; None = whole run (labelled)
    # RT6-01 (additive): True = the drive bus is the motor record's ASSUMED library bus (drive_design.products MotorSpec.V_bus, the value
    # sizing / DRIVE DESIGN rank with; KBMS: √3·480 Vac ASSUMED), recorded ASSUMED, never USER. Dropped from dumps when False.
    library_bus: bool = False

    @model_validator(mode='after')
    def _one_bus(self):
        if sum((self.bus_voltage_V is not None, self.supply_line_line_rms_V is not None, bool(self.library_bus))) > 1:
            raise ValueError('give bus_voltage_V OR supply_line_line_rms_V OR library_bus, not more than one')
        return self

    @model_serializer(mode='wrap')
    def _drop_unset_library_bus(self, handler):
        """A drive without library_bus dumps byte-identically to the schema before RT6-01 (stored specs, fingerprints, manifest ids)."""
        data = handler(self)
        if not data.get('library_bus'):
            data.pop('library_bus', None)
        return data


class GearSelection(_M):
    record_id: str | None = None                           # library gearbox id
    ratio: float | None = Field(default=None, gt=0)        # USER ratio (when no record, or USER OVERRIDE of the record)
    ratio_reason: str | None = None
    inertia: Literal['ON', 'OFF'] = 'ON'                   # verified input-side inertia only; UNKNOWN -> 0 (lower bound)
    efficiency: Literal['OFF'] = 'OFF'                     # lossless (torque upper bound); sensitivity NOT IMPLEMENTED (DESIGN C7)

    @model_validator(mode='after')
    def _ratio(self):
        if self.record_id is None and self.ratio is None:
            raise ValueError('gear needs record_id or ratio')
        if self.record_id is not None and self.ratio is not None and not self.ratio_reason:
            raise ValueError('a ratio override of a gearbox record needs ratio_reason')
        return self


class EncoderSpec(_M):
    record_id: str | None = None                           # library encoder id; None = fixture counts (65536, synthetic)
    resolution_bits: int | None = Field(default=None, ge=1)    # ordered variant for option-range encoders
    mounting: Literal['JOINT', 'MOTOR_SHAFT'] = 'JOINT'
    noise_std_rad: float | None = Field(default=None, ge=0)    # None = UNKNOWN -> 0 (noise NOT MODELLED, labelled)
    noise_reason: str | None = None

    @model_validator(mode='after')
    def _noise(self):
        if self.noise_std_rad is not None and not self.noise_reason:
            raise ValueError('a user encoder noise value needs noise_reason (USER OVERRIDE)')
        return self


class AxisSpec(_M):
    motor: MotorSelection | None = None
    drive: DriveSpec = Field(default_factory=DriveSpec)
    gear: GearSelection | None = None
    encoder: EncoderSpec | None = None
    controller: AxisControlSpec | None = None


class NumericsSpec(_M):
    integrator: Literal['AUTO', 'RK4', 'ETD1', 'SUBSTEP'] = 'AUTO'
    substeps: int | None = Field(default=None, ge=1)       # engine sub-steps; SUBSTEP default = ceil(dt/τe,min)


class AdvancedWindSpec(BaseModel):
    """ADVANCED wind override (DESIGN §5). Built by advanced/wind.build (imported lazily by drivetrain.apply_advanced):
    speed_m_s None = the project's steady wind speed; gust_gain 0 = no gust (the steady wind object's velocity unchanged);
    gust_seed = phase seed of the gust realization; z_m = reference height of the gust spectrum (ASSUMED 10 m)."""
    model_config = ConfigDict(extra='forbid', frozen=True, allow_inf_nan=False)
    speed_m_s: Optional[float] = Field(default=None, ge=0)
    gust_gain: float = Field(default=0., ge=0)
    gust_seed: int = Field(default=0, ge=0)
    z_m: float = Field(default=10., gt=0)


class AdvancedSpec(_M):
    schema_id: Literal['marinesat.advanced-spec.v1'] = SCHEMA
    az: AxisSpec = Field(default_factory=AxisSpec)
    el: AxisSpec = Field(default_factory=AxisSpec)
    estimator: EstimatorSpec | None = None
    numerics: NumericsSpec = Field(default_factory=NumericsSpec)
    wind: Optional[AdvancedWindSpec] = None               # dropped from dumps when None (stored specs, manifest ids unchanged)

    @model_serializer(mode='wrap')
    def _drop_unset_wind(self, handler):
        """A spec without a wind override dumps byte-identically to the pre-wind schema."""
        data = handler(self)
        if data.get('wind') is None:
            data.pop('wind', None)
        return data

    def axis(self, name):
        return getattr(self, name)


# ---------------------------------------------------------------------------- resolved
@dataclass
class ResolvedAxis:
    axis: str
    motor: mm.MotorModel | None = None            # None = historical binding kept
    level: str | None = None
    integrator: str = 'RK4'                       # RK4 | ETD1 | QS | TORQUE
    drive_model: str = 'CORE_BARRIER'
    drive: dict = field(default_factory=dict)     # tagged bus voltage, current limit, speed limit, thermal window
    gear: dict | None = None                      # tagged ratio, input inertia; None = historical
    encoder: dict | None = None                   # tagged counts, noise, mounting; None = historical
    controller: object = None                     # AxisControlSpec or None
    tau_e_s: float | None = None
    dt_over_tau_e: float | None = None

    def canonical(self):
        return dict(axis=self.axis, motor=None if self.motor is None else self.motor.canonical(),
                    fidelity=self.level or 'HISTORICAL BINDING', fidelity_text=mm.LEVEL_TEXT.get(self.level, 'historical binding kept'),
                    integrator=self.integrator, drive_model=self.drive_model, drive=self.drive, gear=self.gear, encoder=self.encoder,
                    controller=None if self.controller is None else _dump(self.controller),
                    tau_e_s=self.tau_e_s, dt_over_tau_e=self.dt_over_tau_e)


def _dump(model):
    return model.model_dump(mode='json') if hasattr(model, 'model_dump') else model


@dataclass
class ResolvedAdvanced:
    spec: AdvancedSpec
    dt_s: float
    axes: dict
    engine: str = 'core'
    substeps: int = 1
    estimator: object = None

    def canonical(self):
        """Scientific content only (fingerprint input)."""
        return dict(schema=SCHEMA, model_mode=MODEL_MODE, dt_s=self.dt_s, engine=self.engine, substeps=self.substeps,
                    numerics_request=self.spec.numerics.model_dump(mode='json'), contract='advanced-numerics-v1',
                    estimator=None if self.estimator is None else _dump(self.estimator),
                    axes={a: self.axes[a].canonical() for a in AXES})

    def codes(self):
        """Numeric per-axis row codes (documented mappings ROW_CODES); rows are numeric only."""
        out = {}
        for a in AXES:
            r = self.axes[a]
            out[f'{a}_fidelity_code'] = ROW_CODES['fidelity'][r.level or 'HISTORICAL BINDING']
            out[f'{a}_integrator_code'] = ROW_CODES['integrator'][r.integrator]
            out[f'{a}_drive_model_code'] = ROW_CODES['drive_model'][r.drive_model]
        return out

    def labels(self):
        return {f'{a}_fidelity': self.axes[a].level or 'HISTORICAL BINDING' for a in AXES} | \
               {f'{a}_integrator': self.axes[a].integrator for a in AXES} | {f'{a}_drive_model': self.axes[a].drive_model for a in AXES}

    def metadata(self):
        return dict(model_mode=MODEL_MODE, resolved=self.canonical(), labels=self.labels(), row_codes=ROW_CODES,
                    solver_method=solver_method(self))


def solver_method(resolved):
    per = ', '.join(f'{a.upper()} {resolved.axes[a].integrator}' for a in AXES)
    eng = 'core SimulationEngine (RK4 step dt)' if resolved.engine == 'core' else f'SubsteppedEngine (RK4, {resolved.substeps} sub-steps per dt)'
    return f'Cummins Newmark .02 s + {eng}; electrical per axis: {per} (advanced-numerics-v1)'


# ---------------------------------------------------------------------------- resolution helpers
def _library_bus_tag(record_id):
    """DriveSpec.library_bus: the bus of the record's library spec (drive_design.products MotorSpec.V_bus, the value sizing.rank and DRIVE DESIGN
    use), tagged with the capability rule's provenance (ASSUMED for every library bus) and, for a PMSM, the formula of the one conversion
    products.pmsm_equivalent_bus with its ASSUMED supply. Never USER. Refused for the fixture and for a record without a library bus."""
    if record_id in ('fixture', 'synthetic.baseline.motor'):
        raise ValueError('library_bus applies to a library motor record; the fixture keeps its own bus')
    motors, _ = mm.library()
    spec = motors[record_id]
    if spec.V_bus is None:
        raise ValueError(f'{record_id}: the library has no bus voltage for this record (UNKNOWN) — library_bus refused')
    field_ = spec.capability['fields']['V_bus']
    out = mm.tag(spec.V_bus, field_['provenance'], source='drive_design.products library spec (the value sizing / DRIVE DESIGN rank with)',
                 note=field_['note'])
    if spec.adapter == 'PMSM_DC_EQUIVALENT':
        from marine_sat_sim.drive_design.products import PMSM_BUS_FORMULA, SUPPLY_VAC_ASSUMED
        out.update(formula=PMSM_BUS_FORMULA, inputs=dict(U_ll_rms_V=dict(value=SUPPLY_VAC_ASSUMED, status='ASSUMED (drive input 480 Vac, '
                                                                                                             'KM_SG_00073 RevH p.32/38)')))
    return out


def _resolve_motor(sel: MotorSelection, drive: DriveSpec):
    model = mm.adapt(sel.record_id)
    level = mm.select_level(model, sel.fidelity)
    model.level = level
    for key, ov in sel.overrides.items():
        if key not in model.values:
            raise ValueError(f'unknown motor override key {key!r}')
        old = model.values[key]
        model.values[key] = mm.tag(ov.value, 'USER OVERRIDE', note=f'USER OVERRIDE of {old["status"]} value {old["value"]!r}; reason: {ov.reason}')
    # bus voltage (drive property)
    if level != 'B':
        if drive.bus_voltage_V is not None:
            old = model.values.get('V_bus', {})
            model.values['V_bus'] = mm.tag(drive.bus_voltage_V, 'USER OVERRIDE' if old.get('value') is not None else 'USER INPUT',
                                           note='DC(-equivalent) bus voltage supplied by the user (drive property)')
        elif drive.supply_line_line_rms_V is not None:
            if model.adapter != 'PMSM_DC_EQUIVALENT':
                raise ValueError('supply_line_line_rms_V applies only to PMSM DC-equivalent motors; use bus_voltage_V')
            from marine_sat_sim.drive_design.products import PMSM_BUS_FORMULA, pmsm_equivalent_bus
            model.values['V_bus'] = mm.tag(pmsm_equivalent_bus(drive.supply_line_line_rms_V), 'DERIVED', formula=PMSM_BUS_FORMULA,
                                           inputs=dict(U_ll_rms_V=dict(value=drive.supply_line_line_rms_V, status='USER INPUT')))
        elif drive.library_bus:
            model.values['V_bus'] = _library_bus_tag(sel.record_id)
        if model.v('V_bus') is None:
            raise ValueError(f'{model.record_id}: bus voltage UNKNOWN — a USER input is required (drive/supply property)')
        for key in ('I_cont',):
            if model.v(key) is None:
                raise ValueError(f'{model.record_id}: {key} UNKNOWN — no current limit, refused')
    return model, level


def _resolve_gear(sel: GearSelection):
    out = dict(efficiency=mm.tag('OFF', 'ASSUMED', note='lossless gear (torque upper bound); efficiency sensitivity NOT IMPLEMENTED'))
    if sel.record_id is not None:
        _, gears = mm.library()
        g = gears[sel.record_id]
        out['record_id'] = g.id; out['name'] = f'{g.manufacturer} {g.model}'
        out['ratio'] = mm.tag(g.ratio, 'VERIFIED', source=g.source)
        if sel.ratio is not None:
            out['ratio'] = mm.tag(sel.ratio, 'USER OVERRIDE', note=f'USER OVERRIDE of VERIFIED ratio {g.ratio!r}; reason: {sel.ratio_reason}')
        J_in = None
        if sel.inertia == 'ON' and g.id in mm.records():
            raw, unit = mm._raw(mm.records()[g.id], 'mass_inertia')
            if raw is not None:
                scale = {'gcm²': 1e-7, 'kg-cm²': 1e-4, 'kg m²': 1., 'kg-m²': 1.}.get(unit)
                if scale is None:
                    raise ValueError(f'{g.id}: unsupported inertia unit {unit!r}')
                J_in = mm.tag(raw*scale, 'VERIFIED', source=g.source, note='gear input-side inertia, added to the rotor axial inertia')
        out['input_inertia_kg_m2'] = J_in or mm.tag(0.0, 'ASSUMED', note=('gear inertia UNKNOWN -> 0 (lower bound)' if sel.inertia == 'ON'
                                                                           else 'gear inertia switched OFF by the user'))
    else:
        out['record_id'] = None; out['name'] = 'USER ratio (no gearbox record)'
        out['ratio'] = mm.tag(sel.ratio, 'USER INPUT', note=sel.ratio_reason)
        out['input_inertia_kg_m2'] = mm.tag(0.0, 'ASSUMED', note='no gearbox record: gear inertia UNKNOWN -> 0 (lower bound)')
    return out


ENCODER_OPTIONS = {   # record -> how counts are obtained (VERIFIED record fields only)
    'positions_per_revolution': 'counts',
}


def _resolve_encoder(sel: EncoderSpec):
    out = dict(mounting=mm.tag(sel.mounting, 'USER INPUT' if sel.mounting != 'JOINT' else 'FIXTURE',
                               note=('measured = quantise(θ_m)/N (motor-shaft encoder; resolution ×N; no backlash/compliance)'
                                     if sel.mounting == 'MOTOR_SHAFT' else 'joint-side encoder (existing model)')))
    if sel.record_id is None:
        out['record_id'] = None; out['counts'] = None     # fixture counts kept
    else:
        rec = mm.records()[sel.record_id]
        if rec.component_type != 'ENCODER':
            raise ValueError(f'{sel.record_id} is not an encoder')
        src = mm._source(rec); out['record_id'] = sel.record_id; out['name'] = f'{rec.manufacturer} {rec.model}'
        counts, _ = mm._raw(rec, 'positions_per_revolution')
        if counts is not None:
            if sel.resolution_bits is not None:
                raise ValueError(f'{sel.record_id}: fixed counts {int(counts)} VERIFIED; no ordered option exists')
            out['counts'] = mm.tag(int(counts), 'VERIFIED', source=src, note='A-quantisation')
        else:
            options = _bit_options(rec)
            if options is None:
                raise ValueError(f'{sel.record_id}: LEVEL C reference — no counts recorded, not executable')
            if sel.resolution_bits is None:
                raise ValueError(f'{sel.record_id}: ordered variant required — choose resolution_bits in {sorted(options)}')
            if sel.resolution_bits not in options:
                raise ValueError(f'{sel.record_id}: resolution_bits {sel.resolution_bits} not in the verified option set {sorted(options)}')
            out['counts'] = mm.tag(2**sel.resolution_bits, 'VERIFIED', source=src, formula='counts = 2^bits',
                                   inputs=dict(bits=dict(value=sel.resolution_bits, status='USER INPUT (ordered variant)'), option_set=sorted(options)),
                                   note='A-quantisation, conditional on the ordered variant; stated accuracy is a systematic spec, NOT mapped to noise')
    if sel.noise_std_rad is None:
        out['noise_std_rad'] = mm.tag(0.0, 'ASSUMED', note='encoder noise UNKNOWN -> 0 (noise NOT MODELLED)')
    else:
        out['noise_std_rad'] = mm.tag(sel.noise_std_rad, 'USER OVERRIDE', note=f'reason: {sel.noise_reason}')
    return out


def _bit_options(rec):
    """Verified resolution option set in bits, from 'resolution' ('17–22' bit) or resolution_min_option/_max_per_rev."""
    p = rec.parameters.get('resolution')
    if p is not None and p.value is not None and (p.unit or '').startswith('bit'):
        text = str(p.value).replace('–', '-').replace('—', '-')
        parts = [s.strip() for s in text.split('-')]
        if len(parts) == 2 and all(s.isdigit() for s in parts):
            return set(range(int(parts[0]), int(parts[1]) + 1))
        if text.strip().isdigit():
            return {int(text)}
    lo, _ = mm._raw(rec, 'resolution_min_option'); hi, _ = mm._raw(rec, 'resolution_max_per_rev')
    if lo is not None and hi is not None:
        return set(range(int(lo), int(hi) + 1))
    return None


def _drive_model(requested, integrator):
    natural = {'RK4': 'CORE_BARRIER', 'ETD1': 'CURRENT_CLAMP', 'QS': 'CURRENT_CLAMP', 'TORQUE': 'TORQUE_SOURCE'}[integrator]
    if requested in ('AUTO', None):
        return natural
    allowed = {'CORE_BARRIER': ('RK4',), 'CURRENT_CLAMP': ('ETD1', 'QS'), 'TORQUE_SOURCE': ('TORQUE',)}[requested]
    if integrator not in allowed:
        raise ValueError(f'drive model {requested} cannot be combined with integrator {integrator} '
                         '(the core barrier limiter is defined through the explicit di/dt; it is never combined with ETD1)')
    return requested


def resolve(spec, dt_s) -> ResolvedAdvanced:
    """Resolve an AdvancedSpec (or its JSON dict) at solver step dt_s. Fails closed with ValueError."""
    if not isinstance(spec, AdvancedSpec):
        spec = AdvancedSpec.model_validate(spec)
    dt = float(dt_s)
    if not (math.isfinite(dt) and dt > 0):
        raise ValueError('invalid dt')
    if spec.wind is not None:
        _check_wind(spec.wind)
    axes = {}
    req = spec.numerics.integrator
    for a in AXES:
        s = spec.axis(a); r = ResolvedAxis(axis=a, controller=s.controller)
        if s.motor is not None:
            model, level = _resolve_motor(s.motor, s.drive)
            r.motor, r.level = model, level
            r.tau_e_s = model.tau_e if level == 'A' else None
            r.dt_over_tau_e = dt/r.tau_e_s if r.tau_e_s else None
            r.integrator = mm.select_integrator(dt, r.tau_e_s if r.tau_e_s else float('inf'), req, level)
            if level == 'B':
                if s.controller is None or not (_has_gains(s.controller) or _has_law(s.controller)):
                    raise ValueError(f'{a}: LEVEL B torque source needs a torque-output controller with explicit gains (N m/rad) '
                                     'or a Controller Lab law')
            r.drive_model = _drive_model(s.drive.model, r.integrator)
            r.drive = dict(V_bus=model.values.get('V_bus'), I_lim=model.values.get('I_cont'), speed_max=model.values.get('speed_max'),
                           T_peak=model.values.get('T_peak'), T_cont=model.values.get('T_cont'),
                           thermal_window_s=(mm.tag(s.drive.thermal_window_s, 'USER INPUT') if s.drive.thermal_window_s
                                             else mm.tag(None, 'ASSUMED', note='thermal flag RMS over the whole run so far')) if level == 'B' else None,
                           speed_policy=('core synthetic 10 %-band governor (CORE_BARRIER)' if r.drive_model == 'CORE_BARRIER'
                                         else 'max speed REPORTED AS EXCEEDANCE FLAG, not governed'))
        else:
            if s.drive.model not in ('AUTO', 'CORE_BARRIER') or s.drive.bus_voltage_V or s.drive.supply_line_line_rms_V or s.drive.library_bus:
                raise ValueError(f'{a}: drive settings need a motor selection (historical motor kept otherwise)')
            if req == 'ETD1':
                raise ValueError(f'{a}: ETD1 requested but the historical motor/limiter is kept (core barrier is never combined with ETD1)')
            r.integrator, r.drive_model = 'RK4', 'CORE_BARRIER'
        if s.gear is not None:
            r.gear = _resolve_gear(s.gear)
        if s.encoder is not None:
            r.encoder = _resolve_encoder(s.encoder)
        axes[a] = r
    resolved = ResolvedAdvanced(spec=spec, dt_s=dt, axes=axes, estimator=spec.estimator)
    if req == 'SUBSTEP' or spec.numerics.substeps:
        taus = [axes[a].tau_e_s for a in AXES if axes[a].tau_e_s]
        n = spec.numerics.substeps or (mm.substeps_for(dt, min(taus)) if taus else 1)
        resolved.engine = 'substep' if n > 1 else 'core'; resolved.substeps = n
        if req == 'SUBSTEP':
            for a in AXES:   # with h = dt/n the explicit RK4 must satisfy h <= τe on every electrical axis
                t = axes[a].tau_e_s
                if t and dt/n > t*mm.AUTO_RK4_THRESHOLD:
                    raise ValueError(f'{a}: SUBSTEP n={n} gives h/τe = {dt/n/t:.2f} > 1')
    return resolved


def _has_gains(ctrl):
    g = getattr(ctrl, 'gains', None)
    return g is not None


def _has_law(ctrl):
    return getattr(ctrl, 'law', None) is not None


def wind_module():
    """advanced/wind.py (imported lazily); ValueError when it is not installed. A broken import inside it still raises."""
    import importlib
    try:
        return importlib.import_module('marine_sat_sim.advanced.wind')
    except ModuleNotFoundError as exc:
        if exc.name == 'marine_sat_sim.advanced.wind':
            raise ValueError('a wind override (AdvancedSpec.wind) was given but advanced/wind.py is not available') from exc
        raise


def _check_wind(wind):
    """Fail closed before a run: the module exists and an explicit speed is inside the model validity (advanced/wind.py)."""
    module = wind_module()
    if wind.speed_m_s is not None:
        cls = module.validity_class(wind.speed_m_s)
        if cls == module.CLASS_OUTSIDE:
            raise ValueError(f'wind speed {wind.speed_m_s} m/s is {module.CLASS_LABELS[cls]}; bound source: {module.BOUND_SOURCE}')

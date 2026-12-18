"""ADVANCED ENGINEERING MODE — motor fidelity classification, record adapters and discrete electrical updates.

Non-core module. Nothing here is used by the HISTORICAL path. Equations follow p2/arch/DESIGN.md:

  electrical ODE (unchanged physics, antenna/coupled_plant.py)   L di/dt = V - R i - K w_m              (DESIGN §8)
  ETD1 exponential update (variation of constants, ZOH on V, first-order hold on w_m)                     (DESIGN §2.5)
      i(s) = e^{-a} i_k + (1-e^{-a})(V - K w_k)/R - (K Δw/R)(1 - (1-e^{-a})/a),   a = s/τe, τe = L/R, Δw = w(s)-w_k
  CURRENT_CLAMP drive (ideal current-limited voltage drive, ETD-consistent)                               (DESIGN §2.6)
      V = clip(u, ±V_bus);  i_end = e^{-a} i_k + (1-e^{-a})(V - K w)/R
      if |i_end| > I_lim:  V = (sign(i_end) I_lim - e^{-a} i_k)/(1-e^{-a}) · R + K w   (then re-clipped to ±V_bus)
  quasi-static current (LEVEL A-QS, L UNKNOWN; singular perturbation L -> 0)                              (DESIGN §8)
      i = (V - K w_m)/R
  torque source (LEVEL B, Kt/R/L UNKNOWN)                                                                (DESIGN §8)
      τ_m = clip(u_τ, ±T_peak);  joint torque N τ_m (efficiency OFF)
  integrator choice AUTO: RK4 iff dt <= τe (|λ|dt <= 1, factor 2.8 inside the RK4 real-axis limit 2.785), else ETD1
                                                                                                          (DESIGN §2.4)
Record adapters (DESIGN §3, §8):
  maxon DIRECT        R, L, Kt, J, I_nom, U_nom, n_max VERIFIED; Ke := Kt (check vs speed constant 1/Kn reported);
                      B DERIVED = Kt·I0/ω0 (no-load current / no-load speed)
  Kollmorgen KBMS     K = Kt (VERIFIED), R = 1.5 R_ll, L = 1.5 L_ll (DERIVED, power-invariant DC equivalent),
                      J, Ic, Ip VERIFIED, speed limit = rated-power speed (ASSUMED: max speed not in KM_SG_00073 RevH),
                      V_bus,eq = √3·U_ll with U_ll a USER input (drive/supply property), or DriveSpec.library_bus = the library's
                      ASSUMED √3·480 Vac (drive_design.products.pmsm_equivalent_bus, the one conversion; RT6-01), B UNKNOWN -> 0 (labelled)
  Kollmorgen AKM2G    LEVEL B torque source: T_cont, T_peak, n_max, J VERIFIED; Kt/R/L/currents UNKNOWN
  maxon EC45 flat 70W LEVEL A-QS: L UNKNOWN (the 120 W sibling's L is NOT reused)

CONSTANTS (every number in this module)
  | name                  | value      | status                                                            |
  | RK4_REAL_AXIS_LIMIT   | 2.785      | VERIFIED (classical RK4 stability interval on the negative real axis) |
  | AUTO_RK4_THRESHOLD    | 1.0        | DERIVED design rule dt/τe <= 1 (DESIGN §2.4, T4 evidence)         |
  | SQRT3                 | √3         | exact (power-invariant three-phase -> DC equivalent)              |
  | PMSM_RL_FACTOR        | 1.5        | exact (R_eq = 1.5 R_ll, L_eq = 1.5 L_ll; DESIGN §8)               |
  | RPM                   | 2π/60      | exact unit conversion                                             |
"""
from __future__ import annotations
import math
from dataclasses import dataclass, field
import numpy as np
from pydantic import Field
from marine_sat_sim.core.validation import Parameters

RK4_REAL_AXIS_LIMIT = 2.785
AUTO_RK4_THRESHOLD = 1.0
SQRT3 = math.sqrt(3.)
PMSM_RL_FACTOR = 1.5
RPM = 2*math.pi/60.

LEVELS = ('A', 'A-QS', 'B', 'C')
LEVEL_TEXT = {'A': 'LEVEL A full electrical (R-L armature + back-EMF)',
              'A-QS': 'LEVEL A-QS quasi-static electrical (L UNKNOWN: electrical lag NOT modelled, error unboundable)',
              'B': 'LEVEL B torque source (Kt/R/L/currents UNKNOWN: current, voltage and electrical power NOT MODELLED)',
              'C': 'LEVEL C reference only (not executable)'}


# --------------------------------------------------------------------------------------------- tagged values
def tag(value, status, formula=None, inputs=None, source=None, note=None):
    """One resolved number with its provenance status VERIFIED / DERIVED / ASSUMED / USER OVERRIDE / FIXTURE / UNKNOWN."""
    out = dict(value=value, status=status)
    if formula is not None: out['formula'] = formula
    if inputs is not None: out['inputs'] = inputs
    if source is not None: out['source'] = source
    if note is not None: out['note'] = note
    return out


@dataclass
class MotorModel:
    """Resolved motor: every value is a tag() dict. `level` is the executable fidelity."""
    record_id: str
    name: str
    adapter: str
    level: str
    values: dict = field(default_factory=dict)
    missing: list = field(default_factory=list)
    notes: list = field(default_factory=list)

    def v(self, key):
        item = self.values.get(key)
        return None if item is None else item['value']

    @property
    def tau_e(self):
        L, R = self.v('L'), self.v('R')
        return None if (L is None or R is None) else L/R

    def canonical(self):
        return dict(record_id=self.record_id, name=self.name, adapter=self.adapter, level=self.level, level_text=LEVEL_TEXT[self.level],
                    values=self.values, missing=list(self.missing), notes=list(self.notes))


def _raw(record, key):
    p = record.parameters.get(key)
    if p is None or p.value is None:
        return None, None
    try:
        return float(p.value), p.unit
    except (TypeError, ValueError):
        return None, p.unit


def _source(record):
    return f'{record.provenance.source_name} · {record.provenance.source_url_or_reference}'


def library():
    """(motors, gearboxes) MotorSpec/GearboxSpec dicts of the verified library (drive_design.products, read-only)."""
    from marine_sat_sim.drive_design.products import library_candidates
    m, g = library_candidates()
    return {x.id: x for x in m}, {x.id: x for x in g}


def records():
    from marine_sat_sim.application.component_extension import real_records
    return real_records()


def fixture_motor_values():
    """Values of the synthetic fixture motor and its core limiter, READ from the fixture objects (no typed numbers)."""
    from marine_sat_sim.scenarios.scenario import SyntheticIntegrationDemo
    from marine_sat_sim.motors.limits import LimitParameters
    p = SyntheticIntegrationDemo(noise=False).axes[0].motor.parameters
    lim = LimitParameters()
    src = 'scenarios/scenario.py MotorParameters + motors/limits.py LimitParameters defaults (SYNTHETIC FIXTURE)'
    t = lambda v: tag(v, 'FIXTURE', source=src)
    return dict(R=t(p.resistance_ohm), L=t(p.inductance_H), K=t(p.kt_Nm_A), J=t(p.inertia_kg_m2), B=t(p.damping_Nm_s),
                V_bus=t(p.voltage_limit_V), I_cont=t(lim.current_limit_A), speed_max=t(lim.speed_limit_rad_s),
                I_peak=tag(None, 'UNKNOWN'), T_peak=tag(None, 'UNKNOWN'), T_cont=t(p.kt_Nm_A*lim.current_limit_A))


# --------------------------------------------------------------------------------------------- adapters
def _library_tag(spec, key, source):
    """Tag of one motor field read from the single capability rule (drive_design.capability), so ADVANCED and DRIVE DESIGN carry one label."""
    f = spec.capability['fields'][key]
    return tag(f['value'], f['provenance'], source=source, note=f['note']) if f['value'] is not None else tag(None, 'UNKNOWN')


def adapt(record_id):
    """MotorModel at its highest available level (before user selection / bus input). Raises KeyError for unknown ids."""
    if record_id in ('fixture', 'synthetic.baseline.motor'):
        return MotorModel('synthetic.baseline.motor', 'MarineSat synthetic fixture DC motor', 'SYNTHETIC', 'A', fixture_motor_values(),
                          notes=['synthetic research fixture (not a product)'])
    motors, _ = library()
    spec = motors[record_id]
    rec = records()[record_id]
    src = _source(rec); name = f'{spec.manufacturer} {spec.model}'
    V = lambda v, note=None: tag(v, 'VERIFIED', source=src, note=note) if v is not None else tag(None, 'UNKNOWN')
    if spec.adapter == 'PMSM_DC_EQUIVALENT':
        kt, _ = _raw(rec, 'torque_sensitivity_kt') if _raw(rec, 'torque_sensitivity_kt')[0] is not None else _raw(rec, 'torque_constant')
        kb, _ = _raw(rec, 'back_emf_constant_kb') if _raw(rec, 'back_emf_constant_kb')[0] is not None else _raw(rec, 'back_emf_constant')
        rll, _ = _raw(rec, 'resistance_line_to_line') if _raw(rec, 'resistance_line_to_line')[0] is not None else _raw(rec, 'resistance_line_line')
        lll, lu = _raw(rec, 'inductance_line_line') if _raw(rec, 'inductance_line_line')[0] is not None else _raw(rec, 'inductance')
        lll_H = lll*1e-3 if (lll is not None and lu == 'mH') else lll
        values = dict(K=V(kt, 'Kt [N m/Arms]; DC-equivalent current i = I_rms (power-invariant)'),
                      R=tag(PMSM_RL_FACTOR*rll, 'DERIVED', formula='R = 1.5 · R_ll', inputs=dict(R_ll=rll), source=src),
                      L=tag(PMSM_RL_FACTOR*lll_H, 'DERIVED', formula='L = 1.5 · L_ll', inputs=dict(L_ll_H=lll_H), source=src),
                      J=V(spec.J), I_cont=V(spec.I_cont), I_peak=V(spec.I_peak), T_cont=V(spec.T_cont), T_peak=V(spec.T_peak),
                      speed_max=_library_tag(spec, 'speed_max', src),
                      B=tag(0.0, 'ASSUMED', note='B UNKNOWN -> 0 (lossless; no-load losses NOT modelled)'),
                      V_bus=tag(None, 'UNKNOWN', note='bus/supply voltage is a DRIVE property: USER INPUT required (U_ll)'))
        notes = []
        if kb is not None and kt:
            ke = SQRT3*kb/1000./RPM
            notes.append(f'reciprocity check: √3·Kb = {ke:.4f} V s/rad vs Kt {kt:.4f} N m/A ({100*abs(ke-kt)/kt:.2f} %); Ke := Kt')
        notes.append('eligibility "Ke 1.375" (line-line rms Kb) is NOT used: it violates MotorParameters.reciprocity')
        missing = ['V_bus (USER)', 'B']
        return MotorModel(record_id, name, spec.adapter, 'A', values, missing, notes)
    if spec.adapter == 'TORQUE_ONLY':
        values = dict(K=tag(None, 'UNKNOWN'), R=tag(None, 'UNKNOWN'), L=tag(None, 'UNKNOWN'), I_cont=tag(None, 'UNKNOWN'),
                      I_peak=tag(None, 'UNKNOWN'), J=V(spec.J), T_cont=V(spec.T_cont), T_peak=V(spec.T_peak), speed_max=V(spec.speed_max),
                      B=tag(0.0, 'ASSUMED', note='B UNKNOWN -> 0'), V_bus=tag(None, 'UNKNOWN'))
        level = 'B' if (spec.T_peak and spec.J) else 'C'
        return MotorModel(record_id, name, spec.adapter, level, values, ['K', 'R', 'L', 'I_cont', 'I_peak', 'V_bus'],
                          ['torque source: current/voltage/electrical power channels NOT MODELLED'])
    # maxon DIRECT (catalogue values are DC-equivalent per maxon convention)
    values = dict(K=V(spec.K), R=V(spec.R), L=V(spec.L), J=V(spec.J), I_cont=V(spec.I_cont),
                  I_peak=tag(None, 'UNKNOWN', note='stall current is not a permissible peak'),
                  T_cont=V(spec.T_cont), T_peak=tag(None, 'UNKNOWN'), speed_max=V(spec.speed_max),
                  V_bus=(tag(spec.V_bus, 'ASSUMED', source=src, note='drive supply = motor nominal voltage (drive property, labelled)')
                         if spec.V_bus else tag(None, 'UNKNOWN')))
    notes = []
    kn, _ = _raw(rec, 'speed_constant')
    if kn and spec.K:
        ke = 60./(2*math.pi*kn)
        notes.append(f'Ke = 1/Kn = {ke:.5f} V s/rad vs Kt {spec.K:.5f} N m/A ({100*abs(ke-spec.K)/spec.K:.2f} %); Ke := Kt')
    i0, i0u = _raw(rec, 'no_load_current'); n0, _ = _raw(rec, 'no_load_speed')
    if spec.K and i0 and n0:
        amps = i0*1e-3 if i0u == 'mA' else i0; w0 = n0*RPM
        values['B'] = tag(spec.K*amps/w0, 'DERIVED', formula='B = Kt · I0 / ω0', inputs=dict(Kt=spec.K, I0_A=amps, omega0_rad_s=w0), source=src,
                          note='all no-load friction torque attributed to viscous loss at the no-load speed (equivalent, not stated)')
    else:
        values['B'] = tag(0.0, 'ASSUMED', note='B UNKNOWN -> 0')
    if spec.adapter == 'DIRECT' and 'ec' in (spec.model or '').lower():
        notes.append('block-commutated EC as DC equivalent: commutation and PWM ripple NOT MODELLED')
    level = 'A' if spec.L else ('A-QS' if (spec.R and spec.K) else ('B' if spec.T_cont else 'C'))
    missing = [] if spec.L else ['L']
    if level == 'A-QS':
        notes.append('L UNKNOWN: quasi-static electrical model; sibling inductances are NOT reused (that would be fabrication)')
    return MotorModel(record_id, name, spec.adapter, level, values, missing, notes)


def classify(record_id):
    """(highest executable level, missing keys) for a library motor id (DESIGN §3 fidelity table)."""
    m = adapt(record_id)
    return m.level, list(m.missing)


def select_level(model: MotorModel, requested='AUTO'):
    """Apply the user's fidelity request. LEVEL C is always refused; a level above the data is refused (fail closed)."""
    have = model.level
    if have == 'C':
        raise ValueError(f'{model.record_id}: LEVEL C reference only — not executable')
    if requested in (None, 'AUTO'):
        return have
    if requested == 'C':
        raise ValueError('LEVEL C is never executable')
    needs = dict(A=('R', 'L', 'K'), **{'A-QS': ('R', 'K'), 'B': ('T_peak',)})[requested]
    absent = [k for k in needs if model.v(k) is None]
    if absent:
        raise ValueError(f'{model.record_id}: LEVEL {requested} refused, UNKNOWN {absent} (available level {have})')
    return requested


# --------------------------------------------------------------------------------------------- numerics
def select_integrator(dt, tau_e, requested='AUTO', level='A'):
    """Per-axis electrical integration (DESIGN §2.4): AUTO = RK4 iff dt <= τe else ETD1. LEVEL A-QS -> QS, LEVEL B -> TORQUE.
    Explicit RK4 with dt/τe > 1 is refused (numerically invalid); SUBSTEP = RK4 on sub-steps (engine)."""
    if level == 'B':
        return 'TORQUE'
    if level == 'A-QS':
        return 'QS'
    if requested in ('AUTO', None):
        return 'RK4' if dt/tau_e <= AUTO_RK4_THRESHOLD else 'ETD1'
    if requested == 'RK4':
        if dt/tau_e > AUTO_RK4_THRESHOLD:
            raise ValueError(f'RK4 refused: dt/τe = {dt/tau_e:.2f} > {AUTO_RK4_THRESHOLD:g} (explicit RK4 numerically invalid; use AUTO/ETD1/SUBSTEP)')
        return 'RK4'
    if requested in ('ETD1', 'SUBSTEP'):
        return 'ETD1' if requested == 'ETD1' else 'RK4'
    raise ValueError(f'unknown integrator {requested!r}')


def substeps_for(dt, tau_e):
    """SUBSTEP engine count n = ceil(dt/τe) so that h = dt/n <= τe (DESIGN §2.4 RK4/n)."""
    return max(1, math.ceil(dt/tau_e - 1e-12))


def etd1_current(i0, w0, w, V, R, L, K, s):
    """DESIGN §2.5: exact solution of L di/dt = V - R i - K w(t) over elapsed time s with V held (ZOH) and w linear
    from w0 (step start) to w (at s). L-stable: amplification e^{-s/τe} in (0,1) for every L > 0."""
    if s <= 0:
        return i0
    a = s*R/L; e = math.exp(-a)
    return e*i0 + (1-e)*(V - K*w0)/R - K*(w - w0)/R*(1 - (1-e)/a)


def clamp_voltage(command, current, speed, R, L, K, V_bus, I_lim, h, w0=None):
    """DESIGN §2.6 CURRENT_CLAMP: bus-clipped voltage reduced so the EXACT step-end current stays in ±I_lim.
    With w0 given, the step-end current is the ETD1 value (first-order hold of the back-EMF from w0 to `speed`, the same
    formula etd1_current uses for the accepted step); with w0=None the speed is held (the DESIGN §2.6 form). The current
    is linear in V with slope (1-e^{-a})/R, so the clamp voltage is solved exactly; it is then re-clipped to ±V_bus.
    Returns (V, clamp_active). ASSUMED ideal current-limited drive; real drive current-loop bandwidth UNKNOWN."""
    V = float(np.clip(command, -V_bus, V_bus))
    w0 = speed if w0 is None else w0
    a = h*R/L; e = math.exp(-a)
    free = e*current - (1-e)*K*w0/R - K*(speed - w0)/R*(1 - (1-e)/a)     # i_end at V = 0
    i_end = free + (1-e)*V/R
    if abs(i_end) > I_lim:
        V = (math.copysign(I_lim, i_end) - free)*R/(1-e)
        return float(np.clip(V, -V_bus, V_bus)), True
    return V, False


def quasi_static_current(V, w, R, K):
    """DESIGN §8 QS: i = (V - K w)/R (L -> 0)."""
    return (V - K*w)/R


def qs_clamp(command, speed, R, K, V_bus, I_lim):
    """QS current-limited drive: V = clip(u, ±V_bus); i = clip((V - K w)/R, ±I_lim); returns (V_eff, i, active)."""
    V = float(np.clip(command, -V_bus, V_bus)); i = quasi_static_current(V, speed, R, K)
    if abs(i) > I_lim:
        i = math.copysign(I_lim, i); return float(np.clip(R*i + K*speed, -V_bus, V_bus)), i, True
    return V, i, False


def torque_source(command, T_peak):
    """DESIGN §8 LEVEL B: τ_m = clip(u_τ, ±T_peak)."""
    return float(np.clip(command, -T_peak, T_peak))


# --------------------------------------------------------------------------------------------- drive objects
class StepContext:
    """Per-step electrical anchor shared by the advanced plant and drives (set by begin_step every engine step)."""
    def __init__(self):
        self.t0 = 0.; self.h = None; self.i0 = np.zeros(2); self.w0 = np.zeros(2)


class ClampLimitParameters(Parameters):
    """Recorded parameters of the ADVANCED CURRENT_CLAMP drive (configuration()/fingerprint)."""
    drive_model: str = 'CURRENT_CLAMP'
    current_limit_A: float = Field(gt=0)
    speed_limit_rad_s: float | None = None
    speed_policy: str = 'REPORTED AS EXCEEDANCE FLAG (not governed)'
    status: str = 'ASSUMED ideal current-limited voltage drive (real drive current-loop bandwidth UNKNOWN)'


class ClampDrive:
    """CURRENT_CLAMP drive exposing the core limiter API (voltage / evaluate) used by DCMotor.applied_voltage and observe."""
    def __init__(self, motor_parameters, current_limit, speed_limit, ctx: StepContext, axis: int):
        self.parameters = ClampLimitParameters(current_limit_A=current_limit, speed_limit_rad_s=speed_limit)
        self.m, self.ctx, self.axis = motor_parameters, ctx, axis

    def evaluate(self, command, current, speed):
        m = self.m
        V, active = clamp_voltage(command, current, speed, m.resistance_ohm, m.inductance_H, m.ke_V_s_rad, m.voltage_limit_V,
                                  self.parameters.current_limit_A, self.ctx.h, self.ctx.w0[self.axis])
        speed_exceeded = self.parameters.speed_limit_rad_s is not None and abs(speed) > self.parameters.speed_limit_rad_s
        return V, active, bool(speed_exceeded)

    def voltage(self, command, current, speed):
        return self.evaluate(command, current, speed)[0]


class QSMotorParameters(Parameters):
    """LEVEL A-QS motor (no inductance field: L UNKNOWN)."""
    resistance_ohm: float = Field(gt=0)
    kt_Nm_A: float = Field(gt=0)
    ke_V_s_rad: float = Field(gt=0)
    inertia_kg_m2: float = Field(gt=0)
    damping_Nm_s: float = Field(default=0, ge=0)
    voltage_limit_V: float = Field(gt=0)
    inductance: str = 'UNKNOWN (quasi-static electrical model; electrical lag NOT modelled)'


class TorqueSourceParameters(Parameters):
    """LEVEL B motor. `voltage_limit_V` holds the COMMAND limit ±T_peak in N m (field name required by the core observe)."""
    t_peak_Nm: float = Field(gt=0)
    t_cont_Nm: float | None = None
    inertia_kg_m2: float = Field(gt=0)
    damping_Nm_s: float = Field(default=0, ge=0)
    voltage_limit_V: float = Field(gt=0)
    kt_Nm_A: float = 1.0
    command_unit: str = 'N m (motor torque)'
    unmodelled: str = 'current, voltage and electrical power NOT MODELLED (Kt/R/L UNKNOWN); their columns are 0 placeholders'


class QSDrive:
    def __init__(self, params: QSMotorParameters, current_limit, speed_limit):
        self.parameters = ClampLimitParameters(drive_model='CURRENT_CLAMP (quasi-static)', current_limit_A=current_limit, speed_limit_rad_s=speed_limit)
        self.m = params

    def evaluate(self, command, current, speed):
        m = self.m
        V, _, active = qs_clamp(command, speed, m.resistance_ohm, m.ke_V_s_rad, m.voltage_limit_V, self.parameters.current_limit_A)
        return V, active, bool(self.parameters.speed_limit_rad_s is not None and abs(speed) > self.parameters.speed_limit_rad_s)

    def voltage(self, command, current, speed):
        return self.evaluate(command, current, speed)[0]


class TorqueSourceDrive:
    def __init__(self, params: TorqueSourceParameters, speed_limit):
        self.parameters = ClampLimitParameters(drive_model='TORQUE_SOURCE', current_limit_A=params.t_peak_Nm, speed_limit_rad_s=speed_limit,
                                               status='torque clip ±T_peak (manufacturer); current_limit_A field holds T_peak in N m')
        self.m = params

    def evaluate(self, command, current, speed):
        tau = torque_source(command, self.m.t_peak_Nm)
        return tau, tau != float(command), bool(self.parameters.speed_limit_rad_s is not None and abs(speed) > self.parameters.speed_limit_rad_s)

    def voltage(self, command, current, speed):
        return self.evaluate(command, current, speed)[0]


class AlgebraicMotor:
    """Duck-typed DCMotor for LEVEL A-QS ('QS') and LEVEL B ('TORQUE') axes (no electrical state is integrated)."""
    def __init__(self, parameters, limiter, kind):
        self.parameters, self.limiter, self.kind = parameters, limiter, kind

    def applied_voltage(self, command, state):
        return float(self.limiter.voltage(command, float(state[0]), float(state[1])))

    def current(self, command, speed):
        if self.kind == 'TORQUE':
            return 0.
        m = self.parameters
        return qs_clamp(command, speed, m.resistance_ohm, m.ke_V_s_rad, m.voltage_limit_V, self.limiter.parameters.current_limit_A)[1]

    def torque(self, command, speed):
        if self.kind == 'TORQUE':
            return torque_source(command, self.parameters.t_peak_Nm)
        return self.parameters.kt_Nm_A*self.current(command, speed)

    def outputs(self, state, command):
        _, w, theta = (float(x) for x in state)
        if self.kind == 'TORQUE':
            tau = torque_source(command, self.parameters.t_peak_Nm)
            return dict(current_A=0., voltage_V=0., torque_Nm=tau, speed_rad_s=w, position_rad=theta, electrical_power_W=0.,
                        mechanical_power_W=tau*w)
        v = self.applied_voltage(command, state); i = float(state[0]); tau = self.parameters.kt_Nm_A*i
        return dict(current_A=i, voltage_V=v, torque_Nm=tau, speed_rad_s=w, position_rad=theta, electrical_power_W=v*i, mechanical_power_W=tau*w)

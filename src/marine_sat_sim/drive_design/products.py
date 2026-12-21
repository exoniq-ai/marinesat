"""Motor / gearbox candidates from the verified component library (manufacturer data only).

MotorSpec values are the DC-equivalent quantities the existing executable model needs
(DCMotor: K·i torque, K·ω back-EMF, R, L, J, bus voltage, current/speed limits).
  * maxon brushed / EC flat: the catalog torque constant, terminal resistance/inductance are
    already DC-equivalent (maxon convention) -> MODELLED directly.
  * Kollmorgen KBMS (three-phase PMSM, sinusoidal): equivalent DC machine, power-invariant
    (DERIVED, formulas recorded): K = Kt [N m/Arms]; i = I_rms; R_eq = 1.5 R_line-line;
    L_eq = 1.5 L_line-line; Ke_eq = sqrt(3) · Kb (V s/rad) which reproduces Kt within
    0.5 % (reciprocity check), so Ke := Kt. Viscous damping B is UNKNOWN for every product → 0 in the
    model (status recorded). J_rotor is reported but NOT dynamically bound (fixture rotor in every run).
    Bus: V_eq = sqrt(3) · U_ll with U_ll = 480 Vac ASSUMED (pmsm_equivalent_bus, the ONE conversion; see below).

DC-EQUIVALENT BUS OF A PMSM (RT6-01; the single truth for sizing, DRIVE DESIGN, capability, the HISTORICAL role override and ADVANCED)
  The DC equivalent above keeps power: e·i = 3 E_ph I_rms with i = I_rms, so its voltage is v = 3 V_ph,rms = sqrt(3) U_ll,rms (the back-EMF
  K w = sqrt(3) Kb w = sqrt(3) E_ll,rms is the same statement; R_eq i = 3 R_ph I_rms the resistive one). The bus of that model is therefore
  the largest line-line rms terminal voltage the drive delivers, times sqrt(3):
      V_bus,eq = sqrt(3) · U_ll,rms,max                                    (exact for the power-invariant DC equivalent)
      U_ll,rms,max = V_dc / sqrt(2)                                       (ASSUMED: linear space-vector modulation limit)
      V_dc = sqrt(2) · U_supply                                           (ASSUMED: unloaded rectified DC peak of the supply)
   => V_bus,eq = sqrt(3) · U_supply = sqrt(3) · 480 = 831.4 V              ASSUMED (the KBMS record carries no drive bus)
  sqrt(2)·480 = 678.8 V is the DC LINK, a different quantity: used as the DC-equivalent bus (the code before RT6-01) it set the model's
  terminal limit to 392 V line-line rms, below the 480 Vac rating, so the KBMS-43X02-A could not reach its own rated-power speed at no load
  (K·w_rated = 725.7 V > 678.8 V). ADVANCED (advanced/mode.py) already used sqrt(3)·U_ll; both paths now call pmsm_equivalent_bus.
  * AKM2G: electrical values not in the readable official source -> torque-only candidate,
    NOT executable (UNKNOWN stays UNKNOWN).
Gearbox ratings (continuous / maximum torque, input speed, efficiency) come from the
datasheet records; where a value is absent it is UNKNOWN (never a default).
"""
from __future__ import annotations
import math
import threading
from contextlib import contextmanager
from dataclasses import dataclass, field, asdict, replace

RPM = 2*math.pi/60.
SUPPLY_VAC_ASSUMED = 480.   # 480 Vac drive input of the KBMS (KM_SG_00073 RevH p.32/38 'Voltage Req'd at Rated Output'); the DC bus is ASSUMED from it
USER_BUS_STATUS = 'USER INPUT (bus voltage entered explicitly by the user)'
PMSM_BUS_FORMULA = 'V_bus,eq = √3 · U_ll'
PMSM_BUS_STATUS = 'ASSUMED supply 480 Vac · DERIVED factor √3'   # label string kept identical to the pre-Phase-3 pin
PMSM_BUS_NOTE = ('power-invariant DC equivalent of the 480 Vac drive input (RT6-01): V = √3·U_ll,rms; U_ll,rms,max = '
                 'V_dc/√2 under linear SVPWM, V_dc = √2·480 unloaded rectified peak; drive bus not in the motor document')


def pmsm_equivalent_bus(supply_line_line_rms_V):
    """THE DC-equivalent bus of a PMSM (power-invariant DC equivalent, module docstring): V_bus,eq = √3 · U_ll. Used by the library adapter
    (MotorSpec.V_bus, ASSUMED 480 Vac) and by ADVANCED (advanced/mode.py, a USER U_ll or the library's ASSUMED bus): one formula, one float."""
    u = float(supply_line_line_rms_V)
    if not (math.isfinite(u) and u > 0):
        raise ValueError('supply line-line rms voltage must be a positive finite number of volts')
    return math.sqrt(3.)*u


@dataclass
class MotorSpec:
    id: str
    manufacturer: str
    model: str
    source: str
    K: float | None                 # N m/A (= V s/rad), DC-equivalent
    R: float | None                 # ohm, DC-equivalent
    L: float | None                 # H
    J: float | None                 # kg m^2
    I_cont: float | None            # A (continuous / nominal)
    I_peak: float | None            # A (manufacturer peak) or None = UNKNOWN
    V_bus: float | None             # V, DC-equivalent bus / nominal voltage
    speed_max: float | None         # rad/s (max permissible / max system speed)
    T_cont: float | None            # N m continuous torque (manufacturer) or derived K*I_cont
    T_peak: float | None            # N m (manufacturer) or None
    mass_kg: float | None
    envelope_mm: tuple | None
    adapter: str                    # 'DIRECT' | 'PMSM_DC_EQUIVALENT' | 'TORQUE_ONLY' | 'SYNTHETIC'
    notes: list[str] = field(default_factory=list)
    status: dict = field(default_factory=dict)   # per-field MODELLED / DERIVED / ASSUMED / UNKNOWN

    @property
    def executable(self):
        """Accepted by the DRIVE DESIGN role-override binding (drive_design.capability.drive_design_bindable). NOT the same as the
        capability state: a bindable motor can still be MODEL-BOUND (ASSUMED input, or dt/τe > 1 under HISTORICAL) — see .capability."""
        from .capability import drive_design_bindable
        return drive_design_bindable(self)

    @property
    def capability(self):
        """THE capability / evidence result (drive_design.capability.capability, HISTORICAL solver)."""
        from .capability import capability
        return capability(self)

    def role_override(self):
        """Values for EngineeringConfiguration.role_overrides (physical validity only)."""
        if not self.executable:
            raise ValueError(f'{self.id}: not executable (electrical data UNKNOWN)')
        # B: viscous damping UNKNOWN for every library motor → 0 (no-load losses not modelled), see status['B'].
        # J_rotor: accepted by the override contract but NOT dynamically bound (the rotor rigid body of the
        # protected mechanism keeps the fixture 0.002 kg m²); reported only.
        return dict(R=self.R, L=self.L, Kt=self.K, Ke=self.K, J_rotor=self.J, B=0.0, voltage_limit=self.V_bus,
                    current_limit=self.I_cont, speed_limit=self.speed_max)


@dataclass
class GearboxSpec:
    id: str
    manufacturer: str
    model: str
    source: str
    ratio: float
    T_cont: float | None            # N m continuous output torque rating
    T_peak: float | None            # N m maximum / repeated peak output torque
    n_in_max: float | None          # rad/s max input speed
    efficiency: float | None        # manufacturer efficiency or None = UNKNOWN (not applied)
    mass_kg: float | None
    backlash: str | None
    notes: list[str] = field(default_factory=list)
    status: dict = field(default_factory=dict)

    @property
    def executable(self):
        """Executable under the protected binding contract: gear ratio 5-20 (fixture limit; drive_design.capability.ratio_bindable)."""
        from .capability import ratio_bindable
        return ratio_bindable(self.ratio)

    @property
    def capability(self):
        """THE capability / evidence result (drive_design.capability.capability, HISTORICAL solver)."""
        from .capability import capability
        return capability(self)


BASELINE_MOTOR = MotorSpec('synthetic.baseline.motor', 'MarineSat', 'Synthetic baseline DC motor (scenario fixture)',
                           'scenarios/scenario.py MotorParameters', K=.2, R=2., L=.04, J=.002, I_cont=3., I_peak=None, V_bus=24.,
                           speed_max=30., T_cont=.6, T_peak=None, mass_kg=None, envelope_mm=None, adapter='SYNTHETIC',
                           notes=['Baseline / synthetic research configuration; 3 A current barrier, 30 rad/s governor, 24 V bus.'],
                           status=dict(K='MODELLED', R='MODELLED', L='MODELLED', J='MODELLED', I_cont='MODELLED', I_peak='UNKNOWN', V_bus='MODELLED', speed_max='MODELLED'))
BASELINE_GEARBOX = GearboxSpec('synthetic.baseline.gearbox', 'MarineSat', 'Synthetic lossless gear, ratio 10 (scenario fixture)',
                               'scenarios/scenario.py IdealGearbox', ratio=10., T_cont=None, T_peak=None, n_in_max=None, efficiency=1.,
                               mass_kg=None, backlash=None, notes=['Lossless ideal gear; no torque rating exists for a fixture.'],
                               status=dict(T_cont='UNKNOWN', T_peak='UNKNOWN', efficiency='MODELLED (lossless)'))
DIRECT_DRIVE = GearboxSpec('direct.drive', 'n/a', 'Direct drive (no gearbox, ratio 1)', 'architecture option', ratio=1., T_cont=None,
                           T_peak=None, n_in_max=None, efficiency=1., mass_kg=None, backlash='none',
                           notes=['Ratio 1 is outside the protected binding range 5-20: evaluated analytically, NOT executable here.'],
                           status=dict(efficiency='ASSUMED (no gear)'))


def _val(record, *keys):
    for k in keys:
        p = record.parameters.get(k)
        if p is not None and p.value is not None:
            try:
                return float(p.value), (p.unit or '')
            except (TypeError, ValueError):
                text = str(p.value).strip()
                if '/' in text and all(part.strip().replace('.', '', 1).isdigit() for part in text.split('/')):
                    a, b = text.split('/'); return float(a)/float(b), (p.unit or '')
                continue
    return None, None


MASS_UNITS = {'kg': 1., 'g': 1e-3}


def _mass_kg(value, unit, notes=None):
    """Mass in kg from the unit printed on the source record (gap G-032); an absent or unrecognised unit gives None = UNKNOWN (never guessed)."""
    if value is None:
        return None
    scale = MASS_UNITS.get((unit or '').strip())
    if scale is None:
        if notes is not None:
            notes.append(f'Mass {value:g} has no recognised unit ({unit!r}) in the source record: UNKNOWN, not converted.')
        return None
    return value*scale


def motor_from_record(record, rid=None):
    rid = rid or record.component_id; man = record.manufacturer or 'UNKNOWN'; src = f"{record.provenance.source_name} · {record.provenance.source_url_or_reference}"
    notes = []; status = {}
    if 'kbms' in rid:
        kt, _ = _val(record, 'torque_constant', 'torque_sensitivity_kt'); kb, _ = _val(record, 'back_emf_constant', 'back_emf_constant_kb')
        rll, _ = _val(record, 'resistance_line_line', 'resistance_line_to_line'); lll, _ = _val(record, 'inductance_line_line', 'inductance')
        j, _ = _val(record, 'rotor_inertia_kbms'); ic, _ = _val(record, 'continuous_current_ic', 'continuous_stall_current')
        ip, _ = _val(record, 'peak_current_ip', 'peak_current'); n, _ = _val(record, 'speed_at_rated_power')
        tc, _ = _val(record, 'continuous_stall_torque_tc'); tp, _ = _val(record, 'peak_stall_torque_tp'); m, m_unit = _val(record, 'weight_kbms')
        m = _mass_kg(m, m_unit, notes)
        ke = math.sqrt(3)*kb/1000./RPM if kb else None
        v_eq = pmsm_equivalent_bus(SUPPLY_VAC_ASSUMED)          # ASSUMED: √3·480 Vac DC-equivalent bus (module docstring, RT6-01)
        if kt and ke:
            notes.append(f'Reciprocity check: sqrt(3)*Kb = {ke:.3f} V s/rad vs Kt {kt:.3f} N m/A ({100*abs(ke-kt)/kt:.1f} %); Ke := Kt for the model.')
        spec = MotorSpec(rid, man, record.model, src, K=kt, R=1.5*rll if rll else None, L=1.5*lll/1000. if lll else None, J=j, I_cont=ic, I_peak=ip,
                         V_bus=v_eq, speed_max=n*RPM if n else None, T_cont=tc, T_peak=tp, mass_kg=m, envelope_mm=None,
                         adapter='PMSM_DC_EQUIVALENT', notes=notes + ['DC-equivalent: K = Kt[N m/Arms], R_eq = 1.5 R_ll, L_eq = 1.5 L_ll, V_eq = sqrt(3)*U_ll with U_ll = 480 Vac ASSUMED (480 Vac drive input (KM_SG_00073 RevH p.32/38); U_ll,rms,max = V_dc/sqrt(2) under linear SVPWM with V_dc = sqrt(2)*480 the unloaded rectified peak; drive bus not specified by the motor document), i = I_rms (power-invariant).',
                                                                   'Speed limit = speed at rated power (max speed not in KM_SG_00073 RevH).',
                                                                   'B (viscous damping) UNKNOWN → 0 in the model (no-load losses not modelled).'],
                         status=dict(K='MODELLED (manufacturer Kt)', R='DERIVED (1.5 R_ll)', L='DERIVED (1.5 L_ll)', J='MODELLED (datasheet; NOT dynamically bound, reported only)', I_cont='MODELLED',
                                     I_peak='MODELLED', V_bus=PMSM_BUS_STATUS, speed_max='ASSUMED (rated-power speed used as speed limit; max speed not in KM_SG_00073 RevH)', envelope='UNKNOWN', mass='MODELLED',
                                     B='UNKNOWN → 0 (no-load losses not modelled)'))
        return spec
    if 'akm2g' in rid:
        tc, _ = _val(record, 'continuous_torque_tcs'); tp, _ = _val(record, 'peak_torque_tps'); n, _ = _val(record, 'max_system_speed'); j, _ = _val(record, 'rotor_inertia_jm')
        return MotorSpec(rid, man, record.model, src, K=None, R=None, L=None, J=j*1e-4 if j else None, I_cont=None, I_peak=None, V_bus=None,
                         speed_max=n*RPM if n else None, T_cont=tc, T_peak=tp, mass_kg=None, envelope_mm=None, adapter='TORQUE_ONLY',
                         notes=['Kt / R / L / currents not in the readable official source: torque-only candidate, NOT executable.'],
                         status=dict(K='UNKNOWN', R='UNKNOWN', L='UNKNOWN', I_cont='UNKNOWN', I_peak='UNKNOWN', T_cont='MODELLED', T_peak='MODELLED', envelope='UNKNOWN', B='UNKNOWN → 0'))
    # maxon catalogue values (RE 40 brushed, EC 45 flat)
    kt, _ = _val(record, 'torque_constant'); r, _ = _val(record, 'terminal_resistance', 'terminal_resistance_phase_to_phase')
    l, _ = _val(record, 'terminal_inductance', 'terminal_inductance_phase_to_phase'); j, _ = _val(record, 'rotor_inertia')
    ic, _ = _val(record, 'nominal_current', 'nominal_current_max_continuous_current'); v, _ = _val(record, 'nominal_voltage')
    n, _ = _val(record, 'max_permissible_speed'); tc, _ = _val(record, 'continuous_torque', 'nominal_torque', 'nominal_torque_max_continuous_torque')
    m, m_unit = _val(record, 'weight_of_motor')
    notes = ['maxon catalogue values are DC-equivalent per maxon convention (block-commutated EC: terminal phase-to-phase).']
    m = _mass_kg(m, m_unit, notes)
    if l is None:
        notes.append('Terminal inductance not recorded: NOT executable.')
    return MotorSpec(rid, man, record.model, src, K=kt/1000. if kt else None, R=r, L=l/1000. if l else None, J=j*1e-7 if j else None,
                     I_cont=ic, I_peak=None, V_bus=v, speed_max=n*RPM if n else None, T_cont=tc/1000. if tc else None, T_peak=None,
                     mass_kg=m, envelope_mm=None, adapter='DIRECT', notes=notes,
                     status=dict(K='MODELLED', R='MODELLED', L='MODELLED' if l else 'UNKNOWN', J='MODELLED (catalogue; NOT dynamically bound, reported only)', I_cont='MODELLED', I_peak='UNKNOWN (stall current is not a permissible peak)',
                                 V_bus='MODELLED (nominal voltage)', speed_max='MODELLED', envelope='UNKNOWN', B='UNKNOWN → 0 (no-load losses not modelled)'))


def with_user_bus(spec, volts):
    """Copy of a motor spec whose bus voltage is an explicit USER entry (provenance USER). The only way a DIRECT / PMSM motor's bus counts as
    known for EXECUTABLE; the library default stays ASSUMED."""
    if volts is None or not volts > 0:
        raise ValueError('user bus voltage must be a positive number of volts')
    return replace(spec, V_bus=float(volts), status={**spec.status, 'V_bus': USER_BUS_STATUS})


_CONTEXT = threading.local()


@contextmanager
def binding_values():
    """Within this block library_candidates() fills a gearbox field the library record lacks from the sourced rows of
    component_bindings.json (sizing / evaluation only; the simulation never reads these values). Used by the GUI; outside
    it the records are unchanged (UNKNOWN stays UNKNOWN)."""
    _CONTEXT.depth = getattr(_CONTEXT, 'depth', 0) + 1
    try:
        yield
    finally:
        _CONTEXT.depth -= 1


def bindings_active():
    return getattr(_CONTEXT, 'depth', 0) > 0


BINDING_TORQUE_KEYS = ('max_continuous_torque',)
BINDING_EFFICIENCY_KEYS = ('max_efficiency',)


def _binding_value(rid, keys, unit):
    """Sourced datasheet row of resources/component_library/component_bindings.json for a record (value, source text) or (None, None).
    Used only for a field the library record itself does not carry; the unit must match exactly."""
    from marine_sat_sim.application.component_extension import _bindings
    extra = _bindings().get(rid) or {}
    for item in extra.get('specs', []):
        if item.get('key') in keys and item.get('unit') == unit and isinstance(item.get('value'), (int, float)) and not isinstance(item.get('value'), bool):
            return float(item['value']), f"{extra.get('source_name', '')} · {extra.get('source_url', '')}"
    return None, None


def gearbox_from_record(record, rid=None, bindings=False):
    rid = rid or record.component_id; man = record.manufacturer or 'UNKNOWN'; src = f"{record.provenance.source_name} · {record.provenance.source_url_or_reference}"
    ratio, _ = _val(record, 'ratio', 'reduction_ratio')
    if ratio is None:
        ar, _ = _val(record, 'absolute_reduction'); ratio = ar
    tc, _ = _val(record, 'continuous_torque_t2d', 'rated_torque_l10', 'max_continuous_torque')
    tp, _ = _val(record, 'maximum_torque_t2max', 'limit_for_repeated_peak_torque', 'max_intermittent_torque_at_gear_output')
    nin, _ = _val(record, 'max_mechanical_input_speed_n1max', 'max_continuous_input_speed')
    eff, _ = _val(record, 'efficiency', 'max_efficiency'); m, m_unit = _val(record, 'mass', 'weight')
    bl = record.parameters.get('backlash') or record.parameters.get('backlash_standard') or record.parameters.get('average_backlash_no_load')
    notes = []; bound = {}
    m = _mass_kg(m, m_unit, notes)                     # unit read from the record (gap G-032; was guessed from the magnitude)
    if tc is None and bindings:
        tc, src_t = _binding_value(rid, BINDING_TORQUE_KEYS, 'N m')
        if tc is not None:
            bound['T_cont'] = f'MODELLED (bindings record: {src_t})'
            notes.append(f'Continuous torque {tc:g} N m read from the component-bindings record ({src_t}); the library record itself carries none.')
    if eff is None and bindings:
        eff, src_e = _binding_value(rid, BINDING_EFFICIENCY_KEYS, '%')
        if eff is not None:
            bound['efficiency'] = f'MODELLED (manufacturer MAX. efficiency = upper bound; bindings record: {src_e})'
            notes.append(f'Efficiency {eff:g} % is the manufacturer MAXIMUM efficiency (upper bound, bindings record: {src_e}); applied as stated, the true value may be lower.')
    if eff is None:
        notes.append('Efficiency not in the readable source: UNKNOWN, not applied (available torque is an upper bound).')
    return GearboxSpec(rid, man, record.model, src, ratio=float(ratio), T_cont=tc, T_peak=tp, n_in_max=nin*RPM if nin else None,
                       efficiency=eff/100. if eff else None, mass_kg=m,
                       backlash=(f'{bl.value} {bl.unit}' if bl is not None and bl.value is not None else None), notes=notes,
                       status=dict(ratio='MODELLED', T_cont=bound.get('T_cont', 'MODELLED' if tc else 'UNKNOWN'), T_peak='MODELLED' if tp else 'UNKNOWN',
                                   n_in_max='MODELLED' if nin else 'UNKNOWN', efficiency=bound.get('efficiency', 'MODELLED (manufacturer)' if eff else 'UNKNOWN'), envelope='UNKNOWN'))


def library_candidates():
    """All real motors and gearboxes of the verified library plus the baseline fixture and the
    direct-drive option. Nothing is fabricated; unknown fields stay None."""
    from marine_sat_sim.application.component_extension import real_records
    motors = [BASELINE_MOTOR]; gearboxes = [BASELINE_GEARBOX, DIRECT_DRIVE]
    for rid, record in sorted(real_records().items()):
        if record.component_type == 'MOTOR':
            motors.append(motor_from_record(record, rid))
        elif record.component_type == 'GEARBOX':
            gearboxes.append(gearbox_from_record(record, rid, bindings_active()))
    return motors, gearboxes


def spec_dict(spec):
    return asdict(spec)

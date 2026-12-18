"""Drivetrain evaluation: MOTOR -> GEARBOX -> OUTPUT SHAFT -> ANTENNA AXIS against a demand envelope.

Available torque at the joint (DERIVED):
    continuous  T_avail,c = min( K·I_cont·i·η ,  gearbox T_cont )
    peak        T_avail,p = min( K·I_peak·i·η ,  gearbox T_peak )          (UNKNOWN when either is UNKNOWN)
    stall bound T_stall   = K·(V_bus/R)·i·η                                (bus-voltage limited)
Required torque = TRACKING peak of the recorded demand (start-up window excluded, see demand.py).
Margins (ONE definition each, available / required):
    torque_margin       = T_avail,c / required_peak        (continuous capacity vs tracking peak)
    peak_torque_margin  = T_avail,p / required_peak        (peak capacity vs tracking peak)
    rms_margin          = T_avail,c / required_rms         (continuous capacity vs RMS demand)
    speed_margin        = ω_avail / ω_req,   current_margin = I_cont / I_req(required_peak)
DECISION CRITERIA (gap G-034; `criteria` argument of evaluate / rank, SIZING_CRITERIA):
  'CONSERVATIVE' (default, historical method): every ESTABLISHED margin of torque, peak, RMS, speed, current gates the verdict.
      Peak and RMS can never relax it (T_avail,p ≥ T_avail,c and RMS ≤ peak), they can only fail it; an UNKNOWN peak rating keeps
      the historical rule (motor peak UNKNOWN → UNVERIFIED). Every PASS is reachable in the simulated run (continuous capacity ≥ peak).
  'STANDARD' (servo practice): RMS demand vs continuous capacity + tracking peak vs peak capacity + speed gate the verdict; both
      the RMS and the peak margin are REQUIRED (UNKNOWN → UNVERIFIED). The continuous-vs-peak torque margin is reported, not gating:
      when it is < 1 the row carries simulation_reachable = False and says so — the simulated drive limits current at I_cont, so a
      run of that drive saturates although the real drive's peak rating covers the demand.
The DESIGN MARGIN (user-selected, labelled; not a measured safety factor) is the PASS threshold: PASS if every gating margin ≥
design margin · MARGINAL if every gating margin ≥ 1 but one is below the design margin · FAIL if any gating margin < 1 ·
UNVERIFIED if the motor or the gear ratio is not executable or a required rating is UNKNOWN and no margin is < 1 (never
recommended; sorts after MARGINAL, before FAIL). `required_with_margin_Nm` = required_peak × design margin is kept for display.
RANKING (`rank_by` argument of rank / per_axis_best, RANK_KEYS): within (executable, result class) rows sort by the chosen
margin, highest first: 'torque_margin' (default, historical order), 'peak_torque_margin', 'rms_margin', 'speed_margin',
'current_margin', or 'worst' = the smallest gating margin of the row.
ASSUMED-DEPENDENT (gap G-033): a margin whose formula reads a field the capability rule (drive_design.capability) calls ASSUMED
— e.g. the KBMS DC-equivalent bus voltage √3·480 Vac (drive_design.products.pmsm_equivalent_bus), or a maxon nominal voltage taken as the bus — is labelled ASSUMED-DEPENDENT in
`margin_status`, in `reasons` and by margin_text() on every surface; for the bus voltage the value below which the voltage
term would set the margin is stated (`bus_threshold_V`). The verdict word is not changed by the label.
THERMAL VERIFICATION UNAVAILABLE (no R_th / τ_th data in any library record; no I²R model) — thermal check NOT IMPLEMENTED.
Speed: joint speed available at the required torque ω = (V_bus − i_req·R)/K / i, capped by the motor
speed limit / i and the gearbox input-speed rating / i.  Efficiency η is applied only when
manufacturer-verified; otherwise it is UNKNOWN and NOT applied (available torque is an upper bound,
flagged). Reflected inertia J_rotor·i² (datasheet) is REPORTED for the gear-ratio trade-off but NOT
simulated: the rotor rigid body of the protected mechanism keeps the fixture value 0.002 kg m² in every run.
"""
from __future__ import annotations
import math
import numpy as np
from .products import MotorSpec, GearboxSpec, BASELINE_MOTOR, BASELINE_GEARBOX
from .capability import ASSUMED_DEPENDENT as ASSUMED_DEPENDENT_WORD

DESIGN_MARGINS = (1.0, 1.25, 1.5, 2.0)
RESULT_ORDER = {'PASS': 0, 'MARGINAL': 1, 'UNVERIFIED': 2, 'FAIL': 3}   # UNVERIFIED is not a failure, but never recommended
SPEED_FLOOR_RAD_S = .05           # reference joint speed when the recorded demand is tiny (labelled)
STIFFNESS_TARGET_NM_RAD = 600.    # ASSUMED controller design target (baseline fixture ≈ 60 N m/rad)
DAMPING_RATIO = .7                # ASSUMED design damping ratio (rigid-body rule); achieved value is computed from the poles
MIN_ACHIEVED_ZETA = .5            # design is iterated (S ← 0.7·S) until the least-damped computed pair reaches this
STIFFNESS_FLOOR_NM_RAD = 100.
FIXTURE_ROTOR_J = .002            # kg m² — rotor rigid body of the protected mechanism (retained in every run)
DYNAMIC_MASS_COUPLING = ('motor electrical parameters bound (role overrides); J_rotor NOT dynamically bound (fixture rotor 0.002 kg m² retained; '
                         'datasheet reflected inertia reported, not simulated); housing mass NOT coupled (DYNAMIC MASS COUPLING NOT IMPLEMENTED)')
THERMAL_NOTE = 'thermal check NOT IMPLEMENTED — THERMAL VERIFICATION UNAVAILABLE: no R_th/τ_th data in any record'


NOT_EVALUATED_INVALID = 'NOT EVALUATED — NUMERICALLY INVALID'
METHOD_TEXT = {'CONSERVATIVE': 'continuous rating vs tracking peak × margin (conservative), peak rating vs tracking peak and continuous rating vs RMS also gating; '
                               'peak rating not reachable in simulation (limiter at I_cont)',
               'STANDARD': 'STANDARD servo sizing: continuous rating vs RMS demand and peak rating vs tracking peak × margin; continuous vs tracking peak '
                           'reported only (simulation_reachable); peak rating not reachable in simulation (limiter at I_cont)'}

SIZING_CRITERIA = {
    'CONSERVATIVE': dict(gating=('torque_margin', 'peak_torque_margin', 'rms_margin', 'speed_margin', 'current_margin'), required=(),
                         text='CONSERVATIVE: continuous capacity vs tracking peak, peak capacity vs tracking peak, continuous capacity vs RMS demand, '
                              'speed and current: every established margin ≥ design margin (peak / RMS can only fail it, never relax it)'),
    'STANDARD': dict(gating=('rms_margin', 'peak_torque_margin', 'speed_margin'), required=('rms_margin', 'peak_torque_margin'),
                     text='STANDARD (servo practice): continuous capacity vs RMS demand, peak capacity vs tracking peak, speed: every margin ≥ design '
                          'margin; RMS and peak margins required; continuous-vs-peak reported (simulation_reachable), not gating'),
}
DEFAULT_CRITERIA = 'CONSERVATIVE'
RANK_KEYS = ('torque_margin', 'peak_torque_margin', 'rms_margin', 'speed_margin', 'current_margin', 'worst')
DEFAULT_RANK_BY = 'torque_margin'
MARGIN_NAMES = dict(torque_margin='torque', peak_torque_margin='peak torque', rms_margin='RMS torque', speed_margin='speed', current_margin='current',
                    stall_bound_Nm='stall bound')
# fields (drive_design.capability names) each term of a margin reads: motor 'm.*', gearbox 'g.*'
_TERM_FIELDS = dict(motor_cont=('m.K', 'm.I_cont', 'm.T_cont', 'g.ratio', 'g.efficiency'), motor_peak=('m.K', 'm.I_peak', 'm.T_peak', 'g.ratio', 'g.efficiency'),
                    stall=('m.K', 'm.V_bus', 'm.R', 'g.ratio', 'g.efficiency'), gear_cont=('g.T_cont',), gear_peak=('g.T_peak',),
                    emf=('m.V_bus', 'm.K', 'm.R', 'g.ratio', 'g.efficiency'), motor_speed=('m.speed_max', 'g.ratio'),
                    gear_speed=('g.n_in_max', 'g.ratio'), current=('m.I_cont', 'm.K', 'g.ratio', 'g.efficiency'))


def _check_criteria(criteria, rank_by=DEFAULT_RANK_BY):
    if criteria not in SIZING_CRITERIA:
        raise ValueError(f'criteria must be one of {tuple(SIZING_CRITERIA)}')
    if rank_by not in RANK_KEYS:
        raise ValueError(f'rank_by must be one of {RANK_KEYS}')


def margin_text(e, key, digits=2):
    """Display text of one margin of an evaluate() row: 'UNKNOWN', '1.35' or '1.35 (ASSUMED-DEPENDENT: V_bus ASSUMED)'. Every surface that
    shows a margin uses this, so an ASSUMED-dependent margin never reads as an established number (gap G-033)."""
    v = (e or {}).get(key)
    if v is None:
        return 'UNKNOWN'
    status = ((e or {}).get('margin_status') or {}).get(key) or ''
    return f'{v:.{digits}f}' + (f' ({status})' if status.startswith('ASSUMED-DEPENDENT') else '')


def rank_value(row, rank_by=DEFAULT_RANK_BY):
    """The number a row is ranked by (higher = better); 'worst' = the smallest gating margin of the row."""
    if rank_by == 'worst':
        gating = row.get('gating_margins') or ('torque_margin', 'speed_margin', 'current_margin')
        values = [row.get(k) for k in gating if row.get(k) is not None]
        return min(values) if values else 0.
    return row.get(rank_by) or 0.


def continuous_capacity(motor, gearbox):
    """(available continuous joint torque, what binds it: 'current' | 'gearbox' | 'voltage'), or (None, None). The one formula of every surface: FIND, ANALYSE, the HUD, the CSV
    and the files read this, with the gearbox values of their context (products.binding_values on the GUI and report surfaces)."""
    i = float(gearbox.ratio); eta = gearbox.efficiency if gearbox.efficiency is not None else 1.
    motor_cont = motor.K*motor.I_cont*i*eta if motor.K and motor.I_cont else (motor.T_cont*i*eta if motor.T_cont else None)
    stall = motor.K*(motor.V_bus/motor.R)*i*eta if motor.K and motor.V_bus and motor.R else None
    known = [(value, name) for value, name in ((motor_cont, 'current'), (gearbox.T_cont, 'gearbox'), (stall, 'voltage')) if value is not None]
    return min(known, key=lambda item: item[0]) if known else (None, None)


def sizing_label(result, mechanical_fit='UNKNOWN', numerically_valid=None, assumed_dependent=None):
    """What a sizing result may be called on screen. PASS / MARGINAL compare catalogue numbers with a demand; the fit of the parts is another question and no
    record answers it today (drive_design/mechanical_fit: MECHANICAL FIT VERIFIED is unreachable), so the label says so. FAIL and UNVERIFIED need no fit.
    numerically_valid False (evaluate: the historical RK4 would not resolve this motor): a run of it would read NOT EVALUATED, and so does its row.
    assumed_dependent: the row's `assumed_dependent` list (evaluate); non-empty -> the PASS / MARGINAL word carries ' — ASSUMED-DEPENDENT'."""
    if numerically_valid is False and result == 'UNVERIFIED':
        return NOT_EVALUATED_INVALID
    if result not in ('PASS', 'MARGINAL'):
        return result
    text = f'SIZING {result}' if mechanical_fit == 'VERIFIED' else f'SIZING {result} — MECHANICAL FIT UNKNOWN'
    return text + (' — ASSUMED-DEPENDENT' if assumed_dependent else '')


def numerical_validity(motor: MotorSpec, solver='HISTORICAL'):
    """Guard (no physics change): dt/τe of the motor under the HISTORICAL explicit RK4 (advanced/metrics.py). dt/τe > 1 ->
    'NUMERICALLY INVALID UNDER HISTORICAL SOLVER'; such a drive is never PASS through the historical path. solver='ADVANCED'
    labels the axis as evaluated in ADVANCED ENGINEERING MODE (per-axis ETD1 / CURRENT_CLAMP, advanced/mode.py)."""
    from marine_sat_sim.advanced.metrics import historical_numerical_validity
    v = historical_numerical_validity(motor)
    if v['valid'] is False and solver == 'ADVANCED':
        v = dict(v, label=v['label'] + ' — evaluated in ADVANCED ENGINEERING MODE (per-axis AUTO integrator: ETD1 + CURRENT_CLAMP)')
    return dict(v, solver=solver)


GEAR_PEAK_UNKNOWN = 'gearbox peak torque rating UNKNOWN (required by the STANDARD criteria)'
FIXTURE_PEAK_UNKNOWN = 'peak capacity UNKNOWN (synthetic fixture: no peak rating exists; required by the STANDARD criteria)'


def rating_unknowns(motor: MotorSpec, gearbox: GearboxSpec, criteria=DEFAULT_CRITERIA):
    """The UNKNOWN-rating list evaluate() produces for this pair, independent of any demand (same rules, same text;
    tests/test_phase2_advanced_gui.py checks equality with evaluate()['unknown'] for every library pair). Used to label
    an applied design UNVERIFIED without a run (drive_design/apply.verification)."""
    _check_criteria(criteria)
    unknown = []
    if gearbox.T_cont is None and gearbox.id not in ('direct.drive', 'synthetic.baseline.gearbox'):
        unknown.append('gearbox continuous torque rating UNKNOWN')
    motor_peak_known = bool((motor.K and motor.I_peak) or motor.T_peak)
    gear_peak_known = gearbox.T_peak is not None or gearbox.id in ('direct.drive', 'synthetic.baseline.gearbox')
    if not (motor_peak_known and gear_peak_known):
        if motor.I_peak is None and motor.T_peak is None and motor.adapter != 'SYNTHETIC':
            unknown.append('motor peak current/torque UNKNOWN')
        elif 'peak_torque_margin' in SIZING_CRITERIA[criteria]['required']:
            unknown.append(FIXTURE_PEAK_UNKNOWN if not motor_peak_known else GEAR_PEAK_UNKNOWN)
    if gearbox.efficiency is None and gearbox.id not in ('direct.drive',):
        unknown.append('gearbox efficiency UNKNOWN (not applied; available torque is an upper bound)')
    return unknown


def _assumed_fields(motor, gearbox, solver):
    """{'m.V_bus': note, …}: fields the capability rule calls ASSUMED (drive_design.capability, the one provenance authority)."""
    from .capability import capability, ASSUMED
    out = {}
    for prefix, spec in (('m', motor), ('g', gearbox)):
        cap = capability(spec, solver)
        for name, f in cap['fields'].items():
            if f['provenance'] == ASSUMED:
                out[f'{prefix}.{name}'] = f['note']
    return out


def _dependence(terms, assumed):
    """ASSUMED fields read by the established terms of one margin (sorted, unique)."""
    return sorted({f for t in terms for f in _TERM_FIELDS[t] if f in assumed})


def evaluate(motor: MotorSpec, gearbox: GearboxSpec, axis_demand: dict, design_margin: float = 1.0, axis='az', solver='HISTORICAL',
             criteria=DEFAULT_CRITERIA):
    """One candidate drivetrain against one axis demand (dict from demand.axis_demand / envelope).
    solver: 'HISTORICAL' (default; a dt/τe > 1 motor is NUMERICALLY INVALID and never PASS/MARGINAL) or 'ADVANCED'.
    criteria: decision criteria, a key of SIZING_CRITERIA ('CONSERVATIVE' default = the historical verdict; 'STANDARD'); see the module notes."""
    _check_criteria(criteria)
    from .capability import capability, MODEL_BOUND
    crit = SIZING_CRITERIA[criteria]
    i = float(gearbox.ratio); eta = gearbox.efficiency if gearbox.efficiency is not None else 1.
    eta_known = gearbox.efficiency is not None
    reasons = []
    req_peak = float(axis_demand['required_peak_Nm']); req_rms = float(axis_demand.get('required_rms_Nm', 0.))
    required = req_peak*design_margin                       # display value only (the margin is the PASS threshold)
    req_speed = max(float(axis_demand.get('joint_speed_peak_rad_s', 0.)), SPEED_FLOOR_RAD_S)
    # torque
    motor_cont = motor.K*motor.I_cont*i*eta if motor.K and motor.I_cont else (motor.T_cont*i*eta if motor.T_cont else None)
    motor_peak = motor.K*motor.I_peak*i*eta if motor.K and motor.I_peak else (motor.T_peak*i*eta if motor.T_peak else None)
    stall = motor.K*(motor.V_bus/motor.R)*i*eta if motor.K and motor.V_bus and motor.R else None
    avail_cont, _ = continuous_capacity(motor, gearbox)
    avail_peak = None
    if motor_peak is not None and (gearbox.T_peak is not None or gearbox.id in ('direct.drive', 'synthetic.baseline.gearbox')):
        avail_peak = min(v for v in (motor_peak, gearbox.T_peak, stall) if v is not None)
    unknown = rating_unknowns(motor, gearbox, criteria)      # the ONE rating-UNKNOWN rule (also read by apply.verification)
    # current and speed (at the tracking peak; the design margin is the threshold, not a multiplier)
    i_req = req_peak/(motor.K*i*eta) if motor.K else None
    current_margin = (motor.I_cont/i_req) if (i_req and motor.I_cont) else None
    speed_avail = None; speed_terms = []
    if motor.K and motor.V_bus and motor.R and i_req is not None:
        emf = max(motor.V_bus - i_req*motor.R, 0.)
        speed_avail = emf/motor.K/i; speed_terms.append('emf')
        if motor.speed_max:
            speed_avail = min(speed_avail, motor.speed_max/i); speed_terms.append('motor_speed')
        if gearbox.n_in_max:
            speed_avail = min(speed_avail, gearbox.n_in_max/i); speed_terms.append('gear_speed')
    elif motor.speed_max:
        speed_avail = motor.speed_max/i if not gearbox.n_in_max else min(motor.speed_max, gearbox.n_in_max)/i
        speed_terms += ['motor_speed'] + (['gear_speed'] if gearbox.n_in_max else [])
    torque_margin = (avail_cont/req_peak) if (avail_cont and req_peak > 0) else None
    speed_margin = (speed_avail/req_speed) if speed_avail is not None else None
    peak_margin = (avail_peak/req_peak) if (avail_peak and req_peak > 0) else None
    rms_margin = (avail_cont/req_rms) if (avail_cont and req_rms > 0) else None
    reflected = motor.J*i*i if motor.J else None
    executable = motor.executable and gearbox.executable
    values = dict(torque_margin=torque_margin, peak_torque_margin=peak_margin, rms_margin=rms_margin, speed_margin=speed_margin, current_margin=current_margin)
    gating = crit['gating']
    margins = [values[k] for k in gating if values[k] is not None]
    missing_required = [k for k in crit['required'] if values[k] is None]
    simulation_reachable = None if torque_margin is None else torque_margin >= 1.
    if not motor.executable:
        reasons.append('motor electrical data UNKNOWN (torque-only candidate): not executable → UNVERIFIED unless a known rating already fails')
    if not gearbox.executable:
        reasons.append(f'gear ratio {i:g} outside the protected binding range 5–20: analytic evaluation only, not executable')
    if avail_cont is None:
        result = 'UNVERIFIED'; reasons.append('available torque cannot be established (motor torque constant/current and gearbox rating UNKNOWN)')
    elif req_peak <= 0:
        result = 'UNVERIFIED'; reasons.append('no demand recorded (zero tracking peak): nothing to size against')
    elif any(m < 1. for m in margins):
        result = 'FAIL'
        bound = ' (upper bound: efficiency UNKNOWN)' if not eta_known and gearbox.id != 'direct.drive' else ''
        if 'torque_margin' in gating and torque_margin < 1.:
            reasons.append(f'INSUFFICIENT DRIVE CAPACITY: {avail_cont:.1f} N m available{bound} < {req_peak:.1f} N m required (tracking peak)')
        if 'peak_torque_margin' in gating and peak_margin is not None and peak_margin < 1.:
            reasons.append(f'INSUFFICIENT PEAK CAPACITY: {avail_peak:.1f} N m peak available{bound} < {req_peak:.1f} N m required (tracking peak)')
        if 'rms_margin' in gating and rms_margin is not None and rms_margin < 1.:
            reasons.append(f'INSUFFICIENT CONTINUOUS CAPACITY: {avail_cont:.1f} N m available{bound} < {req_rms:.1f} N m required (RMS demand)')
        if speed_margin is not None and speed_margin < 1.: reasons.append(f'speed: {speed_avail:.3f} rad/s available < {req_speed:.3f} rad/s required')
        if 'current_margin' in gating and current_margin is not None and current_margin < 1.:
            reasons.append(f'current: {i_req:.2f} A required > {motor.I_cont:.2f} A continuous')
    elif unknown or not motor.executable or not gearbox.executable:
        # A PASS must be runnable: a gear ratio outside the protected binding range (direct drive, ratio 100)
        # can only be evaluated analytically, so it is never reported as PASS (red-team finding, 2026-10-31).
        result = 'UNVERIFIED'
        reasons.append('UNVERIFIED: ' + '; '.join(unknown) if unknown else
                       ('UNVERIFIED: motor electrical data UNKNOWN' if not motor.executable else
                        f'UNVERIFIED: gear ratio {i:g} cannot be simulated (protected binding range 5–20); analytic margins only'))
    elif missing_required:
        result = 'UNVERIFIED'
        reasons.append(f'UNVERIFIED: {criteria} criteria require ' + ', '.join(MARGIN_NAMES[k] + ' margin' for k in missing_required)
                       + (' (no RMS demand recorded)' if 'rms_margin' in missing_required and req_rms <= 0 else ''))
    elif any(m < design_margin for m in margins):
        result = 'MARGINAL'
        reasons.append(f'MARGINAL: smallest margin {min(margins):.2f} ≥ 1 but below the design margin {design_margin:.2f}')
    else:
        result = 'PASS'
    if criteria == 'STANDARD' and simulation_reachable is False and result in ('PASS', 'MARGINAL'):
        reasons.append(f'NOT REACHABLE IN SIMULATION: tracking peak {req_peak:.1f} N m > continuous capacity {avail_cont:.1f} N m — the simulated drive '
                       'limits current at I_cont (peak rating not reachable), so a run of this drive saturates; sized by the STANDARD criteria only')
    validity = numerical_validity(motor, solver)
    if validity['valid'] is False:
        reasons.append(validity['label'])
        if solver != 'ADVANCED' and result in ('PASS', 'MARGINAL'):
            result = 'UNVERIFIED'
    # capability (drive_design.capability: the one rule the library uses too) and ASSUMED-dependent margins (G-033)
    cap_m, cap_g = capability(motor, solver), capability(gearbox, solver)
    capability_reasons = [f"MOTOR {cap_m['state']}: {r}" for r in cap_m['reasons']] + [f"GEARBOX {cap_g['state']}: {r}" for r in cap_g['reasons']]
    if cap_m['state'] == MODEL_BOUND:
        reasons.append(f"MOTOR {MODEL_BOUND} (capability): " + '; '.join(r for r in cap_m['reasons'] if r != validity['label'] or validity['valid'] is not False))
    assumed = _assumed_fields(motor, gearbox, solver)
    cont_terms = [t for t, v in (('motor_cont', motor_cont), ('gear_cont', gearbox.T_cont), ('stall', stall)) if v is not None]
    peak_terms = [t for t, v in (('motor_peak', motor_peak), ('gear_peak', gearbox.T_peak), ('stall', stall)) if v is not None]
    deps = dict(torque_margin=_dependence(cont_terms, assumed) if torque_margin is not None else [],
                rms_margin=_dependence(cont_terms, assumed) if rms_margin is not None else [],
                peak_torque_margin=_dependence(peak_terms, assumed) if peak_margin is not None else [],
                speed_margin=_dependence(speed_terms, assumed) if speed_margin is not None else [],
                current_margin=_dependence(['current'], assumed) if current_margin is not None else [],
                stall_bound_Nm=_dependence(['stall'], assumed) if stall is not None else [])
    short = lambda f: f.split('.', 1)[1]
    margin_status = {k: ('UNKNOWN' if (values.get(k) if k in values else stall) is None else
                         f"{ASSUMED_DEPENDENT_WORD}: {', '.join(short(f) for f in d)} ASSUMED" if d else 'ESTABLISHED') for k, d in deps.items()}
    assumed_dependent = [k for k, d in deps.items() if d]
    bus_threshold = {}
    if 'm.V_bus' in assumed and motor.K and motor.R:
        others = [v for v in (motor_cont, gearbox.T_cont) if v is not None]
        if stall is not None and others:
            bus_threshold['torque_margin'] = min(others)*motor.R/(motor.K*i*eta)        # stall term sets the continuous capacity below this bus
        caps = [v for v in ((motor.speed_max if motor.speed_max else None), (gearbox.n_in_max if gearbox.n_in_max else None)) if v is not None]
        if 'emf' in speed_terms:
            bus_threshold['speed_margin'] = (motor.K*min(caps) + i_req*motor.R) if caps else math.inf   # emf term sets the speed margin below this bus
    if assumed_dependent:
        margins_dep = [MARGIN_NAMES[k] for k in assumed_dependent if k != 'stall_bound_Nm']
        names = (', '.join(margins_dep) + (' margin' if len(margins_dep) == 1 else ' margins') if margins_dep else '') + \
                (' and the stall bound' if 'stall_bound_Nm' in assumed_dependent and margins_dep else 'the stall bound' if 'stall_bound_Nm' in assumed_dependent else '')
        fields = sorted({f for k in assumed_dependent for f in deps[k]})
        text = f'{ASSUMED_DEPENDENT_WORD}: {names} ' + ('reads ' if len(assumed_dependent) == 1 else 'read ') + \
               '; '.join(f'{short(f)} ASSUMED ({assumed[f]})' for f in fields)
        if bus_threshold:
            v_now = motor.V_bus
            text += ' · the bus-voltage term sets ' + ', '.join(
                f"the {MARGIN_NAMES[k]} margin below V_bus = {v:.0f} V" if math.isfinite(v) else f"the {MARGIN_NAMES[k]} margin at any V_bus"
                for k, v in bus_threshold.items()) + f' (assumed {v_now:.0f} V)'
        reasons.append(text + ' — the result holds only under that assumption')
    return dict(axis=axis, motor=motor.id, gearbox=gearbox.id, motor_name=f'{motor.manufacturer} {motor.model}', gearbox_name=f'{gearbox.manufacturer} {gearbox.model}',
                ratio=i, efficiency=gearbox.efficiency, efficiency_status=(gearbox.status.get('efficiency') if 'upper bound' in str(gearbox.status.get('efficiency')) else 'MODELLED (manufacturer)') if eta_known else 'UNKNOWN (not applied)',
                required_peak_Nm=req_peak, required_rms_Nm=req_rms, design_margin=design_margin, required_with_margin_Nm=required,
                startup_peak_Nm=axis_demand.get('startup_peak_Nm'),
                available_continuous_Nm=avail_cont, available_peak_Nm=avail_peak, stall_bound_Nm=stall, motor_continuous_joint_Nm=motor_cont,
                gearbox_continuous_rating_Nm=gearbox.T_cont, gearbox_peak_rating_Nm=gearbox.T_peak,
                required_current_A=i_req, continuous_current_A=motor.I_cont, peak_current_A=motor.I_peak,
                required_speed_rad_s=req_speed, available_speed_rad_s=speed_avail, motor_speed_limit_rad_s=motor.speed_max,
                torque_margin=torque_margin, peak_torque_margin=peak_margin, speed_margin=speed_margin, current_margin=current_margin, rms_margin=rms_margin,
                margin_definition=('margins = available / required (torque, peak torque: tracking peak; RMS: RMS demand); gating ' + ', '.join(MARGIN_NAMES[k] for k in gating)
                                   + f' ({criteria}); PASS ≥ design margin, MARGINAL ≥ 1, FAIL < 1'),
                method=(METHOD_TEXT[criteria] + '; ' + THERMAL_NOTE),
                criteria=criteria, criteria_text=crit['text'], gating_margins=list(gating), simulation_reachable=simulation_reachable,
                reflected_inertia_kg_m2=reflected, reflected_inertia_status='datasheet reflected inertia J_rotor·i² (reported, not simulated; fixture rotor 0.002 kg m² in the run)',
                load_inertia_kg_m2=axis_demand.get('effective_inertia_kg_m2'),
                executable=executable, result=result, reasons=reasons, unknown=unknown,
                numerical_validity=validity['label'], numerically_valid_historical=validity['valid'], dt_over_tau_e=validity['dt_over_tau_e'], solver=solver,
                mechanical_fit='UNKNOWN' if motor.envelope_mm is None else 'ENVELOPE KNOWN (clearance not evaluated)',
                dynamic_mass_coupling=DYNAMIC_MASS_COUPLING,
                motor_capability=cap_m['state'], gearbox_capability=cap_g['state'], capability_reasons=capability_reasons,
                margin_status=margin_status, assumed_dependent=assumed_dependent, assumed_inputs={short(f) if f.startswith('m.') else f: n for f, n in assumed.items()},
                bus_threshold_V=bus_threshold)


def torque_budget(axis_demand: dict, evaluation: dict | None, axis: str):
    """Visible engineering torque budget for one axis."""
    settle = axis_demand.get('settle_s', 0.)
    lines = [(f'{axis.upper()} AXIS', ''),
             ('Wind disturbance (peak, MODELLED)', f"{axis_demand['wind_peak_Nm']:.1f} N m"),
             ('Inertial + Coriolis + friction residual = required + wind + other (M·qdd + c + f; tracking peak, DERIVED)', f"{axis_demand.get('residual_peak_Nm', axis_demand['inertial_peak_Nm']):.1f} N m"),
             ('   of which inertia × joint acceleration estimate (peak, DERIVED)', f"{axis_demand['inertial_peak_Nm']:.1f} N m"),
             ('Other modelled load (base disturbance + gravity, peak, MODELLED)', f"{axis_demand['other_peak_Nm']:.1f} N m"),
             (f'Start-up peak drive torque incl. t < {settle:.1f} s (global |max|, MODELLED; fixture starts aligned, unenergised, under full wind at t = 0 — step response, not tracking)',
              f"{axis_demand.get('startup_peak_Nm', axis_demand['required_peak_Nm']):.1f} N m"),
             (f'Required joint torque = tracking peak after the ASSUMED settle window {settle:.1f} s = max(recorded drive demand, recorded disturbance) (MODELLED)', f"{axis_demand['required_peak_Nm']:.1f} N m"),
             (f'RMS required joint torque (MODELLED; {THERMAL_NOTE})', f"{axis_demand['required_rms_Nm']:.1f} N m")]
    if evaluation:
        e = evaluation
        fmt = lambda v: 'UNKNOWN' if v is None else f'{v:.1f} N m'
        criteria = e.get('criteria', DEFAULT_CRITERIA)
        gating = e.get('gating_margins') or SIZING_CRITERIA[criteria]['gating']
        role = lambda key: 'gating' if key in gating else 'reported, not gating'
        dep = lambda key: (f" · {(e.get('margin_status') or {}).get(key)}" if str((e.get('margin_status') or {}).get(key, '')).startswith(ASSUMED_DEPENDENT_WORD) else '')
        lines += [(f"Design margin (DESIGN MARGIN = PASS threshold on every gating margin, not measured) × required, for display", f"{e['design_margin']:.2f} × → {e['required_with_margin_Nm']:.1f} N m"),
                  ('Available continuous (DERIVED)', fmt(e['available_continuous_Nm'])),
                  (f"Available peak (DERIVED; {role('peak_torque_margin')}; not reachable in simulation: limiter at I_cont)", fmt(e['available_peak_Nm'])),
                  ('Bus-voltage stall bound (not reachable: drive current limit)' + dep('stall_bound_Nm'), fmt(e['stall_bound_Nm'])),
                  ('Decision criteria', e.get('criteria_text') or SIZING_CRITERIA[criteria]['text']),
                  ('Method', METHOD_TEXT[criteria]),
                  (f"Torque margin (available continuous / required tracking peak; {role('torque_margin')})", margin_text(e, 'torque_margin')),
                  (f"Peak torque margin (available peak / required tracking peak; {role('peak_torque_margin')})", margin_text(e, 'peak_torque_margin')),
                  (f"RMS margin (available continuous / required RMS; {role('rms_margin')})", margin_text(e, 'rms_margin')),
                  ('Speed margin', margin_text(e, 'speed_margin')),
                  (f"Current margin ({role('current_margin')})", margin_text(e, 'current_margin')),
                  ('Reflected rotor inertia J_rotor·i² (datasheet; reported, not simulated: fixture rotor 0.002 kg m² in the run)',
                   'UNKNOWN' if e['reflected_inertia_kg_m2'] is None else f"{e['reflected_inertia_kg_m2']:.4f} kg m²"),
                  ('Result', e['result'] + (' — INSUFFICIENT DRIVE CAPACITY' if e['result'] == 'FAIL' and e['torque_margin'] is not None and e['torque_margin'] < 1 else '')
                   + (f' — {ASSUMED_DEPENDENT_WORD}' if e.get('assumed_dependent') and e['result'] in ('PASS', 'MARGINAL') else '')
                   + (' — ' + '; '.join(e['reasons']) if e['result'] in ('UNVERIFIED', 'MARGINAL') and e['reasons'] else ''))]
        if e.get('motor_capability'):
            lines.append(('Capability (drive_design.capability; the library reads the same)', f"motor {e['motor_capability']} · gearbox {e.get('gearbox_capability')}"
                          + (' — ' + '; '.join(e.get('capability_reasons') or []) if e.get('capability_reasons') else '')))
    return lines


def rank(motors, gearboxes, env, design_margin=1.0, include_non_executable=True, solver='HISTORICAL', criteria=DEFAULT_CRITERIA,
         rank_by=DEFAULT_RANK_BY):
    """Rank every motor×gearbox pair per axis: executable PASS first, then MARGINAL, UNVERIFIED, FAIL
    (UNVERIFIED is not a failure but is never recommended); within a class by `rank_by` (RANK_KEYS; default the torque margin,
    the historical order), highest first. `criteria`: decision criteria of every row (SIZING_CRITERIA; see the module notes)."""
    _check_criteria(criteria, rank_by)
    order = RESULT_ORDER
    out = {}
    for axis in ('az', 'el'):
        rows = []
        for m in motors:
            for g in gearboxes:
                # the synthetic fixture gear belongs to the baseline configuration only (no rating exists)
                if (g.id == 'synthetic.baseline.gearbox') != (m.id == 'synthetic.baseline.motor'):
                    continue
                if not include_non_executable and not (m.executable and g.executable):
                    continue
                rows.append(evaluate(m, g, env[axis], design_margin, axis, solver, criteria))
        rows.sort(key=lambda r: (0 if r['executable'] else 1, order[r['result']], -rank_value(r, rank_by)))
        out[axis] = rows
    return out


PER_AXIS_LABELS = ('RECOMMENDATION ONLY', 'NOT REFLECTED IN 3D', 'DYNAMIC MASS COUPLING NOT IMPLEMENTED')
NO_PER_AXIS = 'NO VERIFIED PER-AXIS DRIVE'
NOT_VERIFIED_BY_RUN = 'NOT VERIFIED BY RUN'


def per_axis_best(ranking, rank_by=DEFAULT_RANK_BY):
    """Per-axis recommendation for ADVANCED ENGINEERING MODE (no shared-gearbox constraint): for each axis the executable real
    row with result PASS/MARGINAL, no UNKNOWN rating (`unknown == []`), reachable in simulation (`simulation_reachable` not False:
    a STANDARD-criteria row whose continuous capacity is below the tracking peak would saturate in the run) and the highest `rank_by`
    margin (default torque margin); the synthetic fixture motor / gear is not a product and is never recommended.
    {'az': row | None, 'el': row | None}. best_pair() (shared gearbox) is unchanged."""
    _check_criteria(DEFAULT_CRITERIA, rank_by)
    out = {}
    for axis in ('az', 'el'):
        rows = [e for e in ranking.get(axis, ()) if e['executable'] and e['result'] in ('PASS', 'MARGINAL') and not e['unknown']
                and e.get('simulation_reachable') is not False and e['motor'] != BASELINE_MOTOR.id and e['gearbox'] != BASELINE_GEARBOX.id]
        out[axis] = min(rows, key=lambda e: (RESULT_ORDER[e['result']], -rank_value(e, rank_by))) if rows else None
    return out


def closed_loop_poles(kp, ki, kd, K, ratio, R, L, J, derivative_filter_s=.02):
    """Eigenvalues of the FULL linear single-axis loop as implemented (control/pid.py + motors/dc_motor + rigid joint):
    PID on joint angle → voltage (derivative on measurement through a first-order filter τ_f = derivative_filter_s),
    R-L winding with back-EMF K·N·ω, joint torque K·N·i, rigid inertia J (gear lossless as in the simulated plant).
    States x = [θ, ω, i, x_I, x_D]. Continuous time: the 100 Hz sampling (sample_time_s 0.01) and the current /
    voltage limiters are NOT modelled; friction other than back-EMF is NOT modelled."""
    KN = K*ratio; tf = derivative_filter_s
    A = np.array([[0., 1., 0., 0., 0.],
                  [0., 0., KN/J, 0., 0.],
                  [-kp/L, -KN/L, -R/L, 1./L, -kd/L],
                  [-ki, 0., 0., 0., 0.],
                  [0., 1./tf, 0., 0., -1./tf]])
    return np.linalg.eigvals(A)


def _pole_summary(poles):
    cplx = [p for p in poles if abs(p.imag) > 1e-9]
    real = [p for p in poles if abs(p.imag) <= 1e-9]
    worst = min(cplx, key=lambda p: -p.real/abs(p)) if cplx else None
    zeta = float(-worst.real/abs(worst)) if worst is not None else 1.
    wn = float(abs(worst)) if worst is not None else None
    slow = min(real, key=lambda p: abs(p.real)) if real else None
    tau = float(1./abs(slow.real)) if slow is not None and abs(slow.real) > 1e-12 else None
    return zeta, wn, tau, [[float(p.real), float(p.imag)] for p in sorted(poles, key=lambda p: abs(p))]


def _fixture_inertia(ratio):
    """Joint mass-matrix diagonal of the protected fixture mechanism at q = 0 with the given shared ratio
    (fixture rotor 0.002 kg m² included, as it is in every run). Read-only use of the protected builder."""
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.application.service import build_scenario
    p = new_project(); p.experiment_overrides = dict(p.experiment_overrides, **{'gearbox.ratio': float(ratio)}); p.validate_project(True)
    M = build_scenario(p).mechanism.mass_matrix(np.zeros(2))
    return (float(M[0, 0]), float(M[1, 1]))


def controller_design(az_motor: MotorSpec, el_motor: MotorSpec, gearbox: GearboxSpec, load_inertia=None,
                      stiffness=STIFFNESS_TARGET_NM_RAD, zeta=DAMPING_RATIO, effective_inertia=None,
                      derivative_filter_s=.02, sample_time_s=.01, min_zeta=MIN_ACHIEVED_ZETA):
    """Shared AZ/EL PID (the protected binding has ONE controller override) for the candidate drive —
    a documented LINEAR design on the plant as simulated:
      plant per axis   J_k θ̈ = K_k·N·i − …,  L di/dt = V − R i − K_k·N·θ̇   (lossless gear, as in the coupled plant)
      torque per volt  tpv_k = K_k·N/R_k     back-EMF damping  b_emf,k = (K_k·N)²/R_k   (quasi-static current)
      kp = S / min_k tpv_k                   (stiffness target S, ASSUMED; the weaker axis gets exactly S)
      kd = max_k max(0, 2ζ√(S_k J_k) − b_emf,k) / tpv_k      with S_k = kp·tpv_k
      ki = kp·ω_n/10,  ω_n = min_k √(S_k/J_k)                 (integrator corner a decade below ω_n)
    then the closed-loop eigenvalues of the FULL linear model (PID with derivative filter, electrical lag L,
    back-EMF, rigid joint) are computed for both axes; if the least-damped pair has ζ < min_zeta the target
    is reduced S ← 0.7·S (floor 100 N m/rad) and the design repeated (iterations recorded).
    J_k: `effective_inertia` (recorded effective inertia of the analysed run, fixture rotor included) when
    given; else `load_inertia` + fixture rotor·N²; else the fixture mass matrix at q = 0. The datasheet
    J_rotor is NOT in the simulated plant (D-04) and is therefore not used here.
    Gains are V/rad etc. at the motor terminals; output limits = DC-equivalent bus of the weaker motor."""
    i = float(gearbox.ratio); motors = (az_motor, el_motor)
    vbus = min(m.V_bus for m in motors)
    if effective_inertia is not None:
        J = tuple(float(effective_inertia[k]) for k in range(2)); inertia_source = 'MODELLED (recorded effective inertia of the analysed run; fixture rotor included)'
    elif load_inertia is not None:
        J = tuple(float(load_inertia[k]) + FIXTURE_ROTOR_J*i*i for k in range(2)); inertia_source = 'caller-supplied load inertia + fixture rotor 0.002·N² (simulated plant)'
    else:
        try:
            J = _fixture_inertia(i); inertia_source = 'DERIVED (fixture mass matrix at q = 0, shared ratio applied; fixture rotor included)'
        except Exception as exc:                                   # protected builder unavailable: label, never guess silently
            J = tuple(v + FIXTURE_ROTOR_J*i*i for v in (0.8, 0.6)); inertia_source = f'ASSUMED (SyntheticIntegrationDemo axis values 0.8/0.6 + fixture rotor; builder unavailable: {exc!r})'
    tpv = tuple(m.K*i/m.R for m in motors); b_emf = tuple((m.K*i)**2/m.R for m in motors)
    S = float(stiffness); iterations = []
    while True:
        kp = S/min(tpv)
        S_k = tuple(kp*t for t in tpv)
        kd = max(max(0., 2*zeta*math.sqrt(S_k[k]*J[k]) - b_emf[k])/tpv[k] for k in range(2))
        wn = min(math.sqrt(S_k[k]/J[k]) for k in range(2))
        ki = kp*wn/10.
        per_axis = {}
        for k, axis in enumerate(('az', 'el')):
            m = motors[k]
            z, w, tau, poles = _pole_summary(closed_loop_poles(kp, ki, kd, m.K, i, m.R, m.L, J[k], derivative_filter_s))
            per_axis[axis] = dict(achieved_zeta=z, achieved_wn_rad_s=w, integrator_tau_s=tau, poles=poles, stiffness_Nm_rad=S_k[k],
                                  effective_inertia_kg_m2=J[k], back_emf_damping_Nm_s_rad=b_emf[k], torque_per_volt_Nm_V=tpv[k])
        z_min = min(v['achieved_zeta'] for v in per_axis.values())
        iterations.append(dict(stiffness_Nm_rad=S, kp=kp, ki=ki, kd=kd, achieved_zeta=z_min))
        if z_min >= min_zeta or S <= STIFFNESS_FLOOR_NM_RAD + 1e-9:
            break
        S = max(STIFFNESS_FLOOR_NM_RAD, .7*S)
    worst = min(per_axis.values(), key=lambda v: v['achieved_zeta'])
    return dict(kp=kp, ki=ki, kd=kd, lower=-vbus, upper=vbus, stiffness_Nm_rad=S, stiffness_target_Nm_rad=float(stiffness), damping_ratio=zeta,
                torque_per_volt_Nm_V=min(tpv), effective_inertia_kg_m2=max(J), effective_inertia_per_axis_kg_m2=dict(az=J[0], el=J[1]), inertia_source=inertia_source,
                back_emf_damping_Nm_s_rad=dict(az=b_emf[0], el=b_emf[1]),
                achieved_zeta=worst['achieved_zeta'], achieved_wn_rad_s=worst['achieved_wn_rad_s'],
                integrator_tau_s=max(v['integrator_tau_s'] or 0. for v in per_axis.values()) or None,
                integrator_corner_rad_s=wn/10., poles={a: v['poles'] for a, v in per_axis.items()}, per_axis=per_axis, iterations=iterations,
                derivative_filter_s=derivative_filter_s, sample_time_s=sample_time_s,
                status=(f'ASSUMED stiffness target {stiffness:g} N m/rad (final {S:g}), ζ_design {zeta:g}; linear design (rigid body + back-EMF); '
                        'electrical lag and derivative filter checked by computed poles; 100 Hz sampling NOT modelled; '
                        f'achieved ζ {worst["achieved_zeta"]:.2f} at {worst["achieved_wn_rad_s"] or 0.:.1f} rad/s (linear, DERIVED); verified by simulation only'))


def why_failed(axis_demands: dict, evaluations: dict, tracking: dict):
    """Compact WHY TRACKING FAILED from actual run values."""
    lines = []
    for axis in ('az', 'el'):
        d = axis_demands[axis]; e = evaluations.get(axis)
        avail = e['available_continuous_Nm'] if e else None
        req = d['required_peak_Nm']
        s = f"{axis.upper()} axis required {req:.1f} N m (peak)"
        if avail is not None:
            s += f", available {avail:.1f} N m, {'deficit' if req > avail else 'reserve'} {abs(req-avail):.1f} N m"
        s += f"; current limiter active {100*d['current_limit_fraction']:.0f} % of run"
        if d['travel_limit_fraction'] > 0:
            s += f"; travel limit reached ({100*d['travel_limit_fraction']:.0f} % of run, {d['travel_limit_events']} event(s))"
        lines.append(s)
    lines.append(f"Result: pointing error RMS {tracking['pointing_error_rms_deg']:.2f}°, peak {tracking['pointing_error_peak_deg']:.2f}°"
                 + (' — pointing loss' if tracking['pointing_error_peak_deg'] > 5. else ''))
    return '\n'.join(lines)


def why_works(evaluations: dict, tracking: dict):
    lines = []
    for axis in ('az', 'el'):
        e = evaluations[axis]
        fm = lambda v: 'UNKNOWN' if v is None else f'{v:.2f}'
        lines.append(f"{axis.upper()}: required {e['required_peak_Nm']:.1f} N m (tracking peak; start-up peak {fm(e.get('startup_peak_Nm'))} N m excluded), available {e['available_continuous_Nm']:.1f} N m continuous"
                     f" → torque margin {margin_text(e, 'torque_margin')} vs design margin {e['design_margin']:.2f} ({e['result']}); required speed {e['required_speed_rad_s']:.3f} rad/s, available {fm(e['available_speed_rad_s'])} rad/s"
                     f" (margin {margin_text(e, 'speed_margin')}); current {fm(e['required_current_A'])} A of {fm(e['continuous_current_A'])} A continuous (margin {margin_text(e, 'current_margin')})"
                     + (f"; peak torque margin {margin_text(e, 'peak_torque_margin')}, RMS margin {margin_text(e, 'rms_margin')}" if 'peak_torque_margin' in e else ''))
    lines.append(f"Simulation: saturation {100*tracking['saturation_fraction']:.1f} % of run, travel-limit events {tracking['travel_limit_events']},"
                 f" pointing error RMS {tracking['pointing_error_rms_deg']:.2f}° / peak {tracking['pointing_error_peak_deg']:.2f}°")
    lines.append('SIMULATION-BASED ENGINEERING DESIGN RESULT under the stated model assumptions (synthetic wind-load fixture, software-verified, physical validation pending).')
    return '\n'.join(lines)

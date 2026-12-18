"""G-030 / G-032 / G-033 / G-034 (master completion package): ONE capability / evidence rule (drive_design.capability) read by the
library surface (component_extension.eligibility) and by DRIVE DESIGN (products.MotorSpec / GearboxSpec, sizing.evaluate); mass unit
read from the source record; ASSUMED-DEPENDENT margins; peak and RMS margins in the sizing decision with a ranking parameter.
Pure python (no Qt)."""
import dataclasses
import math

import pytest

from marine_sat_sim.application import component_extension as ce
from marine_sat_sim.drive_design import capability as C, products, sizing, experiment as ex

RECORDS = ce.real_records()
MAXON = ('manufacturer.maxon.148866', 'manufacturer.maxon.148867', 'manufacturer.maxon.148877', 'reference.maxon.608148')
KBMS = 'reference.kollmorgen.kbms-35x01-a'
KBMS43 = 'reference.kollmorgen.kbms-43x02-a'
PLE5, PLE10, GP42C = 'reference.neugart.ple080-i-5', 'reference.neugart.ple080-i-10', 'manufacturer.maxon.203115'
ENV_EL = dict(wind_peak_Nm=28.2, inertial_peak_Nm=.6, base_disturbance_peak_Nm=.04, gravity_peak_Nm=1.6, other_peak_Nm=2.2, required_peak_Nm=46.4,
              required_rms_Nm=28., joint_speed_peak_rad_s=.35, current_peak_A=3., effective_inertia_kg_m2=.66, startup_peak_Nm=46.4)
ENV_AZ = dict(ENV_EL, required_peak_Nm=20.8, required_rms_Nm=19.8, joint_speed_peak_rad_s=.25)


@pytest.fixture(scope='module')
def library():
    motors, gearboxes = products.library_candidates()
    return {m.id: m for m in motors}, {g.id: g for g in gearboxes}


# ------------------------------------------------------------------------------------------------ G-030: one rule, both surfaces
@pytest.mark.parametrize('rid', sorted(RECORDS))
def test_both_surfaces_read_the_same_capability(rid, library):
    record = RECORDS[rid]
    info = ce.eligibility(record)                                    # library surface
    cap = C.capability(record)
    assert info['capability'] == cap
    assert cap['state'] in C.STATES and cap['solver'] == 'HISTORICAL'
    assert (cap['reasons'] == []) == (cap['state'] == C.EXECUTABLE)
    for name, f in cap['fields'].items():
        assert f['provenance'] in C.PROVENANCE, name
        assert (f['value'] is None) == (f['provenance'] == C.UNKNOWN), name       # UNKNOWN stays UNKNOWN, never a number
    if record.component_type not in ('MOTOR', 'GEARBOX'):
        assert cap['paths']['drive_design'] is None
        return
    motors, gearboxes = library
    spec = (motors if record.component_type == 'MOTOR' else gearboxes)[rid]   # DRIVE DESIGN surface
    dd = C.capability(spec)
    assert dd == cap and spec.capability == cap
    assert spec.executable == cap['paths']['drive_design']['bindable']
    assert info['reason'].endswith(' · CAPABILITY ' + cap['summary'])
    assert cap['paths']['catalog']['cls'] == info['cls']
    # a sizing row of DRIVE DESIGN names the same state
    other = gearboxes[PLE5] if record.component_type == 'MOTOR' else motors[KBMS]
    row = sizing.evaluate(spec, other, ENV_EL, 1.0, 'el') if record.component_type == 'MOTOR' else sizing.evaluate(other, spec, ENV_EL, 1.0, 'el')
    assert row['motor_capability' if record.component_type == 'MOTOR' else 'gearbox_capability'] == cap['state']
    if record.component_type == 'GEARBOX':
        assert spec.executable == (info['cls'] == 'A') == (cap['state'] == C.EXECUTABLE)    # both paths agree on gearboxes


def test_state_counts_over_the_library():
    assert C.state_counts(RECORDS) == {'EXECUTABLE': 11, 'MODEL-BOUND': 6, 'PARTIALLY VERIFIED': 9, 'REFERENCE ONLY': 20}
    assert ce.library_summary(RECORDS)['counts'] == {'A': 11, 'B': 11, 'C': 18, 'D': 6}          # catalog classes unchanged


@pytest.mark.parametrize('rid', MAXON)
def test_maxon_motors_are_model_bound_with_the_reasons_of_both_gates(rid, library):
    info = ce.eligibility(RECORDS[rid])
    cap = info['capability']
    assert info['cls'] == 'C' and 'safe binding range' in info['reason'] and 'CAPABILITY MODEL-BOUND' in info['reason']
    assert cap['state'] == C.MODEL_BOUND and cap['paths']['drive_design']['bindable'] and not cap['paths']['catalog']['bindable']
    assert cap['numerics']['valid'] is False and cap['numerics']['dt_over_tau_e'] > 1.
    assert any(r.startswith('NUMERICALLY INVALID UNDER HISTORICAL SOLVER') for r in cap['reasons'])
    assert cap['fields']['V_bus']['provenance'] == C.ASSUMED and any(r.startswith('V_bus ASSUMED') for r in cap['reasons'])
    assert cap['fields']['I_peak']['provenance'] == C.UNKNOWN and cap['fields']['I_peak']['value'] is None
    for k in ('K', 'R', 'L', 'J', 'I_cont', 'speed_max'):
        assert cap['fields'][k]['provenance'] == C.VERIFIED, k
    catalog = cap['paths']['catalog']
    assert any(v.startswith('L = ') for v in catalog['numerical_limit'])               # τe < dt: the one numerical part of the range
    assert any(v.startswith('Kt = ') for v in catalog['fixture_brackets'])             # the rest: fixture brackets, not physics
    assert not any(v.startswith(('Kt', 'J_rotor', 'speed_limit')) for v in catalog['numerical_limit'])
    # ADVANCED resolves the stiff armature (ETD1): the numerical reason goes, the assumed bus stays
    adv = C.capability(RECORDS[rid], 'ADVANCED')
    assert adv['state'] == C.MODEL_BOUND and not any('NUMERICALLY INVALID' in r for r in adv['reasons'])
    # DRIVE DESIGN still binds it (role overrides), never as a PASS under HISTORICAL
    motors, gearboxes = library
    m = motors[rid]
    assert m.executable
    e = sizing.evaluate(m, gearboxes[PLE10], dict(ENV_EL, required_peak_Nm=.5, required_rms_Nm=.3), 1.0, 'el')
    assert e['motor_capability'] == C.MODEL_BOUND and e['result'] not in ('PASS', 'MARGINAL')
    assert any(r.startswith('MOTOR MODEL-BOUND (capability)') for r in e['reasons'])


def test_kbms_and_partial_motors_never_invent_values():
    kbms = C.capability(RECORDS[KBMS])
    assert kbms['state'] == C.MODEL_BOUND and kbms['numerics']['valid'] is True
    assert kbms['fields']['V_bus']['provenance'] == C.ASSUMED and '480 Vac' in kbms['fields']['V_bus']['note']
    assert kbms['fields']['speed_max']['provenance'] == C.ASSUMED
    assert {kbms['fields'][k]['provenance'] for k in ('K', 'R', 'L')} == {C.DERIVED}
    assert 'voltage_limit' in kbms['paths']['catalog']['missing']                          # the catalog path takes no assumed bus
    akm = C.capability(RECORDS['reference.kollmorgen.akm2g-32e'])
    assert akm['state'] == C.PARTIALLY_VERIFIED
    assert set(akm['unknown']) == {'K', 'R', 'L', 'I_cont', 'V_bus'} and all(akm['fields'][k]['value'] is None for k in akm['unknown'])
    ec70 = C.capability(RECORDS['reference.maxon.ec-45-flat-43-5-mm-brushless-70-w-24-v-w'])
    assert ec70['state'] == C.PARTIALLY_VERIFIED and ec70['unknown'] == ['L'] and ec70['fields']['L']['value'] is None


def test_fixture_and_architecture_options(library):
    base = C.capability(products.BASELINE_MOTOR)
    assert base['state'] == C.EXECUTABLE and base['kind'] == 'SYNTHETIC FIXTURE'
    assert {f['provenance'] for k, f in base['fields'].items() if f['value'] is not None} == {C.FIXTURE}
    assert C.capability(products.BASELINE_GEARBOX)['state'] == C.EXECUTABLE
    direct = C.capability(products.DIRECT_DRIVE)
    assert direct['state'] == C.REFERENCE_ONLY and '5–20' in direct['reasons'][0] and not products.DIRECT_DRIVE.executable
    with pytest.raises(ValueError):
        C.capability(products.BASELINE_MOTOR, 'RK45')


def test_a_user_value_on_a_library_id_is_assumed_not_verified(library):
    motors, gearboxes = library
    edited = dataclasses.replace(motors[KBMS43], I_cont=4.0)
    cap = C.capability(edited)
    assert cap['fields']['I_cont']['provenance'] == C.ASSUMED and 'differs from the library record' in cap['fields']['I_cont']['note']
    regeared = dataclasses.replace(gearboxes[PLE5], ratio=8.)
    assert C.capability(regeared)['state'] == C.MODEL_BOUND


# ------------------------------------------------------------------------------------------------ G-032: mass unit
def test_mass_unit_is_read_from_the_record(library):
    motors, gearboxes = library
    assert gearboxes['reference.maxon.223081'].mass_kg == pytest.approx(.46)                 # 460 g
    assert gearboxes['reference.harmonic-drive-llc.csg-20-100-2uh'].mass_kg == pytest.approx(.98)   # 0.98 kg
    assert motors['reference.maxon.608148'].mass_kg == pytest.approx(.1491) and motors[KBMS].mass_kg == pytest.approx(5.17)
    assert products._mass_kg(60., 'kg') == 60. and products._mass_kg(460., 'g') == pytest.approx(.46)
    notes = []
    assert products._mass_kg(60., 'lb', notes) is None and 'UNKNOWN' in notes[0]
    assert products._mass_kg(60., None) is None


def test_a_heavy_gearbox_in_kg_is_not_divided_and_an_unknown_unit_stays_unknown():
    record = RECORDS['reference.harmonic-drive-llc.csg-32-100-2uh']
    heavy = record.model_copy(deep=True); heavy.parameters['mass'] = heavy.parameters['mass'].model_copy(update=dict(value=60.))
    assert products.gearbox_from_record(heavy).mass_kg == 60.                   # the former magnitude guess gave 0.06 kg
    odd = record.model_copy(deep=True); odd.parameters['mass'] = odd.parameters['mass'].model_copy(update=dict(unit='lb'))
    g = products.gearbox_from_record(odd)
    assert g.mass_kg is None and any('no recognised unit' in n for n in g.notes)
    assert C.capability(odd)['fields']['mass_kg']['provenance'] == C.UNKNOWN


# ------------------------------------------------------------------------------------------------ G-033: ASSUMED-DEPENDENT margins
def test_margins_from_the_assumed_kbms_bus_read_assumed_dependent(library):
    motors, gearboxes = library
    e = sizing.evaluate(motors[KBMS], gearboxes[PLE5], ENV_EL, 1.25, 'el')
    assert e['result'] == 'PASS'                                                          # the verdict word is not changed by the label
    for key in ('torque_margin', 'peak_torque_margin', 'rms_margin', 'speed_margin', 'stall_bound_Nm'):
        assert e['margin_status'][key].startswith('ASSUMED-DEPENDENT') and 'V_bus' in e['margin_status'][key], key
        assert key in e['assumed_dependent']
    assert e['margin_status']['current_margin'] == 'ESTABLISHED' and 'current_margin' not in e['assumed_dependent']
    assert 'speed_max' in e['margin_status']['speed_margin']
    assert sizing.margin_text(e, 'speed_margin').endswith('(ASSUMED-DEPENDENT: V_bus, speed_max ASSUMED)')
    assert sizing.margin_text(e, 'current_margin') == f"{e['current_margin']:.2f}"
    # the bus below which the voltage term would set the margin is stated (assumed √3·480 = 831 V, RT6-01)
    assert e['bus_threshold_V']['speed_margin'] == pytest.approx(2.37*2700*2*math.pi/60 + e['required_current_A']*1.5*4.13)
    text = next(r for r in e['reasons'] if r.startswith('ASSUMED-DEPENDENT'))
    assert '831 V' in text and '480 Vac' in text and 'holds only under that assumption' in text
    budget = '\n'.join(f'{k} {v}' for k, v in sizing.torque_budget(dict(ENV_EL, settle_s=.3), e, 'el'))
    assert 'Torque margin' in budget and budget.count('ASSUMED-DEPENDENT') >= 5 and 'Result PASS — ASSUMED-DEPENDENT' in budget
    assert sizing.sizing_label(e['result'], 'UNKNOWN', True, e['assumed_dependent']).endswith('— ASSUMED-DEPENDENT')
    rows = [dict(time_s=k*.01, pointing_error_deg=.01) for k in range(100)]
    head = ex.tracking_verdict(rows, dict(evaluation=dict(az=e, el=e)), requirement_deg=1.)['headline']
    assert f"MARGIN: {e['torque_margin']:.2f} (ASSUMED-DEPENDENT: V_bus ASSUMED)" in head


def test_established_inputs_give_established_margins(library):
    e = sizing.evaluate(products.BASELINE_MOTOR, products.BASELINE_GEARBOX, ENV_EL, 1.0, 'el')
    assert e['assumed_dependent'] == [] and not any(r.startswith('ASSUMED-DEPENDENT') for r in e['reasons'])
    assert sizing.margin_text(e, 'torque_margin') == f"{e['torque_margin']:.2f}" and sizing.margin_text(e, 'peak_torque_margin') == 'UNKNOWN'
    assert sizing.sizing_label('PASS', 'UNKNOWN', True, []) == 'SIZING PASS — MECHANICAL FIT UNKNOWN'


# ------------------------------------------------------------------------------------------------ G-034: peak / RMS in the decision, ranking
def test_peak_capacity_now_gates_the_conservative_verdict(library):
    motors, gearboxes = library
    weak_peak = dataclasses.replace(gearboxes[PLE5], T_peak=40.)          # peak rating below the tracking peak (data case)
    e = sizing.evaluate(motors[KBMS], weak_peak, ENV_EL, 1.0, 'el')
    assert e['torque_margin'] > 1. and e['peak_torque_margin'] < 1.
    assert e['result'] == 'FAIL' and any(r.startswith('INSUFFICIENT PEAK CAPACITY') for r in e['reasons'])
    assert 'peak_torque_margin' in e['gating_margins'] and 'rms_margin' in e['gating_margins'] and e['criteria'] == 'CONSERVATIVE'


def test_standard_criteria_use_rms_and_peak_and_say_when_the_run_cannot_reach_it(library):
    motors, gearboxes = library
    demand = dict(ENV_EL, required_peak_Nm=70., required_rms_Nm=28.)    # continuous 62.8 < tracking peak 70, peak 175, RMS 28
    cons = sizing.evaluate(motors[KBMS], gearboxes[PLE5], demand, 1.0, 'el')
    std = sizing.evaluate(motors[KBMS], gearboxes[PLE5], demand, 1.0, 'el', criteria='STANDARD')
    assert cons['result'] == 'FAIL' and std['result'] == 'PASS'
    assert std['simulation_reachable'] is False and any(r.startswith('NOT REACHABLE IN SIMULATION') for r in std['reasons'])
    assert 'torque_margin' not in std['gating_margins'] and 'STANDARD' in std['margin_definition']
    hot = sizing.evaluate(motors[KBMS], gearboxes[PLE5], dict(demand, required_rms_Nm=65.), 1.0, 'el', criteria='STANDARD')
    assert hot['result'] == 'FAIL' and any(r.startswith('INSUFFICIENT CONTINUOUS CAPACITY') for r in hot['reasons'])
    no_rms = sizing.evaluate(motors[KBMS], gearboxes[PLE5], dict(demand, required_rms_Nm=0.), 1.0, 'el', criteria='STANDARD')
    assert no_rms['result'] == 'UNVERIFIED' and any('no RMS demand recorded' in r for r in no_rms['reasons'])
    best = sizing.per_axis_best({'az': [std], 'el': [std]})
    assert best == {'az': None, 'el': None}                              # a drive the run cannot reach is never recommended
    with products.binding_values():
        m, g = products.library_candidates()
        gp = {x.id: x for x in g}[GP42C]; kb = {x.id: x for x in m}[KBMS]
        row = sizing.evaluate(kb, gp, dict(required_peak_Nm=5., required_rms_Nm=2., joint_speed_peak_rad_s=.3), 1.0, 'az', criteria='STANDARD')
        assert row['result'] == 'UNVERIFIED' and sizing.GEAR_PEAK_UNKNOWN in row['unknown']
    with pytest.raises(ValueError):
        sizing.evaluate(motors[KBMS], gearboxes[PLE5], demand, 1.0, 'el', criteria='FASTEST')


@pytest.mark.parametrize('criteria', tuple(sizing.SIZING_CRITERIA))
def test_rating_unknowns_equal_evaluate_for_every_library_pair(criteria, library):
    motors, gearboxes = library
    for m in motors.values():
        for g in gearboxes.values():
            assert sizing.rating_unknowns(m, g, criteria) == sizing.evaluate(m, g, ENV_AZ, 1.0, 'az', criteria=criteria)['unknown'], (m.id, g.id)


def test_conservative_peak_and_rms_never_change_a_library_verdict(library, monkeypatch):
    motors, gearboxes = library
    env = {'az': ENV_AZ, 'el': ENV_EL}
    now = sizing.rank(list(motors.values()), list(gearboxes.values()), env, 1.25)
    legacy = dict(sizing.SIZING_CRITERIA['CONSERVATIVE'], gating=('torque_margin', 'speed_margin', 'current_margin'))
    monkeypatch.setitem(sizing.SIZING_CRITERIA, 'CONSERVATIVE', legacy)
    before = sizing.rank(list(motors.values()), list(gearboxes.values()), env, 1.25)
    for axis in ('az', 'el'):
        assert [(r['motor'], r['gearbox'], r['result']) for r in now[axis]] == [(r['motor'], r['gearbox'], r['result']) for r in before[axis]]


def test_ranking_criteria_parameter(library):
    motors, gearboxes = library
    env = {'az': ENV_AZ, 'el': ENV_EL}
    default = sizing.rank(list(motors.values()), list(gearboxes.values()), env, 1.25)
    for axis in ('az', 'el'):
        rows = default[axis]
        legacy = sorted(rows, key=lambda r: (0 if r['executable'] else 1, sizing.RESULT_ORDER[r['result']], -(r['torque_margin'] or 0.)))
        assert [(r['motor'], r['gearbox']) for r in rows] == [(r['motor'], r['gearbox']) for r in legacy]   # default = historical order
    for key in ('peak_torque_margin', 'rms_margin', 'worst'):
        ranked = sizing.rank(list(motors.values()), list(gearboxes.values()), env, 1.25, rank_by=key)['el']
        for a, b in zip(ranked, ranked[1:]):
            if (a['executable'], a['result']) == (b['executable'], b['result']):
                assert sizing.rank_value(a, key) >= sizing.rank_value(b, key)
    row = default['el'][0]
    assert sizing.rank_value(row, 'worst') == min(row[k] for k in row['gating_margins'] if row[k] is not None)
    with pytest.raises(ValueError):
        sizing.rank(list(motors.values()), list(gearboxes.values()), env, 1.25, rank_by='price')
    assert sizing.per_axis_best(default, rank_by='rms_margin')['el']['result'] in ('PASS', 'MARGINAL')

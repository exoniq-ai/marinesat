"""MASTER tests for the drive-design fixes D-01..D-09, D-12, D-14, D-15, A1-02, A1-05, A1-09, A1-10 (pure python)."""
import math
import numpy as np
import pytest

from marine_sat_sim.drive_design import products, sizing, demand, apply as da, experiment as ex

ENV_EL = dict(wind_peak_Nm=28.2, inertial_peak_Nm=.6, base_disturbance_peak_Nm=.04, gravity_peak_Nm=1.6, other_peak_Nm=2.2, required_peak_Nm=46.4,
              required_rms_Nm=28., joint_speed_peak_rad_s=.35, current_peak_A=3., effective_inertia_kg_m2=.66, startup_peak_Nm=46.4)
ENV_AZ = dict(wind_peak_Nm=20.8, inertial_peak_Nm=.5, base_disturbance_peak_Nm=.03, gravity_peak_Nm=.02, other_peak_Nm=.6, required_peak_Nm=20.8,
              required_rms_Nm=19.8, joint_speed_peak_rad_s=.25, current_peak_A=3., effective_inertia_kg_m2=.91)


@pytest.fixture(scope='module')
def library():
    motors, gearboxes = products.library_candidates()
    return {m.id: m for m in motors}, {g.id: g for g in gearboxes}


def _rows(n=400, dt=.002, req=10., wind=-8., grav=-1., spike=None, ratio=5.):
    rows = []
    for k in range(n):
        t = k*dt; r = req + (spike if (spike is not None and t < .05) else 0.)
        rows.append(dict(time_s=t, el_joint_required_torque_Nm=r, el_wind_torque_Nm=wind, el_base_disturbance_torque_Nm=0., el_gravity_torque_Nm=grav,
                         el_effective_inertia_kg_m2=.66, el_motor_speed_rad_s=0., el_motor_current_A=1., el_motor_torque_Nm=2., el_limit_hit=False,
                         el_current_limit_active=False, el_voltage_saturated=False, az_joint_required_torque_Nm=0., az_wind_torque_Nm=0.,
                         az_base_disturbance_torque_Nm=0., az_gravity_torque_Nm=0., az_effective_inertia_kg_m2=.6, az_motor_speed_rad_s=0., az_motor_current_A=0.,
                         az_motor_torque_Nm=0., az_limit_hit=False, az_current_limit_active=False, az_voltage_saturated=False, pointing_error_deg=0.,
                         target_azimuth_rad=.3, antenna_azimuth_rad=.3, target_elevation_rad=.7, antenna_elevation_rad=.7,
                         az_motor_position_rad=.3*ratio, el_motor_position_rad=.7*ratio))
    return rows


# ---------------------------------------------------------------- D-01 residual sign
def test_residual_is_required_plus_wind_plus_other():
    d = demand.axis_demand(_rows(), 'el', 5.)
    assert d['residual_peak_Nm'] == pytest.approx(1.)                       # 10 + (−8) + (−1)
    assert d['residual_peak_Nm'] <= d['required_peak_Nm'] + d['wind_peak_Nm'] + 1e-9


# ---------------------------------------------------------------- D-02 start-up window
def test_startup_spike_is_reported_separately_and_excluded_from_tracking_peak():
    d = demand.axis_demand(_rows(spike=30.), 'el', 5.)
    assert d['startup_peak_Nm'] == pytest.approx(40.) and d['required_peak_Nm'] == pytest.approx(10.)
    assert d['settle_s'] == demand.SETTLE_S == .3 and 'ASSUMED' in d['settle_status'] and d['startup_samples'] == 150
    assert d['recorded_drive_peak_Nm'] == pytest.approx(10.) and d['disturbance_peak_Nm'] == pytest.approx(9.)
    lines = dict(sizing.torque_budget(d, None, 'el'))
    assert any('Start-up peak' in k and 'unenergised' in k for k in lines) and any('tracking peak after the ASSUMED settle window' in k for k in lines)


def test_disturbance_bound_still_applies():
    d = demand.axis_demand(_rows(req=1., wind=-20.), 'el', 5.)
    assert d['required_peak_Nm'] == pytest.approx(21.)


# ---------------------------------------------------------------- D-03 single margin definition
def test_design_margin_is_a_threshold_not_a_multiplier(library):
    motors, gearboxes = library
    m, g = motors['reference.kollmorgen.kbms-35x01-a'], gearboxes['reference.neugart.ple080-i-5']
    e = sizing.evaluate(m, g, ENV_EL, 1.25, 'el')
    assert e['torque_margin'] == pytest.approx(62.8/46.4, rel=1e-3) and e['result'] == 'PASS'      # 1.35 ≥ 1.25
    assert e['required_with_margin_Nm'] == pytest.approx(46.4*1.25) and e['required_current_A'] == pytest.approx(46.4/(2.37*5*.98))
    assert sizing.evaluate(m, g, ENV_EL, 1.5, 'el')['result'] == 'MARGINAL'
    assert sizing.evaluate(m, g, dict(ENV_EL, required_peak_Nm=70.), 1.0, 'el')['result'] == 'FAIL'
    assert 'PASS ≥ design margin' in e['margin_definition']


# ---------------------------------------------------------------- D-05 UNVERIFIED
def test_unknown_ratings_and_torque_only_motors_are_unverified_never_pass(library):
    motors, gearboxes = library
    akm = sizing.evaluate(motors['reference.kollmorgen.akm2g-42e'], gearboxes['reference.neugart.ple080-i-10'], ENV_AZ, 1.0, 'az')
    assert akm['result'] == 'UNVERIFIED' and not akm['executable'] and any('UNKNOWN' in r for r in akm['reasons'])
    csg = sizing.evaluate(motors['reference.kollmorgen.kbms-35x01-a'], gearboxes['reference.harmonic-drive-llc.csg-32-100-2uh'], ENV_AZ, 1.0, 'az')
    assert csg['result'] == 'UNVERIFIED' and any('efficiency UNKNOWN' in u for u in csg['unknown'])
    assert sizing.RESULT_ORDER['PASS'] < sizing.RESULT_ORDER['MARGINAL'] < sizing.RESULT_ORDER['UNVERIFIED'] < sizing.RESULT_ORDER['FAIL']
    ranking = sizing.rank(list(motors.values()), list(gearboxes.values()), {'az': ENV_AZ, 'el': ENV_EL}, 1.25)
    results = [r['result'] for r in ranking['az'] if r['executable']]
    assert results == sorted(results, key=sizing.RESULT_ORDER.__getitem__)
    assert 'PASS' not in {r['result'] for r in ranking['az'] if r['unknown'] or not r['executable']}


# ---------------------------------------------------------------- D-14 zero demand
def test_zero_demand_has_its_own_message(library):
    motors, gearboxes = library
    e = sizing.evaluate(motors['reference.kollmorgen.kbms-35x01-a'], gearboxes['reference.neugart.ple080-i-5'], dict(ENV_EL, required_peak_Nm=0.), 1.0, 'el')
    assert e['result'] == 'UNVERIFIED' and any('no demand recorded' in r for r in e['reasons'])


# ---------------------------------------------------------------- D-04 / A1-02 honest labels
def test_rotor_inertia_is_labelled_not_bound(library):
    rec = da.design_record('reference.kollmorgen.kbms-43x02-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5', 1.25, None)
    assert 'J_rotor NOT dynamically bound' in rec['status'] and 'J_rotor NOT dynamically bound' in sizing.DYNAMIC_MASS_COUPLING
    motors, gearboxes = library
    e = sizing.evaluate(motors['reference.kollmorgen.kbms-43x02-a'], gearboxes['reference.neugart.ple080-i-5'], ENV_EL, 1.0, 'el')
    assert 'reported, not simulated' in e['reflected_inertia_status'] and 'NOT dynamically bound' in e['dynamic_mass_coupling']
    spec = ex.scenario_spec('CALM', 0., 0., None, .1)
    p = ex.project_for_spec(spec, rec)
    from marine_sat_sim.application.service import build_scenario
    sc = da.apply_to_scenario(build_scenario(p), rec)
    assert sc.axes[0].motor.parameters.inertia_kg_m2 == pytest.approx(0.00373, rel=1e-2)        # override accepted by the DCMotor …
    assert sc.mechanism.bodies[4].inertia_com_kg_m2[2][2] == pytest.approx(.002)              # … but the rigid rotor keeps the fixture value
    assert 'NOT dynamically bound' in ex.metadata(spec, p, rec)['rotor_inertia_binding']


# ---------------------------------------------------------------- D-07 controller design
def test_controller_design_achieves_its_stated_damping_and_records_poles(library):
    motors, gearboxes = library
    m, g = motors['reference.kollmorgen.kbms-35x01-a'], gearboxes['reference.neugart.ple080-i-5']
    c = sizing.controller_design(m, m, g, effective_inertia=(.621, .656))
    assert c['achieved_zeta'] >= .5 and c['stiffness_Nm_rad'] <= 600. and c['stiffness_target_Nm_rad'] == 600.
    assert 'linear design (rigid body + back-EMF)' in c['status'] and '100 Hz sampling NOT modelled' in c['status'] and 'ASSUMED' in c['status']
    assert c['back_emf_damping_Nm_s_rad']['el'] == pytest.approx((2.37*5)**2/(1.5*4.13))
    assert c['kp'] == pytest.approx(c['stiffness_Nm_rad']/(2.37*5/(1.5*4.13)))
    wn = math.sqrt(c['stiffness_Nm_rad']/.656); assert c['ki'] == pytest.approx(c['kp']*wn/10.)
    poles = sizing.closed_loop_poles(c['kp'], c['ki'], c['kd'], m.K, 5., m.R, m.L, .656)
    cplx = [p for p in poles if abs(p.imag) > 1e-9]
    zeta = min(-p.real/abs(p) for p in cplx)
    assert zeta == pytest.approx(c['per_axis']['el']['achieved_zeta'], rel=1e-6)                     # stated (recorded) ζ is what the poles give
    assert zeta >= sizing.MIN_ACHIEVED_ZETA                                                         # design rule: iterate until ζ ≥ 0.5 (ζ_design 0.7 is the rigid-body target, labelled)
    assert all(p.real < 0 for p in poles) and len(c['poles']['el']) == 5 and c['iterations'][0]['stiffness_Nm_rad'] == 600.
    assert c['integrator_tau_s'] < 1.                                                                       # not the former 5 s integrator
    assert 'recorded effective inertia' in c['inertia_source']


def test_controller_design_iterates_stiffness_down_when_damping_is_low(library):
    motors, gearboxes = library
    m, g = motors['reference.kollmorgen.kbms-35x01-a'], gearboxes['reference.neugart.ple080-i-5']
    c = sizing.controller_design(m, m, g, effective_inertia=(.621, .656), stiffness=4000.)
    assert len(c['iterations']) > 1 and c['stiffness_Nm_rad'] < 4000. and c['achieved_zeta'] >= .5
    assert all(a['stiffness_Nm_rad'] > b['stiffness_Nm_rad'] for a, b in zip(c['iterations'], c['iterations'][1:]))


def test_design_record_without_rows_labels_the_fixture_inertia_source():
    rec = da.design_record('reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5', 1.25, None)
    c = rec['controller']
    assert c['inertia_source'].startswith('DERIVED (fixture mass matrix') and c['effective_inertia_per_axis_kg_m2']['el'] == pytest.approx(.6564, rel=1e-3)
    assert rec['applied'].endswith('+00:00')                                                                # A1-09 UTC


# ---------------------------------------------------------------- D-08 / D-09 / D-15 / A1-10 labels
def test_budget_and_product_labels(library):
    motors, gearboxes = library
    e = sizing.evaluate(motors['reference.kollmorgen.kbms-35x01-a'], gearboxes['reference.neugart.ple080-i-5'], ENV_EL, 1.25, 'el')
    text = '\n'.join(f'{k} {v}' for k, v in sizing.torque_budget(dict(ENV_EL, settle_s=.3), e, 'el'))
    for needle in ('peak rating not reachable in simulation (limiter at I_cont)', 'THERMAL VERIFICATION UNAVAILABLE', 'no R_th/τ_th data in any record',
                   'continuous rating vs tracking peak × margin (conservative)', 'stall bound (not reachable: drive current limit)', 'reported, not simulated'):
        assert needle in text, needle
    kbms = motors['reference.kollmorgen.kbms-35x01-a']
    assert kbms.status['V_bus'] == 'ASSUMED supply 480 Vac · DERIVED factor √3' and kbms.status['B'].startswith('UNKNOWN → 0')
    assert kbms.V_bus == pytest.approx(math.sqrt(3)*480.) and 'NOT dynamically bound' in kbms.status['J']
    assert motors['manufacturer.maxon.148877'].status['B'].startswith('UNKNOWN → 0')
    wb = demand.wind_torque_bound(20.)
    assert wb['status'] == 'steady-wind bound (relative velocity excluded)' and wb['torque_bound_Nm'] == pytest.approx(.5*1.225*.6*400*math.hypot(.1, .2))


# ---------------------------------------------------------------- D-06 ratio from rows
def test_evaluate_run_derives_the_ratio_from_the_rows_and_warns_when_the_project_changed():
    from marine_sat_sim.application.project import new_project
    rows = _rows(ratio=10.)
    p = new_project().validate_project(True)
    assert ex.ratio_from_rows(rows) == 10.
    ev = ex.evaluate_run(rows, p, None, 1.0)
    assert ev['ratio'] == 10. and ev['ratio_source'].startswith('rows') and ev['ratio_warning'] is None
    rec = da.design_record('reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5', 1.25, None)
    p5 = da.apply_to_project(new_project(), rec).validate_project(True)
    ev5 = ex.evaluate_run(rows, p5, rec, 1.0)
    assert ev5['ratio'] == 10. and 'ratio 10' in ev5['ratio_warning'] and 'ratio 5' in ev5['ratio_warning']
    assert ev5['demand']['el']['joint_speed_peak_rad_s'] == ev['demand']['el']['joint_speed_peak_rad_s']       # joint speed unchanged
    assert ev5['evaluated_drive']['gearbox'] == 'reference.neugart.ple080-i-5'
    assert ex.ratio_from_rows([dict(r, az_motor_position_rad=None, el_motor_position_rad=None) for r in rows]) is None


# ---------------------------------------------------------------- D-12 compare() starts from the user's project
def test_spec_from_project_carries_the_users_project_and_project_for_spec_uses_it():
    from marine_sat_sim.application.project import new_project
    p = new_project(); p.display = dict(p.display, pointing_requirement_deg=1.5); p.validate_project(True)
    spec = ex.spec_from_project(p, 1.)
    assert spec['base_project'] is not p and spec['base_project'].display['pointing_requirement_deg'] == 1.5
    q = ex.project_for_spec(spec, None)
    assert q.display['pointing_requirement_deg'] == 1.5 and q.duration_s == 1. and da.active_record(q) is None
    rec = da.design_record('reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5', 1.25, None)
    da.apply_to_project(p, rec)
    spec2 = ex.spec_from_project(p, 1.)
    assert da.active_record(ex.project_for_spec(spec2, None)) is None                       # baseline drops the applied design
    assert da.active_record(ex.project_for_spec(spec2, rec))['label'] == rec['label']
    legacy = ex.project_for_spec(ex.scenario_spec('CALM', 0., 0., None, 1.), None)           # legacy path without a base project still works
    assert legacy.duration_s == 1.
    assert 'base_project' not in ex.metadata(spec, p, None)['scenario']
    import json; json.dumps(ex.metadata(spec, p, None), default=str)


def test_compare_accepts_an_installed_component_project():
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.application.component_extension import real_definitions
    from marine_sat_sim.components.service import replace
    p = new_project().validate_project(True)
    target = next(d for d in real_definitions().values() if 'ple080-i-5' in d.id)
    p = replace(p, 'gearbox', target, 'test', acknowledge=True).validate_project(True)
    rec = da.design_record('reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5', 1.25, None)
    da.apply_to_project(p, rec)
    spec = ex.spec_from_project(p, .2)
    cmp_ = ex.compare(spec, rec, 1.25)
    assert cmp_['project_base'].startswith('USER PROJECT') and 'base_project' not in cmp_['spec']
    assert cmp_['metadata']['candidate']['software_version'] == cmp_['metadata']['baseline']['software_version']
    assert cmp_['candidate']['ratio'] == 5. and cmp_['baseline']['ratio'] == 5.                 # installed real gearbox carried into the baseline too


# ---------------------------------------------------------------- A1-05 / A1-09 metadata
def test_metadata_versions_and_utc():
    import marine_sat_sim
    rec = da.design_record('reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5', 1.5, None)
    spec = ex.scenario_spec('ROUGH', 15., 225., None, 2.)
    meta = ex.metadata(spec, ex.project_for_spec(spec, rec), rec, 1.5)
    assert meta['software_version'] == marine_sat_sim.__version__ == meta['model_versions']['simulation_version']
    assert 'PROJECT-ONLY' in meta['legacy_fingerprint_note'] and meta['created'].endswith('+00:00')
    assert meta['settle_window_s']['value'] == .3 and 'ASSUMED' in meta['settle_window_s']['status']


# ---------------------------------------------------------------- end to end: D-01 identity on a real run, verdict with tracking peak
def test_real_run_residual_identity_and_tracking_peak():
    rec = da.design_record('reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5', 1.25, None)
    rows, p = ex.run_spec(ex.scenario_spec('MODERATE', 20., 315., None, 1.5), rec)
    t = np.array([r['time_s'] for r in rows]); m = t >= .3
    req = np.array([r['el_joint_required_torque_Nm'] for r in rows]); wind = np.array([r['el_wind_torque_Nm'] for r in rows])
    oth = np.array([r['el_base_disturbance_torque_Nm'] + r['el_gravity_torque_Nm'] for r in rows])
    J = np.array([r['el_effective_inertia_kg_m2'] for r in rows]); qdd = np.gradient(np.array([r['el_motor_speed_rad_s'] for r in rows])/5., t)
    rms = lambda v: float(np.sqrt(np.mean(v[m]**2)))
    assert rms(J*qdd - (req + wind + oth)) < .1 and rms(J*qdd - (req - wind - oth)) > 10.
    ev = ex.evaluate_run(rows, p, rec, 1.25); d = ev['demand']['el']
    assert d['startup_peak_Nm'] > d['required_peak_Nm'] and d['required_peak_Nm'] < 35. and ev['evaluation']['el']['result'] == 'PASS'
    assert ev['ratio'] == 5. and ev['ratio_source'].startswith('rows')


def test_non_executable_gear_ratio_is_never_pass():
    """Red-team finding: a gear ratio outside the protected binding range (direct drive i=1, harmonic i=100)
    can only be evaluated analytically and must therefore be UNVERIFIED, never PASS."""
    from marine_sat_sim.drive_design import sizing
    from marine_sat_sim.drive_design.products import library_candidates, DIRECT_DRIVE
    motors, gearboxes = library_candidates()
    m = next(x for x in motors if x.id == 'reference.kollmorgen.kbms-35x01-a')
    tiny = dict(wind_peak_Nm=.1, inertial_peak_Nm=.1, base_disturbance_peak_Nm=0., gravity_peak_Nm=0., other_peak_Nm=0.,
                required_peak_Nm=.5, required_rms_Nm=.3, joint_speed_peak_rad_s=.05, current_peak_A=.1, effective_inertia_kg_m2=.6,
                current_limit_fraction=0., travel_limit_fraction=0., travel_limit_events=0, saturation_events=0)
    for g in [DIRECT_DRIVE] + [x for x in gearboxes if not x.executable]:
        e = sizing.evaluate(m, g, tiny, 1.25, 'el')
        assert e['result'] != 'PASS', (g.id, e['result'])

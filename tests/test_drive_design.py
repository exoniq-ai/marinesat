"""ANTENNA DRIVE SIZING: baseline saturation preserved, candidate drivetrain calculation, margins,
gear-ratio trade-off, AZ/EL independent drives, design margin, UNKNOWN handling, reference-only
handling, mechanical fit UNKNOWN, install / reload / rollback, reproducibility metadata, workspace
invariance and the scientific baseline being untouched."""
import json, math
import numpy as np
import pytest

from marine_sat_sim.drive_design import products, sizing, demand, apply as da, experiment as ex

ENV = {'az': dict(wind_peak_Nm=20.8, inertial_peak_Nm=.5, base_disturbance_peak_Nm=.03, gravity_peak_Nm=.02, other_peak_Nm=.6, required_peak_Nm=20.8,
                  required_rms_Nm=19.8, joint_speed_peak_rad_s=.25, current_peak_A=3., effective_inertia_kg_m2=.91),
       'el': dict(wind_peak_Nm=28.2, inertial_peak_Nm=.6, base_disturbance_peak_Nm=.04, gravity_peak_Nm=1.6, other_peak_Nm=2.2, required_peak_Nm=29.7,
                  required_rms_Nm=28., joint_speed_peak_rad_s=.35, current_peak_A=3., effective_inertia_kg_m2=.81)}


@pytest.fixture(scope='module')
def library():
    motors, gearboxes = products.library_candidates()
    return {m.id: m for m in motors}, {g.id: g for g in gearboxes}


def test_candidate_library_comes_from_verified_records_and_keeps_unknowns(library):
    motors, gearboxes = library
    kbms = motors['reference.kollmorgen.kbms-35x01-a']
    assert kbms.adapter == 'PMSM_DC_EQUIVALENT' and kbms.K == 2.37 and math.isclose(kbms.R, 1.5*4.13) and math.isclose(kbms.L, 1.5*.032)
    assert kbms.I_cont == 5.41 and kbms.I_peak == 21.9 and kbms.executable and kbms.envelope_mm is None
    assert any('Reciprocity' in n for n in kbms.notes)
    akm = motors['reference.kollmorgen.akm2g-32e']
    assert akm.adapter == 'TORQUE_ONLY' and not akm.executable and akm.K is None and akm.status['K'] == 'UNKNOWN'
    seventy = motors['reference.maxon.ec-45-flat-43-5-mm-brushless-70-w-24-v-w']
    assert not seventy.executable and seventy.L is None                         # inductance UNKNOWN -> not executable
    ple5 = gearboxes['reference.neugart.ple080-i-5']
    assert ple5.ratio == 5. and ple5.T_cont == 84. and ple5.T_peak == 175. and ple5.efficiency == .98 and ple5.executable
    gp42 = gearboxes['manufacturer.maxon.203115']
    assert gp42.T_cont is None and gp42.status['T_cont'] == 'UNKNOWN'
    assert not gearboxes['direct.drive'].executable and not gearboxes['reference.harmonic-drive-llc.csg-20-100-2uh'].executable


def test_baseline_drive_fails_the_user_demand(library):
    e = sizing.evaluate(products.BASELINE_MOTOR, products.BASELINE_GEARBOX, ENV['el'], 1.0, 'el')
    assert math.isclose(e['available_continuous_Nm'], 6.0) and e['result'] == 'FAIL'
    assert any('INSUFFICIENT DRIVE CAPACITY' in r for r in e['reasons'])


def test_candidate_calculation_and_margins(library):
    motors, gearboxes = library
    e = sizing.evaluate(motors['reference.kollmorgen.kbms-35x01-a'], gearboxes['reference.neugart.ple080-i-5'], ENV['el'], 1.25, 'el')
    assert math.isclose(e['available_continuous_Nm'], 2.37*5.41*5*.98, rel_tol=1e-9)        # motor-limited (gearbox T2D 84 is higher)
    assert math.isclose(e['available_peak_Nm'], 175., rel_tol=1e-9)                             # gearbox T2max limits the peak
    assert math.isclose(e['required_with_margin_Nm'], 29.7*1.25)
    assert e['torque_margin'] > 1.5 and e['current_margin'] == pytest.approx(e['torque_margin']) and e['speed_margin'] > 10
    assert e['result'] == 'PASS' and e['executable'] and e['mechanical_fit'] == 'UNKNOWN'
    assert 'NOT IMPLEMENTED' in e['dynamic_mass_coupling']


def test_gear_ratio_trade_off_is_explicit(library):
    motors, gearboxes = library
    m = motors['reference.kollmorgen.kbms-35x01-a']
    e5 = sizing.evaluate(m, gearboxes['reference.neugart.ple080-i-5'], ENV['el'], 1.25, 'el')
    e10 = sizing.evaluate(m, gearboxes['reference.neugart.ple080-i-10'], ENV['el'], 1.25, 'el')
    assert e10['available_continuous_Nm'] == 32.                     # i=10: the gearbox continuous rating (32 N m) caps the output
    assert e5['available_continuous_Nm'] > e10['available_continuous_Nm']
    assert e10['available_speed_rad_s'] < e5['available_speed_rad_s']  # higher ratio -> lower output speed
    assert e10['reflected_inertia_kg_m2'] == pytest.approx(4*e5['reflected_inertia_kg_m2'])
    # MASTER audit D-03: single margin definition (available/required vs design margin); i=10 gives 32/29.7 = 1.08 -> MARGINAL, not FAIL
    assert e10['result'] == 'MARGINAL' and e5['result'] == 'PASS'


def test_design_margin_changes_the_verdict_not_the_physics(library):
    motors, gearboxes = library
    m, g = motors['reference.kollmorgen.kbms-43x02-a'], gearboxes['reference.neugart.ple080-i-5']
    results = {dm: sizing.evaluate(m, g, ENV['el'], dm, 'el') for dm in sizing.DESIGN_MARGINS}
    assert all(math.isclose(r['available_continuous_Nm'], results[1.0]['available_continuous_Nm']) for r in results.values())
    assert results[1.0]['result'] == 'PASS' and results[2.0]['result'] in ('MARGINAL', 'FAIL')


def test_unknown_and_reference_only_candidates_are_never_pass(library):
    motors, gearboxes = library
    akm = sizing.evaluate(motors['reference.kollmorgen.akm2g-32e'], gearboxes['reference.neugart.ple080-i-5'], ENV['az'], 1.0, 'az')
    assert akm.get('result') in ('UNVERIFIED', 'FAIL') and not akm['executable']
    gp = sizing.evaluate(motors['reference.kollmorgen.kbms-35x01-a'], gearboxes['manufacturer.maxon.203115'], ENV['az'], 1.0, 'az')
    assert gp['result'] == 'UNVERIFIED' and 'gearbox continuous torque rating UNKNOWN' in gp['unknown']
    direct = sizing.evaluate(motors['reference.kollmorgen.kbms-35x01-a'], gearboxes['direct.drive'], ENV['az'], 1.0, 'az')
    assert not direct['executable'] and any('5–20' in r for r in direct['reasons'])


def test_ranking_prefers_executable_pass_and_keeps_fixture_gear_with_fixture_motor(library):
    motors, gearboxes = library
    ranking = sizing.rank(list(motors.values()), list(gearboxes.values()), ENV, 1.25)
    for axis in ('az', 'el'):
        top = ranking[axis][0]
        assert top['executable'] and top['result'] == 'PASS' and 'kbms' in top['motor']
        assert not any(r['gearbox'] == 'synthetic.baseline.gearbox' and r['motor'] != 'synthetic.baseline.motor' for r in ranking[axis])


def test_az_and_el_may_use_different_motors_and_the_record_round_trips(tmp_path):
    rec = da.design_record('reference.kollmorgen.kbms-43x02-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5', 1.25, 1.0)
    assert rec['az_motor'] != rec['el_motor'] and rec['controller']['status'].startswith('ASSUMED')
    from marine_sat_sim.application.project import new_project, Project
    p = new_project(); da.apply_to_project(p, rec); p.validate_project(True)
    assert p.experiment_overrides['gearbox.ratio'] == 5.
    reopened = Project.model_validate_json(p.model_dump_json())                       # save / reload
    assert da.active_record(reopened)['label'] == rec['label'] and reopened.experiment_overrides['gearbox.ratio'] == 5.
    ro = da.role_overrides(rec)
    assert ro['az_motor']['Kt'] == 2.31 and ro['el_motor']['Kt'] == 2.37 and ro['controller']['upper'] == pytest.approx(math.sqrt(3)*480)
    da.revert_project(reopened)                                                       # rollback
    assert da.active_record(reopened) is None and 'gearbox.ratio' not in reopened.experiment_overrides


def test_non_executable_design_is_refused():
    with pytest.raises(ValueError):
        da.design_record('reference.kollmorgen.akm2g-32e', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5')
    with pytest.raises(ValueError):
        da.design_record('reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-35x01-a', 'direct.drive')


def test_metadata_is_reproducible_and_complete():
    rec = da.design_record('reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5', 1.5, None)
    spec = ex.scenario_spec('ROUGH', 15., 225., None, 2.)
    p = ex.project_for_spec(spec, rec); meta = ex.metadata(spec, p, rec, 1.5)
    for key in ('scenario_id', 'sea', 'wind', 'heading', 'maneuver', 'target', 'az_motor', 'az_gearbox', 'el_motor', 'el_gearbox', 'controller',
                'pointing_requirement_deg', 'design_margin', 'model_versions', 'component_provenance', 'random_seed'):
        assert key in meta
    again = ex.metadata(spec, ex.project_for_spec(spec, rec), rec, 1.5)
    assert again['scenario_id'] == meta['scenario_id']
    assert 'PHYSICAL VALIDATION PENDING' in meta['model_versions']['wind_model'] and 'SIMULATION-BASED' in meta['result_class']
    json.dumps(meta, default=str)


def test_baseline_run_is_untouched_by_the_design_layer_and_saturates():
    """The scientific baseline (no record) is exactly the plain scenario; at 20 m/s FROM 315 it saturates."""
    spec = ex.scenario_spec('MODERATE', 20., 315., None, 1.5)
    rows, project = ex.run_spec(spec, None)
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.core.simulation_engine import SimulationEngine
    plain = SimulationEngine(project.dt_s, project.duration_s).run(build_scenario(ex.project_for_spec(spec)))
    assert len(plain) == len(rows) and all(math.isclose(a['pointing_error_deg'], b['pointing_error_deg']) for a, b in zip(plain, rows))
    d = demand.demand(rows, 10.)
    assert d['el']['current_limit_fraction'] > .5 and d['tracking']['pointing_error_peak_deg'] > 20.
    assert da.active_record(project) is None and ex.evaluate_run(rows, project)['evaluation']['el']['result'] == 'FAIL'


def test_candidate_drive_enters_only_through_role_overrides_and_recovers_tracking():
    rec = da.design_record('reference.kollmorgen.kbms-43x02-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5', 1.25, None)
    spec = ex.scenario_spec('MODERATE', 20., 315., None, 2.)
    rows, project = ex.run_spec(spec, rec)
    from marine_sat_sim.application.service import build_scenario
    scenario = build_scenario(project)                                   # protected builder: still the fixture motor before the override
    assert scenario.axes[1].motor.parameters.kt_Nm_A == .2 and scenario.axes[1].gearbox.ratio == 5.
    da.apply_to_scenario(scenario, rec)
    assert scenario.axes[1].motor.parameters.kt_Nm_A == 2.37 and scenario.axes[0].motor.parameters.kt_Nm_A == 2.31
    assert scenario.axes[1].motor.limiter.parameters.current_limit_A == 5.41          # current limiter stays active
    t = demand.tracking_metrics(rows)
    assert t['saturation_fraction'] < .05 and t['travel_limit_events'] == 0 and t['pointing_error_rms_deg'] < 5. and not t['nan']


def test_export_columns_do_not_fake_channels(tmp_path):
    rec = da.design_record('reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5')
    spec = ex.scenario_spec('CALM', 0., 0., None, .5)
    rows, project = ex.run_spec(spec, rec)
    path = ex.export_rows(tmp_path/'x.csv', rows, project, spec)
    head = path.read_text(encoding='utf-8').splitlines()[0].split(',')
    assert head == ex.EXPORT_COLUMNS
    line = path.read_text(encoding='utf-8').splitlines()[1].split(',')
    assert float(line[head.index('az_torque_available_Nm')]) == pytest.approx(2.37*5.41*5*.98)


def test_tracking_reason_reports_capacity_in_the_hud_fields():
    from marine_sat_sim.application.project import new_project
    cap = da.capacity(new_project())
    assert math.isclose(cap['az_available_Nm'], 6.) and cap['az_current_limit_A'] == 3. and 'BASELINE' in cap['label']

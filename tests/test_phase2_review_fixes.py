"""Phase-2 independent-review fixes (p2/review/REVIEW.md):
S1-2  DRIVE DESIGN analysis / HUD capacity / export use the drivetrain that RAN in an ADVANCED ENGINEERING MODE run (or refuse
      with a stated reason) and carry model_mode, estimator kind and the ground-truth 'DIAGNOSTIC ONLY — NOT A SENSOR' flag;
S1-1  study attribution: no category from a small command-vs-actuator RMS difference; the 2×2 counterfactual decides (JOINT);
S2-7  fixture-motor damping difference labelled (values read); S2-8 met rule labelled; S2-10 thermal proxy label;
S2-13 SEMANTICALLY ATTACHED labelled as an assumption.
All tests are Qt-free (the GUI uses the same helpers in drive_design/run_context.py)."""
import csv
import json
import math
import sys
import tempfile
from pathlib import Path

import pytest

from marine_sat_sim.drive_design import apply as da, experiment as ex, run_context as rc
from marine_sat_sim.drive_design.apply import catalogue
from marine_sat_sim.advanced.mode import AdvancedSpec, MODEL_MODE, resolve

FIXTURE = 'synthetic.baseline.motor'
GP42C = 'manufacturer.maxon.203115'
KBMS = 'reference.kollmorgen.kbms-35x01-a'
PLE5 = 'reference.neugart.ple080-i-5'
DT = .002
EXAMPLES = Path(__file__).resolve().parents[1] / 'examples'


def _rows(n=1201, dt=.01, ratio=(12.25, 12.25), err=lambda t: .1, flags=None, extra=None, advanced=False, gt=False):
    flags = flags or {}
    rows = []
    for k in range(n):
        t = k*dt; az, el = math.radians(160.), math.radians(46.)
        r = dict(time_s=t, pointing_error_deg=err(t), antenna_azimuth_rad=az, antenna_elevation_rad=el, target_azimuth_rad=az, target_elevation_rad=el,
                 az_motor_position_rad=az*ratio[0], el_motor_position_rad=el*ratio[1], wind_speed_mps=15.,
                 az_joint_required_torque_Nm=5., el_joint_required_torque_Nm=6., az_wind_torque_Nm=5., el_wind_torque_Nm=6.)
        for key, t0 in flags.items():
            r[key] = t >= t0
        if extra:
            r.update(extra(t))
        if advanced:
            r['advanced_engineering_mode'] = True; r['estimator_is_ground_truth_diagnostic'] = 1. if gt else 0.
        rows.append(r)
    return rows


def _user_project(requirement=.25):
    from marine_sat_sim.application.project import new_project
    p = new_project()
    rec = da.design_record(FIXTURE, FIXTURE, GP42C, 1.25, requirement, source='APPLY DESIGN (user)')
    da.apply_to_project(p, rec)
    p.display = dict(p.display, pointing_requirement_deg=requirement)
    return p.validate_project(True), rec


def _adv_metadata(axes, estimator=None, config_ratio=None, config_kt=None, label='AIDED_CF (test)'):
    """Run metadata as advanced/runner.advanced_metadata writes it (resolved block + configuration axes of the bound scenario)."""
    spec = AdvancedSpec.model_validate(dict(axes, **({'estimator': estimator} if estimator else {})))
    r = resolve(spec, DT)
    est = (estimator or {}).get('kind')
    meta = dict(model_mode=MODEL_MODE, solver='test',
                advanced=dict(r.metadata(), estimator_label=label if est != 'GROUND_TRUTH_DIAGNOSTIC' else 'GROUND_TRUTH_DIAGNOSTIC — DIAGNOSTIC ONLY — NOT A SENSOR',
                              controller_label='HISTORICAL_PID (test)', hook_labels={},
                              per_axis={a: dict(fidelity=r.axes[a].level or 'HISTORICAL BINDING', integrator=r.axes[a].integrator,
                                                drive_model=r.axes[a].drive_model) for a in ('az', 'el')},
                              rotor_binding={a: dict(J_axial_kg_m2=dict(value=.00217, status='DERIVED'), coordinate_multiplier=5., reflected_axial_kg_m2=.05425)
                                             for a in ('az', 'el') if r.axes[a].motor is not None}))
    if config_ratio is not None:
        meta['configuration'] = dict(axes=[dict(motor=dict(kt_Nm_A=config_kt[j]) if config_kt else {}, gearbox=dict(ratio=config_ratio[j])) for j in range(2)])
    return meta


CAND_AXIS = dict(motor=dict(record_id=KBMS), drive=dict(supply_line_line_rms_V=480.), gear=dict(record_id=PLE5))


def _expected_available(motor_id, gear_id, ratio):
    motors, gears = catalogue(); m, g = motors[motor_id], gears[gear_id]
    eta = g.efficiency if g.efficiency is not None else 1.
    v = m.K*m.I_cont*ratio*eta
    return min(v, g.T_cont) if g.T_cont else v


# ------------------------------------------------------------------------------------------------ S1-2 analysis
def test_historical_run_keeps_the_unchanged_evaluate_run():
    p, rec = _user_project()
    rows = _rows(flags={'el_current_limit_active': .1}, err=lambda t: .5)
    old = ex.evaluate_run(rows, p, rec, 1.25, pointing_requirement_deg=.25)
    new = rc.evaluate_for_run(rows, p, rec, {}, 1.25, pointing_requirement_deg=.25)
    assert new['run_context']['model_mode'] == 'HISTORICAL' and not new['run_context']['advanced_engineering_mode']
    assert new['evaluation'] == old['evaluation'] and new['verdict']['headline'] == old['verdict']['headline'] and new['capacity'] == old['capacity']
    assert rc.capacity_for_run(p, {}) == da.capacity(p) and rc.hud_capacity(p, None) == (da.capacity(p), None, None)


def test_advanced_run_is_evaluated_against_the_per_axis_drivetrain_that_ran_not_the_design_record():
    p, rec = _user_project()                                        # record: fixture motor + GP 42 C (7.35 N m)
    meta = _adv_metadata({'az': CAND_AXIS, 'el': CAND_AXIS}, config_ratio=(5., 5.), config_kt=(2.37, 2.37))
    rows = _rows(ratio=(5., 5.), advanced=True, err=lambda t: .5, flags={'el_current_limit_active': .1},
                 extra=lambda t: dict(el_joint_required_torque_Nm=20.))
    ev = rc.evaluate_for_run(rows, p, rec, meta, 1.25, pointing_requirement_deg=.25)
    want = _expected_available(KBMS, PLE5, 5.)
    for a in ('az', 'el'):
        e = ev['evaluation'][a]
        assert e['motor'] == KBMS and e['gearbox'] == PLE5 and e['ratio'] == 5. and e['solver'] == 'ADVANCED'
        assert e['available_continuous_Nm'] == pytest.approx(want)
        assert e['mechanical_fit'] == 'MECHANICAL FIT UNKNOWN'
    assert ev['capacity']['az_available_Nm'] == pytest.approx(want) and abs(want - da.capacity(p)['az_available_Nm']) > 1.
    v = ev['verdict']
    assert v['primary'] == 'current' and v['limiting_axis'] == 'el'
    assert 'K·I_lim·N' in v['primary_text'] and '2.37 N m/A × 5.41 A × 5' in v['primary_text']        # the KBMS that ran, not the fixture
    assert f"AVAILABLE: {want:.2f} N m" in v['headline']
    assert ev['run_context']['model_mode'] == MODEL_MODE and 'ADVANCED ENGINEERING MODE per-axis drivetrain' in ev['evaluated_drive']['label']
    hud, label, note = rc.hud_capacity(p, meta)
    assert note is None and hud['el_available_Nm'] == pytest.approx(want) and hud['el_current_limit_A'] == pytest.approx(5.41) and label == ev['evaluated_drive']['label']


def test_mixed_axes_historical_binding_axis_uses_the_record_and_its_solver_guard():
    p, rec = _user_project()
    meta = _adv_metadata({'az': CAND_AXIS}, config_ratio=(5., 12.25))
    rows = _rows(ratio=(5., 12.25), advanced=True)
    ev = rc.evaluate_for_run(rows, p, rec, meta, 1.25, pointing_requirement_deg=.25)
    az, el = ev['evaluation']['az'], ev['evaluation']['el']
    assert az['motor'] == KBMS and az['solver'] == 'ADVANCED' and az['ratio'] == 5.
    assert el['motor'] == FIXTURE and el['gearbox'] == GP42C and el['solver'] == 'HISTORICAL' and el['ratio'] == 12.25
    assert el['available_continuous_Nm'] == pytest.approx(da.capacity(p)['el_available_Nm'])
    assert ev['capacity']['ratio'] is None and ev['capacity']['per_axis_ratio'] == {'az': 5., 'el': 12.25}
    assert any('FIXTURE MOTOR DAMPING' in n for n in ev['notes'])                      # the EL fixture motor ran (S2-7 label)


def test_unknown_advanced_drivetrain_is_refused_with_a_reason_never_the_record():
    p, rec = _user_project()
    rows = _rows(ratio=(5., 5.), advanced=True)
    with pytest.raises(rc.AdvancedRunRefused):
        rc.evaluate_for_run(rows, p, rec, {}, 1.25)                                    # ADVANCED rows, no metadata
    try:
        rc.evaluate_for_run(rows, p, rec, {}, 1.25)
    except rc.AdvancedRunRefused as exc:
        assert 'without run metadata' in str(exc)
    bad = _adv_metadata({'az': CAND_AXIS, 'el': CAND_AXIS}, config_ratio=(10., 5.))  # configuration says another ratio ran
    with pytest.raises(rc.AdvancedRunRefused):
        rc.advanced_drivetrain(bad, rec)
    cap = rc.capacity_for_run(p, bad)
    assert 'refused' in cap and 'gear ratio that ran' in cap['refused']
    hud, label, note = rc.hud_capacity(p, bad)
    assert hud == {} and note.startswith('ADVANCED DRIVE CAPACITY UNKNOWN — ')
    meta = _adv_metadata({'az': CAND_AXIS, 'el': CAND_AXIS}, config_ratio=(5., 5.))
    with pytest.raises(rc.AdvancedRunRefused):                                         # rows from another run (ratio 12)
        rc.evaluate_for_run(_rows(ratio=(12.25, 12.25), advanced=True), p, rec, meta, 1.25)
    no_resolved = dict(meta, advanced={'estimator_label': 'x'})
    with pytest.raises(rc.AdvancedRunRefused):
        rc.advanced_drivetrain(no_resolved, rec)


def test_advanced_run_with_historical_bindings_matches_the_historical_evaluation_numbers():
    spec = ex.scenario_spec('MODERATE', 6., 45., None, .1)
    adv = AdvancedSpec.model_validate({'az': {'controller': {'kind': 'TRAVEL_AWARE_PID', 'az_unwrap': 'TRAVEL_AWARE', 'stop_aware_anti_windup': True}},
                                       'estimator': {'kind': 'GROUND_TRUTH_DIAGNOSTIC'}})
    rows, p, meta = ex.run_spec_advanced(spec, None, adv)
    ev = rc.evaluate_for_run(rows, p, None, meta, 1.0)
    old = ex.evaluate_run(rows, p, None, 1.0)
    for a in ('az', 'el'):
        assert ev['evaluation'][a]['available_continuous_Nm'] == old['evaluation'][a]['available_continuous_Nm']
        assert ev['evaluation'][a]['required_peak_Nm'] == pytest.approx(old['evaluation'][a]['required_peak_Nm'])
        assert ev['evaluation'][a]['solver'] == 'HISTORICAL'
    assert ev['run_context']['estimator_is_ground_truth_diagnostic'] and rc.GT_LABEL in ev['run_context']['estimator_label']
    m = ex.metadata(spec, p, None, 1.0, run_metadata=meta)
    assert m['model_mode'] == MODEL_MODE and m['estimator_kind'] == 'GROUND_TRUTH_DIAGNOSTIC' and m['estimator_is_ground_truth_diagnostic'] is True
    assert 'NOT dynamically bound' not in m['rotor_inertia_binding'] and m['rotor_inertia_binding'].startswith('ADVANCED ENGINEERING MODE')


# ------------------------------------------------------------------------------------------------ S1-2 export / metadata
def test_export_csv_and_metadata_carry_model_mode_estimator_and_ground_truth_flag():
    p, rec = _user_project()
    meta = _adv_metadata({'az': CAND_AXIS, 'el': CAND_AXIS}, estimator={'kind': 'GROUND_TRUTH_DIAGNOSTIC'}, config_ratio=(5., 5.))
    rows = _rows(n=50, ratio=(5., 5.), advanced=True, gt=True)
    spec = ex.scenario_spec('MODERATE', 6., 45., None, .1)
    with tempfile.TemporaryDirectory() as d:
        path = Path(d)/'x.csv'
        ex.export_rows(path, rows, p, spec, run_metadata=meta)
        table = list(csv.reader(path.open(encoding='utf-8')))
    head, last = table[0], table[-1]
    assert head == ex.EXPORT_COLUMNS + rc.EXPORT_EXTRA_COLUMNS
    row = dict(zip(head, last))
    assert row['model_mode'] == MODEL_MODE and row['estimator_kind'] == 'GROUND_TRUTH_DIAGNOSTIC'
    assert row['estimator_is_ground_truth_diagnostic'] == '1' and row['estimator_diagnostic_label'] == 'DIAGNOSTIC ONLY — NOT A SENSOR'
    assert float(row['az_torque_available_Nm']) == pytest.approx(_expected_available(KBMS, PLE5, 5.))      # the drive that ran
    m = ex.metadata(spec, p, rec, 1.25, .25, run_metadata=meta)
    assert m['model_mode'] == MODEL_MODE and m['estimator_kind'] == 'GROUND_TRUTH_DIAGNOSTIC' and m['estimator_is_ground_truth_diagnostic'] is True
    assert m['estimator_diagnostic_label'] == 'DIAGNOSTIC ONLY — NOT A SENSOR'
    assert 'NOT dynamically bound' not in m['rotor_inertia_binding']
    assert m['az_motor']['id'] == KBMS and m['az_gearbox']['id'] == PLE5 and m['design_record_drive']['az_motor']['id'] == FIXTURE
    json.dumps(m, default=str)
    bad = _adv_metadata({'az': CAND_AXIS, 'el': CAND_AXIS}, config_ratio=(10., 5.))
    with tempfile.TemporaryDirectory() as d, pytest.raises(rc.AdvancedRunRefused):
        ex.export_rows(Path(d)/'y.csv', rows, p, spec, run_metadata=bad)
    with pytest.raises(rc.AdvancedRunRefused):
        ex.metadata(spec, p, rec, 1.25, .25, run_metadata=bad)


def test_historical_export_without_run_metadata_is_unchanged_and_with_it_is_labelled_historical():
    p, rec = _user_project()
    spec = ex.scenario_spec('MODERATE', 6., 45., None, .1)
    legacy = ex.metadata(spec, p, rec, 1.25, .25)
    assert 'model_mode' not in legacy and 'NOT dynamically bound' in legacy['rotor_inertia_binding']
    labelled = ex.metadata(spec, p, rec, 1.25, .25, run_metadata={})
    assert labelled['model_mode'] == 'HISTORICAL' and labelled['estimator_is_ground_truth_diagnostic'] is False
    assert labelled['scenario_id'] == legacy['scenario_id'] and 'NOT dynamically bound' in labelled['rotor_inertia_binding']
    with tempfile.TemporaryDirectory() as d:
        ex.export_rows(Path(d)/'a.csv', _rows(n=5), p, spec)
        assert next(csv.reader((Path(d)/'a.csv').open(encoding='utf-8'))) == ex.EXPORT_COLUMNS


# ------------------------------------------------------------------------------------------------ S2 labels
def test_fixture_damping_note_reads_both_values():
    from marine_sat_sim.advanced.motor_models import fixture_motor_values
    from marine_sat_sim.drive_design.products import BASELINE_MOTOR
    note = rc.damping_note()
    assert f"B = {BASELINE_MOTOR.role_override()['B']:g} N m s" in note and f"B = {fixture_motor_values()['B']['value']:g} N m s" in note
    assert rc.uses_fixture_motor(dict(az_motor=FIXTURE, el_motor=KBMS)) and not rc.uses_fixture_motor(dict(az_motor=KBMS, el_motor=KBMS))
    from marine_sat_sim.gui import advanced as ga
    text = '\n'.join(ga.resolve_summary({'az': {'motor': {'record_id': 'fixture'}}})['lines'])
    assert 'FIXTURE MOTOR DAMPING' in text


def test_met_rule_is_labelled_in_the_verdict():
    p, rec = _user_project()
    v = ex.evaluate_run(_rows(err=lambda t: .1), p, rec, 1.25, pointing_requirement_deg=.25)['verdict']
    assert v['met'] is True and 'EVERY sample (100 %)' in v['met_rule'] and '99 %' in v['met_rule']


def test_thermal_flag_has_a_proxy_label_and_attachment_is_labelled_assumed():
    from marine_sat_sim.advanced import runner
    from marine_sat_sim.gui import advanced as ga
    assert ga.THERMAL_PROXY_LABEL == runner.THERMAL_PROXY_LABEL and 'no thermal model' in runner.THERMAL_PROXY_LABEL
    from marine_sat_sim.drive_design import mechanical_fit as mf
    rec = da.design_record(KBMS, KBMS, PLE5, 1.0, None)
    assert rec['mechanical_fit']['az']['semantically_attached_source'] == mf.ATTACHMENT_ASSUMED
    assert 'unreachable by construction' in rec['mechanical_fit']['az']['verified_reachability']
    motors, gears = catalogue()
    assert mf.assess(motors[KBMS], gears[PLE5])['semantically_attached_source'] == 'not evaluated'


# ------------------------------------------------------------------------------------------------ S1-1 study attribution
def _studies():
    if str(EXAMPLES) not in sys.path:
        sys.path.insert(0, str(EXAMPLES))
    import phase2_studies
    return phase2_studies


def _fake(rms, f=.6, cmd=.2, act=.2):
    return dict(ok=True, pointing_deg=dict(rms=rms, p95=rms, max=rms), in_requirement_fraction=f, saturation_fraction_after_settle=0.,
                drive_evaluation={a: dict(result='PASS', torque_margin=2., peak_margin=2., current_margin=2., speed_margin=2.) for a in ('az', 'el')},
                axes={a: dict(disturbance_peak_Nm=1., available_continuous_Nm=10., current_limit_fraction=0., voltage_saturated_fraction=0.,
                              speed_limit_fraction=0.) for a in ('az', 'el')},
                command_error_deg=dict(rms=cmd, max=cmd), actuator_error_deg=dict(rms=act), truth_command_min_margin_deg=dict(az=80., el=20.),
                command_az_wraps=dict(count=0), limit_event_count=0, lock_lost=False, nonfinite_channels=[])


def test_single_run_attribution_needs_a_dominant_component():
    ps = _studies()
    assert ps.single_run_attribution(.222, .235) == ps.JOINT_SINGLE                     # the master case (6 % difference)
    assert ps.single_run_attribution(7.3, .23) == 'ESTIMATOR' and ps.single_run_attribution(.02, .06) == 'TRACKING'
    assert ps.verdict(_fake(.42, cmd=.222, act=.235))[1] == ps.JOINT_SINGLE


def test_counterfactual_attribution_reports_joint_when_both_deltas_are_material():
    ps = _studies()
    base, est, ctrl, both = _fake(.422), _fake(.240), _fake(.330), _fake(.137, f=.93)
    att = ps.counterfactual_attribution(base, est, ctrl, both)
    assert att['category'] == ps.JOINT_CF and att['estimator_material'] and att['controller_material']
    assert att['delta_estimator'] == pytest.approx((.422 - .240)/.422) and att['both_verdict'] == 'MARGINAL'
    assert att['requirement_met_with_both_removed'] is False
    only_est = ps.counterfactual_attribution(base, est, _fake(.41), both)
    assert only_est['category'] == 'ESTIMATOR'
    none = ps.counterfactual_attribution(base, _fake(.41), _fake(.40), both)
    assert none['category'].startswith('UNATTRIBUTED')
    assert ps.counterfactual_attribution(base, None, ctrl, both)['category'] == 'NOT RUN'

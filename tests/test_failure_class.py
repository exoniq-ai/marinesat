"""U8b failure classes (outputs/master_completion/DESIGN.md §4; G-010, G-011).

Pure: every class from its own evidence, the gate order, the majority rule and its tie order, insufficient evidence, the IDEAL_UPPER_BOUND
partner API on synthetic records. Violating runs: a real short ADVANCED run over its speed rating and doctored recorded rows (speed exceeded,
kinematically unreachable) through the real verdict, HUD, strip, FIND SUITABLE DRIVE and export paths never read MET. Qt offscreen; no window opens."""
import csv
import json
import subprocess
import sys
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import pytest

from marine_sat_sim.application import failure_class as fc
from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application import run_verdict as rv
from marine_sat_sim.drive_design.experiment import tracking_verdict
from test_redteam1_a import do_run, host_with_panel, manifest, project_of, qt, recorded      # noqa: F401 (qt is a fixture)

ROOT = Path(__file__).resolve().parents[1]
DT, SETTLE, REQ = .01, .3, .25
SERVO_ADV, SERVO_HIST = fc.servo_next('ADVANCED'), fc.servo_next('HISTORICAL')     # the step that separates a servo loss now (registry state)


def rows_with(n=100, error=1., **columns):
    """n samples at t = i*DT; error and every column: a value or a function of (i, t)."""
    def value(v, i, t):
        return v(i, t) if callable(v) else v
    return [dict(time_s=i*DT, pointing_error_deg=float(value(error, i, i*DT)), **{k: value(v, i, i*DT) for k, v in columns.items()}) for i in range(n)]


def at(index, on=True, off=False):
    return lambda i, t: on if i == index else off


def window_count(rows):
    return int(sum(r['time_s'] >= SETTLE for r in rows))


# ================================================================ names and texts
def test_the_package_class_names_exist_with_a_next_step_and_a_drive_cause():
    required = ('CONTROL-LIMITED', 'ESTIMATOR-LIMITED', 'CONTINUOUS-TORQUE-LIMITED', 'PEAK-TORQUE-LIMITED', 'CURRENT-LIMITED', 'SPEED-LIMITED',
                'TRAVEL-LIMITED', 'KINEMATICALLY UNREACHABLE', 'NUMERICALLY LIMITED', 'MODEL-VALIDITY LIMITED', 'VOLTAGE-LIMITED',
                'UNKNOWN / INSUFFICIENT EVIDENCE', 'SERVO ERROR — CAUSE NOT SEPARATED')
    assert set(required) <= set(fc.CLASSES)
    assert set(fc.NEXT) == set(fc.DRIVE_CAUSE) == set(fc.CLASSES)
    assert fc.GATE_ORDER == (fc.NUMERIC, fc.MODEL_VALIDITY, fc.KINEMATIC, fc.SPEED, fc.CONT_TORQUE)
    assert fc.MAJORITY_ORDER[:5] == (fc.TRAVEL, fc.PEAK_TORQUE, fc.CURRENT, fc.VOLTAGE, fc.ESTIMATOR)
    assert (fc.FIND_DRIVE, fc.REVIEW_ESTIMATOR, fc.REVIEW_VISIBILITY, fc.ANALYSE_RUN) == (rv.FIND_DRIVE, rv.REVIEW_ESTIMATOR, rv.REVIEW_VISIBILITY, rv.ANALYSE_RUN)
    assert fc.NEXT[fc.SERVO_NOT_SEPARATED] == 'RUN IDEAL UPPER BOUND' and fc.NEXT[fc.CONTROL] == 'REVIEW CONTROLLER' and fc.NEXT[fc.ACTUATOR_AUTHORITY] == rv.FIND_DRIVE
    assert {name for name, cause in fc.DRIVE_CAUSE.items() if cause is False} >= {fc.CONTROL, fc.ESTIMATOR, fc.KINEMATIC, fc.NUMERIC, fc.MODEL_VALIDITY}


def test_module_is_qt_free():
    code = 'import sys; import marine_sat_sim.application.failure_class; sys.exit("PySide6" in sys.modules)'
    assert subprocess.run([sys.executable, '-X', 'utf8', '-c', code], cwd=ROOT).returncode == 0


# ================================================================ gates
def all_gates():
    return rows_with(error=.1, nan_column=lambda i, t: float('nan') if i == 50 else 0., wind_speed_mps=lambda i, t: 45. if i == 55 else 10.,
                     az_kinematic_unreachable=lambda i, t: 1. if i == 60 else 0., az_command_valid=1., az_speed_exceeded=at(70),
                     el_thermal_exceeded=at(80))


def test_gates_come_in_the_design_order_and_each_one_alone_is_found():
    rows = all_gates()
    assert [g['name'] for g in fc.gates(rows, SETTLE)] == list(fc.GATE_ORDER)
    drop = dict(nan_column=0., wind_speed_mps=10., az_kinematic_unreachable=0., az_speed_exceeded=False, el_thermal_exceeded=False)
    for name, (key, clean) in zip(fc.GATE_ORDER, drop.items()):
        assert fc.gate(rows, SETTLE)['name'] == name
        rows = [dict(r, **{key: clean}) for r in rows]
    assert fc.gate(rows, SETTLE) is None


def test_one_window_sample_suffices_and_the_start_up_window_does_not_count():
    found = fc.gate(rows_with(error=.1, az_speed_exceeded=at(50)), SETTLE)
    assert found['name'] == fc.SPEED and found['kind'] == fc.GATE and found['verdict'] == fc.NOT_MET and found['axis'] == 'az'
    item = found['evidence'][0]
    assert item['column'] == 'az_speed_exceeded' and item['samples'] == 1 and item['of'] == 70 and item['scope'] == 'window' and item['fraction'] == pytest.approx(1/70)
    assert fc.gate(rows_with(error=.1, az_speed_exceeded=at(10)), SETTLE) is None          # t = 0.1 s < SETTLE


def test_a_held_kinematic_flag_of_a_tick_without_command_is_no_evidence():
    held = rows_with(error=.1, el_kinematic_unreachable=1., el_command_valid=0.)
    assert fc.gate(held, SETTLE) is None
    ran = rows_with(error=.1, el_kinematic_unreachable=lambda i, t: 1. if i > 90 else 0., el_command_valid=1.)
    assert fc.gate(ran, SETTLE)['evidence'][0]['samples'] == 9
    assert fc.gate(rows_with(error=.1, el_kinematic_unreachable=at(90, 1., 0.)), SETTLE)['name'] == fc.KINEMATIC     # no validity column: the flag itself


def test_numeric_gate_from_rows_mpc_and_manifest():
    nan = fc.gate(rows_with(error=.1, az_current_A=lambda i, t: float('inf') if i == 40 else 1.), SETTLE)
    assert nan['name'] == fc.NUMERIC and nan['verdict'] == fc.NOT_EVALUATED and nan['evidence'][0]['column'] == 'az_current_A'
    mpc = fc.gate(rows_with(error=.1, az_lab_mpc_unsolved=at(40, 1., 0.)), SETTLE)
    assert mpc['name'] == fc.NUMERIC and mpc['evidence'][0]['column'] == 'az_lab_mpc_unsolved' and mpc['next_step'] == fc.REVIEW_NUMERICS
    invalid = fc.gate((), SETTLE, 'NUMERICALLY INVALID UNDER HISTORICAL SOLVER (AZ dt/τe 9.58)', rv.EVALUATE_ADVANCED)
    assert invalid['name'] == fc.NUMERIC and invalid['next_step'] == rv.EVALUATE_ADVANCED and invalid['reason'].startswith('NUMERICALLY INVALID')


@pytest.mark.parametrize('speed, refused', [(20., False), (41.2, False), (45., True), (56.6, True), (60., True)])
def test_model_validity_is_the_wind_class_of_the_mean_speed(speed, refused):
    rows = rows_with(error=.1, wind_speed_mps=5., wind_mean_speed_mps=speed)       # the gust model's mean speed takes precedence
    found = fc.gate(rows, SETTLE)
    assert (found is not None and found['name'] == fc.MODEL_VALIDITY and found['verdict'] == fc.NOT_EVALUATED) is refused
    if refused:
        assert found['evidence'][0]['column'] == 'wind_mean_speed_mps' and 'not MarineSat evidence' in found['evidence'][0]['threshold']


def test_continuous_torque_says_thermal_proxy_everywhere():
    found = fc.gate(rows_with(error=.1, el_thermal_exceeded=lambda i, t: i > 50), SETTLE)
    assert found['name'] == fc.CONT_TORQUE and found['label'] == fc.THERMAL_PROXY and 'THERMAL PROXY' in found['display']
    assert 'THERMAL PROXY' in found['reason'] and 'THERMAL PROXY' in found['evidence'][0]['threshold']
    assert 'THERMAL PROXY' in fc.line(found) and any('THERMAL PROXY' in line for line in fc.detail_lines(found))


# ================================================================ majority classes
FLAGS = {fc.TRAVEL: dict(az_limit_hit=True), fc.PEAK_TORQUE: dict(el_motor_torque_command_Nm=2., controller_el_command_Nm=5.),
         fc.CURRENT: dict(az_current_limit_active=True), fc.VOLTAGE: dict(el_voltage_saturated=True),
         fc.ESTIMATOR: dict(attitude_command_error_deg=1., estimator_columns_valid=1.), fc.VISIBILITY: dict(satellite_visible=False)}


@pytest.mark.parametrize('name', list(FLAGS))
def test_each_majority_class_from_its_own_column(name):
    found = fc.classify(rows_with(**FLAGS[name]), REQ, SETTLE)
    assert found['name'] == name and found['kind'] == fc.MAJORITY and found['exceeding_samples'] == 70
    assert found['evidence'] and all(e['samples'] == 70 and e['scope'] == 'exceeding' for e in found['evidence'])
    assert found['next_step'] == fc.NEXT[name]


def test_majority_ties_follow_the_design_order():
    columns = {k: v for flags in FLAGS.values() for k, v in flags.items()}
    order = []
    for name, flags in FLAGS.items():
        order.append(fc.classify(rows_with(**columns), REQ, SETTLE)['name'])
        columns.update({k: (False if isinstance(v, bool) and k != 'satellite_visible' else True if k == 'satellite_visible' else 0.) for k, v in flags.items()})
    assert order == list(fc.MAJORITY_ORDER)


def test_a_majority_needs_at_least_the_unexplained_samples():
    minority = fc.classify(rows_with(az_current_limit_active=lambda i, t: i % 10 < 4), REQ, SETTLE)     # 28 of 70 flagged, 42 unexplained
    assert minority['name'] == fc.UNKNOWN and minority['counts'][fc.CURRENT] == 28 and minority['unexplained'] == 42
    half = fc.classify(rows_with(az_current_limit_active=lambda i, t: i % 2 == 0), REQ, SETTLE)        # 35 = 35
    assert half['name'] == fc.CURRENT


def test_more_flagged_samples_beat_the_tie_order():
    rows = rows_with(az_limit_hit=lambda i, t: i > 90, az_current_limit_active=lambda i, t: i > 40)
    assert fc.classify(rows, REQ, SETTLE)['name'] == fc.CURRENT


def test_peak_torque_without_the_controller_column_needs_t_peak():
    rows = rows_with(el_motor_torque_command_Nm=3.)
    blind = fc.classify(rows, REQ, SETTLE)
    assert blind['name'] == fc.UNKNOWN and any(fc.PEAK_TORQUE in text for text in blind['not_evaluable'])
    assert fc.classify(rows, REQ, SETTLE, t_peak=dict(el=3.))['name'] == fc.PEAK_TORQUE
    assert fc.classify(rows_with(el_motor_torque_command_Nm=2., controller_el_command_Nm=2.), REQ, SETTLE)['name'] != fc.PEAK_TORQUE      # not clipped


def test_the_estimator_class_reads_only_valid_estimator_samples():
    assert fc.classify(rows_with(attitude_command_error_deg=1., estimator_columns_valid=0.), REQ, SETTLE)['name'] == fc.UNKNOWN
    assert fc.classify(rows_with(attitude_command_error_deg=.1, estimator_columns_valid=1.), REQ, SETTLE)['name'] == fc.UNKNOWN


# ================================================================ no majority: error source and partner
def split(dominant):
    return dict(dominant=dominant, exceeding=dict(samples=70, command_rms_deg=1. if dominant == 'command' else .1, servo_rms_deg=1. if dominant == 'servo' else .1))


def test_command_error_is_the_estimator_and_never_on_a_ground_truth_run():
    found = fc.classify(rows_with(), REQ, SETTLE, decomposition=split('command'))
    assert found['name'] == fc.ESTIMATOR and found['kind'] == fc.SOURCE and found['drive_cause'] is False and 'command' in found['evidence'][0]['threshold']
    assert fc.classify(rows_with(), REQ, SETTLE, decomposition=split('command'), ground_truth=True)['name'] == fc.UNKNOWN


def test_servo_error_without_an_ideal_run_is_not_separated():
    found = fc.classify(rows_with(), REQ, SETTLE, decomposition=split('servo'), manifest=lab_manifest())
    assert found['name'] == fc.SERVO_NOT_SEPARATED and found['next_step'] == SERVO_ADV and found['drive_cause'] is None
    assert 'no IDEAL_UPPER_BOUND run' in found['partner'] and fc.drive_note(found).startswith('THE DRIVE IS NOT SHOWN TO BE THE CAUSE')


def test_missing_columns_are_unknown_never_a_guess():
    found = fc.classify(rows_with(), REQ, SETTLE)
    assert found['name'] == fc.UNKNOWN and found['next_step'] == rv.ANALYSE_RUN and found['drive_cause'] is None
    assert 'not recorded' in found['reason'] and len(found['not_evaluable']) >= 4
    assert fc.classify(rows_with(), REQ, SETTLE, decomposition=dict(dominant=None, exceeding=None))['name'] == fc.UNKNOWN


def test_nothing_to_classify_without_a_gate_or_an_exceeding_sample():
    assert fc.classify(rows_with(error=.1, az_current_limit_active=True), REQ, SETTLE) is None
    assert fc.classify(rows_with(error=lambda i, t: 5. if t < SETTLE else .1), REQ, SETTLE) is None        # start-up only
    assert fc.classify(rows_with(), None, SETTLE) is None


def test_a_class_record_is_strict_json():
    for found in (fc.gate(all_gates(), SETTLE), fc.classify(rows_with(**FLAGS[fc.PEAK_TORQUE]), REQ, SETTLE),
                  fc.classify(rows_with(), REQ, SETTLE, decomposition=split('servo'), manifest=lab_manifest())):
        json.dumps(found, allow_nan=False)


def test_the_drive_note_names_why_the_drive_is_not_the_cause():
    assert fc.drive_note(dict(name=fc.SPEED, drive_cause=True)) is None
    for name in (fc.CONTROL, fc.ESTIMATOR, fc.KINEMATIC, fc.NUMERIC, fc.MODEL_VALIDITY):
        assert fc.drive_note(dict(name=name, drive_cause=fc.DRIVE_CAUSE[name])).startswith('THE DRIVE IS NOT THE CAUSE')


# ---------------------------------------------------------------- IDEAL_UPPER_BOUND partner (synthetic records: the family is not installed yet)
def lab_spec(family='PASSTHROUGH_PID', estimator=None):
    law = dict(kind='LAB', law=dict(family=family))
    return dict(az=dict(controller=law), el=dict(controller=law), **({'estimator': dict(kind=estimator)} if estimator else {}))


def lab_manifest(requirement=REQ):
    project = project_of(requirement)
    project.display = dict(project.display, advanced_mode=dict(mode='ADVANCED', spec=lab_spec()))
    return rm.build(project).to_dict()


def ideal_record(main, status, run_id='IDEAL-1', mutate=None, family='IDEAL_UPPER_BOUND', estimator='GROUND_TRUTH_DIAGNOSTIC', state='COMPLETED'):
    """What a sealed IDEAL_UPPER_BOUND run record will look like once Controller Lab U5 installs the family: the main manifest with the controller
    law and the estimator changed, its own manifest_id, a run block and a sealed result."""
    data = deepcopy(main)
    for axis in ('az', 'el'):
        data['advanced_spec'][axis]['controller']['law'] = dict(data['advanced_spec'][axis]['controller']['law'], family=family)
    data['advanced_spec']['estimator'] = dict(kind=estimator, tau_s=5.)
    if mutate:
        mutate(data)
    data['manifest_id'] = rm._manifest_id(data)
    data['run'] = dict(run_id=run_id, status=state)
    return rm.seal_result(dict(data, result=dict(status=status, requirement_label='0.25°')))


def test_controller_and_estimator_are_the_only_fields_a_partner_may_change():
    main = lab_manifest(); ideal = ideal_record(main, rv.MET)
    assert fc.is_lab_run(main) and not fc.is_ideal_upper_bound(main) and fc.is_ideal_upper_bound(ideal)
    assert fc.partner_identity(main) == fc.partner_identity(ideal) and fc.partner_problem(main, ideal) is None
    assert fc.seeds(main) == fc.seeds(ideal) and fc.seeds(main)['sea'] is not None


@pytest.mark.parametrize('status, name, step', [(rv.MET, fc.CONTROL, fc.REVIEW_CONTROLLER), (rv.NOT_MET, fc.ACTUATOR_AUTHORITY, rv.FIND_DRIVE)])
def test_the_ideal_partner_separates_control_from_actuator_authority(status, name, step):
    main = lab_manifest()
    found = fc.classify(rows_with(), REQ, SETTLE, decomposition=split('servo'), manifest=main,
                        partners=[ideal_record(main, rv.NOT_EVALUATED, 'OTHER'), ideal_record(main, status)])
    assert found['name'] == name and found['kind'] == fc.PARTNER and found['next_step'] == step and found['partner_run_id'] == 'IDEAL-1'
    assert fc.DIAGNOSTIC_ONLY in found['partner'] and status in found['partner']


def _set(path, value):
    def mutate(data):
        block = data
        for key in path[:-1]:
            block = block[key]
        block[path[-1]] = value
    return mutate


@pytest.mark.parametrize('label, kwargs, problem', [
    ('sea seed', dict(mutate=_set(('environment', 'sea', 'seed'), 999)), 'seeds differ'),
    ('wind', dict(mutate=_set(('environment', 'wind', 'speed_m_s'), 33.)), 'environment differs'),
    ('requirement', dict(mutate=_set(('requirement', 'deg'), .5)), 'requirement differs'),
    ('drive', dict(mutate=_set(('drive', 'az_motor'), 'another.motor')), 'drive differs'),
    ('axis hardware', dict(mutate=_set(('advanced_spec', 'az', 'encoder'), dict(counts=dict(value=1024)))), 'advanced_spec differs'),
    ('family', dict(family='PASSTHROUGH_PID'), 'not an IDEAL_UPPER_BOUND run'),
    ('estimator', dict(estimator='AIDED_CF'), 'not an IDEAL_UPPER_BOUND run'),
    ('stopped', dict(state='STOPPED'), 'run not completed')])
def test_a_record_that_is_not_the_partner_is_named_and_not_used(label, kwargs, problem):
    main = lab_manifest()
    found = fc.classify(rows_with(), REQ, SETTLE, decomposition=split('servo'), manifest=main, partners=[ideal_record(main, rv.MET, **kwargs)])
    assert found['name'] == fc.SERVO_NOT_SEPARATED and problem in found['partner'], label


def test_an_unsealed_or_edited_partner_record_vouches_for_nothing():
    main = lab_manifest()
    unsealed = ideal_record(main, rv.MET); unsealed.pop('result_hash')
    forged = ideal_record(main, rv.NOT_MET); forged['result']['status'] = rv.MET
    edited = ideal_record(main, rv.MET); edited['advanced_spec']['estimator']['tau_s'] = 9.     # hashed, outside the partner identity
    _, result, problems = fc.find_partner(main, [unsealed, forged, edited])
    assert result is None and 'result not sealed' in problems[0] and 'result not sealed' in problems[1] and 'vouch' in problems[2]


def test_no_recorded_sea_seed_shows_no_same_seed():
    main = lab_manifest(); main['environment']['sea']['seed'] = None
    assert 'seed not recorded' in fc.partner_problem(main, ideal_record(main, rv.MET))


# ================================================================ run_verdict wiring
@pytest.mark.parametrize('speed, requirement', [(14, .25), (14, 2.), (15, .25), (20, .25), (14, 5.)])
def test_historical_results_carry_no_class_and_keep_their_next_step(speed, requirement):
    result = rv.evaluate(recorded(speed), manifest(requirement))
    assert 'failure_class' not in result and rv.shown_next_step(result) == result['next_step'] and 'CLASS ' not in rv.result_line(result)


def test_a_lab_run_names_its_class_and_find_is_not_shown_for_an_unseparated_servo_error():
    """14 m/s, 2°: no flag explains the exceeding samples, servo error dominates them (tests/test_redteam1_a.py RT1-14)."""
    result = rv.evaluate(recorded(14), lab_manifest(2.))
    assert result['status'] == rv.NOT_MET and result['next_step'] == rv.FIND_DRIVE and result['primary_reason'].startswith('SERVO ERROR')   # fixed text stays
    found = result['failure_class']
    assert found['name'] == fc.SERVO_NOT_SEPARATED and rv.shown_next_step(result) == SERVO_ADV
    line = rv.result_line(result)
    assert f'CLASS {fc.SERVO_NOT_SEPARATED}' in line and line.endswith(f'NEXT: {SERVO_ADV}') and rv.FIND_DRIVE not in line
    assert f'FAILURE CLASS: {fc.SERVO_NOT_SEPARATED}' in rv.detail_text(result)
    main = lab_manifest(2.)
    with_partner = rv.evaluate(recorded(14), main, dict(partners=[ideal_record(main, rv.MET)]))
    assert with_partner['failure_class']['name'] == fc.CONTROL and rv.shown_next_step(with_partner) == fc.REVIEW_CONTROLLER
    authority = rv.evaluate(recorded(14), main, dict(partners=[ideal_record(main, rv.NOT_MET)]))
    assert authority['failure_class']['name'] == fc.ACTUATOR_AUTHORITY and rv.shown_next_step(authority) == rv.FIND_DRIVE


def test_a_lab_run_lost_to_the_current_limit_is_current_limited_and_keeps_find():
    result = rv.evaluate(recorded(15), lab_manifest())          # the verdict's own primary limit is the current limit on these samples
    assert result['failure_class']['name'] == fc.CURRENT and result['failure_class']['counts'][fc.CURRENT] == 186
    assert rv.shown_next_step(result) == result['next_step'] == rv.FIND_DRIVE


def test_a_lab_run_that_met_carries_no_class():
    result = rv.evaluate(recorded(14), lab_manifest(5.))
    assert result['status'] == rv.MET and 'failure_class' not in result


def test_a_lab_run_with_a_command_error_keeps_the_estimator_step():
    result = rv.evaluate(recorded(14), lab_manifest(.25))
    assert result['failure_class']['name'] == fc.ESTIMATOR and rv.shown_next_step(result) == result['next_step'] == rv.REVIEW_ESTIMATOR


def test_model_validity_and_numerics_read_not_evaluated_on_every_line():
    rows = [dict(r, wind_speed_mps=45.) for r in recorded(14)]
    result = rv.evaluate(rows, manifest(5.))
    assert result['status'] == rv.NOT_EVALUATED and result['failure_class']['name'] == fc.MODEL_VALIDITY and result['next_step'] == fc.REVIEW_VALIDITY
    assert rv.result_line(result).startswith('RESULT: NOT EVALUATED — MODEL-VALIDITY LIMITED') and ' MET' not in rv.result_line(result)
    merged = rv.merged_verdict(tracking_verdict(rows, {}, 5.), result)
    assert merged['met'] is None and merged['headline'].startswith('TRACKING REQUIREMENT NOT EVALUATED — MODEL-VALIDITY LIMITED')
    invalid = [dict(r, el_motor_current_A=float('nan') if i == 100 else 0.) for i, r in enumerate(recorded(14))]
    assert rv.evaluate(invalid, manifest(5.))['failure_class']['name'] == fc.NUMERIC


def test_a_violation_inside_a_partial_run_is_not_met():
    rows = [dict(r, az_speed_exceeded=r['time_s'] > 1.) for r in recorded(14)]
    result = rv.evaluate(rows, manifest(5.), dict(run_state='STOPPED'))
    assert result['status'] == rv.NOT_MET and result['failure_class']['name'] == fc.SPEED


# ================================================================ violating runs never read MET (G-010)
RE40 = 'manufacturer.maxon.148877'


def test_a_real_advanced_run_over_its_speed_rating_never_reads_met():
    from marine_sat_sim.drive_design import experiment as ex
    from marine_sat_sim.advanced.runner import run_spec_advanced
    axis = dict(motor=dict(record_id=RE40, overrides=dict(speed_max=dict(value=.02, reason='TEST INPUT: a rating the run exceeds in its window'))))
    rows, _, _ = run_spec_advanced(ex.scenario_spec('MODERATE', 6., 45., None, .6), None, dict(az=axis))
    assert any(r['az_speed_exceeded'] for r in rows if r['time_s'] >= SETTLE) and isinstance(rows[-1]['az_speed_exceeded'], bool)
    record = rm.build(project_of(30.)).to_dict()
    record['environment'] = dict(record['environment'], duration_s=.6, sea=dict(record['environment']['sea'], tp_s=None))      # no Tp: the settle rule alone
    assert tracking_verdict(rows, {}, 30.)['met'] is True                                                          # the samples alone would read MET
    result = rv.evaluate(rows, record, dict(run_state='COMPLETED'))
    assert result['status'] == rv.NOT_MET and result['failure_class']['name'] == fc.SPEED and result['fraction_within'] == 1.
    assert result['failure_class']['evidence'][0]['column'] == 'az_speed_exceeded' and result['next_step'] == rv.FIND_DRIVE
    line = rv.result_line(result)
    assert 'REQUIREMENT 30° NOT MET' in line and 'REQUIREMENT 30° MET' not in line and 'MET REFUSED' in line
    merged = rv.merged_verdict(tracking_verdict(rows, {}, 30.), result)
    assert merged['met'] is False and merged['headline'].startswith('TRACKING REQUIREMENT NOT MET — SPEED-LIMITED')


def violating(rows, kind):
    if kind == 'speed':
        return [dict(r, az_speed_exceeded=r['time_s'] > 1.) for r in rows]
    return [dict(r, el_kinematic_unreachable=1. if r['time_s'] > 1. else 0., el_command_valid=1.) for r in rows]


def write_rows(path, rows):
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)


def strip_host(qt, tmp_path, requirement=5.):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    host.project = project_of(requirement); panel.sync_from_project()
    views = []; host.viewport = SimpleNamespace(install_components=lambda project: None, set_run_view=views.append)
    strip = run_gate.ActiveConfigStrip(host); host.active_config_strip = strip; strip.resize(1300, 19)
    return host, panel, strip, views


def never_met(text):
    return 'REQUIREMENT 5° MET' not in text and 'TRACKING REQUIREMENT MET' not in text and 'RUN VERIFIED: REQUIREMENT' not in text


@pytest.mark.parametrize('kind, name, step', [('speed', fc.SPEED, rv.FIND_DRIVE), ('kinematic', fc.KINEMATIC, fc.REVIEW_REACH)])
def test_a_violating_run_never_reads_met_on_hud_strip_find_and_export(qt, tmp_path, kind, name, step):
    from marine_sat_sim.gui import run_gate
    assert rv.evaluate(recorded(14), manifest(5.))['status'] == rv.MET                     # the same samples without the flag
    host, panel, strip, views = strip_host(qt, tmp_path)
    rows = violating(recorded(14), kind)
    folder = do_run(host, tmp_path, rows); write_rows(folder/'results.csv', rows); strip.refresh()
    result = host.active_run.result
    assert result['status'] == rv.NOT_MET and result['failure_class']['name'] == name and result['next_step'] == step
    # HUD
    view = views[-1]
    assert view['status'] == rv.NOT_MET and view['result'].startswith('RUN RESULT: REQUIREMENT 5° NOT MET') and never_met(view['result'])
    assert view['colour'] != run_gate.RESULT_COLOUR[rv.MET] and view['drive_note'].startswith('NOT RUN VERIFIED')
    # strip
    assert strip.result.full_text.startswith('RESULT: REQUIREMENT 5° NOT MET') and name in strip.result.full_text
    assert f'FAILURE CLASS: {name}' in strip.result.toolTip() and strip.next.text() == f'NEXT: {step}' and never_met(strip.result.toolTip())
    assert all(never_met(text) for _, text in host.messages)
    # FIND SUITABLE DRIVE: the real entry, then once more on a demand the library can meet (the recorded fixtures are thinned)
    from test_master_drive_design_gui import DEMAND
    boxes = panel._box_ids()
    panel.find_drive(); strip.refresh()
    verdict = panel.last_eval['verdict']
    assert verdict['met'] is False and verdict['headline'].startswith('TRACKING REQUIREMENT NOT MET')
    assert never_met(panel.budget.toPlainText()) and 'TRACKING REQUIREMENT NOT MET' in panel.budget.toPlainText() and f'FAILURE CLASS: {name}' in panel.budget.toPlainText()
    panel.demands[:] = [DEMAND]; panel._find_drive(); strip.refresh()
    assert panel.best_set and never_met(panel.per_axis_label.text()) and all(never_met(text) for _, text in host.messages)
    find = host.messages[-1][1]
    assert find.startswith('FIND SUITABLE DRIVE')
    if kind == 'kinematic':           # the drive is not the cause: ranked, nothing selected, NEXT stays the class's step
        assert 'THE DRIVE IS NOT THE CAUSE (KINEMATICALLY UNREACHABLE)' in find and 'NOTHING SELECTED' in find and panel._box_ids() == boxes
        assert strip.model['next_step'] == fc.REVIEW_REACH and not panel.pending_edits()
    else:                             # a drive is the remedy: FIND selects as before and names the run's class
        assert 'THE DRIVE IS NOT THE CAUSE' not in find and 'SPEED-LIMITED' in find and panel.pending_edits()
    # export: experiment metadata and the .result.md
    meta = json.loads((panel.export()/'experiment_metadata.json').read_text(encoding='utf-8'))
    assert meta['run_result']['status'] == rv.NOT_MET and meta['run_result']['failure_class']['name'] == name and meta['tracking_verdict']['met'] is False
    report = run_gate.write_result_report(folder).read_text(encoding='utf-8')
    assert 'REQUIREMENT 5° NOT MET' in report and f'FAILURE CLASS: {fc.display_name(name)}' in report and never_met(report)


def test_a_met_sealed_before_the_gates_reads_not_met_on_replay_and_report(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel, strip, views = strip_host(qt, tmp_path)
    folder = do_run(host, tmp_path, recorded(14))                       # sealed MET: the result an older rule wrote for these samples
    record = json.loads(run_gate.sidecar_path(folder, folder.name).read_text(encoding='utf-8'))
    assert rm.verified_result(record)['status'] == rv.MET
    rows = violating(recorded(14), 'speed'); write_rows(folder/'results.csv', rows)
    report = run_gate.write_result_report(folder).read_text(encoding='utf-8')
    assert 'REQUIREMENT 5° NOT MET' in report and 'SEALED BEFORE THE FAILURE-CLASS RULE' in report and never_met(report)
    host.replay = SimpleNamespace(rows=run_gate.stored_rows(folder/'results.csv'), metadata={})
    run_gate.replay_loaded(host, folder/'results.csv', dict(run_id=folder.name))
    assert host.active_run.state == run_gate.REPLAY and host.active_run.result['status'] == rv.NOT_MET
    assert run_gate.hud_view(host.active_run)['result'].startswith('RUN RESULT: REQUIREMENT 5° NOT MET')
    assert rm.verified_result(host.active_run.manifest)['status'] == rv.MET          # the seal is kept, the claim is not
    assert rv.stored_result(record, rm.verified_result(record), [dict(r, az_speed_exceeded=False) for r in rows])['status'] == rv.MET


def test_stored_rows_read_nothing_from_a_file_that_is_no_table(tmp_path):
    from marine_sat_sim.gui import run_gate
    (tmp_path/'results.csv').write_text('x', encoding='utf-8')
    assert run_gate.stored_rows(tmp_path/'results.csv') is None and run_gate.stored_rows(tmp_path/'missing.csv') is None
    assert rv.gated_result(dict(status=rv.MET), None) == dict(status=rv.MET)


def test_next_opens_the_advanced_panel_for_a_class_step():
    from unittest.mock import MagicMock
    from marine_sat_sim.gui import run_gate
    for step in fc.LAB_NEXT_STEPS:
        dock = MagicMock()
        strip = SimpleNamespace(model=dict(next_step=step), main=SimpleNamespace(advanced_dock=dock))
        run_gate.ActiveConfigStrip.open_next(strip)
        dock.show.assert_called_once()


# ================================================================ display path: every run classified from its rows, stored result unchanged (G-011)
def advanced_manifest(requirement=REQ):
    """An ADVANCED run without a Lab law (every hook default)."""
    project = project_of(requirement)
    project.display = dict(project.display, advanced_mode=dict(mode='ADVANCED', spec={}))
    return rm.build(project).to_dict()


def ideal_of(main, status):
    data = deepcopy(main)
    for axis in ('az', 'el'):
        data['advanced_spec'][axis]['controller'] = dict(kind='LAB', law=dict(family='IDEAL_UPPER_BOUND', params={}, reference={}))
    data['advanced_spec']['estimator'] = dict(kind='GROUND_TRUTH_DIAGNOSTIC')
    data['manifest_id'] = rm._manifest_id(data)
    data['run'] = dict(run_id='IDEAL-2', status='COMPLETED')
    return rm.seal_result(dict(data, result=dict(status=status)))


def test_display_classifies_a_historical_servo_loss_and_leaves_the_stored_result_alone():
    rows, record = recorded(14), manifest(2.)
    stored = rv.evaluate(rows, record)
    assert 'failure_class' not in stored and stored['next_step'] == rv.FIND_DRIVE
    before = deepcopy(stored)
    shown = rv.display_result(stored, rows, record)
    assert stored == before and shown is not stored and shown['next_step'] == rv.FIND_DRIVE
    found = shown['failure_class']
    assert found['name'] == fc.SERVO_NOT_SEPARATED and found['derived'] == rv.DISPLAY_ONLY and rv.shown_next_step(shown) == SERVO_HIST
    line = rv.result_line(shown)
    assert line.endswith(f'NEXT: {SERVO_HIST}') and rv.FIND_DRIVE not in line and rv.DISPLAY_ONLY in rv.detail_text(shown)
    split = rv.display_result(stored, None, record)                                # no rows: the stored error split still names the servo loss
    assert split['failure_class']['name'] == fc.SERVO_NOT_SEPARATED and split['failure_class']['derived'] == rv.FROM_SPLIT and stored == before


@pytest.mark.parametrize('speed, requirement', [(15, .25), (20, .25), (20, 2.), (14, .25), (14, 5.)])
def test_display_keeps_an_actuator_majority_an_estimator_loss_and_a_met(speed, requirement):
    rows, record = recorded(speed), manifest(requirement)
    stored = rv.evaluate(rows, record)
    assert rv.display_result(stored, rows, record) is stored


@pytest.mark.parametrize('status, name, step', [(rv.MET, fc.CONTROL, fc.REVIEW_CONTROLLER), (rv.NOT_MET, fc.ACTUATOR_AUTHORITY, rv.FIND_DRIVE)])
def test_display_of_a_non_lab_advanced_run_uses_the_ideal_partner(status, name, step):
    rows, main = recorded(14), advanced_manifest(2.)
    stored = rv.evaluate(rows, main)
    assert 'failure_class' not in stored and rv.display_result(stored, rows, main)['failure_class']['name'] == fc.SERVO_NOT_SEPARATED
    shown = rv.display_result(stored, rows, main, partners=[ideal_of(main, status)])
    assert shown['failure_class']['name'] == name and rv.shown_next_step(shown) == step


def with_sensor_seeds(record, imu):
    out = deepcopy(record)
    out['run'] = dict(out.get('run') or dict(run_id='R', status='COMPLETED'),
                      inputs=dict(sensors=dict(seeds=dict(imu=imu, encoders=[102, 103], current_sensors=[104, 105]), run_seeds=None)))
    return out


def test_sensor_seeds_of_run_inputs_are_compared_when_both_records_carry_them():
    main = lab_manifest()
    ideal = ideal_record(main, rv.MET)                  # the result digest covers run_id, manifest_id and result: run.inputs may be added
    assert fc.partner_problem(with_sensor_seeds(main, 101), with_sensor_seeds(ideal, 101)) is None
    assert fc.partner_problem(with_sensor_seeds(main, 101), with_sensor_seeds(ideal, 999)) == 'sensor seeds differ (run.inputs.sensors)'
    assert fc.partner_problem(with_sensor_seeds(main, 101), ideal) is None          # one record names none: not compared, said in the class
    found = fc.classify(rows_with(), REQ, SETTLE, decomposition=split('servo'), manifest=with_sensor_seeds(main, 101), partners=[ideal])
    assert found['name'] == fc.CONTROL and fc.SENSOR_SEEDS_NOTE in found['partner']
    both = fc.classify(rows_with(), REQ, SETTLE, decomposition=split('servo'), manifest=with_sensor_seeds(main, 101), partners=[with_sensor_seeds(ideal, 101)])
    assert 'same sensor seeds (run.inputs)' in both['partner']
    other = fc.classify(rows_with(), REQ, SETTLE, decomposition=split('servo'), manifest=with_sensor_seeds(main, 101), partners=[with_sensor_seeds(ideal, 999)])
    assert other['name'] == fc.SERVO_NOT_SEPARATED and 'sensor seeds differ' in other['partner']


def test_a_historical_servo_loss_never_offers_find_on_any_surface(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    from test_master_drive_design_gui import DEMAND
    host, panel, strip, views = strip_host(qt, tmp_path, 2.)
    rows = recorded(14)
    folder = do_run(host, tmp_path, rows); write_rows(folder/'results.csv', rows); strip.refresh()
    record = host.project.display[run_gate.LAST_RUN_KEY]
    assert rm.verified_result(record)['next_step'] == rv.FIND_DRIVE and 'failure_class' not in record['result']        # the sealed result: unchanged
    assert host.active_run.result['failure_class']['name'] == fc.SERVO_NOT_SEPARATED
    assert strip.next.text() == f'NEXT: {SERVO_HIST}' and fc.SERVO_NOT_SEPARATED in views[-1]['result']                # strip, HUD
    assert not any('NEXT: FIND SUITABLE DRIVE' in text for _, text in host.messages)
    panel.find_drive(); panel.demands[:] = [DEMAND]; panel._find_drive(); strip.refresh()
    find = host.messages[-1][1]
    assert 'THE DRIVE IS NOT SHOWN TO BE THE CAUSE (SERVO ERROR — CAUSE NOT SEPARATED)' in find and f'NEXT {SERVO_HIST}' in find
    assert strip.model['next_step'] == SERVO_HIST and 'NEXT: FIND SUITABLE DRIVE' not in panel.budget.toPlainText()
    assert f'NEXT: {SERVO_HIST}' in panel.budget.toPlainText()
    meta = json.loads((panel.export()/'experiment_metadata.json').read_text(encoding='utf-8'))
    assert meta['run_result']['failure_class']['name'] == fc.SERVO_NOT_SEPARATED and meta['run_result']['failure_class']['derived'] == rv.DISPLAY_ONLY
    report = run_gate.write_result_report(folder).read_text(encoding='utf-8')
    assert f'NEXT: {SERVO_HIST}' in report and 'NEXT: FIND SUITABLE DRIVE' not in report
    reopened = SimpleNamespace(project=SimpleNamespace(display={run_gate.LAST_RUN_KEY: record}))      # another session: the rows come from results.csv
    view = run_gate._last_run(reopened)
    assert run_gate.strip_model(run_gate.ActiveRun(), dict(manifest_id=record['manifest_id']), [], view)['next_step'] == SERVO_HIST
    (folder/'results.csv').unlink()                                                     # no rows: the stored error split still names the servo loss
    gone = run_gate._last_run(reopened)['result']
    assert gone['next_step'] == rv.FIND_DRIVE and gone['failure_class']['derived'] == rv.FROM_SPLIT and rv.shown_next_step(gone) == SERVO_HIST


def advanced_record(folder=None):
    """An ADVANCED record sealed before the violation check existed: a MET without `violation_check`."""
    project = project_of(.25)
    project.display = dict(project.display, advanced_mode=dict(mode='ADVANCED', spec={}))
    final = rm.finalize(rm.build(project), dict(run_id='OLD-ADV', run_state='COMPLETED', configuration={}), run_folder=folder)
    return rm.seal_result(dict(final, result=dict(status=rv.MET, requirement_label='0.25°', settle_s=SETTLE, window_s=[SETTLE, 4.])))


def test_an_advanced_met_sealed_before_the_check_is_never_a_bare_met_after_reopen(tmp_path):
    from marine_sat_sim.gui import run_gate

    def reopened(record):
        return SimpleNamespace(project=SimpleNamespace(display={run_gate.LAST_RUN_KEY: record}), active_run=run_gate.ActiveRun(),
                               active_config_strip=SimpleNamespace(current=dict(manifest_id=record['manifest_id'])))
    unreachable = advanced_record()
    shown = run_gate._last_run(reopened(unreachable))['result']
    assert shown['status'] == rv.MET and shown['seal_note'] == rv.SEALED_UNCHECKED and 'seal_note' not in unreachable['result']
    assert rv.SEALED_UNCHECKED in rv.result_line(shown) and rv.SEALED_UNCHECKED in rv.result_line(shown, 'RUN RESULT', with_next=False, with_reason=False)
    assert run_gate.result_colour(shown) != run_gate.RESULT_COLOUR[rv.MET]
    assert run_gate.drive_run_note(reopened(unreachable)) == f'NOT RUN VERIFIED · {rv.SEALED_UNCHECKED}'
    clean = tmp_path/'clean'; clean.mkdir(); write_rows(clean/'results.csv', recorded(14))
    checked = run_gate._last_run(reopened(advanced_record(clean)))['result']
    assert checked['status'] == rv.MET and 'seal_note' not in checked
    bad = tmp_path/'bad'; bad.mkdir(); write_rows(bad/'results.csv', violating(recorded(14), 'speed'))
    refused = run_gate._last_run(reopened(advanced_record(bad)))['result']
    assert refused['status'] == rv.NOT_MET and refused['failure_class']['name'] == fc.SPEED
    fresh = rv.evaluate(recorded(14), advanced_manifest(5.))            # evaluated now: it carries the check and needs no rows
    assert fresh['status'] == rv.MET and fresh['violation_check'] == rv.VIOLATION_CHECKED and not rv.rows_needed(fresh, advanced_manifest(5.))
    assert 'violation_check' not in rv.evaluate(recorded(14), manifest(5.))           # a HISTORICAL MET is unchanged

"""Run verdict: the whole recorded run against the requirement captured at RUN (application/run_verdict.py). Runs no solver."""
import csv
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application import run_verdict as rv
from marine_sat_sim.application.project import new_project
from marine_sat_sim.drive_design.demand import SETTLE_S
from marine_sat_sim.drive_design.experiment import met_rule_text, tracking_verdict

ROOT = Path(__file__).resolve().parents[1]
DATA = Path(__file__).with_name('data')            # every 10th sample of the GUI baseline runs; 15 / 20 m/s to t = 4 s
FULL = ROOT / 'outputs' / 'phase3_20261104' / 'baseline_gui'
DT = .002


def manifest(requirement=.25):
    project = new_project()
    display = dict(project.display)
    display.pop('pointing_requirement_deg', None)
    if requirement is not None:
        display['pointing_requirement_deg'] = requirement
    project.display = display
    return rm.build(project).to_dict()


def rows_of(errors, **flags):
    return [dict(time_s=i * DT, pointing_error_deg=float(e), **{k: bool(v[i]) for k, v in flags.items()}) for i, e in enumerate(errors)]


def read_rows(path):
    with path.open(encoding='utf-8', newline='') as stream:
        return [{k: (v == 'True' if v in ('True', 'False') else float(v)) for k, v in row.items()} for row in csv.DictReader(stream)]


def recorded(speed):
    return read_rows(DATA / f'run_rows_{speed}.csv')


def full_run(speed):
    path = FULL / f'rows_{speed}.csv'
    if not path.exists():
        pytest.skip(f'recorded baseline not present: {path}')
    return read_rows(path)


def test_module_is_qt_free():
    code = 'import sys; import marine_sat_sim.application.run_verdict; sys.exit("PySide6" in sys.modules)'
    assert subprocess.run([sys.executable, '-X', 'utf8', '-c', code], cwd=ROOT).returncode == 0


def test_met_needs_every_sample_of_the_window_and_ignores_start_up():
    settled = int(SETTLE_S / DT)
    errors = [5.] * settled + [.1] * 1000            # far outside only inside the ASSUMED start-up window
    result = rv.evaluate(rows_of(errors), manifest())
    assert result['status'] == rv.MET and result['fraction_within'] == 1.
    assert result['first_exceed_t'] is None and result['primary_reason'] is None and result['next_step'] is None
    assert result['max_deg'] == pytest.approx(.1) and result['full_run']['max_deg'] == 5.
    errors[settled + 500] = .26                      # one sample is enough: the rule is 100 %, no second threshold
    result = rv.evaluate(rows_of(errors), manifest())
    assert result['status'] == rv.NOT_MET and result['fraction_within'] == pytest.approx(999 / 1000)
    assert result['first_exceed_t'] == pytest.approx((settled + 500) * DT)


def test_equal_to_the_requirement_is_within():
    assert rv.evaluate(rows_of([.25] * 400), manifest())['status'] == rv.MET


@pytest.mark.parametrize('speed', [14, 15, 20])
def test_recorded_runs_share_met_and_window_with_the_drive_design_verdict(speed):
    rows = recorded(speed)
    panel = tracking_verdict(rows, {}, .25)
    result = rv.evaluate(rows, manifest())
    assert result['status'] == rv.NOT_MET and panel['met'] is False
    assert result['fraction_within'] == panel['fraction_within'] and result['limiting_axis'] == panel['limiting_axis']


def test_the_false_lock_of_the_baseline_is_not_met_and_says_why():
    """14 m/s FROM 225°, 0.25°: the HUD ended on a green lock (last sample 0.14°). Full 20 s run, 10001 samples."""
    rows = full_run(14)
    result = rv.evaluate(rows, manifest())
    assert result['last_sample_deg'] == pytest.approx(.1414, abs=1e-3) and result['status'] == rv.NOT_MET
    assert result['fraction_within'] == pytest.approx(.0652, abs=1e-3)              # the MET window t >= SETTLE_S
    assert result['rms_deg'] == pytest.approx(1.047, abs=1e-3) and result['max_deg'] == pytest.approx(4.396, abs=1e-3)
    full = result['full_run']                                                        # same run including start-up: labelled, kept apart
    assert full['fraction_within'] == pytest.approx(.0660, abs=1e-3) and full['rms_deg'] == pytest.approx(1.098, abs=1e-3)
    assert result['p95_deg'] == pytest.approx(1.689, abs=1e-3) and result['first_exceed_t'] >= SETTLE_S
    parts = result['decomposition']
    assert parts['dominant'] == 'command' and parts['command']['rms_deg'] == pytest.approx(.876, abs=1e-3) and parts['servo']['rms_deg'] == pytest.approx(.621, abs=1e-3)
    assert parts['command']['p95_deg'] == pytest.approx(1.610, abs=1e-3) and parts['servo']['p95_deg'] == pytest.approx(.885, abs=1e-3)
    assert parts['command']['share'] + parts['servo']['share'] == pytest.approx(1.) and parts['command']['share'] > .6
    assert result['primary_reason'] == 'COMMAND ERROR 0.88° > SERVO ERROR 0.62° (ESTIMATOR-DRIVEN COMMAND)' and result['limiting_axis'] is None
    assert result['next_step'] == rv.REVIEW_ESTIMATOR
    assert result['transient'] == 'WIND-ONSET TRANSIENT: CURRENT LIMIT @0.12 s, PEAK 4.40° @0.32 s'
    assert rv.result_line(result) == ('RESULT: REQUIREMENT 0.25° NOT MET · 6.5 % WITHIN · RMS 1.05° · '
                                      'COMMAND ERROR 0.88° > SERVO ERROR 0.62° (ESTIMATOR-DRIVEN COMMAND) · NEXT: REVIEW ATTITUDE ESTIMATOR')


def test_cropped_fixture_keeps_the_diagnosis_of_the_full_run():
    result = rv.evaluate(recorded(14), manifest())
    assert result['primary_reason'].startswith('COMMAND ERROR 0.8') and result['next_step'] == rv.REVIEW_ESTIMATOR
    assert result['transient'] == 'WIND-ONSET TRANSIENT: CURRENT LIMIT @0.12 s, PEAK 4.40° @0.32 s'


@pytest.mark.parametrize('speed', [15, 20])
def test_recorded_saturation_keeps_its_evidence_and_the_drive_step(speed):
    result = rv.evaluate(recorded(speed), manifest())
    assert result['primary_reason'] == 'ACTUATOR SATURATION → TRAVEL LIMIT' and result['limiting_axis'] in ('az', 'el')
    assert result['engineering_reason'].startswith(rv.LOSS_PREFIX) and result['next_step'] == rv.FIND_DRIVE
    assert result['decomposition']['dominant'] == 'servo' and result['transient'] is None


def test_full_saturated_run_names_the_axis_that_limited_first():
    assert rv.evaluate(full_run(20), manifest())['limiting_axis'] == 'el'      # EL 0.062 s, AZ 0.070 s: finer than the cropped fixture


def geometry_rows(command_offset, antenna_offset, n=400):
    rows = rows_of([1.] * n)
    for row in rows:
        row.update(target_azimuth_rad=.5, target_elevation_rad=.7, command_target_azimuth_rad=.5 + command_offset, command_target_elevation_rad=.7,
                   antenna_azimuth_rad=.5 + command_offset + antenna_offset, antenna_elevation_rad=.7)
    return rows


def test_servo_dominant_points_to_the_drive():
    result = rv.evaluate(geometry_rows(.001, .02), manifest())
    assert result['primary_reason'].startswith('SERVO ERROR') and '(SERVO TRACKING ERROR)' in result['primary_reason'] and result['next_step'] == rv.FIND_DRIVE


def test_error_angles_are_true_3d_angles_not_az_differences():
    result = rv.evaluate(geometry_rows(.02, 0.), manifest())
    expected = np.degrees(np.arccos(np.cos(.7)**2 * np.cos(.02) + np.sin(.7)**2))      # spherical law of cosines, same elevation
    assert result['decomposition']['command']['rms_deg'] == pytest.approx(expected, rel=1e-6)
    assert result['decomposition']['command']['rms_deg'] < np.degrees(.02) * .8


def test_equal_errors_or_missing_columns_stay_not_attributed():
    assert rv.evaluate(geometry_rows(.01, -.01), manifest())['primary_reason'] == 'NOT ATTRIBUTED'    # same angle on both sides of the command
    rows = geometry_rows(.02, 0.)
    for row in rows:
        del row['command_target_azimuth_rad']
    result = rv.evaluate(rows, manifest())
    assert result['primary_reason'] == 'NOT ATTRIBUTED' and result['decomposition'] is None and result['next_step'] == rv.FIND_DRIVE
    rows = geometry_rows(.02, 0.); rows[200]['antenna_elevation_rad'] = float('nan')
    assert rv.evaluate(rows, manifest())['decomposition'] is None


def test_a_recorded_limit_outranks_the_decomposition():
    rows = geometry_rows(.02, 0.)
    for row in rows:
        row['az_current_limit_active'] = True
    result = rv.evaluate(rows, manifest())
    assert result['primary_reason'] == 'ACTUATOR SATURATION' and result['next_step'] == rv.FIND_DRIVE and result['decomposition']['dominant'] == 'command'


def test_ground_truth_diagnostic_is_not_called_an_estimator_problem():
    rows = geometry_rows(.02, 0.)
    for row in rows:
        row.update(estimator_is_ground_truth_diagnostic=1., attitude_command_error_deg=0., estimator_columns_valid=True)
    result = rv.evaluate(rows, manifest())
    assert 'GROUND-TRUTH ATTITUDE RUN' in result['primary_reason'] and result['next_step'] == rv.ANALYSE_RUN


def test_transient_needs_a_limit_that_did_not_become_primary_and_a_later_peak():
    errors = [5.] * 100 + [1.] * 300
    flags = [False] * 400; flags[150] = True
    assert rv.evaluate(rows_of(errors, az_current_limit_active=flags), manifest())['transient'] is None      # peak before the limit
    errors = [1.] * 400; errors[200] = 5.
    text = rv.evaluate(rows_of(errors, az_current_limit_active=flags), manifest())['transient']
    assert text == 'START-UP TRANSIENT: CURRENT LIMIT @0.30 s, PEAK 5.00° @0.40 s'                           # no wind recorded


def test_merged_verdict_replaces_only_a_not_attributed_reason():
    rows = recorded(14); result = rv.evaluate(rows, manifest()); verdict = tracking_verdict(rows, {}, .25)
    merged = rv.merged_verdict(verdict, result)
    assert 'COMMAND ERROR' in merged['engineering_reason'] and 'NOT ATTRIBUTED' not in merged['engineering_reason']
    assert 'UNATTRIBUTED' not in merged['headline'] and 'PRIMARY CAUSE: COMMAND ERROR' in merged['headline'] and merged['why'][0] == result['transient']
    assert verdict['engineering_reason'].endswith('out-of-tolerance samples)')          # the input is not modified
    saturated = tracking_verdict(recorded(20), {}, .25)
    assert rv.merged_verdict(saturated, rv.evaluate(recorded(20), manifest())) is saturated


@pytest.mark.parametrize('column, reason, next_step', [('az_current_limit_active', 'ACTUATOR SATURATION', rv.FIND_DRIVE),
                                                       ('az_limit_hit', 'TRAVEL LIMIT', rv.FIND_DRIVE)])
def test_reason_comes_from_recorded_flags(column, reason, next_step):
    result = rv.evaluate(rows_of([1.] * 400, **{column: [True] * 400}), manifest())
    assert result['status'] == rv.NOT_MET and result['primary_reason'] == reason and result['next_step'] == next_step
    assert result['limiting_axis'] == 'az'


def test_estimator_evidence_points_to_the_estimator():
    rows = rows_of([1.] * 400)
    for row in rows:
        row.update(attitude_command_error_deg=1., estimator_is_ground_truth_diagnostic=0., estimator_columns_valid=True)
    result = rv.evaluate(rows, manifest())
    assert result['primary_reason'] == 'ESTIMATOR ERROR' and result['next_step'] == rv.REVIEW_ESTIMATOR


def test_no_evidence_is_never_a_guessed_reason():
    result = rv.evaluate(rows_of([1.] * 400), manifest())
    assert result['primary_reason'] == 'NOT ATTRIBUTED' and result['limiting_axis'] is None


def test_no_requirement_gives_numbers_but_no_claim():
    result = rv.evaluate(rows_of([1.] * 400), manifest(None))
    assert result['status'] == rv.NOT_DEFINED and result['requirement_label'] == rm.NOT_DEFINED_LABEL
    assert result['fraction_within'] is None and result['primary_reason'] is None and result['rms_deg'] == pytest.approx(1.)
    line = rv.result_line(result)
    assert line.startswith('RESULT: NO REQUIREMENT — NOT EVALUATED') and ' MET' not in line


def test_the_requirement_is_the_one_captured_at_run():
    captured = manifest(.25)
    later = dict(captured, requirement=dict(captured['requirement'], deg=5.))
    assert rv.evaluate(rows_of([1.] * 400), captured)['status'] == rv.NOT_MET
    assert rv.evaluate(rows_of([1.] * 400), later)['status'] == rv.MET


@pytest.mark.parametrize('rows, reason', [([], 'NO RECORDED SAMPLES'),
                                          ([dict(time_s=0.)], 'POINTING ERROR NOT RECORDED'),
                                          ([dict(time_s=0., pointing_error_deg=None)], 'POINTING ERROR NOT RECORDED'),
                                          ([dict(time_s=.5, pointing_error_deg=float('nan'))], 'NON-FINITE POINTING ERROR')])
def test_unusable_samples_never_read_met(rows, reason):
    result = rv.evaluate(rows, manifest())
    assert result['status'] == rv.NOT_EVALUATED and result['primary_reason'] == reason and result['fraction_within'] is None


def test_a_nan_inside_a_good_run_is_not_met_material():
    errors = [.1] * 400; errors[300] = float('nan')
    assert rv.evaluate(rows_of(errors), manifest())['status'] == rv.NOT_EVALUATED


def test_missing_manifest_is_not_recorded():
    result = rv.evaluate(rows_of([.1] * 400), None)
    assert result['status'] == rv.NOT_EVALUATED and result['requirement_label'] == rm.NOT_RECORDED
    assert rm.NOT_RECORDED in result['primary_reason'] and rv.result_line(None) == 'RESULT: NOT RECORDED'


@pytest.mark.parametrize('state', ['STOPPED', 'ERROR'])
def test_a_partial_run_cannot_claim_met_but_keeps_its_violation(state):
    clean = rv.evaluate(rows_of([.1] * 400), manifest(), dict(run_state=state))
    assert clean['status'] == rv.NOT_EVALUATED and clean['partial'] and state in clean['primary_reason']
    assert rv.result_line(clean).startswith('RESULT (PARTIAL RUN): NOT EVALUATED')
    violated = rv.evaluate(rows_of([1.] * 400), manifest(), dict(run_state=state))
    assert violated['status'] == rv.NOT_MET and violated['partial']
    assert rv.result_line(violated).startswith('RESULT (PARTIAL RUN): REQUIREMENT 0.25° NOT MET')


def test_run_shorter_than_the_settle_window_uses_the_verdict_fallback():
    rows = rows_of([.1] * 10)                         # t < SETTLE_S on every sample
    result = rv.evaluate(rows, manifest())
    assert result['status'] == rv.MET and result['fraction_within'] == 1. and result['rms_deg'] == pytest.approx(.1)


def test_result_is_strict_json_and_leaves_the_manifest_id_alone(tmp_path):
    data = manifest()
    result = rv.evaluate(recorded(14), data)
    json.dumps(result, allow_nan=False)
    final = dict(rm.finalize(data, dict(run_id='RUN-1', run_state='COMPLETED')), result=result)
    path = rm.write_sidecar(final, tmp_path / 'x.json')
    back = rm.read_sidecar(path)
    assert back['manifest_id'] == data['manifest_id'] and back['result']['status'] == rv.NOT_MET


def test_brief_line_has_the_verdict_only():
    assert rv.result_line(rv.evaluate(recorded(14), manifest()), 'RUN RESULT', with_next=False, with_reason=False).startswith('RUN RESULT: REQUIREMENT 0.25° NOT MET · ')
    assert ' · COMMAND' not in rv.result_line(rv.evaluate(recorded(14), manifest()), 'RUN RESULT', with_next=False, with_reason=False)


def test_detail_text_labels_both_windows_and_the_instant_hud():
    text = rv.detail_text(rv.evaluate(recorded(14), manifest()))
    for needle in ('Tracking window t ≥ 0.3 s', 'Whole run including start-up', 'INSTANT', 'First exceedance', 'Error split in the window', 'WIND-ONSET TRANSIENT',
                   met_rule_text(SETTLE_S)):
        assert needle in text
    assert rv.detail_text(None) == rm.NOT_RECORDED

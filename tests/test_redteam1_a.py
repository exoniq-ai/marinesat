"""Red team 1, package A: every result, diagnosis and PASS belongs to one run (outputs/phase3_20261104/redteam1/REPORT.md).
RT1-01 02 03 04 11 12 13 14 15 16 18 20 22 23 24 and M1. Real DRIVE DESIGN panel and gui/run_gate functions on a host; Qt offscreen; runs no solver."""
import csv
import inspect
import json
import math
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import pytest

from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application import run_verdict as rv
from marine_sat_sim.application.project import new_project
from marine_sat_sim.drive_design import apply as da
from marine_sat_sim.drive_design.experiment import tracking_verdict

DATA = Path(__file__).with_name('data')
FULL = Path(__file__).resolve().parents[1]/'outputs'/'phase3_20261104'/'baseline_gui'
KBMS = 'reference.kollmorgen.kbms-35x01-a'
PLE5 = 'reference.neugart.ple080-i-5'
PLE10 = 'reference.neugart.ple080-i-10'
GP42C = 'manufacturer.maxon.203115'
FIXTURE = 'synthetic.baseline.motor'
STALE = 'CORE METADATA FIELD STALE: 3.0 A; RUN LIMIT 5.41 A (AUTHORITATIVE: MANIFEST)'


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def read_rows(path):
    with path.open(encoding='utf-8', newline='') as stream:
        return [{k: (v == 'True' if v in ('True', 'False') else float(v)) for k, v in row.items()} for row in csv.DictReader(stream)]


def recorded(speed):
    return read_rows(DATA/f'run_rows_{speed}.csv')


def project_of(requirement=.25, duration=None, wind=None):
    project = new_project().validate_project(True)
    display = dict(project.display); display.pop('pointing_requirement_deg', None)
    if requirement:
        display['pointing_requirement_deg'] = requirement
    project.display = display
    if duration is not None:
        project.duration_s = duration
    if wind is not None:
        component = next(c for c in project.graph.components if c.type == 'wind')
        component.parameters = dict(component.parameters, speed=float(wind))
    return project


def manifest(requirement=.25, duration=None):
    return rm.build(project_of(requirement, duration)).to_dict()


def host_with_panel(qt, tmp_path):
    from PySide6.QtWidgets import QMainWindow
    from marine_sat_sim.gui import run_gate
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    host = QMainWindow(); host.project = project_of(); host.project_path = None; host.messages = []; host.rows = []
    host.message = lambda level, text: host.messages.append((level, text)); host.mark_dirty = lambda: None; host.safe = lambda fn: fn()
    host.require_editable = lambda: None; host.data_model = SimpleNamespace(rows=[]); host.active_run = run_gate.ActiveRun()
    host.controller = SimpleNamespace(state='READY', metadata=None, run_folder=None, bus=SimpleNamespace(all_rows=lambda: host.rows))
    host.viewport = SimpleNamespace(install_components=lambda project: None)
    def install_project(project, path=None):
        host.project = project
        host.drive_design.sync_from_project()
        run_gate.clear(host)
    host.install_project = install_project
    panel = DriveDesignPanel(host); host.drive_design = panel
    return host, panel


COUNTER = {'run': 0}


def do_run(host, tmp_path, rows, state='COMPLETED', configuration=None, advanced=None):
    """One run through capture / started / finish, as main.py drives them. Returns the run folder."""
    from marine_sat_sim.gui import run_gate
    COUNTER['run'] += 1
    run_id = f"RUN-{COUNTER['run']}"
    folder = tmp_path/'runs'/run_id; folder.mkdir(parents=True)
    host.drive_design.set_run_record(da.active_record(host.project))
    run_gate.capture(host, host.project.model_copy(deep=True)); run_gate.started(host)
    host.rows = rows; host.controller.run_folder = folder
    host.controller.metadata = dict(run_id=run_id, timestamp_utc='2026-11-05T10:00:00+00:00', elapsed_wall_s=1., configuration=configuration or {}, advanced=advanced or {})
    host.controller.state = state
    assert run_gate.finish(host) is True
    return folder


def low_error(rows):
    return [dict(r, pointing_error_deg=.1) for r in rows]


def sized_panel_row(motor, gearbox, axis):
    return dict(axis=axis, motor=motor, gearbox=gearbox, motor_name=motor, gearbox_name=gearbox, ratio=5., result='PASS', torque_margin=3.,
                executable=True, unknown=[], reasons=[])


# ---------------------------------------------------------------- RT1-01 / RT1-11 export reads the run
def test_export_after_a_new_run_without_analyse_writes_the_new_run(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project = project_of(5.)
    do_run(host, tmp_path, recorded(14)); run_a = deepcopy(host.active_run.manifest)
    panel.analyse_last_run()
    assert panel.last_eval['verdict']['met'] is True
    host.project = project_of(.25, wind=14.)
    do_run(host, tmp_path, recorded(14)); run_b = host.active_run
    assert panel.last_eval is None and run_b.result['status'] == rv.NOT_MET and run_b.manifest['manifest_id'] != run_a['manifest_id']
    meta = json.loads((panel.export()/'experiment_metadata.json').read_text(encoding='utf-8'))
    assert meta['run_manifest_id'] == run_b.manifest['manifest_id'] and meta['run_id'] == run_b.manifest['run']['run_id']
    assert meta['run_result']['status'] == rv.NOT_MET and meta['run_result']['status'] != 'MET' and meta['requirement'] == '0.25°'
    assert meta['tracking_verdict'] is None and meta['tracking_verdict_status'].startswith('NOT ANALYSED')


def test_export_takes_the_scenario_from_the_manifest_not_the_project(qt, tmp_path):
    from marine_sat_sim.application.sea_presets import apply_sea_preset
    host, panel = host_with_panel(qt, tmp_path)
    host.project = project_of(.25, wind=5.)
    do_run(host, tmp_path, recorded(14)); ran = host.active_run.manifest['environment']
    wind = next(c for c in host.project.graph.components if c.type == 'wind'); wind.parameters = dict(wind.parameters, speed=14.)     # edited after the run
    apply_sea_preset(host.project, 'CALM'); host.project.display = dict(host.project.display, pointing_requirement_deg=2.); host.project.duration_s = 30.
    folder = panel.export()
    meta = json.loads((folder/'experiment_metadata.json').read_text(encoding='utf-8'))
    assert meta['wind']['speed_m_s'] == ran['wind']['speed_m_s'] == 5. and meta['wind']['from_deg'] == ran['wind']['from_deg']
    assert meta['sea']['preset'] == 'MODERATE' and meta['sea']['hs_m'] == ran['sea']['hs_m'] and meta['sea']['tp_s'] == ran['sea']['tp_s']
    assert meta['scenario']['duration_s'] == ran['duration_s'] and meta['pointing_requirement_deg'] == .25
    with (folder/'last_run_drive_channels.csv').open(encoding='utf-8', newline='') as stream:
        assert float(next(csv.DictReader(stream))['wind_from_deg']) == ran['wind']['from_deg']


def test_export_carries_the_drive_of_the_run_after_another_apply(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    da.apply_to_project(host.project, da.design_record(FIXTURE, FIXTURE, GP42C, 1.25, None, source='test'))
    do_run(host, tmp_path, recorded(14))
    ran = rc_view(host)
    assert da.active_record(ran)['gearbox'] == GP42C
    da.revert_project(host.project)                                     # the run stays on screen; the project moved on
    meta = json.loads((panel.export()/'experiment_metadata.json').read_text(encoding='utf-8'))
    assert meta['az_gearbox']['id'] == GP42C


def rc_view(host):
    from marine_sat_sim.drive_design import run_context as rc
    from marine_sat_sim.gui import run_gate
    return rc.run_view_project(host.project, run_gate.run_record(host))


def test_a_replay_without_a_record_refuses_the_experiment_export(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    host.replay = SimpleNamespace(rows=recorded(14), metadata={}); host.active_run = run_gate.ActiveRun(run_gate.REPLAY)
    with pytest.raises(ValueError, match='DRIVE NOT RECORDED'):
        panel.export()


# ---------------------------------------------------------------- RT1-02 FIND
def test_find_analyses_the_last_run_instead_of_an_old_demand(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    calm = [dict(r, el_joint_required_torque_Nm=.5, az_joint_required_torque_Nm=.5) for r in recorded(14)]
    do_run(host, tmp_path, calm); panel.analyse_last_run()
    do_run(host, tmp_path, recorded(20))
    assert panel.demands == [] and panel.ranking is None
    panel.find_drive()
    assert len(panel.demands) == 1 and panel.analysed_run == panel.run_key() == (host.active_run.manifest['manifest_id'], host.active_run.manifest['run']['run_id'])
    assert f"DEMAND FROM RUN {panel.run_key()[1]}" in host.messages[-1][1]
    expected = panel.last_eval['demand']['el']['required_peak_Nm']
    assert next(e for e in panel.ranking['el'])['required_peak_Nm'] == pytest.approx(expected)


def test_find_says_why_when_the_run_cannot_be_analysed(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    with pytest.raises(ValueError, match='press Run first'):
        panel.find_drive()
    assert panel.ranking is None
    run_gate.capture(host, host.project); run_gate.started(host)
    with pytest.raises(ValueError, match='in progress'):
        panel.find_drive()
    host.controller.state = 'READY'; host.active_run = run_gate.ActiveRun()
    host.project = project_of(.25, duration=.2)
    do_run(host, tmp_path, recorded(14)[:5])
    with pytest.raises(ValueError, match='NO TRACKING WINDOW'):
        panel.find_drive()
    assert panel.table.rowCount() == 0


def test_find_on_a_window_shorter_than_tp_names_it(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    host.project = project_of(.25, duration=1.)
    do_run(host, tmp_path, recorded(14)[:51])
    panel.find_drive()
    assert 'DEMAND FROM A RUN NOT EVALUATED: WINDOW SHORTER THAN Tp' in host.messages[-1][1]


# ---------------------------------------------------------------- RT1-03 window rule
@pytest.mark.parametrize('end', [.02, .3])
def test_end_not_past_the_settle_window_is_not_evaluated(end):
    rows = [dict(time_s=i*.002, pointing_error_deg=.05) for i in range(int(end/.002) + 1)]
    result = rv.evaluate(rows, manifest(.25, duration=end))
    assert result['status'] == rv.NOT_EVALUATED and result['primary_reason'].startswith(rv.NO_WINDOW) and result['next_step'] == rv.RUN_LONGER
    assert result['rms_deg'] is None and result['window_s'] is None and result['fraction_within'] is None and result['full_run'] is not None
    text = rv.detail_text(result)
    assert 'Tracking window t ≥' not in text and 'MET RULE' not in text and rv.WINDOW_RULE in text
    assert 'ASSUMED' in rv.WINDOW_RULE


def test_window_shorter_than_tp_is_not_evaluated_even_with_a_violation():
    clean = [dict(time_s=i*.002, pointing_error_deg=.05) for i in range(501)]
    violated = [dict(r, pointing_error_deg=3.) for r in clean]
    for rows in (clean, violated):
        result = rv.evaluate(rows, manifest(.25, duration=1.))
        assert result['status'] == rv.NOT_EVALUATED and result['primary_reason'].startswith(rv.WINDOW_SHORTER)
        assert '0.7 s < Tp 7 s' in result['primary_reason'] and result['next_step'] == rv.RUN_LONGER
    assert rv.result_line(result).startswith('RESULT: NOT EVALUATED — WINDOW SHORTER THAN Tp') and 'REQUIREMENT' not in rv.result_line(result).split(' · ')[0]


def test_window_equal_to_tp_is_evaluated():
    rows = [dict(time_s=i*.02, pointing_error_deg=.05) for i in range(366)]
    assert rv.evaluate(rows, manifest(.25, duration=7.3))['status'] == rv.MET


def test_without_tp_only_the_settle_rule_applies():
    rows = [dict(time_s=i*.002, pointing_error_deg=.05) for i in range(501)]
    data = rm.build(project_of(.25, duration=1.)).to_dict(); data['environment']['sea']['tp_s'] = None
    assert rv.evaluate(rows, data)['status'] == rv.MET
    short = [dict(time_s=i*.002, pointing_error_deg=.05) for i in range(11)]
    assert rv.evaluate(short, rv.requirement_record(.25))['status'] == rv.NOT_EVALUATED        # no manifest End: the last sample is the End


def test_a_met_line_always_names_its_window():
    result = rv.evaluate([dict(time_s=i*.1, pointing_error_deg=.05) for i in range(201)], manifest(.25))
    assert result['status'] == rv.MET
    assert 'WINDOW 0.3–20.0 s' in rv.result_line(result) and 'WINDOW 0.3–20.0 s' in rv.result_line(result, 'RUN RESULT', with_next=False, with_reason=False)


def test_the_panel_verdict_cannot_contradict_a_run_not_evaluated():
    rows = [dict(time_s=i*.002, pointing_error_deg=.05) for i in range(501)]
    result = rv.evaluate(rows, manifest(.25, duration=1.))
    verdict = tracking_verdict(rows, {}, .25)
    assert verdict['met'] is True
    merged = rv.merged_verdict(verdict, result)
    assert merged['met'] is None and merged['headline'].startswith('TRACKING REQUIREMENT NOT EVALUATED — WINDOW SHORTER THAN Tp') and ' MET' not in merged['headline'].split(' · ')[0]


def test_short_run_hud_is_never_green(qt):
    from marine_sat_sim.gui import run_gate
    data = manifest(.25, duration=.02)
    result = rv.evaluate([dict(time_s=i*.002, pointing_error_deg=.05) for i in range(11)], data)
    view = run_gate.hud_view(run_gate.ActiveRun(run_gate.COMPLETED, data, result))
    assert view['colour'] == run_gate.RESULT_OTHER_COLOUR and 'NOT EVALUATED' in view['result']


# ---------------------------------------------------------------- RT1-04 never-run drive
def run_record_on_project(host, tmp_path):
    do_run(host, tmp_path, recorded(14))
    return host.project.display['last_run_manifest']


def test_a_row_the_run_did_not_use_never_reads_run_with_this_drivetrain(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    run_record_on_project(host, tmp_path)
    panel.per_axis = {'az': sized_panel_row(KBMS, PLE5, 'az'), 'el': sized_panel_row(KBMS, PLE5, 'el')}; panel._show_per_axis()
    assert 'NOT RUN WITH THIS DRIVETRAIN' in panel.per_axis_label.text() and 'RUN WITH THIS DRIVETRAIN: ' not in panel.per_axis_label.text()


def test_a_row_equal_to_the_drive_that_ran_shows_that_run(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    last = run_record_on_project(host, tmp_path)
    motor, gearbox = rm.axis_drive(last, 'az')
    panel.per_axis = {'az': sized_panel_row(motor, gearbox, 'az'), 'el': sized_panel_row(motor, gearbox, 'el')}; panel._show_per_axis()
    assert f"RUN WITH THIS DRIVETRAIN: {rv.NOT_MET}" in panel.per_axis_label.text()
    host.project.duration_s = 30.; panel._show_per_axis()               # same drive, other configuration: that run does not speak for it
    assert 'NOT VERIFIED BY RUN' in panel.per_axis_label.text() and 'RUN WITH THIS DRIVETRAIN: ' not in panel.per_axis_label.text()


def test_axis_drive_reads_shared_and_per_axis_gearboxes():
    shared = dict(drive=dict(az_motor='a', el_motor='b', gearbox='g'))
    per_axis = dict(drive=dict(az_motor='a', el_motor='b', gearbox='AZ g1 · EL g2'))
    assert rm.axis_drive(shared, 'el') == ('b', 'g') and rm.axis_drive(per_axis, 'az') == ('a', 'g1') and rm.axis_drive(per_axis, 'el') == ('b', 'g2')


# ---------------------------------------------------------------- RT1-12 / RT1-13 replay
def test_report_in_replay_uses_the_replayed_run():
    from marine_sat_sim.gui.main import MainWindow
    host = SimpleNamespace(replay=object(), replay_folder=Path('A'), controller=SimpleNamespace(run_folder='B'))
    assert MainWindow.shown_run_folder(host) == Path('A')
    host.replay = None
    assert MainWindow.shown_run_folder(host) == 'B'
    assert 'self.shown_run_folder()' in inspect.getsource(MainWindow.export_engineering_report)
    assert 'self.replay_folder=Path(path).parent' in inspect.getsource(MainWindow.load_replay)


def test_analyse_in_replay_evaluates_the_drive_of_the_side_file(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    data = rm.finalize(manifest(.25), dict(run_id='RUN-A', run_state='COMPLETED'))
    replay_project = project_of(.25); run_gate.overlay_record(replay_project, (None, data))
    rows = recorded(14)
    da.apply_to_project(host.project, da.design_record(KBMS, KBMS, 'reference.neugart.ple080-i-10', 1.25, None, source='test'))     # same ratio 10, other drive
    host.replay = SimpleNamespace(rows=rows, metadata={}); host.component_replay_project = replay_project
    host.active_run = run_gate.ActiveRun(run_gate.REPLAY, data, rv.evaluate(rows, data))
    panel.analyse_last_run()
    assert 'BASELINE' in panel.last_eval['evaluated_drive']['label'] and panel.last_eval['capacity']['az_available_Nm'] == pytest.approx(6.)
    assert 'Kollmorgen' not in panel.budget.toPlainText().split('CAPACITY')[0]


def test_analyse_in_replay_with_an_unknown_drive_says_not_recorded(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    host.replay = SimpleNamespace(rows=recorded(14), metadata={}); host.component_replay_project = project_of(None)
    host.active_run = run_gate.ActiveRun(run_gate.REPLAY)
    with pytest.raises(ValueError, match='DRIVE NOT RECORDED'):
        panel.analyse_last_run()
    assert panel.last_eval is None


def test_replay_result_without_a_record_is_not_recorded_not_todays_requirement(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    host.active_run = run_gate.ActiveRun(run_gate.REPLAY)
    result = panel._run_result(recorded(14))
    assert result['status'] == rv.NOT_EVALUATED and rm.NOT_RECORDED in result['primary_reason']


# ---------------------------------------------------------------- RT1-14 dominant source
def test_diagnosis_comes_from_the_samples_above_the_requirement():
    """14 m/s FROM 225°, requirement 2°: whole window command > servo, but every exceeding sample is servo error."""
    result = rv.evaluate(recorded(14), manifest(2.))
    parts = result['decomposition']
    assert parts['command']['rms_deg'] > parts['servo']['rms_deg']
    assert parts['exceeding']['servo_rms_deg'] > 3. > .2 > parts['exceeding']['command_rms_deg'] and parts['dominant'] == 'servo'
    assert result['primary_reason'].startswith('SERVO ERROR 3.2') and 'EXCEEDING SAMPLES' in result['primary_reason'] and 'WINDOW RMS COMMAND 0.88° / SERVO 0.63°' in result['primary_reason']
    assert result['next_step'] == rv.FIND_DRIVE
    assert 'samples above the requirement' in rv.detail_text(result) and 'Error split in the window' in rv.detail_text(result)


def test_full_run_at_2_deg_names_the_servo():
    path = FULL/'rows_14.csv'
    if not path.exists():
        pytest.skip('recorded baseline not present')
    parts = rv.evaluate(read_rows(path), manifest(2.))['decomposition']
    assert parts['exceeding']['samples'] == 237 and parts['exceeding']['servo_rms_deg'] == pytest.approx(3.234, abs=1e-3) and parts['exceeding']['command_rms_deg'] == pytest.approx(.091, abs=1e-3)


@pytest.mark.parametrize('speed, requirement, dominant, step', [(14, .25, 'command', rv.REVIEW_ESTIMATOR), (14, .5, 'command', rv.REVIEW_ESTIMATOR), (14, 1., 'command', rv.REVIEW_ESTIMATOR),
                                                                (15, .25, 'servo', rv.FIND_DRIVE), (20, .25, 'servo', rv.FIND_DRIVE)])
def test_fixtures_keep_their_diagnosis(speed, requirement, dominant, step):
    result = rv.evaluate(recorded(speed), manifest(requirement))
    assert result['decomposition']['dominant'] == dominant and result['next_step'] == step


def test_no_exceeding_sample_no_diagnosis():
    result = rv.evaluate(recorded(14), manifest(5.))
    assert result['status'] == rv.MET and result['decomposition']['exceeding'] is None and result['decomposition']['dominant'] is None
    assert result['primary_reason'] is None and 'samples above the requirement' not in rv.detail_text(result)


def test_command_dominant_not_met_does_not_send_back_to_find():
    assert rv.evaluate(recorded(14), manifest(.25))['next_step'] == rv.REVIEW_ESTIMATOR


# ---------------------------------------------------------------- RT1-15 diagnostic estimators
def advanced_manifest(estimator, requirement=5.):
    from marine_sat_sim.gui import advanced as ga
    project = project_of(requirement); ga.store(project, ga.ADVANCED, dict(estimator=estimator))
    return rm.build(project).to_dict()


@pytest.mark.parametrize('estimator, label', [(dict(kind='GROUND_TRUTH_DIAGNOSTIC'), 'DIAGNOSTIC ONLY — NOT A SENSOR'), (dict(kind='AIDED_CF'), 'IDEAL TRUTH-DERIVED AID — DIAGNOSTIC / NOT A SENSOR')])
def test_a_diagnostic_run_is_labelled_everywhere_and_is_not_green(qt, estimator, label):
    from marine_sat_sim.gui import run_gate
    data = advanced_manifest(estimator)
    assert label in rm.summary_line(data) and label in rm.diagnostic_label(data)
    result = rv.evaluate(recorded(14), data)
    assert result['status'] == rv.MET and label in result['diagnostic']
    assert rv.DIAGNOSTIC_TEXT in rv.result_line(result) and rv.DIAGNOSTIC_TEXT in rv.result_line(result, 'RUN RESULT', with_next=False, with_reason=False)
    assert label in rv.detail_text(result)
    view = run_gate.hud_view(run_gate.ActiveRun(run_gate.COMPLETED, data, result))
    assert rv.DIAGNOSTIC_TEXT in view['result'] and view['colour'] == run_gate.RESULT_OTHER_COLOUR != run_gate.RESULT_COLOUR[rv.MET]
    assert label in view['diagnostic']
    merged = rv.merged_verdict(tracking_verdict(recorded(14), {}, 5.), result)
    assert merged['headline'].endswith(rv.DIAGNOSTIC_TEXT)


def test_a_real_estimator_stays_green_and_unlabelled(qt):
    from marine_sat_sim.gui import run_gate
    data = advanced_manifest(dict(kind='AIDED_CF', accel_aid='NONE', init='ACCELEROMETER'))
    result = rv.evaluate(recorded(14), data)
    assert result['diagnostic'] is None and rv.DIAGNOSTIC_TEXT not in rv.result_line(result)
    assert run_gate.result_colour(result) == run_gate.RESULT_COLOUR[rv.MET]
    assert rv.evaluate(recorded(14), manifest(5.))['diagnostic'] is None


def test_ground_truth_rows_carry_the_label_without_a_manifest():
    rows = [dict(r, estimator_is_ground_truth_diagnostic=1.) for r in recorded(14)]
    assert rv.DIAGNOSTIC_TEXT in rv.evaluate(rows, manifest(5.))['diagnostic']


def test_strip_shows_the_diagnostic_result_in_amber(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    from marine_sat_sim.gui import advanced as ga
    ga.store(host.project, ga.ADVANCED, dict(estimator=dict(kind='GROUND_TRUTH_DIAGNOSTIC'))); host.project.display['pointing_requirement_deg'] = 5.
    strip = run_gate.ActiveConfigStrip(host); host.active_config_strip = strip; strip.resize(1300, 19)
    do_run(host, tmp_path, recorded(14))
    assert rv.DIAGNOSTIC_TEXT in strip.result.full_text and run_gate.RESULT_OTHER_COLOUR in strip.result.styleSheet() and 'DIAGNOSTIC ONLY' in strip.summary.full_text


def test_export_labels_the_ideal_aid(qt):
    from marine_sat_sim.drive_design import run_context as rc
    label = 'AIDED_CF (x) — IDEAL TRUTH-DERIVED AID — DIAGNOSTIC / NOT A SENSOR'
    metadata = dict(model_mode='ADVANCED ENGINEERING MODE', advanced=dict(estimator_label='AIDED_CF (x)', hook_labels=dict(estimator_display_label=label),
                                                                          resolved=dict(estimator=dict(kind='AIDED_CF'), axes={})))
    fields = rc.export_fields(metadata)
    assert fields['estimator_diagnostic_label'] == label and rc.row_extra({}, fields)[-1] == label
    assert rc.export_fields({})['estimator_diagnostic_label'] is None and rc.row_extra({}, rc.export_fields({}))[-1] == ''


# ---------------------------------------------------------------- RT1-16 / M1 what ran
def run_metadata(pid_az=(1., 2., 3.), pid_el=(4., 5., 6.), kt=2.37, volts=831.384, ratio=5., core_limit=3., advanced=None):
    pid = [dict(kp=a, ki=b, kd=c, lower=-volts, upper=volts) for a, b, c in (pid_az, pid_el)]
    axes = [dict(motor=dict(kt_Nm_A=kt, voltage_limit_V=volts), gearbox=dict(ratio=ratio)) for _ in range(2)]
    return dict(run_id='RUN-1', run_state='COMPLETED', configuration=dict(axes=axes, pid=pid, actuator_limits=dict(current_limit_A=core_limit)), advanced=advanced or {})


def design_manifest():
    project = project_of(.25)
    da.apply_to_project(project, da.design_record(KBMS, KBMS, PLE5, 1.25, None, source='test'))
    return rm.build(project)


def test_finalize_records_what_ran_beside_the_request_and_the_id_stays():
    built = design_manifest()
    final = rm.finalize(built, run_metadata())
    resolved = final['run']['resolved']
    assert final['manifest_id'] == built.manifest_id == rm._manifest_id(final)
    assert resolved['az']['controller_gains']['ki'] == 2. and resolved['el']['controller_gains']['kd'] == 6.
    assert final['drive']['controller_gains'] == built.drive['controller_gains'] != resolved['az']['controller_gains']     # the request stays, labelled
    assert 'REQUEST' in resolved['note']
    for axis in ('az', 'el'):
        assert resolved[axis]['current_limit_A'] == pytest.approx(5.41) and resolved[axis]['kt_Nm_A'] == 2.37 and resolved[axis]['ratio'] == 5. and resolved[axis]['voltage_limit_V'] == 831.384
        assert resolved[axis]['current_limit_source'] == rm.LIMIT_RECORD


def test_core_metadata_note_is_computed_not_written():
    assert rm.finalize(design_manifest(), run_metadata())['core_metadata_note'] == STALE
    assert 'CORE METADATA FIELD STALE: 4.5 A' in rm.finalize(design_manifest(), run_metadata(core_limit=4.5))['core_metadata_note']
    assert 'core_metadata_note' not in rm.finalize(design_manifest(), run_metadata(core_limit=5.41))
    assert 'core_metadata_note' not in rm.finalize(rm.build(project_of()), run_metadata())           # baseline: the core field is the limit that ran
    assert rm.finalize(rm.build(project_of()), run_metadata())['run']['resolved']['az']['current_limit_source'] == rm.LIMIT_CORE


def test_advanced_axis_limit_comes_from_the_resolved_drive_per_axis():
    advanced = dict(resolved=dict(axes=dict(az=dict(motor=dict(record_id='m'), drive=dict(I_lim=dict(value=7.5))), el=dict(motor=None, drive={}))))
    final = rm.finalize(design_manifest(), run_metadata(advanced=advanced))
    assert final['run']['resolved']['az']['current_limit_A'] == 7.5 and final['run']['resolved']['az']['current_limit_source'] == rm.LIMIT_ADVANCED
    assert final['run']['resolved']['el']['current_limit_A'] == pytest.approx(5.41)
    assert final['core_metadata_note'] == 'CORE METADATA FIELD STALE: 3.0 A; RUN LIMIT AZ 7.5 A / EL 5.41 A (AUTHORITATIVE: MANIFEST)'


def test_without_a_configuration_nothing_is_invented():
    final = rm.finalize(design_manifest(), dict(run_id='RUN-1'))
    assert final['run']['resolved'] is None and 'core_metadata_note' not in final


def test_manifest_dialog_and_export_show_what_ran(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    da.apply_to_project(host.project, da.design_record(KBMS, KBMS, PLE5, 1.25, None, source='test'))
    host.active_config_strip = run_gate.ActiveConfigStrip(host)
    do_run(host, tmp_path, recorded(14), configuration=run_metadata()['configuration'])
    text = run_gate.manifest_text(host)
    assert STALE in text and 'RAN AZ: current limit 5.41 A' in text and 'REQUEST AT BUILD' in text
    assert run_gate.export_record(host)['core_metadata_note'] == STALE
    meta = json.loads((panel.export()/'experiment_metadata.json').read_text(encoding='utf-8'))
    assert meta['core_metadata_note'] == STALE


# ---------------------------------------------------------------- RT1-18 SIZED / RUN VERIFIED
def sized_project():
    project = project_of(.25)
    return da.apply_to_project(project, da.design_record(KBMS, KBMS, PLE5, 1.25, None, source='test', ranked=dict(az='PASS', el='PASS')))


def test_a_sizing_pass_says_no_run_verified_it():
    line = da.hud_status(sized_project())
    assert line.startswith('DRIVE DESIGN PASS · capacity ') and line.endswith('SIZING PASS — NOT VERIFIED BY RUN')


def test_after_a_run_the_line_is_sized_plus_what_the_run_said():
    project = sized_project()
    line = da.hud_status(project, 'NOT RUN VERIFIED · RUN RESULT: REQUIREMENT 0.25° NOT MET')
    assert line.startswith('SIZED PASS · NOT RUN VERIFIED') and 'DRIVE DESIGN PASS' not in line and 'NOT VERIFIED BY RUN' not in line


@pytest.mark.parametrize('status, reason, note', [(rv.MET, None, 'RUN VERIFIED: REQUIREMENT 0.25° MET'), (rv.NOT_MET, 'x', 'NOT RUN VERIFIED · RUN RESULT: REQUIREMENT 0.25° NOT MET'),
                                                  (rv.NOT_EVALUATED, 'x', 'NOT RUN VERIFIED · RUN NOT EVALUATED')])
def test_drive_run_note_is_a_statement_of_the_completed_run(qt, status, reason, note):
    from marine_sat_sim.gui import run_gate
    data = rm.seal_result(dict(manifest(.25), run=dict(run_id='R', status='COMPLETED'), result=dict(status=status, requirement_label='0.25°', primary_reason=reason)))
    host = SimpleNamespace(project=project_of(), active_run=run_gate.ActiveRun(), active_config_strip=SimpleNamespace(current=dict(manifest_id=data['manifest_id'])))
    host.project.display = dict(host.project.display, **{run_gate.LAST_RUN_KEY: data})
    assert run_gate.drive_run_note(host) == note
    host.active_config_strip.current = dict(manifest_id='other')
    assert run_gate.drive_run_note(host) is None


def test_find_separates_sized_from_run_verified(qt, tmp_path):
    from test_master_drive_design_gui import DEMAND
    host, panel = host_with_panel(qt, tmp_path)
    host.drive_design.last_eval = dict(evaluation=dict(az=dict(result='FAIL', torque_margin=.5), el=dict(result='PASS', torque_margin=2.)), verdict={})
    panel.demands.append(DEMAND); panel.analysed_run = panel.run_key(); panel._find_drive()
    text = host.messages[-1][1]
    assert 'SIZED, NOT RUN VERIFIED — BEST VERIFIED CONFIGURATION: AZ ' in text


def test_find_says_when_the_active_drive_is_already_the_best_set(qt, tmp_path):
    from test_master_drive_design_gui import DEMAND
    host, panel = host_with_panel(qt, tmp_path)
    panel.demands.append(DEMAND); panel._find_drive(); best = panel.best_pair(panel.ranking)
    da.apply_to_project(host.project, da.design_record(best['az']['motor'], best['el']['motor'], best['gearbox'], 1.25, None, source='test'))
    panel._find_drive()
    assert 'THE ACTIVE DRIVE IS ALREADY THE BEST SIZED SET' in host.messages[-1][1]


def test_bus_voltage_difference_is_explained_from_the_catalogue():
    from marine_sat_sim.drive_design.products import library_candidates
    motor = next(m for m in library_candidates()[0] if m.id == KBMS)
    assert motor.role_override()['voltage_limit'] == motor.V_bus == pytest.approx(831.384, abs=1e-3)      # HISTORICAL binds and clips at it
    note = da.bus_note(dict(az_motor=KBMS, el_motor=KBMS))
    assert note.startswith(f'BUS {motor.V_bus:.0f} V ASSUMED') and 'HISTORICAL clips the voltage' in note and 'bus voltage UNKNOWN' in note
    assert da.bus_note(dict(az_motor=FIXTURE, el_motor=FIXTURE)) is None and da.bus_note(None) is None


def test_historical_voltage_limit_is_a_real_clip():
    from marine_sat_sim.motors.dc_motor import DCMotor, MotorParameters
    motor = DCMotor(MotorParameters(resistance_ohm=1., inductance_H=.01, kt_Nm_A=.1, ke_V_s_rad=.1, inertia_kg_m2=.01, damping_Nm_s=0., voltage_limit_V=48.))
    assert motor.applied_voltage(1000., [0., 0., 0.]) == 48.


def test_advanced_refusal_names_the_historical_assumption(qt):
    from marine_sat_sim.gui import advanced as ga
    project = project_of(); ga.store(project, ga.ADVANCED, dict(az=dict(motor=dict(record_id=KBMS)), el=dict(motor=dict(record_id=KBMS))))
    reason = ga.run_block_reason(project)
    assert 'bus voltage UNKNOWN' in reason and 'V ASSUMED' in reason and reason.endswith('Or select HISTORICAL.')


# ---------------------------------------------------------------- RT1-20 result digest
def sealed_record(tmp_path, status=rv.NOT_MET):
    data = rm.seal_result(dict(manifest(.25), run=dict(run_id='RUN-1', status='COMPLETED'), result=dict(status=status, requirement_label='0.25°', rms_deg=1.)))
    return json.loads(json.dumps(data))


def test_digest_covers_result_run_and_manifest_and_survives_json(tmp_path):
    data = sealed_record(tmp_path)
    assert rm.verified_result(data) == data['result']
    assert rm.verified_result(dict(data, result=dict(data['result'], status=rv.MET))) is None
    assert rm.verified_result(dict(data, run=dict(data['run'], run_id='RUN-2'))) is None
    assert rm.verified_result(dict(data, manifest_id='other')) is None
    unsealed = dict(data); unsealed.pop('result_hash')
    assert rm.verified_result(unsealed) is None and rm.verified_result(None) is None


def forged_host(qt, tmp_path, forge):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    strip = run_gate.ActiveConfigStrip(host); host.active_config_strip = strip; strip.resize(1300, 19)
    do_run(host, tmp_path, recorded(14))
    assert strip.status.text() == run_gate.ACTIVE_IS_LAST_RUN
    forge(host)
    run_gate.clear(host)
    return host, strip


def test_a_hand_edited_result_in_the_project_reads_not_recorded(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    def forge(host):
        host.project.display[run_gate.LAST_RUN_KEY]['result'].update(status=rv.MET, rms_deg=.01)
    host, strip = forged_host(qt, tmp_path, forge)
    assert strip.result.full_text == 'RESULT: NOT RECORDED' and run_gate.RESULT_COLOUR[rv.MET] not in strip.result.styleSheet()
    assert run_gate._last_run(host)['result'].get('status') is None and strip.next.isHidden()
    assert host.drive_design._by_run().endswith(rm.NOT_RECORDED)


def test_a_result_without_a_digest_reads_not_recorded(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, strip = forged_host(qt, tmp_path, lambda h: h.project.display[run_gate.LAST_RUN_KEY].pop('result_hash'))
    assert strip.result.full_text == 'RESULT: NOT RECORDED'


def test_side_file_gone_is_not_active_equals_last_run(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    def forge(host):
        Path(host.project.display[run_gate.LAST_RUN_KEY]['sidecar_path']).unlink()
    host, strip = forged_host(qt, tmp_path, forge)
    assert strip.status.text() == run_gate.SIDE_FILE_MISSING != run_gate.ACTIVE_IS_LAST_RUN
    assert run_gate.SIDE_FILE_MISSING in next(line for line in run_gate.manifest_text(host).splitlines() if line.startswith('SIDE FILE'))
    assert run_gate.drive_run_note(host) is None and host.drive_design._by_run() == 'NOT VERIFIED BY RUN'


def test_strip_model_side_file_missing():
    from marine_sat_sim.gui import run_gate
    last = dict(manifest_id='same', run=dict(status='COMPLETED'), result=dict(status=rv.MET), side_file_missing=True)
    assert run_gate.strip_model(run_gate.ActiveRun(), dict(manifest_id='same'), [], last)['status'] == run_gate.SIDE_FILE_MISSING
    assert run_gate.strip_model(run_gate.ActiveRun(), dict(manifest_id='same'), ['wind'], last)['status'].startswith('PENDING')


def test_a_forged_side_file_replays_as_not_recorded(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    folder = do_run(host, tmp_path, recorded(14))
    file = run_gate.sidecar_path(folder, folder.name)
    data = json.loads(file.read_text(encoding='utf-8')); data['result'].update(status=rv.MET, rms_deg=.01); file.write_text(json.dumps(data), encoding='utf-8')
    run_gate.replay_loaded(host, folder/'results.csv', dict(run_id=folder.name))
    assert host.active_run.state == run_gate.REPLAY and host.active_run.result is None and host.active_run.manifest['manifest_id'] == data['manifest_id']
    assert run_gate.strip_model(host.active_run, None, [], None)['result'].get('status') is None
    assert run_gate.hud_view(host.active_run)['result'] == 'RUN RESULT: NOT RECORDED'
    assert rv.result_line(rm.verified_result(host.active_run.manifest)) == 'RESULT: NOT RECORDED'
    text = run_gate.write_result_report(folder).read_text(encoding='utf-8')
    assert 'NOT RECORDED' in text and 'REQUIREMENT 0.25° MET' not in text


def test_a_sealed_record_replays_with_its_result(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    folder = do_run(host, tmp_path, recorded(14))
    run_gate.replay_loaded(host, folder/'results.csv', dict(run_id=folder.name))
    assert host.active_run.result['status'] == rv.NOT_MET


# ---------------------------------------------------------------- RT1-22 the panel forgets what is not on screen
@pytest.mark.parametrize('leave', ['clear', 'replay', 'new_run'])
def test_every_exit_takes_the_analysis_off_the_screen(qt, tmp_path, leave):
    from test_master_drive_design_gui import DEMAND
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    folder = do_run(host, tmp_path, recorded(14)); panel.analyse_last_run(); panel.find_drive()
    panel.comparison = dict(spec={})
    assert panel.demands and panel.ranking and panel.per_axis and panel.table.rowCount()
    if leave == 'clear':
        run_gate.clear(host)
    elif leave == 'replay':
        run_gate.replay_loaded(host, folder/'results.csv', dict(run_id=folder.name))
    else:
        do_run(host, tmp_path, recorded(20))
    assert panel.demands == [] and panel.last_eval is None and panel.ranking is None and panel.per_axis is None and panel.comparison is None
    assert panel.analysed_run is None and panel.table.rowCount() == 0 and panel.budget.toPlainText().startswith('NO ANALYSIS ON SCREEN')
    assert 'FIND SUITABLE DRIVE first' in panel.per_axis_label.text() and not panel.apply_per_axis_button.isEnabled()
    with pytest.raises(ValueError):
        panel.apply_per_axis()


def test_new_project_receives_no_advice_of_the_old_one(qt, tmp_path):
    from marine_sat_sim.gui import advanced as ga
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14)); panel.analyse_last_run(); panel.find_drive()
    host.install_project(new_project().validate_project(True))
    with pytest.raises(ValueError):
        panel.apply_per_axis()
    assert ga.stored(host.project)['mode'] == ga.HISTORICAL


def test_apply_design_keeps_the_advice_bound_to_its_run(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14)); panel.analyse_last_run(); panel.find_drive()
    key = panel.analysed_run
    panel.apply_design()
    assert panel.ranking and panel.analysed_run == key and da.active_record(host.project)


def test_a_new_run_keeps_the_record_main_reported_at_its_start(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14))
    assert panel._run_requirement == .25


# ---------------------------------------------------------------- RT1-23 CSV / MAT metadata
@pytest.mark.parametrize('kind', ['csv', 'mat'])
def test_csv_and_mat_metadata_name_the_run(qt, tmp_path, kind, monkeypatch):
    from scipy.io import loadmat
    from marine_sat_sim.gui import main as gui_main, run_gate
    from marine_sat_sim.application.service import export_csv, export_mat
    host, panel = host_with_panel(qt, tmp_path)
    do_run(host, tmp_path, recorded(14))
    path = tmp_path/f'x.{kind}'
    monkeypatch.setattr(gui_main.QFileDialog, 'getSaveFileName', staticmethod(lambda *a, **k: (str(path), '')))
    w = SimpleNamespace(replay=None, controller=host.controller, message=host.message, report_error=lambda *a: pytest.fail(str(a)), active_run=host.active_run, project=host.project)
    gui_main.MainWindow.export(w, kind)
    if kind == 'csv':
        meta = json.loads(path.with_suffix('.metadata.json').read_text(encoding='utf-8'))
    else:
        meta = json.loads(str(loadmat(path, simplify_cells=True)['metadata']['json']))
    assert meta['manifest_id'] == host.active_run.manifest['manifest_id'] and meta['requirement'] == '0.25°'
    assert meta['result']['status'] == rv.NOT_MET and meta['sidecar_path'] == host.active_run.sidecar
    assert meta['run_id'] == host.controller.metadata['run_id']          # the existing keys stay
    assert 'manifest_id' not in host.controller.metadata                 # the run's own metadata is not touched


def test_export_without_a_record_writes_not_recorded(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, _ = host_with_panel(qt, tmp_path)
    host.active_run = run_gate.ActiveRun(run_gate.REPLAY)
    stated = run_gate.export_record(host)
    assert stated['manifest_id'] == stated['requirement'] == stated['result'] == stated['sidecar_path'] == rm.NOT_RECORDED


# ---------------------------------------------------------------- RT1-24 COMPARE
def test_compare_with_advanced_selected_says_which_path_ran(qt, tmp_path, monkeypatch):
    import marine_sat_sim.gui.drive_design as gd
    from marine_sat_sim.gui import advanced as ga
    host, panel = host_with_panel(qt, tmp_path)
    da.apply_to_project(host.project, da.design_record(FIXTURE, FIXTURE, GP42C, 1.25, None, source='test'))
    ga.store(host.project, ga.ADVANCED, {})
    fake = dict(spec=dict(sea='MODERATE', wind_speed=14., wind_from_deg=225., duration_s=4.), table=[], baseline=dict(why=''), candidate=dict(why=''))
    monkeypatch.setattr(gd, 'compare', lambda spec, record, margin: fake)
    panel.compare_designs(); panel._thread.join()
    from PySide6.QtWidgets import QApplication
    QApplication.processEvents()
    assert panel.comparison['run_path'] == f'{gd.HISTORICAL_PATH} — {gd.ADVANCED_NOT_USED}'
    assert panel.budget.toPlainText().startswith(f'BASELINE vs CANDIDATE · {gd.HISTORICAL_PATH} — {gd.ADVANCED_NOT_USED}')
    assert any(gd.ADVANCED_NOT_USED in text for _, text in host.messages)


def test_compare_in_historical_is_labelled_without_the_warning(qt, tmp_path, monkeypatch):
    import marine_sat_sim.gui.drive_design as gd
    host, panel = host_with_panel(qt, tmp_path)
    da.apply_to_project(host.project, da.design_record(FIXTURE, FIXTURE, GP42C, 1.25, None, source='test'))
    fake = dict(spec=dict(sea='MODERATE', wind_speed=14., wind_from_deg=225., duration_s=4.), table=[], baseline=dict(why=''), candidate=dict(why=''))
    monkeypatch.setattr(gd, 'compare', lambda spec, record, margin: fake)
    panel.compare_designs(); panel._thread.join()
    from PySide6.QtWidgets import QApplication
    QApplication.processEvents()
    assert panel.comparison['run_path'] == gd.HISTORICAL_PATH and gd.ADVANCED_NOT_USED not in panel.budget.toPlainText()

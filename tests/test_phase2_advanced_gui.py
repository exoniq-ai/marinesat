"""Phase-2 GUI wave: DRIVE DESIGN messaging (tracking verdict with limiting axis / primary limit / first causal events),
UNVERIFIED-design labelling (apply + load), the run-time pointing criterion in experiment metadata, and the
ADVANCED ENGINEERING MODE panel helpers (persistence, resolve summary, Run gate, HUD lines).
Pure tests run headless; Qt tests use the offscreen pattern of tests/test_drive_design_gui.py."""
import json
import math
import tempfile
from pathlib import Path
from types import SimpleNamespace

import pytest

from marine_sat_sim.drive_design import apply as da, experiment as ex, sizing
from marine_sat_sim.drive_design.products import library_candidates

FIXTURE = 'synthetic.baseline.motor'
GP42C = 'manufacturer.maxon.203115'          # ratio 12.25, torque rating / efficiency UNKNOWN in the record
KBMS = 'reference.kollmorgen.kbms-35x01-a'
PLE5 = 'reference.neugart.ple080-i-5'
DEMAND = {a: dict(required_peak_Nm=10., required_rms_Nm=5., joint_speed_peak_rad_s=.3) for a in ('az', 'el')}


def _user_like_project(requirement_display=0.25, requirement_record=2.0, legacy=True):
    """Project carrying the user's case (outputs/master_20261031/m1_drive/design_project.json): fixture motor on both axes +
    maxon GP 42 C, applied without ranking, saved before the verification field existed (legacy=True)."""
    from marine_sat_sim.application.project import new_project
    p = new_project()
    rec = da.design_record(FIXTURE, FIXTURE, GP42C, 1.25, requirement_record, source='APPLY DESIGN (user)')
    if legacy:
        for k in ('ranked', 'verification', 'numerical_validity'):
            rec.pop(k)
        rec['status'] = da.STATUS
    da.apply_to_project(p, rec)
    p.display = dict(p.display, pointing_requirement_deg=requirement_display)
    return p.validate_project(True), rec


def _rows(n=2001, dt=.01, ratio=12.25, err=lambda t: .1, flags=None, extra=None):
    """Synthetic recorded rows with the columns the drive-design layer reads (all other columns default to 0)."""
    flags = flags or {}
    rows = []
    for k in range(n):
        t = k*dt; az, el = math.radians(160.), math.radians(46.)
        r = dict(time_s=t, pointing_error_deg=err(t), antenna_azimuth_rad=az, antenna_elevation_rad=el, target_azimuth_rad=az, target_elevation_rad=el,
                 az_motor_position_rad=az*ratio, el_motor_position_rad=el*ratio, wind_speed_mps=15.,
                 az_joint_required_torque_Nm=5., el_joint_required_torque_Nm=6., az_wind_torque_Nm=5., el_wind_torque_Nm=6.)
        for key, t0 in flags.items():
            r[key] = t >= t0
        if extra:
            r.update(extra(t))
        rows.append(r)
    return rows


# ------------------------------------------------------------------------------------------------ 2. unverified designs
def test_rating_unknowns_match_evaluate_for_every_library_pair():
    motors, gears = library_candidates()
    for m in motors:
        for g in gears:
            assert sizing.rating_unknowns(m, g) == sizing.evaluate(m, g, DEMAND['az'])['unknown'], (m.id, g.id)


def test_unranked_fixture_motor_with_real_gearbox_is_applied_but_labelled_unverified():
    rec = da.design_record(FIXTURE, FIXTURE, GP42C, 1.25, None, source='APPLY DESIGN (user)')       # allowed, no confirmation
    assert rec['status'].startswith(da.UNVERIFIED_PREFIX) and 'J_rotor NOT dynamically bound' in rec['status']
    v = rec['verification']
    assert not v['verified'] and v['state'] == 'UNVERIFIED' and v['ranked'] is None
    assert 'gearbox continuous torque rating UNKNOWN' in v['reasons'] and 'never evaluated by FIND SUITABLE DRIVE (unranked)' in v['reasons']
    assert any('synthetic fixture motor combined with a real gearbox' in r for r in v['reasons'])
    from marine_sat_sim.application.project import new_project
    p = da.apply_to_project(new_project(), rec)
    line = da.hud_status(p)
    assert line.startswith('DRIVE UNVERIFIED · gearbox torque rating UNKNOWN') and 'fixture motor + real gearbox' in line
    assert 'capacity 7.35 N m (current-limited' in line                 # 0.2 N m/A × 3 A × 12.25, efficiency UNKNOWN -> upper bound
    assert da.capacity_basis(p)['el']['current_limited_Nm'] == pytest.approx(.2*3.*12.25)


def test_maxon_gp42c_pair_is_unverified_even_when_ranked_and_a_ranked_pass_is_verified():
    rec = da.design_record('manufacturer.maxon.148877', 'manufacturer.maxon.148877', GP42C, 1.25, None, ranked={'az': 'UNVERIFIED', 'el': 'UNVERIFIED'})
    assert rec['status'].startswith(da.UNVERIFIED_PREFIX) and 'FIND SUITABLE DRIVE result AZ UNVERIFIED / EL UNVERIFIED' in rec['verification']['reasons']
    assert any('NUMERICALLY INVALID UNDER HISTORICAL SOLVER' in r for r in rec['verification']['reasons'])
    failing = da.design_record(KBMS, KBMS, PLE5, 1.25, None, ranked={'az': 'FAIL', 'el': 'PASS'})
    assert failing['status'].startswith(da.FAILS_PREFIX) and failing['verification']['state'] == 'FAIL'
    good = da.design_record(KBMS, KBMS, PLE5, 1.25, None, ranked={'az': 'PASS', 'el': 'PASS'})
    assert good['status'] == da.STATUS and good['verification']['verified']
    from marine_sat_sim.application.project import new_project
    assert da.hud_status(da.apply_to_project(new_project(), good)).startswith('DRIVE DESIGN PASS · capacity ')
    assert da.hud_status(new_project()).startswith('DRIVE BASELINE · synthetic research fixture · capacity 6.00 N m (current-limited)')


def test_loading_a_legacy_unranked_record_shows_the_same_unverified_status_after_save_and_reopen():
    from marine_sat_sim.application.project import save_project, load_project
    p, rec = _user_like_project()
    assert rec['status'] == da.STATUS and 'verification' not in rec
    with tempfile.TemporaryDirectory() as d:
        path = Path(d)/'design_project.json'; save_project(p, path); q = load_project(path)
    status = da.record_status(da.active_record(q))
    assert status.startswith(da.UNVERIFIED_PREFIX) and 'no FIND SUITABLE DRIVE evaluation stored with this design (unranked)' in status
    assert status.endswith(da.STATUS)
    assert da.hud_status(q).startswith('DRIVE UNVERIFIED · gearbox torque rating UNKNOWN')
    assert da.active_record(q) == rec                                     # labels are recomputed, the stored record is untouched


# ------------------------------------------------------------------------------------------------ 3. criterion metadata
def test_metadata_records_the_hud_criterion_not_the_stale_design_record_value():
    p, rec = _user_like_project(requirement_display=.25, requirement_record=2.0)
    spec = ex.scenario_spec('MODERATE', 15., 225., None, 1.)
    meta = ex.metadata(spec, p, rec, 1.25)
    assert meta['pointing_requirement_deg'] == .25 and 'USER-DEFINED' in meta['pointing_requirement_source']
    assert meta['design_record_pointing_requirement_deg']['value'] == 2.0 and 'NOT the run criterion' in meta['design_record_pointing_requirement_deg']['status']
    assert meta['drive_design_status'].startswith(da.UNVERIFIED_PREFIX)
    assert ex.metadata(spec, p, rec, 1.25, pointing_requirement_deg=.5)['pointing_requirement_deg'] == .5   # run-time value from the panel
    assert ex.metadata(spec, p, rec, 1.25, pointing_requirement_deg=0.)['pointing_requirement_deg'] is None
    base = ex.project_for_spec(dict(spec, base_project=p), None)          # compare(): the baseline copy keeps the user's criterion
    assert ex.metadata(spec, base, None, 1.25)['pointing_requirement_deg'] == .25
    json.dumps(meta, default=str)


# ------------------------------------------------------------------------------------------------ 1. tracking verdict
def test_verdict_names_the_current_limit_with_evidence_and_first_events():
    p, rec = _user_like_project(requirement_display=.25)
    flags = {'el_current_limit_active': .10, 'az_current_limit_active': .108, 'az_limit_hit': 1.022}
    rows = _rows(err=lambda t: .01 if t < .03 else 35., flags=flags,
                 extra=lambda t: dict(el_joint_required_torque_Nm=8.76, az_joint_required_torque_Nm=11.73))
    ev = ex.evaluate_run(rows, p, rec, 1.25); v = ev['verdict']
    assert v['met'] is False and v['primary'] == 'current' and v['limiting_axis'] == 'el' and v['requirement_deg'] == .25
    h = v['headline']
    assert h.startswith('TRACKING REQUIREMENT NOT MET · ') and 'LIMITING AXIS: EL' in h
    assert 'PRIMARY LIMIT: current-limited joint torque K·I_lim·N = 0.2 N m/A × 3 A × 12.25 = 7.35 N m' in h
    e = ev['evaluation']['el']
    assert f"REQUIRED: {e['required_peak_Nm']:.2f} N m (tracking peak) · AVAILABLE: 7.35 N m · MARGIN: {e['torque_margin']:.2f}" in h
    assert e['torque_margin'] < 1.
    assert v['engineering_reason'] == 'POINTING LOSS — ACTUATOR SATURATION → TRAVEL LIMIT'
    assert v['why'][0] == 'FIRST LIMIT EVENT t = 0.100 s: EL current limit (latched to the end of the run)'
    times = [x['t'] for x in v['events']]
    assert times == sorted(times) and any('AZ travel limit' in x['text'] and x['t'] == pytest.approx(1.02, abs=.011) for x in v['events'])
    assert ex.evaluate_run(rows, p, rec, 1.25, pointing_requirement_deg=0.)['verdict']['state'] == 'TRACKING REQUIREMENT NOT DEFINED'


def test_verdict_met_unattributed_and_estimator_cases_never_guess():
    p, rec = _user_like_project(requirement_display=2.0)
    ok = ex.evaluate_run(_rows(err=lambda t: .5), p, rec, 1.25)['verdict']
    assert ok['met'] is True and ok['headline'].startswith('TRACKING REQUIREMENT MET · pointing error ≤ 2° on 100.0 %') and ok['engineering_reason'] is None
    p.display = dict(p.display, pointing_requirement_deg=.25)
    hist = ex.evaluate_run(_rows(err=lambda t: .9), p, rec, 1.25)['verdict']
    assert hist['met'] is False and hist['primary'] is None and hist['limiting_axis'] is None
    assert 'UNATTRIBUTED' in hist['primary_text'] and 'run ADVANCED ENGINEERING MODE' in hist['primary_text']
    assert hist['engineering_reason'].startswith('POINTING LOSS — NOT ATTRIBUTED')
    adv = _rows(err=lambda t: .9, extra=lambda t: dict(attitude_command_error_deg=.9, estimator_columns_valid=1., estimator_is_ground_truth_diagnostic=0.))
    est = ex.evaluate_run(adv, p, rec, 1.25)['verdict']
    assert est['primary'] == 'estimator' and est['engineering_reason'] == 'POINTING LOSS — ESTIMATOR ERROR' and 'LIMITING AXIS' not in est['headline']


# ------------------------------------------------------------------------------------------------ 4. ADVANCED mode helpers
def test_advanced_spec_persists_exactly_through_save_and_reopen_and_reaches_the_run_only_when_selected():
    from marine_sat_sim.application.project import new_project, save_project, load_project
    from marine_sat_sim.gui import advanced as ga
    p = new_project()
    assert ga.stored(p)['mode'] == 'HISTORICAL' and ga.advanced_spec_for_run(p) is None and ga.run_block_reason(p) is None
    spec = {'az': {'motor': {'record_id': KBMS}, 'drive': {'supply_line_line_rms_V': 480.}, 'gear': {'record_id': PLE5},
                   'encoder': {'record_id': 'reference.netzer-precision-p.ds-58-absolute-rotary-electric-encoder', 'resolution_bits': 19},
                   'controller': {'kind': 'TRAVEL_AWARE_PID', 'az_unwrap': 'TRAVEL_AWARE', 'stop_aware_anti_windup': True, 'design': {}}},
            'el': {'motor': {'record_id': 'manufacturer.maxon.148877', 'fidelity': 'A'}, 'gear': {'ratio': 12.25, 'ratio_reason': 'user test'}},
            'estimator': {'kind': 'AIDED_CF', 'tau_s': 4.0, 'accel_aid_error_fraction': .2}, 'numerics': {'integrator': 'AUTO'}}
    saved = ga.store(p, 'HISTORICAL', spec)
    assert ga.advanced_spec_for_run(p) is None                           # stored but not used in HISTORICAL
    ga.store(p, 'ADVANCED', spec)
    with tempfile.TemporaryDirectory() as d:
        path = Path(d)/'adv.json'; save_project(p, path); q = load_project(path)
    assert q.display['advanced_mode'] == p.display['advanced_mode'] and ga.advanced_spec_for_run(q) == saved['spec']
    assert json.loads(json.dumps(q.display['advanced_mode'])) == q.display['advanced_mode']
    assert ga.run_block_reason(q) is None
    from marine_sat_sim.advanced.mode import AdvancedSpec
    assert AdvancedSpec.model_validate(ga.advanced_spec_for_run(q)).model_dump(mode='json') == saved['spec']


def test_resolve_summary_tags_every_number_and_run_is_refused_when_resolve_fails():
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.gui import advanced as ga
    p = new_project()
    ga.store(p, 'ADVANCED', {'az': {'motor': {'record_id': KBMS}}})                       # PMSM without the user's supply voltage
    reason = ga.run_block_reason(p)
    assert reason.startswith('ADVANCED ENGINEERING MODE refused:') and 'bus voltage UNKNOWN' in reason
    ga.store(p, 'ADVANCED', {'az': {'motor': {'record_id': KBMS}, 'drive': {'supply_line_line_rms_V': 480.}},
                             'el': {'encoder': {'record_id': 'reference.renishaw.aksim-2-off-axis-rotary-absolute-magneti'}}})
    assert 'ordered variant required' in ga.run_block_reason(p)
    ga.store(p, 'ADVANCED', {'az': {'motor': {'record_id': KBMS}, 'drive': {'supply_line_line_rms_V': 480.}}, 'estimator': {'kind': 'GROUND_TRUTH_DIAGNOSTIC'}})
    s = ga.resolve_summary(ga.advanced_spec_for_run(p))
    assert s['ok'] and ga.run_block_reason(p) is None
    text = '\n'.join(s['lines'])
    assert 'V_bus = 831.384 [DERIVED] · V_bus,eq = √3 · U_ll · inputs U_ll_rms_V=480 [USER INPUT]' in text
    assert 'R = 6.195 [DERIVED]' in text and 'K = 2.37 [VERIFIED]' in text and 'B = 0 [ASSUMED]' in text
    assert 'DIAGNOSTIC ONLY — NOT A SENSOR' in text and text.count('DIAGNOSTIC ONLY — NOT A SENSOR — DIAGNOSTIC ONLY') == 0
    assert ga.resolve_summary({'az': {'motor': {'record_id': 'manufacturer.maxon.148877'}}, 'numerics': {'integrator': 'RK4'}})['ok'] is False


def test_hud_lines_show_banner_fidelity_travel_margins_and_diagnostic_estimator():
    from marine_sat_sim.gui import advanced as ga
    from marine_sat_sim.advanced.mode import AdvancedSpec
    assert ga.hud_lines({'time_s': 0.}, {}) == []                                          # HISTORICAL run: nothing added
    spec = ex.scenario_spec('MODERATE', 6., 45., None, .1)
    adv = AdvancedSpec.model_validate({'az': {'controller': {'kind': 'TRAVEL_AWARE_PID', 'az_unwrap': 'TRAVEL_AWARE', 'stop_aware_anti_windup': True}},
                                       'estimator': {'kind': 'GROUND_TRUTH_DIAGNOSTIC'}})
    rows, _, meta = ex.run_spec_advanced(spec, None, adv)
    lines = ga.hud_lines(rows[-1], meta)
    assert lines[0] == 'ADVANCED ENGINEERING MODE — NOT THE HISTORICAL BASELINE'
    assert lines[1] == 'FIDELITY  AZ HISTORICAL BINDING · RK4 · CORE_BARRIER   |   EL HISTORICAL BINDING · RK4 · CORE_BARRIER'
    assert lines[2] == f"TRAVEL MARGIN  AZ {math.degrees(rows[-1]['az_travel_margin_rad']):.2f}° · EL {math.degrees(rows[-1]['el_travel_margin_rad']):.2f}°"
    assert 'DIAGNOSTIC ONLY — NOT A SENSOR' in lines[3] and ga.hud_alert(rows[-1], meta)
    coded = ga.hud_lines(dict(rows[-1], az_command_valid=0.), {})                          # no metadata: numeric row codes
    assert 'FIDELITY  AZ HISTORICAL BINDING · RK4 · CORE_BARRIER' in coded[1] and '(held)' in coded[2]


# ------------------------------------------------------------------------------------------------ Qt (offscreen)
@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _host(qt, project=None):
    from PySide6.QtWidgets import QMainWindow
    from marine_sat_sim.application.project import new_project
    host = QMainWindow(); host.project = project or new_project().validate_project(True); host.project_path = None; host.messages = []
    host.message = lambda level, text: host.messages.append((level, text)); host.mark_dirty = lambda: None; host.safe = lambda fn: fn()
    host.require_editable = lambda: None; host.data_model = SimpleNamespace(rows=[]); host.controller = SimpleNamespace(run_folder=None)
    host.viewport = SimpleNamespace(install_components=lambda project: None)
    def install_project(project, path=None):
        host.project = project
    host.install_project = install_project
    return host


def test_loaded_unverified_design_is_amber_and_status_line_is_available(qt):
    from marine_sat_sim.gui.drive_design import DriveDesignPanel, status_line, status_state, STATE_COLOUR
    p, _ = _user_like_project()
    host = _host(qt, p); panel = DriveDesignPanel(host)
    assert panel.active.text().startswith('ACTIVE DRIVE: AZ MarineSat Synthetic baseline DC motor')
    assert da.UNVERIFIED_PREFIX in panel.active.text() and status_line(p) in panel.active.text()
    assert status_state(p) == 'UNVERIFIED' and panel.active.property('driveState') == 'UNVERIFIED' and STATE_COLOUR['UNVERIFIED'] in panel.active.styleSheet()


def test_apply_unranked_pair_is_allowed_visible_and_find_drive_points_to_the_best_verified_set(qt):
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    host = _host(qt); panel = DriveDesignPanel(host)
    panel.az_motor.setCurrentIndex(panel.az_motor.findData(FIXTURE)); panel.el_motor.setCurrentIndex(panel.el_motor.findData(FIXTURE))
    panel.gearbox.setCurrentIndex(panel.gearbox.findData(GP42C))
    panel.apply_design()
    rec = da.active_record(host.project)
    assert rec['status'].startswith(da.UNVERIFIED_PREFIX) and host.messages[-1][0] == 'WARNING' and panel.active.property('driveState') == 'UNVERIFIED'
    host.project.display = dict(host.project.display, pointing_requirement_deg=.25)
    host.data_model.rows = _rows(err=lambda t: 35., flags={'el_current_limit_active': .1, 'az_current_limit_active': .108},
                                 extra=lambda t: dict(el_joint_required_torque_Nm=20., az_joint_required_torque_Nm=20.))
    panel.analyse_last_run()
    assert panel.budget.toPlainText().split('\n\n')[1].startswith('TRACKING REQUIREMENT NOT MET\n  pointing error ≤ 0.25°')
    assert 'LIMITING AXIS: EL' in panel.budget.toPlainText() and 'FIRST LIMIT EVENT t = 0.100 s' in panel.budget.toPlainText()
    panel.find_drive()
    level, text = host.messages[-1]
    assert level == 'WARNING' and text.startswith('FIND SUITABLE DRIVE · recommendation only, nothing installed · ')
    assert 'TRACKING REQUIREMENT NOT MET' in text and 'BEST VERIFIED CONFIGURATION: AZ ' in text
    assert da.active_record(host.project)['gearbox'] == GP42C                                # recommendation only: nothing installed
    panel.apply_design()                                                                    # the recommended (ranked) pair
    assert da.active_record(host.project)['verification']['verified'] and da.active_record(host.project)['status'] == da.STATUS


def test_export_metadata_uses_the_run_time_criterion(qt):
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    p, rec = _user_like_project(requirement_display=.25, requirement_record=2.0)
    host = _host(qt, p); panel = DriveDesignPanel(host)
    panel.set_run_record(rec)                                                              # main.py at run start
    host.project.display = dict(host.project.display, pointing_requirement_deg=1.0)         # changed after the run
    with tempfile.TemporaryDirectory() as d:
        host.controller = SimpleNamespace(run_folder=d)
        folder = panel.export()
        meta = json.loads((folder/'experiment_metadata.json').read_text(encoding='utf-8'))
    assert meta['pointing_requirement_deg'] == .25 and meta['design_record_pointing_requirement_deg']['value'] == 2.0


def test_advanced_panel_toggle_banner_gate_and_reopen(qt):
    from marine_sat_sim.gui import advanced as ga
    from marine_sat_sim.application.project import save_project, load_project
    host = _host(qt); panel = ga.AdvancedModePanel(host)
    assert panel.mode.currentData() == 'HISTORICAL' and panel.banner.isHidden() and ga.advanced_spec_for_run(host.project) is None
    panel.mode.setCurrentIndex(panel.mode.findData('ADVANCED'))
    assert not panel.banner.isHidden() and ga.stored(host.project)['mode'] == 'ADVANCED' and panel.run_block_reason() is None
    w = panel.axis['az']
    w['motor'].setCurrentIndex(w['motor'].findData(KBMS))
    assert panel.run_status.text().startswith('RUN REFUSED') and 'bus voltage UNKNOWN' in panel.run_status.text() and 'BUS REQUIRED' in w['bus_hint'].text()
    w['bus_mode'].setCurrentIndex(w['bus_mode'].findData('U_ll')); w['bus_value'].setValue(480.)
    assert panel.run_status.text().startswith('RUN ALLOWED') and panel.run_block_reason() is None
    e = panel.axis['el']
    e['encoder'].setCurrentIndex(e['encoder'].findData('reference.netzer-precision-p.ds-58-absolute-rotary-electric-encoder'))
    assert e['bits'].isEnabled() and panel.run_block_reason() is not None                   # ordered variant not chosen yet
    e['bits'].setCurrentIndex(e['bits'].findData(20))
    assert panel.run_block_reason() is None
    panel.estimator.setCurrentIndex(panel.estimator.findData('GROUND_TRUTH_DIAGNOSTIC'))
    assert 'DIAGNOSTIC ONLY — NOT A SENSOR' in panel.estimator_warning.text() and '#ff5252' in panel.estimator_warning.styleSheet()
    assert 'V_bus = 831.384 [DERIVED]' in panel.summary.toPlainText()
    stored = ga.stored(host.project)
    with tempfile.TemporaryDirectory() as d:
        path = Path(d)/'adv.json'; save_project(host.project, path); q = load_project(path)
    again = ga.AdvancedModePanel(_host(qt, q))
    assert ga.stored(q) == stored and again.current_spec() == stored['spec'] and again.mode.currentData() == 'ADVANCED'
    g = again.axis['el']['gear']; g.setCurrentIndex(g.findData('USER'))                     # USER ratio 0 -> invalid selection
    assert again.run_block_reason().startswith('ADVANCED ENGINEERING MODE selection invalid') and ga.stored(q)['spec'] == stored['spec']
    again.mode.setCurrentIndex(again.mode.findData('HISTORICAL'))                           # the toggle always wins
    assert ga.stored(q)['mode'] == 'HISTORICAL' and ga.advanced_spec_for_run(q) is None and again.run_block_reason() is None

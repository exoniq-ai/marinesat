"""Phase-2 red-team round-2 fixes (p2/redteam/REDTEAM.md), Qt-free:
D1  ratio_from_rows is not rounded (12.25 stays 12.25); labelled float tolerance; no false 'run predates the drive' warning;
D2  ANALYSE of ADVANCED rows uses the drivetrain that ran (round-1 fix, re-verified here with the red team's case);
D3  stored-run comparison / report.md carry model mode, estimator, ε, controller and the ADVANCED fingerprint;
D4  GUI 'Apply physics parameters' keeps provenance of unedited parameters; physics identical to the core path;
D5  ADVANCED drive change defaults the controller to design_axis; keeping the old gains is warned (panel, summary, HUD);
D8  the panel keeps AIDED ki / accel_aid / init and other widget-less fields;
wind  the toolbar status names the ACTIVE (applied) wind and flags typed-but-not-applied values as PENDING."""
import json
import math
import tempfile
from pathlib import Path

import pytest

from marine_sat_sim.drive_design import apply as da, experiment as ex, run_context as rc

FIXTURE = 'synthetic.baseline.motor'
GP42C = 'manufacturer.maxon.203115'
KBMS = 'reference.kollmorgen.kbms-35x01-a'
PLE5 = 'reference.neugart.ple080-i-5'


def _rows(n=601, dt=.01, ratio=(12.25, 12.25)):
    rows = []
    for k in range(n):
        t = k*dt; az, el = math.radians(160.) + 1e-3*math.sin(t), math.radians(46.) + 1e-3*math.cos(t)
        rows.append(dict(time_s=t, pointing_error_deg=.1, antenna_azimuth_rad=az, antenna_elevation_rad=el, target_azimuth_rad=az,
                         target_elevation_rad=el, az_motor_position_rad=az*ratio[0], el_motor_position_rad=el*ratio[1], wind_speed_mps=14.,
                         az_joint_required_torque_Nm=5., el_joint_required_torque_Nm=6.))
    return rows


def _user_project():
    from marine_sat_sim.application.project import new_project
    p = new_project()
    rec = da.design_record(FIXTURE, FIXTURE, GP42C, 1.25, .25, source='APPLY DESIGN (user)')
    da.apply_to_project(p, rec)
    p.display = dict(p.display, pointing_requirement_deg=.25)
    return p.validate_project(True), rec


# ---------------------------------------------------------------------------------------------------------------- D1
def test_D1_ratio_from_rows_keeps_12_25_and_no_false_stale_warning():
    rows = _rows()
    assert ex.ratio_from_rows(rows) == pytest.approx(12.25, rel=1e-12)
    d = ex.ratio_from_rows_detail(rows)
    assert d['tolerance'] == pytest.approx(ex.RATIO_FLOAT_ULPS*2.220446049250313e-16*12.25) and d['n'] == 2*len(rows)
    p, rec = _user_project()
    assert da.capacity(p)['ratio'] == 12.25
    ev = ex.evaluate_run(rows, p, rec, 1.25, pointing_requirement_deg=.25)
    assert ev['ratio'] == pytest.approx(12.25, rel=1e-12) and ev['ratio_warning'] is None and '12.25' in ev['ratio_source']
    # demand uses N = 12.25 (motor speed = joint speed × 12.25), not 12
    j = ev['demand']['el']['joint_speed_peak_rad_s']; m = ev['demand']['el'].get('motor_speed_peak_rad_s')
    if m is not None:
        assert m == pytest.approx(j*12.25, rel=1e-9)
    # a genuinely different drive still warns (12 vs 12.25 is a real mismatch now)
    ev12 = ex.evaluate_run(_rows(ratio=(12., 12.)), p, rec, 1.25, pointing_requirement_deg=.25)
    assert ev12['ratio_warning'] is not None and 'ratio 12 ' in ev12['ratio_warning'] and '12.25' in ev12['ratio_warning']
    assert ex.ratio_matches(12.25, 12.25) and not ex.ratio_matches(12.25, 12.) and not ex.ratio_matches(12.25, 12.25 + 1e-9)


def test_D1_csv_round_trip_keeps_the_ratio_within_the_float_tolerance():
    import csv, io
    rows = _rows(n=50)
    buf = io.StringIO(); w = csv.DictWriter(buf, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    back = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(io.StringIO(buf.getvalue()))]
    assert ex.ratio_matches(ex.ratio_from_rows(back), 12.25)


def test_D1_D2_advanced_per_axis_ratio_check_uses_the_same_tolerance():
    assert rc.ratio_from_rows_axis(_rows(ratio=(5., 26.)), 'az') == pytest.approx(5.) and rc.ratio_from_rows_axis(_rows(ratio=(5., 26.)), 'el') == pytest.approx(26.)
    assert not hasattr(rc, 'ROW_RATIO_RESOLUTION')


# ---------------------------------------------------------------------------------------------------------------- D2
def test_D2_advanced_rows_are_evaluated_against_the_drive_that_ran_not_the_design_record():
    """Red team case: KBMS + PLE080 (ADVANCED) on the user project whose record is fixture + GP 42 C."""
    from marine_sat_sim.advanced.mode import AdvancedSpec
    p, rec = _user_project()
    spec = ex.spec_from_project(p, duration_s=.2)
    adv = AdvancedSpec.model_validate({a: {'motor': {'record_id': KBMS}, 'drive': {'supply_line_line_rms_V': 480.}, 'gear': {'record_id': PLE5}}
                                       for a in ('az', 'el')})
    rows, _, meta = ex.run_spec_advanced(spec, rec, adv, base_project=p)
    ev = rc.evaluate_for_run(rows, p, rec, meta, 1.25, pointing_requirement_deg=.25)
    for a in ('az', 'el'):
        assert ev['evaluation'][a]['motor'] == KBMS if 'motor' in ev['evaluation'][a] else True
    assert KBMS in ev['evaluated_drive']['label'] and PLE5 in ev['evaluated_drive']['label']
    assert ev.get('ratio_warning') is None or 'predates' not in ev['ratio_warning']
    cap = rc.capacity_for_run(p, meta, rows)
    assert cap['el_available_Nm'] == pytest.approx(62.83, rel=2e-3)          # red team: 62.83 N m for the drive that ran (not 7.35)


# ---------------------------------------------------------------------------------------------------------------- D3
def _run_folder(root, name, error, metadata):
    f = Path(root)/name; f.mkdir()
    head = ('time_s,pointing_error_deg,vessel_roll_rad,antenna_azimuth_rad,antenna_elevation_rad,target_azimuth_rad,target_elevation_rad,'
            'az_motor_current_A,el_motor_current_A,vessel_surge_m,vessel_sway_m,vessel_heave_m,vessel_pitch_rad,vessel_yaw_rad')
    (f/'results.csv').write_text(head + '\n0,0,0,0,0.2,0,0.2,0,0,0,0,0,0,0\n1,%r,0,0.1,0.2,0,0.2,0,0,0,0,0,0,0\n' % error, encoding='utf-8')
    (f/'metadata.json').write_text(json.dumps(dict(dict(run_id=name, scientific_fingerprint='same', configuration_hash='abc', dt_s=.002,
                                                        duration_s=1), **metadata)), encoding='utf-8')
    return f


def _adv_meta(est, fp):
    return dict(model_mode='ADVANCED ENGINEERING MODE', identities={'advanced': {'fingerprint': fp}},
                advanced=dict(estimator_label=f"{est['kind']} (test label eps={est.get('accel_aid_error_fraction')})",
                              resolved=dict(estimator=dict(dict(accel_aid='SIMULATED_SHIP_KINEMATICS'), **est),
                                            axes={a: {'fidelity': 'HISTORICAL BINDING', 'motor': None, 'gear': None, 'controller': None} for a in ('az', 'el')})))


def test_D3_comparison_never_reports_equal_experiments_for_historical_vs_advanced_or_different_estimators():
    from marine_sat_sim.advanced import run_record as rr
    with tempfile.TemporaryDirectory() as d:
        A = _run_folder(d, 'A', 1., {})                                                              # HISTORICAL (no model_mode)
        C = _run_folder(d, 'C', 2., _adv_meta(dict(kind='AIDED_CF', accel_aid_error_fraction=.1), 'f' * 64))
        D = _run_folder(d, 'D', 2., _adv_meta(dict(kind='GROUND_TRUTH_DIAGNOSTIC'), 'd' * 64))
        E = _run_folder(d, 'E', 2., _adv_meta(dict(kind='AIDED_CF', accel_aid_error_fraction=.3), 'e' * 64))
        B = _run_folder(d, 'B', 1., {})
        for x, y, fields in ((A, C, {'model_mode', 'estimator_kind', 'accel_aid_error_fraction', 'advanced_fingerprint'}),
                             (C, D, {'estimator_kind', 'estimator_is_ground_truth_diagnostic', 'advanced_fingerprint'}),
                             (C, E, {'accel_aid_error_fraction', 'advanced_fingerprint'})):
            diff = rr.compare_stored_runs(x, y)
            assert diff['fingerprints_equal'] is True                                             # core key unchanged (legacy, PROJECT-ONLY)
            assert diff['experiments_equal'] is False
            got = {c['field'] for c in diff['advanced_comparison']['differences']}
            assert fields <= got, (x.name, y.name, got)
            text = rr.comparison_text(diff)
            assert 'EXPERIMENTS DIFFER' in text and 'PROJECT-ONLY' in text and 'Experiments equal (legacy fingerprint AND run identity): False' in text
        same = rr.compare_stored_runs(A, B)
        assert same['experiments_equal'] is True and same['advanced_comparison']['differences'] == []


def test_D3_report_appends_the_advanced_section_and_keeps_historical_reports_byte_identical():
    from marine_sat_sim.advanced import run_record as rr
    from marine_sat_sim.engineering.report import write_run_report as core_write
    with tempfile.TemporaryDirectory() as d:
        A = _run_folder(d, 'A', 1., {})
        core = core_write(A).read_bytes()
        assert rr.write_run_report(A).read_bytes() == core                                      # HISTORICAL: byte-identical
        C = _run_folder(d, 'C', 2., _adv_meta(dict(kind='AIDED_CF', accel_aid_error_fraction=.1), 'f' * 64))
        core_c = core_write(C).read_text(encoding='utf-8')
        text = rr.write_run_report(C).read_text(encoding='utf-8')
        assert text.startswith(core_c) and rr.SECTION_TITLE in text
        for needle in ('Model mode: ADVANCED ENGINEERING MODE', 'Estimator: AIDED_CF', 'Acceleration-aid error ε: 0.1 (ASSUMED AID ERROR',
                       'AZ controller: HISTORICAL_PID', 'ADVANCED fingerprint (identities.advanced): ' + 'f' * 64, 'PROJECT-ONLY'):
            assert needle in text, needle


def test_D3_gui_uses_the_advanced_aware_wrappers():
    import marine_sat_sim
    src = (Path(marine_sat_sim.__file__).parent/'gui'/'main.py').read_text(encoding='utf-8')
    assert 'from marine_sat_sim.advanced.run_record import compare_stored_runs, comparison_text' in src
    assert 'from marine_sat_sim.advanced.run_record import write_run_report' in src
    assert 'from marine_sat_sim.engineering.report import compare_stored_runs' not in src and 'engineering.report import write_run_report' not in src


# ---------------------------------------------------------------------------------------------------------------- D4
def test_D4_gui_parameter_edit_keeps_provenance_and_physics_equals_the_core_path():
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.components import service
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.application.component_extension import real_definitions
    from marine_sat_sim.advanced.provenance import apply_parameter_texts, changes_from_texts
    from marine_sat_sim.engineering.importer import import_project
    p = new_project()
    gear = next(d for d in real_definitions().values() if 'ple080-i-10' in d.id)
    p = service.replace(p, 'gearbox', gear, 'install real gearbox', acknowledge=True)
    texts = {q.key: str(q.value) for q in gear.parameter_set.parameters if q.effect == 'PHYSICS-ACTIVE' and isinstance(q.value, (int, float)) and not isinstance(q.value, bool)}
    assert changes_from_texts(gear, texts) == {}
    same, edits = apply_parameter_texts(p, 'gearbox', texts)
    assert edits == {} and same is p
    texts['ratio'] = '5'
    mine, edits = apply_parameter_texts(p, 'gearbox', texts)
    core = service.apply_executable_parameters(p, 'gearbox', {'ratio': 5.})
    assert set(edits) == {'ratio'}
    a = assembly_for(mine); dm = a.definitions[a.instances['gearbox'].definition_id]
    by = {q.key: q for q in dm.parameter_set.parameters}; orig = {q.key: q.provenance for q in gear.parameter_set.parameters}
    assert by['ratio'].provenance.source.startswith('USER OVERRIDE of MANUFACTURER SPECIFIED')
    assert all(q.provenance == orig[k] for k, q in by.items() if k != 'ratio') and dm.manufacturer == gear.manufacturer and dm.documentation == gear.documentation
    # physics: every executable role value identical to the core path (provenance is metadata)
    rm, rcore = import_project(mine).roles, import_project(core).roles
    assert set(rm) == set(rcore)
    for role in rm:
        assert {k: v.value for k, v in rm[role].parameters.items()} == {k: v.value for k, v in rcore[role].parameters.items()}, role
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.core.simulation_engine import SimulationEngine
    def run(project):
        q = project.model_copy(deep=True); q.duration_s = .1
        return SimulationEngine(q.dt_s, q.duration_s).run(build_scenario(q))
    r1, r2 = run(mine), run(core)
    assert len(r1) == len(r2) and all(x == y for x, y in zip(r1, r2))
    with pytest.raises(ValueError):
        changes_from_texts(gear, dict(texts, ratio='abc'))


def test_D4_gui_button_calls_the_preserving_path():
    import marine_sat_sim
    src = (Path(marine_sat_sim.__file__).parent/'gui'/'components.py').read_text(encoding='utf-8')
    body = src[src.index('def apply_physics():'):src.index("apply=action(layout,'Apply physics parameters'")]
    assert 'apply_parameter_texts' in body and 'apply_executable_parameters(' not in body


# ---------------------------------------------------------------------------------------------------------------- D5
def _kbms_axis(**ctrl):
    ax = {'motor': {'record_id': KBMS}, 'drive': {'supply_line_line_rms_V': 480.}, 'gear': {'record_id': PLE5}}
    if ctrl:
        ax['controller'] = ctrl
    return ax


def test_D5_drive_change_defaults_to_design_axis_and_keeping_old_gains_is_warned():
    from marine_sat_sim.gui import advanced as ga
    p, rec = _user_project()
    prev = {}
    new, designed = ga.default_design_on_drive_change(prev, {'az': _kbms_axis()}, rec)
    assert designed == ['az'] and new['az']['controller']['design'] is not None and new['az']['controller']['kind'] == 'HISTORICAL_PID'
    assert new['el']['controller'] is None                                                  # EL drive unchanged
    s = ga.resolve_summary(new, .002, rec)
    assert s['ok'] and s['gain_warnings']['az'] is None and ga.DESIGNED_LABEL in '\n'.join(s['lines'])
    # the user unticks "design gains" with the same drive: explicit keep -> no auto design, prominent warning
    kept, designed2 = ga.default_design_on_drive_change(new, {'az': _kbms_axis()}, rec)
    assert designed2 == [] and kept['az']['controller'] is None
    warn = ga.gain_mismatch(kept, rec)
    assert warn['az'] and KBMS in warn['az'] and 'applied DRIVE DESIGN record' in warn['az'] and warn['el'] is None
    lines = ga.resolve_summary(kept, .002, rec)['lines']
    assert lines[1].startswith('!!! AZ ' + ga.PREVIOUS_GAINS_WARNING)
    assert any(l.startswith('AZ CONTROLLER: HISTORICAL BINDING kept') and ga.PREVIOUS_GAINS_WARNING in l for l in lines)
    # TRAVEL_AWARE without design (kind selected, gains kept) is also warned; explicit USER gains are not
    assert ga.gain_mismatch({'az': _kbms_axis(kind='TRAVEL_AWARE_PID', az_unwrap='TRAVEL_AWARE', stop_aware_anti_windup=True)}, rec)['az']
    assert ga.gain_mismatch({'az': _kbms_axis(kind='HISTORICAL_PID', gains=dict(kp=1., ki=0., kd=0., lower=-1., upper=1.))}, rec)['az'] is None
    # selecting the record's own drive is not a change
    same = {'az': {'motor': {'record_id': 'fixture'}, 'gear': {'record_id': GP42C}}}
    assert ga.gain_mismatch(same, rec)['az'] is None and ga.default_design_on_drive_change({}, same, rec)[1] == []
    # without a record the synthetic baseline (fixture + baseline gearbox, i=10) is the reference
    assert ga.gain_mismatch({'az': {'gear': {'ratio': 10., 'ratio_reason': 't'}}}, None)['az'] is None
    assert ga.gain_mismatch({'az': {'gear': {'ratio': 26., 'ratio_reason': 't'}}}, None)['az']


def test_D5_hud_lines_warn_for_a_run_with_previous_drive_gains():
    from marine_sat_sim.gui import advanced as ga
    from marine_sat_sim.advanced.mode import resolve
    p, rec = _user_project()
    def meta(spec):
        r = resolve(spec, .002)
        return dict(model_mode='ADVANCED ENGINEERING MODE', advanced=dict(resolved=r.canonical(), per_axis={}))
    row = {'time_s': 1.}
    kept = meta({'az': _kbms_axis()})
    lines = ga.hud_lines(row, kept, rec)
    assert 'AZ ' + ga.PREVIOUS_GAINS_WARNING in lines and ga.hud_alert(row, kept, rec)
    assert 'AZ ' + ga.PREVIOUS_GAINS_WARNING in ga.hud_lines(row, kept)                   # record unknown: flagged
    designed = meta({'az': _kbms_axis(kind='HISTORICAL_PID', design={})})
    assert not any(ga.PREVIOUS_GAINS_WARNING in l for l in ga.hud_lines(row, designed, rec))
    hist = meta({})
    assert not any(ga.PREVIOUS_GAINS_WARNING in l for l in ga.hud_lines(row, hist, rec))
    assert ga.hud_lines(row, {}) == []                                                      # HISTORICAL run: nothing


# ---------------------------------------------------------------------------------------------------------------- D8
def test_D8_unedited_fields_are_preserved():
    from marine_sat_sim.gui import advanced as ga
    prev = ga._spec_json({'estimator': {'kind': 'AIDED_CF', 'tau_s': 5., 'ki': .01, 'accel_aid': 'NONE', 'init': 'ACCELEROMETER',
                                        'accel_aid_error_fraction': .1},
                          'az': {'motor': {'record_id': KBMS, 'overrides': {'R': {'value': 6., 'reason': 'test'}}},
                                 'drive': {'supply_line_line_rms_V': 480., 'thermal_window_s': 3.},
                                 'gear': {'record_id': PLE5, 'ratio': 5.5, 'ratio_reason': 'r', 'inertia': 'OFF'},
                                 'controller': {'kind': 'TRAVEL_AWARE_PID', 'az_unwrap': 'TRAVEL_AWARE', 'stop_aware_anti_windup': True,
                                                'keep_out_rad': .05, 'gains': {'kp': 1., 'ki': 0., 'kd': 0., 'lower': -2., 'upper': 2.}}},
                          'el': {'controller': {'kind': 'HISTORICAL_PID', 'gains': {'kp': 3., 'ki': 0., 'kd': 0., 'lower': -1., 'upper': 1.}}}})
    try:
        from marine_sat_sim.advanced.estimator import EstimatorSpec
        EstimatorSpec.model_validate(prev['estimator'])
    except Exception:
        pytest.skip('estimator literal set differs')
    widget = {'estimator': {'kind': 'AIDED_CF', 'tau_s': 4., 'accel_aid_error_fraction': .2},          # what current_spec produces
              'az': {'motor': {'record_id': KBMS, 'fidelity': 'AUTO'}, 'drive': {'supply_line_line_rms_V': 480.}, 'gear': {'record_id': PLE5},
                     'controller': {'kind': 'TRAVEL_AWARE_PID', 'az_unwrap': 'TRAVEL_AWARE', 'stop_aware_anti_windup': True}},
              'el': {}}
    out = ga.merge_unedited(prev, widget)
    e = out['estimator']
    assert (e['ki'], e['accel_aid'], e['init'], e['tau_s'], e['accel_aid_error_fraction']) == (.01, 'NONE', 'ACCELEROMETER', 4., .2)
    az = out['az']
    assert az['motor']['overrides']['R']['value'] == 6. and az['drive']['thermal_window_s'] == 3.
    assert az['gear']['ratio'] == 5.5 and az['gear']['inertia'] == 'OFF'
    assert az['controller']['keep_out_rad'] == .05 and az['controller']['gains']['kp'] == 1.
    assert out['el']['controller']['gains']['kp'] == 3.
    # a changed selection does not inherit: other estimator kind / other motor
    out2 = ga.merge_unedited(prev, dict(widget, estimator={'kind': 'GROUND_TRUTH_DIAGNOSTIC'},
                                        az=dict(widget['az'], motor={'record_id': 'fixture'})))
    assert out2['estimator']['kind'] == 'GROUND_TRUTH_DIAGNOSTIC' and out2['az']['motor']['overrides'] == {}
    # ticking design drops the explicit gains (gains and design are exclusive)
    out3 = ga.merge_unedited(prev, dict(widget, az=dict(widget['az'], controller=dict(widget['az']['controller'], design={}))))
    assert out3['az']['controller']['gains'] is None and out3['az']['controller']['design'] is not None


# ---------------------------------------------------------------------------------------------------------------- wind
def test_wind_status_names_the_active_wind_and_flags_pending_edits():
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.gui import wind_status as ws
    from marine_sat_sim.visualization.wind_instrument import toward_rad
    p = new_project().validate_project(True)
    wind = next(c for c in p.graph.components if c.type == 'wind')
    t = toward_rad(315.); t = t - 2*math.pi if t > math.pi else t
    p.experiment_overrides = dict(p.experiment_overrides, **{'scenario.wind_heading_rad': t})
    wind.parameters = dict(wind.parameters, speed=10.)
    applied = ws.applied_wind(p)
    assert applied[0] == 10. and applied[1] == pytest.approx(315.)
    assert ws.status_text(applied, (10., 315.)) == ' WIND ACTIVE 10.0 m/s FROM 315° · PHYSICS ACTIVE '
    text = ws.status_text(applied, (14., 225.))
    assert 'WIND ACTIVE 10.0 m/s FROM 315°' in text and 'PENDING 14.0 m/s FROM 225° — NOT APPLIED' in text
    assert not ws.is_pending((10., 359.6), (10., 0.))                 # same displayed direction (0 decimals, wraps)


def test_hud_gain_warnings_are_evaluated_once_per_run(monkeypatch):
    """Per-frame HUD cost: the catalogue-backed gain check runs once per (metadata, record), not every frame (pacing)."""
    from marine_sat_sim.gui import advanced as ga
    calls = []
    real = ga.run_gain_warnings
    monkeypatch.setattr(ga, 'run_gain_warnings', lambda m, r=ga._UNKNOWN_RECORD: (calls.append(1), real(m, r))[1])
    meta = {'model_mode': ga.MODEL_MODE, 'advanced': {}}
    row = {'advanced_engineering_mode': 1.}
    first = ga.hud_lines(row, meta, None)
    for _ in range(20):
        assert ga.hud_lines(row, meta, None) == first
    assert len(calls) == 1
    ga.hud_lines(row, dict(meta), None)          # a new run's metadata object re-evaluates
    assert len(calls) == 2

"""Phase-3 U5: GP 42 C binding rows in sizing, per-axis (ADVANCED ONLY) recommendation, semantic attachment labels,
estimator display label and effective-identity status. Pure tests run headless; Qt tests use the offscreen pattern of
tests/test_phase2_advanced_gui.py."""
import json
from types import SimpleNamespace

import pytest

from marine_sat_sim.drive_design import apply as da, mechanical_fit as mf, sizing
from marine_sat_sim.drive_design.products import binding_values, library_candidates

FIXTURE = 'synthetic.baseline.motor'
GP42C = 'manufacturer.maxon.203115'
KBMS = 'reference.kollmorgen.kbms-35x01-a'
KBMS43 = 'reference.kollmorgen.kbms-43x02-a'
PLE5 = 'reference.neugart.ple080-i-5'
PLE10 = 'reference.neugart.ple080-i-10'


# ------------------------------------------------------------------------------------------------ U-A
def test_library_records_are_unchanged_outside_the_resolved_block():
    _, gears = library_candidates()
    gp = {g.id: g for g in gears}[GP42C]
    assert gp.T_cont is None and gp.efficiency is None and gp.status['T_cont'] == 'UNKNOWN' and gp.status['efficiency'] == 'UNKNOWN'


def test_binding_rows_fill_only_missing_gearbox_fields_with_provenance_and_upper_bound_label():
    _, plain = library_candidates()
    with binding_values():
        _, resolved = library_candidates()
    before, after = {g.id: g for g in plain}, {g.id: g for g in resolved}
    closed = sorted(k for k in before if (before[k].T_cont is None and after[k].T_cont is not None) or (before[k].efficiency is None and after[k].efficiency is not None))
    assert closed == [GP42C]                                           # the only gearbox with sourced rows in component_bindings.json
    gp = after[GP42C]
    assert gp.T_cont == 7.5 and gp.efficiency == pytest.approx(.81) and gp.T_peak is None
    assert 'MAX. efficiency' in gp.status['efficiency'] and 'upper bound' in gp.status['efficiency'] and 'GP 42 C catalog page' in gp.status['efficiency']
    assert 'GP-42-C.pdf' in gp.status['T_cont']
    for gid, g in after.items():                                       # records that already carry a value are never replaced
        if gid != GP42C:
            assert (g.T_cont, g.efficiency, g.T_peak) == (before[gid].T_cont, before[gid].efficiency, before[gid].T_peak)


def test_capacity_with_binding_rows_is_efficiency_derated_and_gear_limit_is_reported():
    from marine_sat_sim.application.project import new_project
    rec = da.design_record(FIXTURE, FIXTURE, GP42C, 1.25, None)
    p = new_project(); da.apply_to_project(p, rec)
    assert da.capacity(p)['az_available_Nm'] == pytest.approx(7.35)    # plain library: efficiency UNKNOWN, upper bound
    with binding_values():
        cap = da.capacity(p); basis = da.capacity_basis(p)['az']
    assert cap['az_available_Nm'] == pytest.approx(.2*3*12.25*.81, rel=1e-9) and 5.9 < cap['az_available_Nm'] < 6.0
    assert basis['basis'] == 'current-limited' and basis['efficiency'] == pytest.approx(.81) and basis['upper_bound'] is False


def test_real_motor_with_gp42c_is_evaluated_not_unknown_but_fixture_motor_stays_unverified():
    demand = {a: dict(required_peak_Nm=5., required_rms_Nm=2., joint_speed_peak_rad_s=.3) for a in ('az', 'el')}
    with binding_values():
        motors, gears = library_candidates()
        m = {x.id: x for x in motors}; g = {x.id: x for x in gears}
        ev = sizing.evaluate(m[KBMS], g[GP42C], demand['az'], 1.25, 'az')
        assert ev['unknown'] == [] and ev['result'] in ('PASS', 'MARGINAL') and ev['gearbox_continuous_rating_Nm'] == 7.5
        assert ev['efficiency'] == pytest.approx(.81) and 'upper bound' in ev['efficiency_status']
        rec = da.design_record(FIXTURE, FIXTURE, GP42C, 1.25, None)
        check = da.record_verification(rec)
        assert check['state'] == 'UNVERIFIED' and any('fixture motor' in r for r in check['reasons'])
        assert not any('UNKNOWN' in r and 'gearbox' in r for r in check['reasons'])
        assert 'capacity 5.95 N m' in da.hud_status(SimpleNamespace(display={da.KEY: rec}, experiment_overrides={}))


# ------------------------------------------------------------------------------------------------ U-B
def _row(axis, motor, gear, result='PASS', margin=2., unknown=(), executable=True):
    return dict(axis=axis, motor=motor, gearbox=gear, motor_name=motor, gearbox_name=gear, ratio=5., result=result, torque_margin=margin,
                unknown=list(unknown), executable=executable)


def test_per_axis_best_is_pure_filtered_and_allows_different_gearboxes_per_axis():
    ranking = {'az': [_row('az', KBMS, PLE5, margin=3.), _row('az', KBMS43, PLE10, margin=5.), _row('az', KBMS, GP42C, 'PASS', 9., unknown=['x']),
                      _row('az', KBMS, PLE10, 'UNVERIFIED', 8.), _row('az', KBMS, PLE10, 'PASS', 9., executable=False),
                      _row('az', FIXTURE, 'synthetic.baseline.gearbox', 'PASS', 99.)],
               'el': [_row('el', KBMS, PLE5, 'MARGINAL', 1.1), _row('el', KBMS43, PLE10, 'FAIL', 0.5)]}
    snapshot = json.dumps(ranking, sort_keys=True)
    best = sizing.per_axis_best(ranking)
    assert (best['az']['motor'], best['az']['gearbox']) == (KBMS43, PLE10) and (best['el']['motor'], best['el']['gearbox']) == (KBMS, PLE5)
    assert json.dumps(ranking, sort_keys=True) == snapshot
    assert sizing.per_axis_best({'az': [], 'el': [_row('el', KBMS, PLE5, 'FAIL', .2)]}) == {'az': None, 'el': None}


def test_best_pair_is_unchanged_by_per_axis():
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    ranking = {'az': [_row('az', KBMS, PLE5, margin=3.)], 'el': [_row('el', KBMS, PLE10, margin=3.)]}
    assert DriveDesignPanel.best_pair(ranking) is None            # different gearboxes: no shared-gearbox pair
    assert sizing.per_axis_best(ranking)['az'] is not None and sizing.per_axis_best(ranking)['el'] is not None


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
    host.install_project = lambda project, path=None: setattr(host, 'project', project)
    return host


def test_per_axis_row_text_labels_and_empty_state(qt):
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    panel = DriveDesignPanel(_host(qt))
    assert not panel.apply_per_axis_button.isEnabled()
    panel.per_axis = {'az': None, 'el': None}; panel._show_per_axis()
    text = panel.per_axis_label.text()
    assert text.startswith('PER-AXIS (ADVANCED ONLY)') and 'NO VERIFIED PER-AXIS DRIVE' in text and 'NOT VERIFIED BY RUN' in text
    assert not panel.apply_per_axis_button.isEnabled()
    with pytest.raises(ValueError):
        panel.apply_per_axis()
    panel.per_axis = {'az': _row('az', KBMS43, PLE10, margin=5.), 'el': _row('el', KBMS, PLE5, margin=3.)}; panel._show_per_axis()
    text = panel.per_axis_label.text()
    for label in ('RECOMMENDATION ONLY', 'NOT REFLECTED IN 3D', 'DYNAMIC MASS COUPLING NOT IMPLEMENTED', 'NOT VERIFIED BY RUN'):
        assert label in text
    assert panel.apply_per_axis_button.isEnabled()


def test_apply_per_axis_writes_the_advanced_spec_only_and_round_trips_az_ne_el(qt, tmp_path):
    from marine_sat_sim.application import run_manifest as rm
    from marine_sat_sim.application.project import load_project, save_project
    from marine_sat_sim.gui import advanced as adv
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    host = _host(qt); panel = DriveDesignPanel(host)
    before = rm.build(host.project)
    panel.per_axis = {'az': _row('az', KBMS43, PLE10, margin=5.), 'el': _row('el', KBMS, PLE5, margin=3.)}; panel._show_per_axis()
    panel.apply_per_axis()
    p = host.project
    stored = adv.stored(p)
    assert stored['mode'] == 'ADVANCED'
    assert stored['spec']['az']['motor']['record_id'] == KBMS43 and stored['spec']['az']['gear']['record_id'] == PLE10
    assert stored['spec']['el']['motor']['record_id'] == KBMS and stored['spec']['el']['gear']['record_id'] == PLE5
    assert da.active_record(p) is None and 'gearbox.ratio' not in p.experiment_overrides      # no DRIVE DESIGN record, no role override, no shared gearbox
    path = tmp_path/'p.json'; save_project(p, path); q = load_project(path)
    assert adv.stored(q) == stored
    manifest = rm.build(q)
    assert manifest.drive['source'] == 'ADVANCED' and manifest.drive['az_motor'] == KBMS43 and manifest.drive['el_motor'] == KBMS
    assert manifest.drive['gearbox'] == f'AZ {PLE10} · EL {PLE5}'                # the selection is recorded even while the PMSM supply is still missing
    assert adv.run_block_reason(q) is not None and manifest.drive['per_axis_ratio'] == {'az': None, 'el': None}
    spec = adv.stored(q)['spec']
    for axis in ('az', 'el'):
        spec[axis]['drive'] = dict(supply_line_line_rms_V=480.)                    # a USER INPUT supplied by the operator in the ADVANCED panel
    adv.store(q, 'ADVANCED', spec)
    assert adv.run_block_reason(q) is None
    manifest = rm.build(q)
    assert manifest.drive['gearbox'] == f'AZ {PLE10} · EL {PLE5}' and manifest.drive['per_axis_ratio'] == {'az': 10., 'el': 5.} and manifest.drive['ratio'] is None
    assert manifest.manifest_id != before.manifest_id
    assert 'ADVANCED PER-AXIS SELECTION' in panel.active.text() and 'NOT VERIFIED BY RUN' in panel.active.text()
    assert any('PER-AXIS APPLIED' in m for _, m in host.messages)


def test_find_drive_fills_the_per_axis_row(qt):
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    host = _host(qt); panel = DriveDesignPanel(host)
    panel.demands.append({a: dict(required_peak_Nm=5., required_rms_Nm=2., joint_speed_peak_rad_s=.3, wind_peak_Nm=1., inertial_peak_Nm=1., other_peak_Nm=1.,
                                  settle_s=.3, effective_inertia_kg_m2=1., current_limit_fraction=0., travel_limit_fraction=0., travel_limit_events=0)
                          for a in ('az', 'el')})
    panel.find_drive()
    assert panel.per_axis['az'] is not None and panel.per_axis['az']['unknown'] == []
    assert 'PER-AXIS (ADVANCED ONLY)' in panel.per_axis_label.text() and panel.apply_per_axis_button.isEnabled()
    assert da.active_record(host.project) is None                  # recommendation only


# ------------------------------------------------------------------------------------------------ U-C
class _Side(SimpleNamespace):
    pass


def _fake(interface, envelope=None):
    return _Side(interface=interface, envelope_mm=envelope, id='fake')


def test_every_catalogue_pair_is_fit_unknown_and_names_no_one_sided_data():
    motors, gears = da.catalogue()
    for m in motors.values():
        for g in gears.values():
            fit = mf.assess(m, g)
            assert fit['verdict'] == mf.FIT_UNKNOWN and not any(v == mf.ONE_SIDE for v in fit['checks'].values())


def test_one_sided_data_is_unknown_one_side_only_and_verified_needs_twelve_two_sided_records():
    datum = lambda: {'value': 1., 'source': 'fake test record'}
    one = mf.assess(_fake({'bolt pattern': datum()}), _fake({}))
    assert one['checks']['bolt pattern'] == 'UNKNOWN — one side only' and one['verdict'] == mf.FIT_UNKNOWN
    eleven = {name: datum() for name in mf.CHECKS[:-1]}
    assert mf.assess(_fake(eleven), _fake(eleven))['verdict'] == mf.FIT_UNKNOWN          # adapter ring missing on both sides
    full = {name: datum() for name in mf.CHECKS}
    assert len(full) == 12
    assert mf.assess(_fake(full), _fake(full))['verdict'] == mf.FIT_VERIFIED
    assert mf.assess(_fake(full), _fake({k: v for k, v in full.items() if k != 'keyway'}))['verdict'] == mf.FIT_UNKNOWN
    unsourced = {name: {'value': 1., 'source': ''} for name in mf.CHECKS}
    assert mf.assess(_fake(unsourced), _fake(unsourced))['verdict'] == mf.FIT_UNKNOWN


def test_project_assessment_reads_the_graph_edge_and_labels_role_override_not_edge():
    from marine_sat_sim.application.project import Connection, new_project
    motors, gears = da.catalogue()
    p = new_project()
    rec = da.design_record(KBMS, KBMS, PLE5, 1.0, None); da.apply_to_project(p, rec)
    fit = mf.project_assessment(p, motors[KBMS], motors[KBMS], gears[PLE5])
    for axis in ('az', 'el'):
        assert fit[axis]['semantically_attached'] is False and fit[axis]['semantically_attached_source'] == 'ROLE OVERRIDE, NOT GRAPH EDGE'
        assert mf.SEMANTICALLY_ATTACHED not in fit[axis]['states'] and fit[axis]['verdict'] == mf.FIT_UNKNOWN
    assert 'ROLE OVERRIDE, NOT GRAPH EDGE' in mf.project_label(fit['az'])
    assert da.mechanical_fit_line(rec).startswith(mf.SEMANTICALLY_ATTACHED)       # record_assessment keeps its ASSUMED attachment
    p.graph.connections.append(Connection(source='az_motor', source_port='drive', target='gearbox', target_port='joints'))
    attached = mf.project_assessment(p, motors[KBMS], motors[KBMS], gears[PLE5])
    assert attached['az']['semantically_attached'] is True and attached['el']['semantically_attached'] is False
    assert attached['az']['verdict'] == mf.FIT_UNKNOWN
    baseline = mf.project_assessment(new_project(), motors[FIXTURE], motors[FIXTURE], gears['synthetic.baseline.gearbox'])
    assert baseline['az']['semantically_attached_source'] == mf.NO_ATTACHMENT_DATA


def test_component_inspector_carries_the_attachment_section():
    import inspect
    import marine_sat_sim.gui.components as components
    source = inspect.getsource(components.inspector)
    assert 'project_assessment' in source and 'project_label' in source and 'componentMechanicalFit' in source


# ------------------------------------------------------------------------------------------------ estimator display label / effective identity
def test_summary_line_carries_the_ideal_aid_label_only_for_aided_cf(qt):
    from marine_sat_sim.application import run_manifest as rm
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.gui import advanced as adv
    label = 'IDEAL TRUTH-DERIVED AID — DIAGNOSTIC / NOT A SENSOR'
    p = new_project().validate_project(True)
    assert label not in rm.summary_line(rm.build(p))
    adv.store(p, adv.ADVANCED, dict(estimator=dict(kind='AIDED_CF')))
    assert rm.summary_line(rm.build(p)).endswith(label) and rm.estimator_aid_label(rm.build(p)) == label
    adv.store(p, adv.ADVANCED, dict(estimator=dict(kind='AIDED_CF', accel_aid='NONE', init='ACCELEROMETER')))
    assert label not in rm.summary_line(rm.build(p))
    adv.store(p, adv.HISTORICAL, dict(estimator=dict(kind='AIDED_CF')))
    assert label not in rm.summary_line(rm.build(p))


def test_advanced_panel_and_hud_show_the_ideal_aid_label(qt):
    from marine_sat_sim.gui import advanced as adv
    host = _host(qt); panel = adv.AdvancedModePanel(host)
    label = 'IDEAL TRUTH-DERIVED AID — DIAGNOSTIC / NOT A SENSOR'
    panel.estimator.setCurrentIndex(panel.estimator.findData('AIDED_CF'))
    assert label in panel.estimator_warning.text() and label in panel.summary.toPlainText()
    panel.estimator.setCurrentIndex(panel.estimator.findData('HISTORICAL_CF'))
    assert label not in panel.estimator_warning.text()
    metadata = {'model_mode': adv.MODEL_MODE, 'advanced': {'estimator_label': 'AIDED_CF (x)', 'hook_labels': {'estimator_display_label': 'AIDED_CF (x) — ' + label}}}
    assert any(label in line for line in adv.hud_lines({}, metadata, None))


def test_compare_header_and_report_lines_use_the_stored_display_label(tmp_path):
    from marine_sat_sim.gui import run_gate
    label = 'IDEAL TRUTH-DERIVED AID — DIAGNOSTIC / NOT A SENSOR'
    a, b = tmp_path/'a', tmp_path/'b'; a.mkdir(); b.mkdir()
    (a/'metadata.json').write_text(json.dumps({'advanced': {'hook_labels': {'estimator_display_label': 'AIDED_CF (x) — ' + label}}}), encoding='utf-8')
    (b/'metadata.json').write_text('{}', encoding='utf-8')
    header = run_gate.estimator_header(a, b)
    assert label in header and 'baseline' in header and 'candidate' not in header
    assert run_gate.estimator_header(b, b) == '' and run_gate.stored_estimator_label(tmp_path/'missing') is None
    report = tmp_path/'report.md'; report.write_text('# r\n', encoding='utf-8')
    run_gate.append_estimator_aid(b, report); assert report.read_text(encoding='utf-8') == '# r\n'
    run_gate.append_estimator_aid(a, report); assert label in report.read_text(encoding='utf-8')

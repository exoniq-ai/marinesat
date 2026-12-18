"""U10a ADVANCED panel: Controller Lab registry states, estimator truth use, wind override badge, PENDING / APPLIED / ACTIVE, failure class.
Qt offscreen (no window opens); the registry is patched with monkeypatch.setitem where a family state that is not installed yet is needed."""
import json
from types import SimpleNamespace

import pytest

from marine_sat_sim.advanced import controllers as C
from marine_sat_sim.application import failure_class as fc, run_manifest as rm, run_verdict as rv
from marine_sat_sim.gui import advanced as ga
from test_phase2_advanced_gui import _host, qt                                    # noqa: F401 (qt is a fixture)

DIAG = 'DIAGNOSTIC ONLY — NOT DEPLOYABLE'
GT = 'GROUND_TRUTH_DIAGNOSTIC'


def _panel(qt, monkeypatch=None, **families):
    for name, status in families.items():
        monkeypatch.setitem(C.FAMILIES, name, C.Family(status, f'test {name}', (lambda spec, ctx: None) if status == C.AVAILABLE else None))
    host = _host(qt); panel = ga.AdvancedModePanel(host)
    panel.mode.setCurrentIndex(panel.mode.findData('ADVANCED'))
    return host, panel


def _item(panel, axis, family):
    box = panel.axis[axis]['law']; return box, box.findData(family)


def _select(panel, axis, family):
    box, i = _item(panel, axis, family); box.setCurrentIndex(i)


# ------------------------------------------------------------------------------------------------ 1. registry
def test_every_registry_family_is_listed_with_its_state_and_reason(qt):
    host, panel = _panel(qt)
    for row in C.describe():
        box, i = _item(panel, 'az', row['name'])
        assert i > 0, row['name']
        assert f"{row['name']} — {row['state']}" in box.itemText(i)
        assert row['reason'] in box.itemData(i, 3)                                  # Qt.ToolTipRole
        assert box.model().item(i).isEnabled() == row['executable']
    states = {C.state(n) for n in C.FAMILIES}
    assert {C.STATE_EXECUTABLE, C.STATE_DIAGNOSTIC, C.STATE_UNAVAILABLE, C.STATE_FUTURE} <= states


def test_a_planned_family_reads_planned_and_is_not_selectable(qt, monkeypatch):
    monkeypatch.setitem(C.FAMILIES, 'PLANNED_PROBE', C.Family(C.PLANNED, 'probe: module not written', 'not_a_module:make'))
    host, panel = _panel(qt)
    box, i = _item(panel, 'az', 'PLANNED_PROBE')
    assert i > 0 and f"PLANNED_PROBE — {C.STATE_PLANNED}" in box.itemText(i)
    assert not box.model().item(i).isEnabled()


def test_a_family_that_is_not_executable_is_not_selectable_and_is_refused(qt):
    host, panel = _panel(qt)
    box, i = _item(panel, 'az', 'H_INFINITY')
    assert not box.model().item(i).isEnabled()
    box.setCurrentIndex(i)                                                           # a programmatic selection still cannot be applied
    assert 'UNAVAILABLE' in panel.axis['az']['law_state'].text() and not panel.lab_apply.isEnabled()
    assert panel.apply_lab() is False and ga.lab_state(host.project.display['advanced_mode']['spec'])['az'] is None
    assert 'NOT APPLIED' in panel.lab_refusal.text() and 'H_INFINITY' in panel.lab_refusal.text()


def test_an_executable_law_is_applied_with_labelled_parameters(qt):
    host, panel = _panel(qt)
    _select(panel, 'el', 'PASSTHROUGH_PID')
    panel.axis['el']['law_params'].setText('{"beta": 0.8}'); panel.axis['el']['law_params'].editingFinished.emit()
    panel.axis['el']['ref_zeta'].setValue(0.9)
    prov = panel.axis['el']['law_prov'].text()
    assert 'w_f: DERIVED' in prov and 'zeta_f: 0.9 [USER]' in prov and 'beta: 0.8 [USER]' in prov and 'DEFAULT of the family' in prov
    assert panel.apply_lab() is True
    spec = ga.stored(host.project)['spec']
    law = spec['el']['controller']['law']
    assert spec['el']['controller']['kind'] == 'LAB' and law['family'] == 'PASSTHROUGH_PID' and law['params'] == {'beta': 0.8} and law['reference']['zeta_f'] == 0.9
    assert 'law' not in (spec['az'].get('controller') or {})
    assert panel.run_block_reason() is None


# ------------------------------------------------------------------------------------------------ 2. diagnostic
def test_diagnostic_family_shows_its_label_and_needs_the_ground_truth_estimator(qt, monkeypatch):
    host, panel = _panel(qt, monkeypatch, IDEAL_UPPER_BOUND=C.AVAILABLE)
    box, i = _item(panel, 'az', 'IDEAL_UPPER_BOUND')
    assert DIAG in box.itemText(i) and box.model().item(i).isEnabled()
    box.setCurrentIndex(i)
    assert panel.axis['az']['law_state'].text().startswith(DIAG) and '#ff5252' in panel.axis['az']['law_state'].styleSheet()
    assert 'REFUSED BEFORE APPLY' in panel.axis['az']['law_state'].text() and GT in panel.lab_refusal.text()
    assert not panel.lab_apply.isEnabled() and panel.apply_lab() is False and ga.lab_state(ga.stored(host.project)['spec'])['az'] is None
    assert ga.law_block_reason('IDEAL_UPPER_BOUND', 'AIDED_CF') and ga.law_block_reason('IDEAL_UPPER_BOUND', GT) is None
    panel.estimator.setCurrentIndex(panel.estimator.findData(GT))
    assert panel.lab_apply.isEnabled() and 'REFUSED BEFORE APPLY' not in panel.axis['az']['law_state'].text()
    assert panel.apply_lab() is True and ga.lab_state(ga.stored(host.project)['spec'])['az']['family'] == 'IDEAL_UPPER_BOUND'
    assert panel.run_block_reason() is None
    panel.estimator.setCurrentIndex(panel.estimator.findData('HISTORICAL_CF'))      # the estimator is stored as edited: Run is refused with the reason
    assert GT in panel.run_block_reason() and panel.run_status.text().startswith('RUN REFUSED')


# ------------------------------------------------------------------------------------------------ 3. estimator truth use
def test_estimators_include_realistic_ekf_and_show_their_truth_use(qt):
    host, panel = _panel(qt)
    kinds = [panel.estimator.itemData(i) for i in range(panel.estimator.count())]
    assert 'REALISTIC_AIDED_EKF' in kinds
    assert 'YAW FROM TRUTH' in panel.truth_use.text() and 'no heading sensor model' in panel.truth_use.text()      # HISTORICAL_CF
    panel.estimator.setCurrentIndex(panel.estimator.findData(GT))
    assert 'DIAGNOSTIC' in panel.truth_use.text()
    panel.estimator.setCurrentIndex(panel.estimator.findData('REALISTIC_AIDED_EKF'))
    assert ga.stored(host.project)['spec']['estimator']['kind'] == 'REALISTIC_AIDED_EKF'
    assert 'simulated heading' in panel.truth_use.text() and 'RESEARCH / SYNTHETIC AID' in panel.truth_use.text() and panel.run_block_reason() is None
    assert 'TRUTH USE' not in json.dumps(ga.stored(host.project)['spec']) and 'YAW' not in json.dumps(ga.stored(host.project)['spec'])
    i = panel.estimator.findData('REALISTIC_AIDED_EKF')
    assert 'simulated heading' in panel.estimator.itemData(i, 3)


# ------------------------------------------------------------------------------------------------ 4. wind
def test_wind_badge_texts_per_class():
    normal, severe, survival, outside = (ga.wind_badge(v) for v in (15., 30., 50., 60.))
    text = lambda b: '\n'.join(b['lines'])
    assert 'WIND-ONLY STRESS — SEA STATE NOT CO-SCALED' not in text(normal) and 'NORMAL OPERATING' in text(normal)
    for b in (severe, survival):
        assert 'WIND-ONLY STRESS — SEA STATE NOT CO-SCALED' in text(b) and 'VESSEL FORWARD-SPEED CONTRIBUTION NOT MODELLED' in text(b)
        assert 'TRACKING REGION: NOT DETERMINED' in text(b) and 'Cobham SAILOR' in text(b)
    assert 'SEVERE OPERATING' in text(severe) and 'SURVIVAL' in text(survival) and not normal['refused'] and not survival['refused']
    assert outside['refused'] and 'Cobham SAILOR data sheets' in outside['reason'] and 'OUTSIDE REFERENCE ENVELOPE' in outside['reason']
    assert ga.wind_badge(20.)['class'] == 'NORMAL' and ga.wind_badge(56.6)['class'] == 'SURVIVAL' and ga.wind_badge(56.7)['refused']


def test_wind_override_group_badge_and_refusal_above_the_bound(qt):
    host, panel = _panel(qt)
    assert 'PROJECT WIND' in panel.wind_badge.text() and '20 m/s NORMAL envelope' in panel.wind_note.text() and not panel.wind_speed.isEnabled()
    panel.wind_on.setChecked(True); panel.wind_speed.setValue(30.); panel.wind_gain.setValue(1.); panel.wind_seed.setValue(7)
    badge = panel.wind_badge.text()
    assert 'SEVERE OPERATING' in badge and 'BOUND: REFERENCE PRODUCT' in badge and 'WIND-ONLY STRESS — SEA STATE NOT CO-SCALED' in badge
    assert 'VESSEL FORWARD-SPEED CONTRIBUTION NOT MODELLED' in badge and 'TRACKING REGION: NOT DETERMINED' in badge
    panel.wind_speed.setValue(15.)
    assert 'WIND-ONLY STRESS' not in panel.wind_badge.text() and 'NORMAL OPERATING' in panel.wind_badge.text()
    panel.wind_speed.setValue(60.)
    assert 'REFUSED' in panel.wind_badge.text() and 'Cobham SAILOR data sheets' in panel.wind_badge.text() and '#ff5252' in panel.wind_badge.styleSheet()
    assert not panel.lab_apply.isEnabled() and panel.apply_lab() is False and ga.stored(host.project)['spec'].get('wind') is None
    panel.wind_speed.setValue(56.6)
    assert panel.apply_lab() is True and ga.stored(host.project)['spec']['wind'] == dict(speed_m_s=56.6, gust_gain=1.0, gust_seed=7, z_m=10.)
    assert panel.run_block_reason() is None


# ------------------------------------------------------------------------------------------------ 5. pending / applied / active
def test_pending_applied_active_change_across_edit_apply_run(qt):
    host, panel = _panel(qt)
    assert 'none' in panel.lab_pending.text() and 'project wind (main bar)' in panel.lab_applied.text() and ga.NO_RUN in panel.lab_active.text()
    panel.wind_on.setChecked(True); panel.wind_speed.setValue(30.)
    assert panel.lab_pending.text().startswith(ga.PENDING_TEXT) and 'wind project wind (main bar) -> OVERRIDE 30 m/s' in panel.lab_pending.text()
    assert 'project wind (main bar)' in panel.lab_applied.text() and panel.lab_apply.isEnabled()
    _select(panel, 'az', 'PASSTHROUGH_PID')
    assert 'AZ law none -> PASSTHROUGH_PID' in panel.lab_pending.text()
    assert panel.apply_lab() is True
    assert 'none' in panel.lab_pending.text() and 'OVERRIDE 30 m/s' in panel.lab_applied.text() and 'AZ PASSTHROUGH_PID' in panel.lab_applied.text()
    assert ga.NO_RUN in panel.lab_active.text() and not panel.lab_apply.isEnabled()
    record = rm.build(host.project)                                                  # the run starts: its manifest is fixed
    host.active_run = SimpleNamespace(state='RUNNING', manifest=record, result=None)
    panel.refresh_last_run()
    assert 'AZ PASSTHROUGH_PID' in panel.lab_active.text() and 'OVERRIDE 30 m/s [SEVERE]' in panel.lab_active.text() and 'gust gain 0' in panel.lab_active.text()
    panel.wind_speed.setValue(35.)                                                   # edited after the run started
    assert '35 m/s' in panel.lab_pending.text() and 'OVERRIDE 30 m/s' in panel.lab_applied.text() and 'OVERRIDE 30 m/s [SEVERE]' in panel.lab_active.text()
    panel.apply_lab()
    assert 'OVERRIDE 35 m/s' in panel.lab_applied.text() and 'OVERRIDE 30 m/s [SEVERE]' in panel.lab_active.text()     # ACTIVE is the run's, not the widgets'
    host.active_run = SimpleNamespace(state='COMPLETED', manifest=rm.build(host.project), result=None)
    panel.refresh_last_run()
    assert 'OVERRIDE 35 m/s [SEVERE]' in panel.lab_active.text()


def test_a_historical_run_record_reads_as_such(qt):
    host, panel = _panel(qt)
    host.project.display = dict(host.project.display, last_run_manifest=dict(model_mode='HISTORICAL', manifest_id='abc123'))
    panel.refresh_last_run(force=True)
    assert 'HISTORICAL run' in panel.lab_active.text() and 'abc123' in panel.lab_active.text()


# ------------------------------------------------------------------------------------------------ 6. result after a run
def test_failure_class_evidence_next_step_and_mpc_label_are_shown_after_a_run(qt, monkeypatch):
    host, panel = _panel(qt, monkeypatch, MPC=C.AVAILABLE)
    for a in ('az', 'el'):
        _select(panel, a, 'MPC')
    assert panel.apply_lab() is True
    host.project.display = dict(host.project.display, pointing_requirement_deg=.25)
    record = rm.build(host.project)
    rows = [dict(time_s=i*.01, pointing_error_deg=2.0, az_lab_mpc_unsolved=1.0 if i > 50 else 0., az_lab_mpc_unsolved_ticks=float(max(0, i - 50)),
                 el_lab_mpc_unsolved_ticks=0.) for i in range(200)]
    result = rv.evaluate(rows, record, dict(run_state='COMPLETED'))
    host.data_model = SimpleNamespace(rows=rows)
    host.active_run = SimpleNamespace(state='COMPLETED', manifest=record, result=result)
    panel.refresh_last_run()
    text = panel.run_result.toPlainText()
    assert 'FAILURE CLASS: NUMERICALLY LIMITED' in text and 'evidence: AZ az_lab_mpc_unsolved' in text and 'NEXT REVIEW NUMERICAL SETTINGS' in text
    assert 'AZ MPC: MPC NOT CONVERGED ON 149 TICKS' in text and 'EL MPC: every tick solved' in text
    assert 'AZ MPC' in '\n'.join(ga.run_result_lines(result, rows, record)) and fc.law_families(record) == dict(az='MPC', el='MPC')
    assert ga.run_result_lines(None, None, None) == ['LAST RUN RESULT: NOT RECORDED']

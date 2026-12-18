"""RT6-03/04/05/06/07/10 (GUI part): Lab command shaping is inherited, PASSTHROUGH_PID gain warning, law design warnings in the panel,
decimal policy of the Lab reference boxes and the user bus box, a cancel accepted after the last solver tick, REPLAY without side file."""
from types import SimpleNamespace

import pytest

from marine_sat_sim.application import failure_class as fc
from marine_sat_sim.drive_design import experiment as ex
from marine_sat_sim.gui import advanced as ga
from test_phase2_advanced_gui import _host, qt                                    # noqa: F401


def _panel(qt):
    host = _host(qt); panel = ga.AdvancedModePanel(host)
    panel.mode.setCurrentIndex(panel.mode.findData('ADVANCED'))
    return host, panel


def _applied(host, axis):
    return ga.stored(host.project)['spec'][axis]['controller']


@pytest.mark.parametrize('box, unwrap, stop', [('HISTORICAL_PID', 'OFF', False), ('TRAVEL_AWARE_PID', 'TRAVEL_AWARE', True)])
def test_lab_axis_inherits_command_shaping_of_the_controller_selection(qt, box, unwrap, stop):
    host, panel = _panel(qt)
    w = panel.axis['az']
    w['controller'].setCurrentIndex(w['controller'].findData(box))
    w['law'].setCurrentIndex(w['law'].findData('SMC'))
    assert panel.apply_lab() is not False
    c = _applied(host, 'az')
    assert c['kind'] == 'LAB' and c.get('az_unwrap', 'OFF') == unwrap and bool(c.get('stop_aware_anti_windup', False)) is stop


def _manifest(unwrap, stop):
    ctrl = dict(kind='LAB', az_unwrap=unwrap, stop_aware_anti_windup=stop)
    return dict(schema=1, advanced_spec=dict(az=dict(controller=ctrl, motor=None), el=dict(controller=dict(kind='LAB')), estimator=dict(kind='X')))


def test_ideal_partner_identity_sees_a_different_command_shaping():
    assert fc.partner_identity(_manifest('OFF', False)) != fc.partner_identity(_manifest('TRAVEL_AWARE', True))
    assert fc.partner_identity(_manifest('OFF', False)) == fc.partner_identity(_manifest('OFF', False))


def test_passthrough_pid_without_gains_warns_on_a_drive_change_like_historical_pid():
    spec = dict(az=dict(motor=dict(record_id='some.other.motor'), controller=dict(kind='LAB', law=dict(family='PASSTHROUGH_PID', params={}))))
    assert ga._keeps_built_gains(spec['az'])
    with_gains = dict(az=dict(controller=dict(kind='LAB', law=dict(family='PASSTHROUGH_PID', params={'gains': {}}))))
    assert not ga._keeps_built_gains(with_gains['az'])
    assert not ga._keeps_built_gains(dict(controller=dict(kind='LAB', law=dict(family='SMC', params={}))))


def _metadata(**record):
    return dict(advanced=dict(controller_lab=dict(axes=dict(az=dict(family='SMC', outputs_record=record, columns=['az_lab_du_reversals_per_s']))),
                              hook_labels={}))


def test_law_design_warnings_and_chattering_are_shown_next_to_the_result():
    md = _metadata(warnings=['REACHING CONDITION NOT ENFORCEABLE: budget', 'BOUNDARY LAYER WIDENED: x', 'EFFECTIVELY LINEAR: x'], min_zeta_met=False, achieved_zeta=.435)
    text = '\n'.join(ga.law_design_lines(md, [dict(az_lab_du_reversals_per_s=10.), dict(az_lab_du_reversals_per_s=30.)]))
    assert 'REACHING CONDITION NOT ENFORCEABLE' in text and 'BOUNDARY LAYER WIDENED' in text and 'MIN ZETA NOT MET: achieved zeta 0.435' in text
    assert 'EFFECTIVELY LINEAR' not in text and 'mean 20' in text and 'max 30' in text
    assert 'not evaluated' in '\n'.join(ga.law_design_lines(md, None))


def test_law_design_reads_zeta_from_the_hook_labels_when_the_record_lacks_it():
    md = _metadata(); md['advanced']['hook_labels'] = {'az_controller_lab': dict(min_zeta_met=False, achieved_zeta=.5)}
    assert 'MIN ZETA NOT MET' in '\n'.join(ga.law_design_lines(md, []))
    assert ga.law_design_lines(_metadata(min_zeta_met=True), [dict(az_lab_du_reversals_per_s=0.)])[0].startswith('AZ CHATTERING')


@pytest.mark.parametrize('name, text, expected', [('ref_wf', '0.125', .125), ('ref_zeta', '0.7', .7), ('ref_wf', '0,125', .125)])
def test_lab_reference_boxes_read_dot_and_comma_in_tr_tr(qt, name, text, expected):
    from PySide6.QtCore import QLocale
    previous = QLocale(); QLocale.setDefault(QLocale('tr_TR'))
    try:
        host, panel = _panel(qt); box = panel.axis['az'][name]
        assert box.valueFromText(text) == pytest.approx(expected)
    finally:
        QLocale.setDefault(previous)


def test_rate_box_rejects_negatives_other_than_the_derived_sentinel(qt):
    host, panel = _panel(qt); box = panel.axis['az']['ref_rate']
    assert box._typed('-0.5')[0] is None and box._typed('-1')[0] == -1. and box._typed('0.25')[0] == .25


def test_user_bus_box_follows_the_decimal_policy(qt):
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    from marine_sat_sim.gui.numbers import DecimalSpinBox
    assert isinstance(DriveDesignPanel(_host(qt)).user_bus, DecimalSpinBox)


def test_a_cancel_accepted_after_the_last_solver_tick_gives_no_result(monkeypatch):
    def late(*args, **kwargs):
        assert ex.cancel_comparison()
        return dict(table=[])
    monkeypatch.setattr(ex, '_compare', late)
    with pytest.raises(ex.ComparisonCancelled):
        ex.compare({}, None)
    assert not ex.COMPARISON_CANCEL.is_set()


def test_replay_without_side_file_does_not_show_the_last_run_against_its_rows(qt):
    host, panel = _panel(qt)
    host.project.display['last_run_manifest'] = dict(manifest_id='LAST', run=dict(run_id='R1'), result=dict(verdict='MET'))
    host.active_run = SimpleNamespace(state='REPLAY', manifest=None, result=None)
    panel.refresh_last_run(force=True)
    assert 'REPLAY on screen' in panel.lab_active.text() and 'R1' not in panel.lab_active.text()
    assert 'NOT RECORDED' in panel.run_result.toPlainText() and 'MET' not in panel.run_result.toPlainText().replace('NOT RECORDED', '')

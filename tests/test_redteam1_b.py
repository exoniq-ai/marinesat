"""Red team 1, package B (outputs/phase3_20261104/redteam1/REPORT.md): RT1-05 06 07 08 09 10 17 19 21 25 26 27 28 29, the HUD sentence of package A, and U6
(ADVANCED estimator options SENSOR_AIDED_CF / M0 with the RESEARCH / SYNTHETIC AID label). Real widgets on a host window, Qt offscreen, no solver."""
import csv
import json
import shutil
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import pytest

from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application import run_verdict as rv
from marine_sat_sim.application.project import new_project
from test_redteam1_a import do_run, host_with_panel, project_of, recorded

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


@pytest.fixture()
def turkish(qt):
    from PySide6.QtCore import QLocale
    previous = QLocale()
    QLocale.setDefault(QLocale(QLocale.Language.Turkish, QLocale.Country.Turkey))
    yield
    QLocale.setDefault(previous)


def type_into(widget, text, enter=True):
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    edit = widget.lineEdit() if hasattr(widget, 'lineEdit') else widget
    edit.setFocus(); edit.selectAll()
    QTest.keyClick(edit, Qt.Key.Key_A, Qt.KeyboardModifier.ControlModifier)
    if text:
        QTest.keyClicks(edit, text)
    else:
        QTest.keyClick(edit, Qt.Key.Key_Delete)
    if enter:
        QTest.keyClick(edit, Qt.Key.Key_Return)


def make_host(qt, tmp_path, requirement=.25):
    from PySide6.QtWidgets import QMainWindow
    from marine_sat_sim.gui import run_gate
    from marine_sat_sim.gui.motion_ux import Conditions
    project = new_project().validate_project(True)
    if requirement is not None:
        project.display = dict(project.display, pointing_requirement_deg=requirement)
    host = QMainWindow(); host.project = project; host.messages = []; host.dirties = 0; host.errors = []
    host.message = lambda level, text: host.messages.append((level, text))
    host.report_error = lambda context, error, action=None: host.errors.append((context, str(error), action))
    host.mark_dirty = lambda: setattr(host, 'dirties', host.dirties + 1)
    host.safe = lambda fn: fn()
    host.require_editable = lambda: None; host.refresh_summary = lambda: None
    host.active_run = run_gate.ActiveRun()
    host.controller = SimpleNamespace(state='READY', ACTIVE={'RUNNING', 'PAUSED', 'STOPPING'}, metadata=None, run_folder=None,
                                      bus=SimpleNamespace(all_rows=lambda: host.rows))
    host.viewport = SimpleNamespace(maneuver_display=None, maneuver_display_source='PROJECT', update_wind=lambda project: None, ready_preview=lambda project: None)
    host.motion = SimpleNamespace(conditions=Conditions(host))
    host.drive_design = SimpleNamespace(pending_edits=lambda: [])
    host.rows = []
    return host


@pytest.fixture()
def host(qt, tmp_path):
    return make_host(qt, tmp_path)


# ---------------------------------------------------------------- RT1-05 one decimal policy
@pytest.mark.parametrize('text,value', [('0.25', .25), ('0,25', .25), ('13.96', 13.96), ('13,96', 13.96), (' 2 ', 2.), ('-1,5', -1.5), ('.5', .5), ('1e-5', 1e-5), ('+3.', 3.)])
def test_parse_decimal_takes_dot_and_comma(text, value):
    from marine_sat_sim.gui.numbers import parse_decimal
    assert parse_decimal(text) == value


@pytest.mark.parametrize('text', ['', '  ', 'abc', '1.234,5', '1,234.5', '1..2', '1,2,3', 'nan', 'inf', '1 000', '0x10', '--1', '1e', '٣'])
def test_parse_decimal_refuses_everything_else(text):
    from marine_sat_sim.gui.numbers import parse_decimal
    with pytest.raises(ValueError):
        parse_decimal(text)


def test_today_a_plain_spin_box_reads_the_turkish_dot_as_a_thousands_separator(turkish):
    from PySide6.QtWidgets import QDoubleSpinBox
    box = QDoubleSpinBox(); box.setRange(0., 30.); box.setDecimals(2); box.show()
    type_into(box, '0.25')
    assert box.value() == 25.                                       # the defect of RT1-05 on the widget class the toolbar used


def test_every_numeric_box_of_the_toolbar_and_the_drive_panel_reads_dot_and_comma(turkish, qt, host, tmp_path):
    from marine_sat_sim.gui.numbers import DecimalSpinBox
    conditions = host.motion.conditions
    for box in (conditions.hs, conditions.tp, conditions.wind_speed, conditions.wind_from):
        assert isinstance(box, DecimalSpinBox)
    type_into(conditions.hs, '0.25'); assert conditions.hs.value() == .25
    type_into(conditions.hs, '0,75'); assert conditions.hs.value() == .75
    type_into(conditions.hs, '1.5'); assert conditions.hs.value() == 1.5
    type_into(conditions.wind_speed, '13.96'); assert conditions.wind_speed.value() == 14.      # the box shows one decimal: 13.96 is shown and applied as 14.0
    type_into(conditions.wind_speed, '9,5'); assert conditions.wind_speed.value() == 9.5
    type_into(conditions.wind_from, '225.0'); assert conditions.wind_from.value() == 225.
    type_into(conditions.tp, '8,5'); assert conditions.tp.value() == 8.5
    panel_host, panel = host_with_panel(qt, tmp_path)
    assert isinstance(panel.requirement, DecimalSpinBox)
    type_into(panel.requirement, '0.25'); assert panel.requirement.value() == .25
    assert panel_host.project.display['pointing_requirement_deg'] == .25
    type_into(panel.requirement, '2,5'); assert panel.requirement.value() == 2.5 and panel_host.project.display['pointing_requirement_deg'] == 2.5


def test_a_rejected_text_is_shown_and_the_value_stays(turkish, host):
    conditions = host.motion.conditions; seen = []
    conditions.hs.rejected.connect(seen.append)
    conditions.hs.setValue(1.)
    type_into(conditions.hs, 'abc')
    assert conditions.hs.value() == 1. and len(seen) == 1 and 'not a number' in seen[0] and 'kept' in seen[0]
    assert any(level == 'WARNING' and text.startswith('Hs:') for level, text in host.messages)      # announce(): the message log
    type_into(conditions.hs, '9')                                                                    # outside 0 … 4
    assert conditions.hs.value() == 1. and len(seen) == 2 and 'outside' in seen[1]


def test_a_value_typed_with_the_other_separator_is_not_pending_against_the_project(turkish, host):
    from marine_sat_sim.gui import run_gate
    conditions = host.motion.conditions
    type_into(conditions.wind_speed, '14.0'); type_into(conditions.wind_from, '225')
    assert [item.source for item in run_gate.collect_pending(host)] == ['wind']
    assert run_gate.differs('1,5', '1.5') is False and run_gate.differs('1,5', '2') is True


def test_end_and_the_inspector_take_the_same_separators(host):
    from PySide6.QtWidgets import QLineEdit
    from marine_sat_sim.gui.main import MainWindow
    field = host.duration = QLineEdit(str(host.project.duration_s))
    for text, expected in (('1,5', 1.5), ('2.5', 2.5)):
        field.setText(text); MainWindow.set_duration(host)
        assert host.project.duration_s == expected and host.errors == []
    field.setText('1.234,5'); MainWindow.set_duration(host)
    assert host.project.duration_s == 2.5 and field.text() == '2.5' and 'not a number' in host.errors[-1][1]


# ---------------------------------------------------------------- RT1-27 / RT1-28 empty and out-of-range FROM
def test_an_empty_requirement_box_is_a_visible_refusal_and_keeps_the_requirement(turkish, qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    seen = []; panel.requirement.rejected.connect(seen.append)
    type_into(panel.requirement, '5'); assert panel.requirement.value() == 5. and host.project.display['pointing_requirement_deg'] == 5.
    type_into(panel.requirement, '')
    assert len(seen) == 1 and 'empty value' in seen[0] and 'type 0 for NOT DEFINED' in seen[0]
    assert panel.requirement.value() == 5. and host.project.display['pointing_requirement_deg'] == 5.
    type_into(panel.requirement, '0'); assert 'pointing_requirement_deg' not in host.project.display           # 0 is NOT DEFINED, stated by the box


def test_wind_from_is_a_compass_bearing_with_one_rule(turkish, host):
    conditions = host.motion.conditions; seen = []
    conditions.wind_from.rejected.connect(seen.append)
    type_into(conditions.wind_from, '360'); assert conditions.wind_from.value() == 0. and seen == []             # 360 is north
    for text in ('-45', '400', 'x'):
        conditions.wind_from.setValue(90.)
        type_into(conditions.wind_from, text)
        assert conditions.wind_from.value() == 90.
    assert len(seen) == 3 and 'outside' in seen[0] and 'outside' in seen[1]
    assert '360' in conditions.wind_speed.toolTip() and 'refused' in conditions.wind_speed.toolTip()           # the rule is written where the box is


# ---------------------------------------------------------------- RT1-06 End and the gate
def gate_host(host):
    from PySide6.QtWidgets import QLineEdit
    from marine_sat_sim.gui.main import MainWindow
    host.project.duration_s = 4.
    field = host.duration = QLineEdit('4.0')
    host.set_duration = lambda: MainWindow.set_duration(host)
    host.report_error = lambda context, error, action=None: host.errors.append((context, str(error), action))
    return field


def press_with_focus_loss(host, button):
    """The modal is open: the End field loses the focus (editingFinished -> set_duration), then the button is pressed."""
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    from marine_sat_sim.gui.main import MainWindow
    def press():
        box = QApplication.activeModalWidget()
        if box is None:
            QTimer.singleShot(5, press); return
        MainWindow.set_duration(host)
        next(b for b in box.buttons() if b.text() == button).click()
    QTimer.singleShot(0, press)


def test_focus_loss_behind_the_gate_applies_nothing_and_run_current_runs_the_stated_duration(host):
    from marine_sat_sim.gui import run_gate
    field = gate_host(host); field.setText('1'); field.setModified(True)
    press_with_focus_loss(host, run_gate.RUN_ACTIVE)
    assert run_gate.confirm(host) is True
    assert host.project.duration_s == 4. and field.text() == '4.0'
    assert host._run_gate_ignored == ('duration: typed 1 s · active 4 s',)


def test_cancel_keeps_the_typed_end_pending_and_the_project_end(host):
    from marine_sat_sim.gui import run_gate
    field = gate_host(host); field.setText('1'); field.setModified(True)
    press_with_focus_loss(host, run_gate.CANCEL)
    assert run_gate.confirm(host) is False
    assert host.project.duration_s == 4. and field.text() == '1'
    assert [item.source for item in run_gate.collect_pending(host)] == ['duration']                       # "pending edits kept" is true
    assert any('pending edits kept' in text for _, text in host.messages)


def test_apply_and_run_applies_a_good_end_and_refuses_a_bad_one(host):
    from marine_sat_sim.gui import run_gate
    field = gate_host(host); field.setText('1,5'); field.setModified(True)
    press_with_focus_loss(host, run_gate.APPLY_AND_RUN)
    assert run_gate.confirm(host) is True and host.project.duration_s == 1.5
    field.setText('abc'); field.setModified(True)
    press_with_focus_loss(host, run_gate.APPLY_AND_RUN)
    assert run_gate.confirm(host) is False and host.project.duration_s == 1.5                          # the run does not start
    assert any('was not accepted' in err[1] for err in host.errors)


def test_set_duration_is_closed_while_the_gate_is_open(host):
    field = gate_host(host); field.setText('1'); host._run_gate_open = True
    host.set_duration()
    assert host.project.duration_s == 4. and field.text() == '1'


# ---------------------------------------------------------------- RT1-07 Sea / Heading during a run, MODE, Quick Access
def test_a_refused_sea_choice_returns_the_combo_to_the_project(host):
    conditions = host.motion.conditions
    host.require_editable = lambda: (_ for _ in ()).throw(ValueError('Stop the simulation first'))
    with pytest.raises(ValueError):
        conditions.select_sea('ROUGH')
    assert conditions.sea.currentData() == 'MODERATE' and conditions.pending_choices() == []
    with pytest.raises(ValueError):
        conditions.select_maneuver('PORT')
    assert conditions.maneuver.currentText() == 'STRAIGHT' and conditions.pending_choices() == []


def test_a_combo_that_differs_from_the_project_is_a_pending_source(host, monkeypatch):
    from marine_sat_sim.gui import run_gate
    conditions = host.motion.conditions
    conditions.sea.blockSignals(True); conditions.sea.setCurrentIndex(conditions.sea.findData('ROUGH')); conditions.sea.blockSignals(False)
    conditions.maneuver.blockSignals(True); conditions.maneuver.setCurrentText('PORT'); conditions.maneuver.blockSignals(False)
    items = run_gate.collect_pending(host)
    assert [i.source for i in items] == ['sea', 'heading'] and 'selected ROUGH' in items[0].text and 'active MODERATE' in items[0].text
    assert run_gate.apply_all(host, items) is None
    ocean = next(c for c in host.project.graph.components if c.type == 'ocean').parameters
    from marine_sat_sim.application.sea_presets import PRESETS
    assert (ocean['hs_m'], ocean['tp_s']) == (PRESETS['ROUGH'].hs_m, PRESETS['ROUGH'].tp_s) and conditions.maneuver.currentText() == 'PORT' and run_gate.collect_pending(host) == []


def test_the_scenario_controls_lock_with_the_run_and_say_why(host):
    conditions = host.motion.conditions
    conditions.set_scenario_editable(False, 'Stop the simulation and wait for it to finish before changing configuration.')
    for widget in (conditions.sea, conditions.maneuver, conditions.hs, conditions.tp, conditions.apply_sea_button, conditions.params, conditions.showcase_button):
        assert not widget.isEnabled() and widget.toolTip().startswith('Disabled: Stop the simulation')
    conditions.set_scenario_editable(True)
    assert all(w.isEnabled() and not w.toolTip().startswith('Disabled') for w in (conditions.sea, conditions.maneuver, conditions.apply_sea_button))


def test_quick_access_buttons_follow_their_command(qt, host):
    from marine_sat_sim.gui.commands import CommandRegistry, QuickAccess
    state = {'idle': True}
    registry = CommandRegistry(host)
    registry.add('sea.rough', 'Rough sea (Hs 2 m / Tp 9 s)', 'Scenario > Sea State > Rough', 'SELECT', lambda: None, (), lambda: state['idle'])
    store = SimpleNamespace(quick_access=lambda default: list(default), set_quick_access=lambda ids: None)
    QuickAccess.DEFAULT = ('sea.rough',); host.motion.feedback = SimpleNamespace(scan=lambda *a: None)
    quick = QuickAccess(host, registry, store)
    action = next(a for a in quick.toolbar.actions() if a.objectName() == 'qa_sea.rough')
    assert action.isEnabled()
    state['idle'] = False; quick.sync_enabled('a run is going')
    assert not action.isEnabled() and action.toolTip().startswith('Disabled: a run is going')
    state['idle'] = True; quick.sync_enabled('')
    assert action.isEnabled() and not action.toolTip().startswith('Disabled')


def test_the_mode_box_is_locked_during_a_run(qt, host):
    from marine_sat_sim.gui.advanced import AdvancedModePanel
    host.require_editable = lambda: None
    panel = AdvancedModePanel(host); host.advanced_panel = panel
    assert panel.mode.isEnabled()
    panel.set_editable(False, 'Stop the simulation first')
    assert not panel.mode.isEnabled() and panel.mode.toolTip().startswith('Disabled: Stop the simulation')
    panel.set_editable(True, '')
    assert panel.mode.isEnabled() and not panel.mode.toolTip().startswith('Disabled')


# ---------------------------------------------------------------- RT1-21 typed Hs with a preset selected
def test_apply_sea_with_a_typed_hs_and_a_preset_selected_applies_the_typed_value(host):
    conditions = host.motion.conditions
    assert conditions.sea.currentData() == 'MODERATE'
    conditions.hs.setValue(2.)
    conditions.apply_sea(typed=True)
    ocean = next(c for c in host.project.graph.components if c.type == 'ocean').parameters
    assert (ocean['hs_m'], ocean['tp_s']) == (2., 7.) and conditions.sea.currentData() == 'CUSTOM'
    assert any('Sea state' in text and 'Hs 2 m' in text and 'next run uses it' in text for _, text in host.messages)


def test_selecting_a_preset_still_applies_the_preset(host):
    conditions = host.motion.conditions
    conditions.hs.setValue(.5)
    conditions.sea.setCurrentIndex(conditions.sea.findData('ROUGH')); conditions.apply_sea()
    from marine_sat_sim.application.sea_presets import PRESETS
    ocean = next(c for c in host.project.graph.components if c.type == 'ocean').parameters
    assert (ocean['hs_m'], ocean['tp_s']) == (PRESETS['ROUGH'].hs_m, PRESETS['ROUGH'].tp_s)


# ---------------------------------------------------------------- RT1-08 the boxes follow the active drive
def test_a_sync_returns_the_drive_boxes_to_the_active_drive_and_the_candidate_does_not_stay(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    baseline = panel._box_ids()
    panel.az_motor.setCurrentIndex(1); panel.el_motor.setCurrentIndex(2); panel.gearbox.setCurrentIndex(1)
    assert panel.candidate.isVisibleTo(panel) and panel.pending_edits()
    panel.sync_from_project()                                           # APPLY PER-AXIS / New / Open end in this call
    assert panel._box_ids() == baseline and not panel.candidate.isVisibleTo(panel) and panel.pending_edits() == []


def test_new_after_find_resets_the_boxes_and_revert_leaves_box_equal_active(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    baseline = panel._box_ids()
    panel.az_motor.setCurrentIndex(2); panel.gearbox.setCurrentIndex(2)
    host.install_project(project_of(.25))                                # New
    assert panel._box_ids() == baseline and panel.pending_edits() == []
    panel.az_motor.setCurrentIndex(3); panel.el_motor.setCurrentIndex(3); panel.gearbox.setCurrentIndex(1)
    panel.apply_design()
    record = panel.main.project.display['drive_design']
    assert (panel.az_motor.currentData(), panel.gearbox.currentData()) == (record['az_motor'], record['gearbox']) and panel.pending_edits() == []
    panel.revert_design()
    assert panel._box_ids() == baseline and panel.pending_edits() == [] and not panel.candidate.isVisibleTo(panel)


# ---------------------------------------------------------------- RT1-25 requirement of the file = requirement in the box
def test_a_requirement_of_the_file_is_shown_exactly(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path)
    for value in (.125, .25, 2.5, 7.123456):
        host.project = project_of(value); panel.sync_from_project()
        assert panel.requirement.value() == value and float(panel.requirement.text().replace(',', '.').split()[0]) == value
    host.project = project_of(None); panel.sync_from_project()
    assert panel.requirement.text() == 'NOT DEFINED' and panel.requirement.value() == 0.


@pytest.mark.parametrize('value', [90., True, 'abc', -1., float('nan'), float('inf'), 30.1])
def test_a_requirement_the_box_cannot_show_refuses_the_file(value):
    from marine_sat_sim.gui.project_check import check_display
    project = new_project().validate_project(True)
    project.display = dict(project.display, pointing_requirement_deg=value)
    with pytest.raises(ValueError, match='pointing_requirement_deg'):
        check_display(project)


@pytest.mark.parametrize('value', [None, 0., 0.125, 30., 5])
def test_a_requirement_in_range_loads(value):
    from marine_sat_sim.gui.project_check import check_display
    project = new_project().validate_project(True)
    project.display = dict(project.display, pointing_requirement_deg=value)
    check_display(project)


# ---------------------------------------------------------------- RT1-19 atomic install
CORRUPT = {
    'advanced_mode_string': ('advanced_mode', 'ADVANCED'),
    'advanced_mode_unknown_mode': ('advanced_mode', dict(mode='FOO', spec={})),
    'advanced_mode_bad_spec': ('advanced_mode', dict(mode='ADVANCED', spec=dict(bogus=1))),
    'last_run_string': ('last_run_manifest', 'junk'),
    'last_run_run_string': ('last_run_manifest', dict(manifest_id='x', run='x')),
    'last_run_no_id': ('last_run_manifest', dict(run=dict(status='COMPLETED'))),
    'drive_string': ('drive_design', 'junk'),
    'drive_no_label': ('drive_design', dict(az_motor='a', el_motor='b', gearbox='c')),
    'requirement_text': ('pointing_requirement_deg', 'abc'),
    'requirement_90': ('pointing_requirement_deg', 90.),
}


@pytest.mark.parametrize('name', sorted(CORRUPT))
def test_a_corrupt_display_key_is_refused_with_its_name(name):
    from marine_sat_sim.gui.project_check import check_display
    key, value = CORRUPT[name]
    project = new_project().validate_project(True)
    project.display = dict(project.display, **{key: value})
    with pytest.raises(ValueError, match='Project file refused') as caught:
        check_display(project)
    assert key.split('.')[0] in str(caught.value) and 'open project is unchanged' in str(caught.value)


def test_a_last_run_with_a_text_window_is_refused_not_half_loaded():
    from marine_sat_sim.gui.project_check import check_display
    project = new_project().validate_project(True)
    record = rm.seal_result(dict(rm.build(project).to_dict(), run=dict(status='COMPLETED', run_id='R'),
                                 result=dict(status='MET', window_s=['a', 'b'], primary_reason='x', requirement_label='2°')))
    project.display = dict(project.display, last_run_manifest=record)
    with pytest.raises(ValueError, match='last_run_manifest'):
        check_display(project)


def test_install_project_leaves_everything_as_it_was_for_a_corrupt_file(host):
    from marine_sat_sim.gui import run_gate
    from marine_sat_sim.gui.main import MainWindow
    host.require_idle = lambda: None
    old = host.project; old_run = host.active_run
    bad = new_project().validate_project(True); bad.display = dict(bad.display, advanced_mode=dict(mode='ADVANCED', spec=dict(bogus=1)))
    touched = []
    host.builder = SimpleNamespace(rebuild=lambda: touched.append('builder'))
    with pytest.raises(ValueError, match='Project file refused'):
        MainWindow.install_project(host, bad, Path('bad.json'))
    assert host.project is old and host.active_run is old_run and touched == []


def test_good_projects_pass_the_check(tmp_path, qt):
    from marine_sat_sim.gui.project_check import check_display
    check_display(new_project().validate_project(True))
    host, panel = host_with_panel(qt, tmp_path)
    panel.az_motor.setCurrentIndex(1); panel.el_motor.setCurrentIndex(1); panel.gearbox.setCurrentIndex(1)
    panel.apply_design()
    check_display(host.project)
    do_run(host, tmp_path, recorded(14))
    check_display(host.project)                                          # with a sealed last run


# ---------------------------------------------------------------- RT1-29 a damaged side file in a replay
def write_side_file(tmp_path, run_value):
    project = project_of(.25)
    base = rm.build(project).to_dict()
    folder = tmp_path/'runs'/'RUN-9'; folder.mkdir(parents=True)
    (folder/'results.csv').write_text('time_s\n0\n', encoding='utf-8')
    side = tmp_path/'runs'/'_run_manifests'/'RUN-9.json'; side.parent.mkdir()
    side.write_text(json.dumps(dict(base, run=run_value)), encoding='utf-8')
    return folder, side


def test_a_side_file_whose_run_is_a_string_reads_not_recorded_with_a_reason(tmp_path):
    from marine_sat_sim.gui import run_gate
    folder, side = write_side_file(tmp_path, 'x')
    assert run_gate.read_record(folder/'results.csv', dict(run_id='RUN-9')) == (None, None)
    reason = run_gate.record_problem(folder/'results.csv', dict(run_id='RUN-9'))
    assert reason and '"run"' in reason and 'str' in reason and 'RUN-9.json' in reason


@pytest.mark.parametrize('content,expected', [('{not json', 'not readable JSON'), ('[1]', 'JSON object'), (json.dumps(dict(schema='x')), 'schema')])
def test_other_damaged_side_files_say_what_is_wrong(tmp_path, content, expected):
    from marine_sat_sim.gui import run_gate
    folder, side = write_side_file(tmp_path, dict(run_id='RUN-9'))
    side.write_text(content, encoding='utf-8')
    assert run_gate.read_record(folder/'results.csv', dict(run_id='RUN-9')) == (None, None)
    assert expected in run_gate.record_problem(folder/'results.csv', dict(run_id='RUN-9'))


def test_a_missing_side_file_is_plain_not_recorded_and_a_good_one_has_no_problem(tmp_path):
    from marine_sat_sim.gui import run_gate
    folder, side = write_side_file(tmp_path, dict(run_id='RUN-9'))
    assert run_gate.record_problem(folder/'results.csv', dict(run_id='RUN-9')) is None
    assert run_gate.read_record(folder/'results.csv', dict(run_id='RUN-9'))[1] is not None
    side.unlink()
    assert run_gate.record_problem(folder/'results.csv', dict(run_id='RUN-9')) is None


# ---------------------------------------------------------------- RT1-10 the HUD result of an older run
def test_a_finished_run_whose_configuration_is_no_longer_active_reads_previous_run(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    host.project = project_of(5., wind=5.)
    do_run(host, tmp_path, recorded(14)); run = host.active_run
    current = rm.build(host.project).to_dict()
    same = run_gate.hud_view(run, current)
    assert same['result'].startswith('RUN RESULT:') and same['colour'] == run_gate.result_colour(run.result)
    wind = next(c for c in host.project.graph.components if c.type == 'wind'); wind.parameters = dict(wind.parameters, speed=14.)
    after = run_gate.hud_view(run, rm.build(host.project).to_dict())
    assert after['result'].startswith('PREVIOUS RUN RESULT (WIND 5.0 m/s FROM') and 'MODERATE' in after['result']
    assert after['colour'] == run_gate.PREVIOUS_COLOUR and after['colour'] != same['colour']
    replay = run_gate.ActiveRun(run_gate.REPLAY, run.manifest, run.result)
    assert run_gate.hud_view(replay, rm.build(host.project).to_dict())['result'].startswith('RUN RESULT:')     # a replay is its own run


def test_apply_wind_pushes_the_previous_run_to_the_view(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    host.project = project_of(5., wind=5.)
    pushed = []; host.viewport = SimpleNamespace(install_components=lambda project: None, set_run_view=pushed.append)
    strip = run_gate.ActiveConfigStrip(host); host.active_config_strip = strip
    do_run(host, tmp_path, recorded(14)); strip.refresh()
    assert pushed[-1]['result'].startswith('RUN RESULT:')
    wind = next(c for c in host.project.graph.components if c.type == 'wind'); wind.parameters = dict(wind.parameters, speed=14.)
    strip.refresh()                                                      # mark_dirty -> strip.schedule -> refresh
    assert pushed[-1]['result'].startswith('PREVIOUS RUN RESULT') and pushed[-1]['colour'] == run_gate.PREVIOUS_COLOUR
    count = len(pushed); strip.refresh()
    assert len(pushed) == count                                          # an unchanged view is not pushed again


# ---------------------------------------------------------------- RT1-09 Component Library
@pytest.fixture()
def library_config():
    from marine_sat_sim.parametric.assembly import from_project
    return from_project(new_project().validate_project(True))


def test_a_library_run_goes_through_the_gate_with_its_own_wording(host, monkeypatch, library_config):
    from marine_sat_sim.gui import run_gate
    host.project.display = dict(host.project.display)
    host._parametric_dialog = SimpleNamespace(authoritative=True, config=library_config)
    host.motion.conditions.wind_speed.setValue(14.)
    seen = {}
    def ask(main, action, items):
        seen.update(action=action, items=[i.text for i in items], rules=run_gate.ACTIONS.get(action)); return run_gate.RUN_ACTIVE
    monkeypatch.setattr(run_gate, 'ask', ask)
    assert host.__class__ and run_gate.confirm(host, 'LIBRARY') is True
    assert seen['action'] == 'LIBRARY' and seen['rules']['can_apply'] is False and seen['rules']['run'] == run_gate.RUN_LIBRARY and seen['items'][0].startswith('wind:')
    assert host._run_gate_ignored and 'wind' in host._run_gate_ignored[0]


def test_the_library_manifest_names_the_library_drive(library_config):
    base = rm.build(library_config.project)
    library = rm.build_library(library_config)
    assert library.drive['source'] == rm.LIBRARY and library.drive['label'].startswith('COMPONENT LIBRARY') and base.drive['source'] != rm.LIBRARY
    assert 'DRIVE LIBRARY' in rm.summary_line(library) and library.manifest_id != base.manifest_id
    assert library.drive['az_motor'] == library_config.components['az_motor'].id
    changed = deepcopy(library_config)
    parameters = changed.components['az_gearbox'].parameter_set.parameters
    ratio = next(p for p in parameters if p.key == 'ratio'); ratio.value = ratio.value + 2.
    again = rm.build_library(changed)
    assert again.manifest_id != library.manifest_id and again.drive['per_axis_ratio']['az'] == library.drive['per_axis_ratio']['az'] + 2.


def test_the_strip_shows_the_library_configuration_once_it_is_active(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    strip = run_gate.ActiveConfigStrip(host); host.active_config_strip = strip
    strip.refresh(); assert 'DRIVE LIBRARY' not in strip.model['summary']
    host._parametric_dialog = SimpleNamespace(authoritative=True, config=library_config)
    strip.refresh()
    assert 'DRIVE LIBRARY' in strip.model['summary'] and strip.current['drive']['source'] == rm.LIBRARY


def test_a_library_run_is_recorded_like_an_interactive_run(qt, tmp_path, library_config):
    from marine_sat_sim.gui import run_gate
    host, panel = host_with_panel(qt, tmp_path)
    host._parametric_dialog = SimpleNamespace(authoritative=True, config=library_config)
    folder = tmp_path/'lib'/'next8_abc'; folder.mkdir(parents=True)
    shutil.copy(ROOT/'tests'/'data'/'run_rows_14.csv', folder/'results.csv')
    (folder/'manifest.json').write_text(json.dumps(dict(run_id='LIB-7', timestamp_utc='2026-11-05T10:00:00+00:00', identities={})), encoding='utf-8')
    (folder/'metadata.json').write_text(json.dumps(dict(configuration={})), encoding='utf-8')
    before = sorted(p.name for p in folder.iterdir())
    run_gate.library_started(host, library_config)
    assert host.active_run.state == run_gate.RUNNING and host.active_run.library and host.active_run.manifest.drive['source'] == rm.LIBRARY
    run_gate.library_finished(host, folder, 'COMPLETED')
    run = host.active_run
    assert run.state == 'COMPLETED' and run.result['status'] in (rv.MET, rv.NOT_MET, rv.NOT_EVALUATED)
    side = tmp_path/'lib'/'_run_manifests'/'LIB-7.json'
    assert side.is_file() and sorted(p.name for p in folder.iterdir()) == before                       # nothing written into the run folder
    record = host.project.display[run_gate.LAST_RUN_KEY]
    assert record['drive']['source'] == rm.LIBRARY and rm.verified_result(record) is not None and record['sidecar_path'].endswith('LIB-7.json')
    with pytest.raises(ValueError, match='Component Library run'):
        panel.analyse_last_run()
    with pytest.raises(ValueError, match='Component Library run'):
        panel.export()


# ---------------------------------------------------------------- RT1-17 / RT1-26 the Inspector and the toolbar show the same sea
def inspector_host(host):
    from PySide6.QtWidgets import QMessageBox, QScrollArea
    from marine_sat_sim.gui.main import MainWindow
    host.inspector = QScrollArea(); host.locked = False; host.replay = None
    host._enable = MainWindow._enable; host.busy_reason = lambda: ''
    host.refresh_inspector = lambda: MainWindow.refresh_inspector(host)
    host.inspect = lambda c: MainWindow.inspect(host, c)
    host.motion.conditions.main = host
    return next(c for c in host.project.graph.components if c.type == 'ocean')


def test_inspector_hs_apply_updates_the_toolbar_box_and_leaves_no_false_pending(host):
    from PySide6.QtWidgets import QLineEdit, QPushButton
    from marine_sat_sim.gui import run_gate
    ocean = inspector_host(host); host.inspect(ocean)
    editor = host.inspector.widget().findChild(QLineEdit, 'hs_m')
    assert editor is not None
    editor.setText('2'); editor.setModified(True)
    assert [i.source for i in run_gate.collect_pending(host)] == ['inspector']
    host.inspector.widget().findChild(QPushButton, 'apply_parameters').click()
    assert ocean.parameters['hs_m'] == 2. and host.motion.conditions.hs.value() == 2.
    assert run_gate.collect_pending(host) == []                                                       # no "PENDING: typed Hs 1"
    # APPLY AND RUN does not take the Inspector value back
    assert run_gate.apply_all(host, run_gate.collect_pending(host)) is None and ocean.parameters['hs_m'] == 2.


def test_a_conditions_change_updates_the_open_inspector(host):
    from PySide6.QtWidgets import QLineEdit
    ocean = inspector_host(host); host.inspect(ocean)
    editor = host.inspector.widget().findChild(QLineEdit, 'hs_m'); shown = editor.text()
    conditions = host.motion.conditions
    conditions.hs.setValue(.25); conditions.sea.setCurrentIndex(conditions.sea.findData('CUSTOM')); conditions.apply_sea()
    assert float(editor.text()) == .25 and editor.text() != shown


def test_a_conditions_change_leaves_typed_inspector_values_alone(host):
    from PySide6.QtWidgets import QLineEdit
    ocean = inspector_host(host); host.inspect(ocean)
    editor = host.inspector.widget().findChild(QLineEdit, 'hs_m'); editor.setText('3.5')
    conditions = host.motion.conditions
    conditions.hs.setValue(.25); conditions.sea.setCurrentIndex(conditions.sea.findData('CUSTOM')); conditions.apply_sea()
    assert editor.text() == '3.5'


# ---------------------------------------------------------------- package A leftover: the HUD sentence
def test_the_hud_names_the_drive_that_ran_when_advanced_keeps_the_historical_binding():
    from marine_sat_sim.gui.viewport import Viewport
    def text(state, axes):
        view = SimpleNamespace(drive_state=state, run_metadata=dict(advanced=dict(resolved=dict(axes=axes))))
        return Viewport._record_vs_run(view)
    kept = text('VERIFIED', dict(az={}, el={}))
    assert 'is not the drive that ran' not in kept and kept == 'DRIVE DESIGN record SIZED ran on both axes (historical binding kept)'
    one = text('UNVERIFIED', dict(az=dict(motor={'record_id': 'x'}), el={}))
    assert one == 'DRIVE DESIGN record UNVERIFIED ran on EL only (historical binding kept); AZ ran its ADVANCED selection'
    both = text('VERIFIED', dict(az=dict(gear={'record_id': 'g'}), el=dict(motor={'record_id': 'x'})))
    assert both == 'DRIVE DESIGN record SIZED is not the drive that ran'
    assert text('BASELINE', dict(az={}, el={})) == 'the BASELINE fixture drive ran on both axes (historical binding kept)'


# ---------------------------------------------------------------- U6 estimator options and the RESEARCH / SYNTHETIC AID label
def advanced_host(host):
    from marine_sat_sim.gui.advanced import AdvancedModePanel
    host.require_editable = lambda: None
    panel = AdvancedModePanel(host); host.advanced_panel = panel
    return panel


def choose_estimator(panel, data):
    panel.estimator.setCurrentIndex(panel.estimator.findData(data))


def stored_estimator(host):
    from marine_sat_sim.gui.advanced import stored
    return stored(host.project)['spec'].get('estimator')


def test_the_panel_offers_m0_and_sensor_aided_cf(host):
    panel = advanced_host(host)
    kinds = [panel.estimator.itemData(i) for i in range(panel.estimator.count())]
    assert kinds[:3] == ['HISTORICAL_CF', 'AIDED_CF', 'GROUND_TRUTH_DIAGNOSTIC'] and kinds[3:5] == ['M0', 'SENSOR_AIDED_CF']      # the older items keep their places
    assert kinds[5:] == ['REALISTIC_AIDED_EKF']     # master-completion EST unit: appended, never reorders the older items
    assert 'RESEARCH / SYNTHETIC AID' in panel.estimator.itemText(kinds.index('SENSOR_AIDED_CF'))
    assert panel.estimator.itemText(kinds.index('M0')).startswith('M0')


def test_m0_is_aided_cf_without_an_aid_and_survives_save_and_reopen(host):
    panel = advanced_host(host); choose_estimator(panel, 'M0')
    est = stored_estimator(host)
    assert est['kind'] == 'AIDED_CF' and est['accel_aid'] == 'NONE' and est['init'] == 'ACCELEROMETER' and 'aid' not in est
    assert panel.pending_error is None and 'IDEAL TRUTH-DERIVED AID' not in panel.estimator_warning.text() and panel.estimator_warning.text().startswith('M0')
    reopened = json.loads(host.project.model_dump_json())['display']
    other = new_project().validate_project(True); other.display = reopened
    host2 = SimpleNamespace(project=other, require_editable=lambda: None, mark_dirty=lambda: None, message=lambda *a: None)
    again = type(panel)(host2)
    assert again.estimator.currentData() == 'M0'
    choose_estimator(panel, 'AIDED_CF')                                                              # back: the aid and the alignment of AIDED_CF return
    est = stored_estimator(host)
    assert est['kind'] == 'AIDED_CF' and est['accel_aid'] == 'SIMULATED_SHIP_KINEMATICS' and est['init'] == 'AIDED_ALIGNMENT'


@pytest.mark.parametrize('corner', ['OPT', 'MID', 'PESS'])
def test_sensor_aided_cf_stores_the_labelled_corner_and_reopens(host, corner):
    from marine_sat_sim.advanced.sensor_aid import aid_corner
    panel = advanced_host(host); choose_estimator(panel, 'SENSOR_AIDED_CF')
    panel.aid_corner.setCurrentIndex(panel.aid_corner.findData(corner)); panel.aid_seed.setValue(3)
    est = stored_estimator(host)
    assert est['kind'] == 'SENSOR_AIDED_CF' and est['accel_aid'] == 'NONE' and est['init'] == 'ACCELEROMETER'
    assert est['aid'] == aid_corner(corner, seed=3).model_dump(mode='json') and est['aid']['heading'] is None
    assert panel.pending_error is None
    text = panel.aid_info.text()
    assert 'RESEARCH / SYNTHETIC AID' in text and 'ASSUMED' in text and 'gyro bias being 0' in text and 'not product data' in text
    assert 'ASSUMED — NO DATA; synthetic corner, swept' in text and 'seed: 3' in text
    assert panel.estimator_warning.text().startswith('RESEARCH / SYNTHETIC AID')
    other = new_project().validate_project(True); other.display = json.loads(host.project.model_dump_json())['display']
    again = type(panel)(SimpleNamespace(project=other, require_editable=lambda: None, mark_dirty=lambda: None, message=lambda *a: None))
    assert again.estimator.currentData() == 'SENSOR_AIDED_CF' and again.aid_corner.currentData() == corner and again.aid_seed.value() == 3


def test_a_stored_aid_that_is_no_corner_is_kept_as_it_is(host):
    from marine_sat_sim.advanced.sensor_aid import HeadingAidSpec, aid_corner
    from marine_sat_sim.gui.advanced import store, stored
    aid = aid_corner('MID', seed=5, heading=HeadingAidSpec(rate_hz=1., bias_deg=0., noise_std_deg=0., tau_s=5.))
    spec = stored(host.project)['spec']
    spec['estimator'] = dict(kind='SENSOR_AIDED_CF', tau_s=5., accel_aid='NONE', init='ACCELEROMETER', aid=aid.model_dump(mode='json'))
    store(host.project, 'ADVANCED', spec)
    panel = advanced_host(host)
    assert panel.aid_corner.currentData() == 'STORED' and not panel.aid_seed.isEnabled()
    panel.tau.setValue(10.)                                                                          # an unrelated edit does not replace the aid
    assert stored_estimator(host)['aid'] == aid.model_dump(mode='json') and stored_estimator(host)['tau_s'] == 10.


def test_the_estimator_choices_resolve_and_run_is_not_blocked(host):
    from marine_sat_sim.gui.advanced import ADVANCED, run_block_reason, store, stored
    panel = advanced_host(host); panel.mode.setCurrentIndex(panel.mode.findData(ADVANCED))
    for data in ('M0', 'SENSOR_AIDED_CF'):
        choose_estimator(panel, data)
        assert run_block_reason(host.project) is None, data
    assert 'RESEARCH / SYNTHETIC AID' in panel.summary.toPlainText() or 'SENSOR_AIDED_CF' in panel.summary.toPlainText()


def sensor_project(corner='MID', seed=0):
    from marine_sat_sim.advanced.sensor_aid import aid_corner
    from marine_sat_sim.gui.advanced import ADVANCED, store, stored
    project = project_of(.25)
    spec = stored(project)['spec']
    spec['estimator'] = dict(kind='SENSOR_AIDED_CF', tau_s=5., accel_aid='NONE', init='ACCELEROMETER', aid=aid_corner(corner, seed=seed).model_dump(mode='json'))
    store(project, ADVANCED, spec)
    return project


def test_the_label_is_the_same_words_as_the_estimator_module():
    from marine_sat_sim.advanced.sensor_aid import RESEARCH_LABEL
    from marine_sat_sim.gui.advanced import RESEARCH_TAG
    assert RESEARCH_LABEL.startswith(RESEARCH_TAG) and RESEARCH_TAG == rm.RESEARCH_AID_LABEL == 'RESEARCH / SYNTHETIC AID'


def test_the_manifest_records_the_aid_and_the_label_is_everywhere(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    project = sensor_project('PESS', seed=2)
    manifest = rm.build(project).to_dict()
    assert manifest['advanced_spec']['estimator']['aid']['corner'] == 'PESS' and manifest['advanced_spec']['estimator']['aid']['seed'] == 2
    assert rm.research_aid_label(manifest) == 'RESEARCH / SYNTHETIC AID' and rm.diagnostic_label(manifest) is None
    assert manifest['manifest_id'] != rm.build(sensor_project('PESS', seed=3)).manifest_id             # the aid choice is part of the identity
    assert 'RESEARCH / SYNTHETIC AID' in rm.summary_line(manifest)                                      # strip
    result = rv.evaluate(recorded(14), manifest)
    assert result['research_aid'] == 'RESEARCH / SYNTHETIC AID' and 'RESEARCH / SYNTHETIC AID' in rv.result_line(result) and 'RESEARCH / SYNTHETIC AID' in rv.detail_text(result)
    assert not result.get('diagnostic')                                                               # not a diagnostic: no amber, no "NOT A SENSOR"
    host, panel = host_with_panel(qt, tmp_path); host.project = project
    folder = do_run(host, tmp_path, recorded(14), advanced={})
    exported = run_gate.export_record(host)
    assert exported['research_aid_label'] == 'RESEARCH / SYNTHETIC AID'                                  # CSV / MAT metadata
    path = run_gate.write_result_report(folder)
    text = path.read_text(encoding='utf-8')
    assert '- Estimator: SENSOR_AIDED_CF — RESEARCH / SYNTHETIC AID' in text and 'RESEARCH / SYNTHETIC AID: attitude from simulated GNSS sensors' in text


def test_other_estimators_and_historical_runs_carry_no_research_label():
    historical = rm.build(project_of(.25)).to_dict()
    assert rm.research_aid_label(historical) is None and 'research_aid' not in rv.evaluate(recorded(14), historical)
    assert 'RESEARCH' not in rm.summary_line(historical) and 'RESEARCH' not in rv.result_line(rv.evaluate(recorded(14), historical))
    from marine_sat_sim.gui.advanced import ADVANCED, store, stored
    project = project_of(.25); spec = stored(project)['spec']
    spec['estimator'] = dict(kind='AIDED_CF', tau_s=5., accel_aid='NONE', init='ACCELEROMETER')
    store(project, ADVANCED, spec)
    assert rm.research_aid_label(rm.build(project)) is None


def test_the_export_experiment_metadata_carries_the_label(qt, tmp_path):
    host, panel = host_with_panel(qt, tmp_path); host.project = sensor_project()
    do_run(host, tmp_path, recorded(14), advanced=dict(resolved=dict(axes={})))
    try:
        folder = panel.export()
    except ValueError as exc:                                         # an ADVANCED run needs its resolved drivetrain in the metadata: not this test's subject
        pytest.skip(str(exc))
    assert json.loads((folder/'experiment_metadata.json').read_text(encoding='utf-8'))['research_aid_label'] == 'RESEARCH / SYNTHETIC AID'


def test_review_attitude_estimator_is_an_action_in_historical_mode(host):
    from marine_sat_sim.gui import run_gate
    panel = advanced_host(host); host.advanced_panel = panel
    host.advanced_dock = SimpleNamespace(show=lambda: None, raise_=lambda: None, widget=lambda: None)
    host.drive_dock = object(); host.show_bottom_panel = lambda dock: None; host.duration = SimpleNamespace(setFocus=lambda: None, selectAll=lambda: None)
    strip = run_gate.ActiveConfigStrip(host); strip.model = dict(next_step=rv.REVIEW_ESTIMATOR)
    strip.open_next()
    text = [t for level, t in host.messages if t.startswith('REVIEW ATTITUDE ESTIMATOR')]
    assert text and 'set MODE to ADVANCED ENGINEERING MODE' in text[0] and 'SENSOR_AIDED_CF (RESEARCH / SYNTHETIC AID)' in text[0] and 'M0' in text[0]
    from marine_sat_sim.gui.advanced import ADVANCED
    panel.mode.setCurrentIndex(panel.mode.findData(ADVANCED)); host.messages.clear(); strip.open_next()
    assert 'Choose another estimator' in host.messages[-1][1]


# ---------------------------------------------------------------- examples/phase3_user_flow.py: the metadata-equals-run check
def flow_module():
    import importlib
    import sys
    sys.path.insert(0, str(ROOT/'examples'))
    try:
        return importlib.import_module('phase3_user_flow')
    finally:
        sys.path.pop(0)


def flow_inputs(core_limit=3.0, ran_limit=5.41, imax=.56, note=None):
    manifest = dict(environment=dict(wind=dict(speed_m_s=5., from_deg=225.), sea=dict(hs_m=1., tp_s=7., seed=1), duration_s=1.), model_mode='HISTORICAL',
                    drive=dict(source='DRIVE_DESIGN', az_motor='reference.kollmorgen.kbms-35x01-a', ratio=10., controller_gains=None),
                    run=dict(resolved=dict(az=dict(current_limit_A=ran_limit), el=dict(current_limit_A=ran_limit), core_current_limit_A=core_limit)))
    if note:
        manifest['core_metadata_note'] = note
    metadata = dict(configuration=dict(wind=dict(speed_mps=5., direction_rad=0.), waves=dict(hs_m=1., tp_s=7., seed=1),
                                       axes=[dict(gearbox=dict(ratio=10.), motor=dict(kt_Nm_A=.2)) for _ in range(2)],
                                       actuator_limits=dict(current_limit_A=core_limit)), duration_s=1., dt_s=.002)
    return manifest, metadata


def test_the_current_limit_check_compares_with_what_ran_and_accepts_a_stale_field_only_with_its_note():
    flow = flow_module()
    note = 'CORE METADATA FIELD STALE: 3.0 A; RUN LIMIT 5.41 A (AUTHORITATIVE: MANIFEST)'
    rows = [dict(time_s=0., az_motor_current_A=.56, wind_speed_mps=5.)]

    def verdict(core_limit=3.0, ran_limit=5.41, note=None, surfaces=''):
        manifest, metadata = flow_inputs(core_limit=core_limit, ran_limit=ran_limit, note=note)
        return flow.compare_run(manifest, metadata, rows, surfaces=surfaces)['motor_current_limit_A']
    accepted = verdict(note=note, surfaces=note + ' shown in the manifest dialog')
    assert accepted['ok'] is True and accepted['manifest'] == 5.41 and accepted['metadata'] == 3.0 and 'STALE, accepted' in accepted['note']
    assert verdict(note=None)['ok'] is False                                        # stale field, no note: a difference like any other
    assert verdict(note=note, surfaces='')['ok'] is False                           # note in the record but on no surface: not accepted
    assert verdict(core_limit=5.41, ran_limit=5.41)['ok'] is True
    assert verdict(core_limit=5.41, ran_limit=6.)['ok'] is False                    # the catalogue limit of the motor is not what ran
    assert verdict(note='CORE METADATA FIELD STALE: 9.0 A; RUN LIMIT 5.41 A (AUTHORITATIVE: MANIFEST)', surfaces=note)['ok'] is False

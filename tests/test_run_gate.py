"""RUN gate, active-run state and ACTIVE CONFIGURATION strip (gui/run_gate.py). Qt offscreen; no MainWindow / 3D view is instantiated
(pattern of tests/test_drive_design_gui.py); MainWindow methods run unbound on a host with real widgets. Runs no solver."""
import inspect
import json
import threading
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import pytest

from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application import run_verdict as rv
from marine_sat_sim.application.project import new_project


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


class Panel:
    """A panel that reports through the hooks. The real panels are in tests/test_run_panels.py."""

    def __init__(self):
        self.pending = []; self.applied = []

    def pending_edits(self):
        return list(self.pending)

    def apply_pending(self):
        self.applied.append(list(self.pending)); self.pending = []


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
    host.drive_design = Panel()
    host.rows = []
    host.drive_dock = object(); host.advanced_dock = SimpleNamespace(show=lambda: host.messages.append(('DOCK', 'advanced shown')), raise_=lambda: None)
    host.show_bottom_panel = lambda dock: host.messages.append(('DOCK', 'drive shown' if dock is host.drive_dock else 'other'))
    return host


@pytest.fixture()
def host(qt, tmp_path):
    return make_host(qt, tmp_path)


def applied_wind(project):
    from marine_sat_sim.gui.wind_status import applied_wind as read
    return read(project)


def choose(monkeypatch, answer):
    from marine_sat_sim.gui import run_gate
    calls = []
    def ask(main, action, items):
        calls.append([item.text for item in items]); return answer
    monkeypatch.setattr(run_gate, 'ask', ask)
    return calls


def type_wind(host, speed=14., direction=225.):
    host.motion.conditions.wind_speed.setValue(speed); host.motion.conditions.wind_from.setValue(direction)


def click_in_dialog(qt, text):
    """Presses `text` in the modal once it is open; the wrapped .exec() returns on the click."""
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    seen = {}
    def press():
        box = QApplication.activeModalWidget()
        if box is None:
            QTimer.singleShot(5, press); return
        seen.update(text=box.informativeText(), title=box.windowTitle(), buttons={b.text(): b.isEnabled() for b in box.buttons()})
        next(b for b in box.buttons() if b.text() == text).click()
    QTimer.singleShot(0, press)
    return seen


# ---------------------------------------------------------------- gate: no pending, no dialog
def test_no_pending_opens_no_dialog(host, monkeypatch):
    from marine_sat_sim.gui import run_gate
    calls = choose(monkeypatch, run_gate.CANCEL)
    assert run_gate.collect_pending(host) == [] and run_gate.confirm(host) is True and calls == []


def test_the_real_gate_is_the_only_caller_path(host):
    from marine_sat_sim.gui.main import MainWindow
    start = inspect.getsource(MainWindow._start_science)
    assert start.index('run_block_reason') < start.index("confirm_pending('RUN')") < start.index('Thread(target=work')
    assert 'capture' in start and 'start_configuration' in start
    assert '_start_science' in inspect.getsource(MainWindow.run)


# ---------------------------------------------------------------- gate: the three answers
def test_dialog_lists_what_is_ignored_and_cancel_keeps_everything(qt, host):
    from marine_sat_sim.gui import run_gate
    type_wind(host); before = host.project.model_dump()
    seen = click_in_dialog(qt, run_gate.CANCEL)
    assert run_gate.confirm(host, 'RUN') is False
    assert set(seen['buttons']) == {'APPLY AND RUN', 'RUN CURRENT ACTIVE CONFIGURATION', 'CANCEL'} and all(seen['buttons'].values())
    assert 'wind: typed 14.0 m/s FROM 225°' in seen['text'] and 'IGNORED BY RUN CURRENT ACTIVE CONFIGURATION' in seen['text']
    assert 'ACTIVE CONFIGURATION: HISTORICAL · ' in seen['text']
    assert host.project.model_dump() == before and host.motion.conditions.wind_speed.value() == 14.
    assert any('cancelled' in text for _, text in host.messages)


def test_escape_and_window_close_are_cancel(qt, host):
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    from marine_sat_sim.gui import run_gate
    type_wind(host)
    QTimer.singleShot(0, lambda: QApplication.activeModalWidget().reject())
    assert run_gate.confirm(host) is False


def test_apply_and_run_applies_then_passes(qt, host):
    from marine_sat_sim.gui import run_gate
    type_wind(host)
    click_in_dialog(qt, run_gate.APPLY_AND_RUN)
    assert run_gate.confirm(host) is True
    assert applied_wind(host.project) == pytest.approx((14., 225.)) and run_gate.collect_pending(host) == [] and host._run_gate_ignored == ()


def test_run_active_keeps_the_old_configuration_and_records_what_was_ignored(qt, host):
    from marine_sat_sim.gui import run_gate
    type_wind(host); before = host.project.model_dump()
    click_in_dialog(qt, run_gate.RUN_ACTIVE)
    assert run_gate.confirm(host) is True
    assert host.project.model_dump() == before
    assert len(host._run_gate_ignored) == 1 and 'wind' in host._run_gate_ignored[0]
    assert any(level == 'WARNING' and 'ignored' in text for level, text in host.messages)


def test_failed_apply_never_runs_and_says_why(host, monkeypatch):
    from marine_sat_sim.gui import run_gate
    choose(monkeypatch, run_gate.APPLY_AND_RUN)
    type_wind(host)
    def refuse(*values):
        raise ValueError('Wind speed out of range')
    host.motion.conditions.apply_wind = refuse
    assert run_gate.confirm(host) is False
    assert host.errors and 'Wind speed out of range' in host.errors[0][1] and 'not started' in host.errors[0][2]


def test_apply_that_leaves_a_pending_edit_does_not_run(host, monkeypatch):
    from marine_sat_sim.gui import run_gate
    choose(monkeypatch, run_gate.APPLY_AND_RUN)
    type_wind(host); host.motion.conditions.apply_wind = lambda *values: None
    assert run_gate.confirm(host) is False and 'still pending' in host.errors[0][1]


def test_first_failure_stops_the_following_sources(host):
    from marine_sat_sim.gui import run_gate
    calls = []
    def boom():
        raise ValueError('no')
    items = [run_gate.Pending('a', 'a', boom), run_gate.Pending('b', 'b', lambda: calls.append('b'))]
    assert run_gate.apply_all(host, items) == 'a: no' and calls == []


# ---------------------------------------------------------------- sources
def test_a_panel_without_apply_pending_disables_apply_until_it_provides_it(qt, host):
    from marine_sat_sim.gui import run_gate
    host.drive_design = SimpleNamespace(pending_edits=lambda: ['drive: x'])
    seen = click_in_dialog(qt, run_gate.CANCEL)
    run_gate.confirm(host)
    assert seen['buttons']['APPLY AND RUN'] is False and seen['buttons']['RUN CURRENT ACTIVE CONFIGURATION'] is True
    assert 'NOT APPLICABLE FROM HERE' in seen['text'] and 'drive' in seen['text']
    panel = host.drive_design = Panel(); panel.pending = ['drive: x']
    seen = click_in_dialog(qt, run_gate.APPLY_AND_RUN)
    assert run_gate.confirm(host) is True and panel.applied == [['drive: x']] and seen['buttons']['APPLY AND RUN'] is True


def test_sea_boxes_are_pending_at_their_display_precision_and_apply_keeps_the_typed_values(qt, host, monkeypatch):
    from marine_sat_sim.gui import run_gate
    conditions = host.motion.conditions; ocean = next(c for c in host.project.graph.components if c.type == 'ocean')
    assert run_gate.collect_pending(host) == []
    ocean.parameters = dict(ocean.parameters, hs_m=1.001)             # the box shows 1.00: nothing typed
    assert run_gate.collect_pending(host) == []
    ocean.parameters = dict(ocean.parameters, hs_m=1.)
    conditions.hs.setValue(2.35); conditions.tp.setValue(8.5)
    item = run_gate.collect_pending(host)[0]
    assert item.source == 'sea' and 'typed Hs 2.35 m / Tp 8.5 s' in item.text and 'active Hs 1 m / Tp 7 s' in item.text
    assert conditions.sea.currentData() != 'CUSTOM'                   # the case where apply_sea alone would reload the preset
    choose(monkeypatch, run_gate.APPLY_AND_RUN)
    assert run_gate.confirm(host) is True
    assert (ocean.parameters['hs_m'], ocean.parameters['tp_s']) == (2.35, 8.5) and run_gate.collect_pending(host) == []


def test_wind_and_sea_typed_together_both_reach_the_project(qt, host, monkeypatch):
    """Each Conditions apply rewrites every box from the project: the second edit would be lost and the gate would still read clean."""
    from marine_sat_sim.gui import run_gate
    type_wind(host); host.motion.conditions.hs.setValue(1.25)
    assert run_gate.pending_sources(host) == ['wind', 'sea']
    choose(monkeypatch, run_gate.APPLY_AND_RUN)
    assert run_gate.confirm(host) is True
    ocean = next(c for c in host.project.graph.components if c.type == 'ocean')
    assert ocean.parameters['hs_m'] == 1.25 and applied_wind(host.project) == pytest.approx((14., 225.))
    assert host.motion.conditions.hs.value() == 1.25 and run_gate.collect_pending(host) == []


def test_duration_typed_without_enter_is_pending(qt, host, monkeypatch):
    from PySide6.QtWidgets import QLineEdit
    from marine_sat_sim.gui import run_gate
    from marine_sat_sim.gui.main import MainWindow
    field = host.duration = QLineEdit(str(host.project.duration_s))
    host.report_error = lambda *a: None
    host.set_duration = lambda: MainWindow.set_duration(host)
    host.project.duration_s = 7.                                      # programmatic: nothing typed
    assert run_gate.collect_pending(host) == []
    field.setText('2.5'); field.setModified(True)
    item = run_gate.collect_pending(host)[0]
    assert item.source == 'duration' and 'typed 2.5 s' in item.text and 'active 7 s' in item.text
    choose(monkeypatch, run_gate.APPLY_AND_RUN)
    assert run_gate.confirm(host) is True and host.project.duration_s == 2.5


def test_run_disabling_the_end_field_after_apply_reports_nothing(qt, host):
    """Run locks the field: focus leaves it and editingFinished fires while the solver is starting."""
    from PySide6.QtWidgets import QLineEdit
    from marine_sat_sim.gui.main import MainWindow
    field = host.duration = QLineEdit(str(host.project.duration_s)); reported = []
    host.report_error = lambda *a: reported.append(a)
    def starting():
        raise ValueError('Run is starting; wait for the solver to start.')
    host.require_editable = starting
    MainWindow.set_duration(host)
    assert reported == []
    field.setText('3.5'); MainWindow.set_duration(host)               # a real edit while starting is still refused and restored
    assert len(reported) == 1 and field.text() == str(host.project.duration_s)


def test_a_bad_duration_does_not_read_as_applied(qt, host, monkeypatch):
    from PySide6.QtWidgets import QLineEdit
    from marine_sat_sim.gui import run_gate
    from marine_sat_sim.gui.main import MainWindow
    field = host.duration = QLineEdit('abc'); field.setModified(True)
    host.set_duration = lambda: MainWindow.set_duration(host)
    choose(monkeypatch, run_gate.APPLY_AND_RUN)
    assert run_gate.confirm(host) is False and "End [s] 'abc' was not accepted" in host.errors[-1][1]


def test_apply_order_keeps_the_drive_last(host):
    from PySide6.QtWidgets import QLineEdit
    from marine_sat_sim.gui import run_gate
    edit = QLineEdit('1'); edit.setObjectName('speed'); run_gate.track_inspector(host, 'Wind', [edit], lambda: None); edit.setText('2')
    host.drive_design.pending = ['drive: x']; host.advanced_panel = SimpleNamespace(pending_edits=lambda: ['advanced: y'])
    type_wind(host); host.motion.conditions.hs.setValue(2.)
    assert run_gate.pending_sources(host) == ['wind', 'sea', 'inspector', 'advanced', 'drive']


def test_batch_offers_no_apply_and_names_what_it_runs(qt, host):
    from marine_sat_sim.gui import run_gate
    type_wind(host)
    seen = click_in_dialog(qt, run_gate.RUN_FROZEN)
    assert run_gate.confirm(host, 'BATCH') is True
    assert seen['buttons']['APPLY AND RUN'] is False and run_gate.BATCH_NOTE in seen['text'] and seen['title'] == 'BATCH: pending edits'


def test_any_panel_reports_through_the_hooks(host):
    from marine_sat_sim.gui import run_gate
    host.drive_design.pending = ['drive: from the panel']
    assert [i.text for i in run_gate.collect_pending(host)] == ['drive: from the panel']
    host.experiments = SimpleNamespace(pending_edits=lambda: ['experiments: x'], apply_pending=lambda: None)
    items = run_gate.collect_pending(host)
    assert run_gate.pending_sources(host) == ['experiments', 'drive'] and items[0].apply is host.experiments.apply_pending


def test_an_unreadable_panel_fails_closed(host):
    from marine_sat_sim.gui import run_gate
    def boom():
        raise RuntimeError('torn')
    host.advanced_panel = SimpleNamespace(pending_edits=boom)
    items = run_gate.collect_pending(host)
    assert items[0].source == 'advanced' and 'unreadable' in items[0].text and items[0].apply is None


def test_inspector_compares_with_what_it_showed_not_with_the_parameter(host):
    from PySide6.QtWidgets import QLineEdit
    from marine_sat_sim.gui import run_gate
    speed = QLineEdit('6.0'); speed.setObjectName('speed')
    fixed = QLineEdit('1.0'); fixed.setObjectName('fixed'); fixed.setReadOnly(True)
    done = []
    run_gate.track_inspector(host, 'Wind', [speed, fixed], lambda: (done.append(1), run_gate.rebase_inspector(host)))
    assert run_gate.collect_pending(host) == []
    wind = next(c for c in host.project.graph.components if c.type == 'wind')
    wind.parameters = dict(wind.parameters, speed=14.); host.motion.conditions.sync_from_project()
    assert run_gate.collect_pending(host) == []                  # Apply wind under an open inspector: stale text, not an edit
    speed.setText('6'); assert run_gate.collect_pending(host) == []      # same number
    speed.setText('8.5')
    item = run_gate.collect_pending(host)[0]
    assert item.source == 'inspector' and 'speed 6.0 → 8.5' in item.text and item.apply is not None
    item.apply(); assert done == [1] and run_gate.collect_pending(host) == []
    fixed.setText('2'); assert run_gate.collect_pending(host) == []       # read-only is not an edit
    speed.setText('abc'); assert run_gate.pending_sources(host) == ['inspector']


def test_a_replaced_inspector_page_is_not_a_crash(host):
    from PySide6.QtWidgets import QLineEdit, QWidget
    from shiboken6 import delete
    from marine_sat_sim.gui import run_gate
    page = QWidget(); edit = QLineEdit('1', page); edit.setObjectName('x')
    run_gate.track_inspector(host, 'c', [edit], None); delete(page)
    assert run_gate.collect_pending(host) == []


def test_component_inspector_is_reported_by_its_workspace_once(host):
    from PySide6.QtWidgets import QLineEdit
    from marine_sat_sim.gui import run_gate
    edit = QLineEdit('1'); edit.setObjectName('physics_x')
    run_gate.track_inspector(host, 'Motor', [edit]); edit.setText('2')
    assert run_gate.collect_pending(host) == [] and len(run_gate.component_inspector_changes(host)) == 1
    host.components_workspace = SimpleNamespace(pending_edits=lambda: run_gate.component_inspector_changes(host), apply_pending=lambda: None)
    assert [i.source for i in run_gate.collect_pending(host)] == ['inspector']
    run_gate.track_inspector(host, 'Wind', [edit], lambda: None); edit.setText('3')     # main.py's own editors: not the workspace's
    assert len(run_gate.collect_pending(host)) == 1 and run_gate.component_inspector_changes(host) == []


def test_a_cancelled_gate_leaves_no_live_session_behind(host):
    from marine_sat_sim.application.operator_session import OperatorSession
    from marine_sat_sim.gui.main import MainWindow
    fake = SimpleNamespace(session=OperatorSession(), _start_science=lambda: False, _sync_visual_status=lambda: None)
    fake.session.begin()
    assert fake.session.state == 'RUNNING'
    MainWindow._start_science_for_session(fake)
    assert fake.session.state == 'STOPPED'
    fake = SimpleNamespace(session=OperatorSession(), _start_science=lambda: True, _sync_visual_status=lambda: None)
    fake.session.begin(); MainWindow._start_science_for_session(fake)
    assert fake.session.state == 'RUNNING'


# ---------------------------------------------------------------- active run
def science_host(host, tmp_path, monkeypatch):
    """Enough of MainWindow for the unbound _start_science: the worker's compile runs for real, the controller is a recorder."""
    from marine_sat_sim.gui.main import MainWindow
    started = threading.Event(); host.started = []
    def start_configuration(config, **kwargs):
        host.started.append(config); started.set()
    host.controller.start_configuration = start_configuration
    host._start_result = SimpleNamespace(emit=lambda result: None)
    host.tabs = SimpleNamespace(setCurrentIndex=lambda index: None); host.set_locked = lambda value: None
    host.confirm_pending = lambda action='RUN': MainWindow.confirm_pending(host, action)
    host.started_event = started
    return MainWindow


def test_cancelled_gate_starts_nothing_and_captures_nothing(host, tmp_path, monkeypatch):
    from marine_sat_sim.gui import run_gate
    MainWindow = science_host(host, tmp_path, monkeypatch)
    choose(monkeypatch, run_gate.CANCEL); type_wind(host)
    assert MainWindow._start_science(host) is False
    assert host.active_run.state == run_gate.NONE and not getattr(host, '_starting_science', False) and host.started == []


def test_run_captures_the_copy_it_runs_and_the_project_may_change_afterwards(host, tmp_path, monkeypatch):
    from marine_sat_sim.gui import run_gate
    MainWindow = science_host(host, tmp_path, monkeypatch)
    expected = rm.build(host.project)
    assert MainWindow._start_science(host) is True
    assert host.started_event.wait(120) and host.active_run.state == run_gate.CAPTURED
    assert host.active_run.manifest.manifest_id == expected.manifest_id
    host.project.display['pointing_requirement_deg'] = 1.
    assert host.active_run.manifest.requirement['deg'] == .25


def test_terminal_state_of_the_previous_run_is_not_this_run(host, tmp_path):
    from marine_sat_sim.gui import run_gate
    host.controller.state = 'COMPLETED'; run_gate.capture(host, host.project)
    assert run_gate.finish(host) is False and host.active_run.state == run_gate.CAPTURED and host.dirties == 0


def run_to(host, tmp_path, state, errors=(1.,)*400, metadata=None):
    from marine_sat_sim.gui import run_gate
    folder = tmp_path/'runs'/'RUN-1'; folder.mkdir(parents=True, exist_ok=True); (folder/'results.csv').write_text('x', encoding='utf-8')
    run_gate.capture(host, host.project); run_gate.started(host)
    host.rows = [dict(time_s=i*.002, pointing_error_deg=e) for i, e in enumerate(errors)]
    host.controller.run_folder = folder
    host.controller.metadata = dict(metadata or dict(run_id='RUN-1', timestamp_utc='2026-11-04T10:00:00+00:00', elapsed_wall_s=3., scientific_fingerprint='f'))
    host.controller.state = state
    return folder


def test_finish_records_once_outside_the_run_folder(host, tmp_path):
    from marine_sat_sim.gui import run_gate
    folder = run_to(host, tmp_path, 'COMPLETED')
    listing = sorted(p.name for p in folder.iterdir())
    assert run_gate.finish(host) is True and run_gate.finish(host) is False
    assert host.dirties == 1 and host.active_run.state == run_gate.COMPLETED
    file = tmp_path/'runs'/'_run_manifests'/'RUN-1.json'
    assert file.is_file() and sorted(p.name for p in folder.iterdir()) == listing
    data = rm.read_sidecar(file)
    assert data['run']['run_id'] == 'RUN-1' and data['run']['status'] == 'COMPLETED' and Path(data['run']['run_folder']) == folder
    assert data['result']['status'] == rv.NOT_MET and data['ignored_pending'] == []
    stored = host.project.display[run_gate.LAST_RUN_KEY]
    assert stored['manifest_id'] == data['manifest_id'] and stored['result'] == data['result'] and Path(stored['sidecar_path']) == file
    host.project.model_dump_json()                                 # survives Save
    assert any(level == 'WARNING' and 'NOT MET' in text for level, text in host.messages)


def test_a_deleted_run_folder_does_not_stop_the_record(host, tmp_path):
    from marine_sat_sim.gui import run_gate
    folder = run_to(host, tmp_path, 'ERROR'); (folder/'results.csv').unlink(); folder.rmdir()
    assert run_gate.finish(host) is True and host.active_run.state == run_gate.ERROR
    assert (tmp_path/'runs'/'_run_manifests'/'RUN-1.json').is_file()


def test_side_file_failure_warns_and_keeps_the_display_running(host, tmp_path, monkeypatch):
    from marine_sat_sim.gui import run_gate
    run_to(host, tmp_path, 'COMPLETED')
    def denied(*a, **k):
        raise PermissionError('read only')
    monkeypatch.setattr(run_gate.run_manifest, 'write_sidecar', denied)
    assert run_gate.finish(host) is True
    assert host.project.display[run_gate.LAST_RUN_KEY]['run']['run_id'] == 'RUN-1'
    assert 'sidecar_path' not in host.project.display[run_gate.LAST_RUN_KEY]
    assert any('side file not written' in text for _, text in host.messages)


def test_a_broken_verdict_never_reaches_the_display_tick(host, tmp_path, monkeypatch):
    from marine_sat_sim.gui import run_gate
    run_to(host, tmp_path, 'COMPLETED')
    def broken(*a, **k):
        raise RuntimeError('bug')
    monkeypatch.setattr(run_gate.run_verdict, 'evaluate', broken)
    assert run_gate.finish(host) is True and run_gate.finish(host) is False
    assert any('Run record not completed' in text for _, text in host.messages)


def test_ignored_edits_are_on_record(host, tmp_path, monkeypatch):
    from marine_sat_sim.gui import run_gate
    choose(monkeypatch, run_gate.RUN_ACTIVE); type_wind(host)
    assert run_gate.confirm(host) is True
    run_to(host, tmp_path, 'COMPLETED'); run_gate.finish(host)
    data = rm.read_sidecar(tmp_path/'runs'/'_run_manifests'/'RUN-1.json')
    assert 'wind' in data['ignored_pending'][0]


def test_failed_start_returns_to_the_previous_state(host, tmp_path):
    from marine_sat_sim.gui import run_gate
    run_to(host, tmp_path, 'COMPLETED'); run_gate.finish(host)
    previous = host.active_run
    run_gate.capture(host, host.project); run_gate.start_failed(host)
    assert host.active_run is previous


def test_manifest_that_cannot_be_built_leaves_the_run_not_recorded(host, tmp_path, monkeypatch):
    from marine_sat_sim.gui import run_gate
    def broken(project):
        raise RuntimeError('no')
    monkeypatch.setattr(run_gate.run_manifest, 'build', broken)
    run_gate.capture(host, host.project)
    assert host.active_run.manifest is None
    monkeypatch.undo()
    run_gate.started(host); host.controller.state = 'COMPLETED'; host.rows = [dict(time_s=0., pointing_error_deg=.1)]
    assert run_gate.finish(host) is True
    assert host.active_run.result['status'] == rv.NOT_EVALUATED and run_gate.LAST_RUN_KEY not in host.project.display


# ---------------------------------------------------------------- side file location and replay
def test_side_file_name_cannot_leave_the_folder():
    from marine_sat_sim.gui.run_gate import sidecar_path
    assert sidecar_path('/x/runs/RUN-1', 'RUN-1') == Path('/x/runs/_run_manifests/RUN-1.json')
    for bad in (None, '', '.', '..', '../evil', 'a/b', 5):
        assert sidecar_path('/x/runs/RUN-1', bad) is None


def test_replay_with_and_without_a_side_file(host, tmp_path):
    from marine_sat_sim.gui import run_gate
    folder = run_to(host, tmp_path, 'COMPLETED'); run_gate.finish(host)
    run_gate.replay_loaded(host, folder/'results.csv', dict(run_id='RUN-1'))
    run = host.active_run
    assert run.state == run_gate.REPLAY and run.manifest['run']['run_id'] == 'RUN-1' and run.result['status'] == rv.NOT_MET
    run_gate.replay_loaded(host, tmp_path/'other'/'results.csv', dict(run_id='RUN-2'))
    assert host.active_run.state == run_gate.REPLAY and host.active_run.manifest is None
    assert run_gate.strip_model(host.active_run, None, [], None)['summary'] == rm.NOT_RECORDED


def test_a_side_file_of_another_run_or_a_corrupt_one_is_not_recorded(host, tmp_path):
    from marine_sat_sim.gui import run_gate
    folder = run_to(host, tmp_path, 'COMPLETED'); run_gate.finish(host)
    records = tmp_path/'runs'/'_run_manifests'
    (records/'RUN-2.json').write_bytes((records/'RUN-1.json').read_bytes())
    run_gate.replay_loaded(host, folder/'results.csv', dict(run_id='RUN-2'))
    assert host.active_run.manifest is None
    (records/'RUN-1.json').write_text('{', encoding='utf-8')
    run_gate.replay_loaded(host, folder/'results.csv', dict(run_id='RUN-1'))
    assert host.active_run.manifest is None


def test_side_files_are_invisible_to_the_folder_scans(tmp_path):
    """experiments/store.py lists runs/*/manifest.json and seal_legacy_run hashes the run folder only."""
    records = tmp_path/'runs'/'_run_manifests'; records.mkdir(parents=True)
    (records/'RUN-1.json').write_text('{}', encoding='utf-8')
    assert list((tmp_path/'runs').glob('*/manifest.json')) == []
    source = (Path(__file__).resolve().parents[1]/'src/marine_sat_sim/parametric/runs.py').read_text(encoding='utf-8')
    assert 'folder.iterdir()' in source


# ---------------------------------------------------------------- the display key stays out of every run input
def test_last_run_key_reaches_no_run_input_and_no_identity(host, tmp_path):
    from marine_sat_sim.engineering.identity import project_physics_payload
    from marine_sat_sim.engineering.importer import import_project
    from marine_sat_sim.experiments.models import scientific_project
    from marine_sat_sim.gui import run_gate
    clean = deepcopy(host.project)
    run_to(host, tmp_path, 'COMPLETED'); run_gate.finish(host)
    assert run_gate.LAST_RUN_KEY in host.project.display
    assert import_project(host.project).model_dump() == import_project(clean).model_dump()
    assert scientific_project(host.project) == scientific_project(clean)
    assert project_physics_payload(host.project) == project_physics_payload(clean)
    assert rm.build(host.project).manifest_id == rm.build(clean).manifest_id


# ---------------------------------------------------------------- strip
LAST = dict(manifest_id='same', run=dict(status='COMPLETED'), result=dict(status=rv.NOT_MET, requirement_label='0.25°', next_step=rv.FIND_DRIVE))
CURRENT = dict(manifest_id='same')


@pytest.mark.parametrize('current, pending, last, status, kind', [
    (CURRENT, [], LAST, 'ACTIVE = LAST RUN', 'ok'),
    (dict(manifest_id='other'), [], LAST, 'NEW RUN NEEDED', 'warn'),
    (CURRENT, [], None, 'NEW RUN NEEDED', 'warn'),
    (CURRENT, [], dict(LAST, run=dict(status='STOPPED')), 'NEW RUN NEEDED', 'warn'),
    (CURRENT, [], dict(LAST, run=dict(status='ERROR')), 'NEW RUN NEEDED', 'warn'),
    (CURRENT, ['wind', 'drive'], LAST, 'PENDING EDITS: wind, drive', 'pending')])
def test_strip_status(qt, current, pending, last, status, kind):
    from marine_sat_sim.gui import run_gate
    model = run_gate.strip_model(run_gate.ActiveRun(), current, pending, last)
    assert model['status'] == status and model['kind'] == kind


def test_a_result_of_another_configuration_is_labelled_and_offers_no_next_step(qt):
    from marine_sat_sim.gui import run_gate
    same = run_gate.strip_model(run_gate.ActiveRun(), CURRENT, [], LAST)
    other = run_gate.strip_model(run_gate.ActiveRun(), dict(manifest_id='other'), [], LAST)
    assert same['heading'] == 'RESULT' and same['next_step'] == rv.FIND_DRIVE
    assert other['heading'] == 'PREVIOUS RUN' and other['next_step'] is None


def make_strip(host):
    from marine_sat_sim.gui import run_gate
    strip = run_gate.ActiveConfigStrip(host); host.active_config_strip = strip; strip.resize(1300, 19); strip.refresh()
    return strip


def test_strip_follows_the_run_and_the_result_line(qt, host, tmp_path):
    from marine_sat_sim.gui import run_gate
    strip = make_strip(host)
    assert strip.status.text() == 'NEW RUN NEEDED' and strip.summary.full_text.startswith('HISTORICAL · DRIVE BASELINE · REQ 0.25°') and strip.result.isHidden()
    run_to(host, tmp_path, 'RUNNING')
    assert strip.status.text() == run_gate.RUN_IN_PROGRESS
    host.project.display['pointing_requirement_deg'] = 1.; strip.refresh()
    assert 'REQ 0.25°' in strip.summary.full_text                       # the captured run, not the edited project
    host.project.display['pointing_requirement_deg'] = .25
    host.controller.state = 'COMPLETED'; run_gate.finish(host)
    assert strip.status.text() == 'ACTIVE = LAST RUN' and not strip.result.isHidden()
    assert strip.result.full_text.startswith('RESULT: REQUIREMENT 0.25° NOT MET · 0.0 % WITHIN · RMS 1.00° · NOT ATTRIBUTED')
    assert 'NEXT' not in strip.result.full_text and strip.next.text() == 'NEXT: FIND SUITABLE DRIVE' and not strip.next.isHidden()
    assert 'Whole run including start-up' in strip.result.toolTip()
    host.project.duration_s = 30.; strip.refresh()
    assert strip.status.text() == 'NEW RUN NEEDED' and strip.result.full_text.startswith('PREVIOUS RUN') and strip.next.isHidden()


def test_reset_keeps_the_project_record_and_returns_to_none(qt, host, tmp_path):
    from marine_sat_sim.gui import run_gate
    strip = make_strip(host); run_to(host, tmp_path, 'COMPLETED'); run_gate.finish(host)
    run_gate.clear(host)
    assert host.active_run.state == run_gate.NONE and strip.status.text() == 'ACTIVE = LAST RUN'


def test_strip_shows_typed_edits_without_a_build(qt, host, monkeypatch):
    from marine_sat_sim.gui import run_gate
    strip = make_strip(host); builds = []
    original = run_gate.run_manifest.build
    monkeypatch.setattr(run_gate.run_manifest, 'build', lambda project: (builds.append(1), original(project))[1])
    strip.poll(); strip.poll()
    assert builds == [] and strip.status.text() == 'NEW RUN NEEDED'
    type_wind(host); strip.poll()
    assert strip.status.text() == 'PENDING EDITS: wind' and builds == []
    host.drive_design.pending = ['drive: x']; strip.poll()
    assert strip.status.text() == 'PENDING EDITS: wind, drive'


def test_unreadable_pending_stops_the_polling_not_the_application(qt, host, monkeypatch):
    from marine_sat_sim.gui import run_gate
    strip = make_strip(host)
    def boom(main):
        raise RuntimeError('torn')
    monkeypatch.setattr(run_gate, 'pending_sources', boom)
    strip.poll(); strip.refresh()
    assert not strip._poll_timer.isActive() and any('unreadable' in text for _, text in host.messages)
    monkeypatch.setattr(run_gate, 'collect_pending', lambda main: (_ for _ in ()).throw(RuntimeError('torn')))
    with pytest.raises(RuntimeError):                               # the gate has no 'nothing pending' fallback: Run is refused
        run_gate.confirm(host)


def test_mark_dirty_burst_costs_one_build_and_a_run_costs_none(qt, host, monkeypatch, tmp_path):
    from marine_sat_sim.gui import run_gate
    strip = make_strip(host); builds = []
    original = run_gate.run_manifest.build
    monkeypatch.setattr(run_gate.run_manifest, 'build', lambda project: (builds.append(1), original(project))[1])
    for _ in range(5):
        strip.schedule()
    qt.processEvents()
    assert len(builds) == 1
    run_to(host, tmp_path, 'RUNNING'); builds.clear()
    strip.refresh(); strip.poll()
    assert builds == []


def test_tick_and_mark_dirty_sources_keep_the_build_off_the_tick():
    from marine_sat_sim.gui.main import MainWindow
    assert 'build(' not in inspect.getsource(MainWindow.tick) and 'run_gate.finish' in inspect.getsource(MainWindow.tick)
    assert 'schedule' in inspect.getsource(MainWindow.mark_dirty)
    assert 'run_gate.clear' in inspect.getsource(MainWindow.install_project) and 'run_gate.clear' in inspect.getsource(MainWindow.reset)
    assert 'replay_loaded' in inspect.getsource(MainWindow.load_replay)


def test_long_text_elides_and_the_tooltip_keeps_it(qt, host):
    strip = make_strip(host)
    strip.summary.set_full_text('X ' * 400, 'full')
    strip.summary.resize(120, 16); strip.summary._elide()
    assert strip.summary.text().endswith('…') and strip.summary.full_text == 'X ' * 400 and strip.summary.toolTip() == 'full'


def test_click_opens_every_field_with_the_folder_and_the_side_file(qt, host, tmp_path):
    from PySide6.QtCore import QPoint, Qt
    from PySide6.QtTest import QTest
    from marine_sat_sim.gui import run_gate
    strip = make_strip(host); host.show(); strip.show()
    folder = run_to(host, tmp_path, 'COMPLETED'); run_gate.finish(host)
    QTest.mouseClick(strip, Qt.MouseButton.LeftButton, pos=QPoint(4, 4))
    text = host.manifest_dialog.text.toPlainText()
    assert f'RUN FOLDER: {folder}' in text and 'RUN-1.json' in text and '"manifest_id"' in text
    assert 'REQUIREMENT 0.25° NOT MET' in text and '"controller_source"' in text
    host.manifest_dialog.close(); host.close()


def test_dialog_says_not_recorded_for_a_replay_without_a_side_file(qt, host, tmp_path):
    from marine_sat_sim.gui import run_gate
    make_strip(host)
    run_gate.replay_loaded(host, tmp_path/'x'/'results.csv', dict(run_id='RUN-9'))
    dialog = run_gate.show_manifest(host)
    text = dialog.text.toPlainText()
    assert 'RUN RECORD: NOT RECORDED' in text and 'RUN FOLDER: NOT RECORDED' in text and 'SIDE FILE: NOT RECORDED' in text
    dialog.close()


def test_next_opens_the_panel_of_the_step(qt, host, tmp_path):
    strip = make_strip(host)
    strip.model = dict(next_step=rv.FIND_DRIVE); strip.open_next()
    assert host.messages[-1] == ('DOCK', 'drive shown')
    strip.model = dict(next_step=rv.REVIEW_ESTIMATOR); strip.open_next()
    assert host.messages[-1] == ('DOCK', 'advanced shown')


# ---------------------------------------------------------------- layout
def strip_on_scene_host(qt):
    """The responsive page of tests/test_phase2_pacing_layout.py with the strip configured as MainWindow does."""
    from test_phase2_pacing_layout import _scene_host
    from marine_sat_sim.gui import run_gate
    host = _scene_host(qt)
    host.project = new_project().validate_project(True); host.active_run = run_gate.ActiveRun(); host.message = lambda *a: None
    run_gate.configure(host)
    return host


def test_strip_row_gives_the_3d_view_its_height_back(qt):
    from test_phase2_pacing_layout import _scene_host, _settle
    plain = _scene_host(qt); plain.show(); _settle(qt, plain, (1540, 960)); _settle(qt, plain, (1366, 768))
    host = strip_on_scene_host(qt); host.show(); _settle(qt, host, (1540, 960)); _settle(qt, host, (1366, 768))
    assert host.responsive.level == plain.responsive.level
    assert host.viewport.height() >= plain.viewport.height() - 1      # offscreen font metrics; the real window is measured equal
    assert host.active_config_toolbar.height() <= 19
    plain.close(); host.close()


def test_info_labels_live_in_the_strip_and_responsive_still_drives_them(qt):
    from test_phase2_pacing_layout import _settle
    host = strip_on_scene_host(qt); host.show(); _settle(qt, host, (1540, 960))
    r = host.responsive; strip = host.active_config_strip
    assert r.info.parent() is strip.info_cell and r.line.parent() is strip.info_cell
    assert r.level == 0 and r.info.isVisible() and not r.line.isVisible()
    r.timer.stop(); r._pending = None; r._set_level(2); qt.processEvents()
    assert not r.info.isVisible() and r.line.isVisible() and 'REPRESENTATIVE GEOMETRY' in r.line.toolTip()
    host.close()


def test_result_takes_the_info_cell_on_a_narrow_window(qt):
    from marine_sat_sim.gui import run_gate
    host = strip_on_scene_host(qt); strip = host.active_config_strip; host.show()
    strip.current = dict(manifest_id='same'); host.project.display[run_gate.LAST_RUN_KEY] = LAST
    host.resize(1300, 800); qt.processEvents(); strip.render()
    assert strip.info_cell.isHidden() and not strip.result.isHidden()
    host.resize(run_gate.INFO_BESIDE_RESULT_MIN_PX + 40, 800); qt.processEvents()
    assert strip.width() >= run_gate.INFO_BESIDE_RESULT_MIN_PX and not strip.info_cell.isHidden()
    host.close()


def test_workspace_layout_keeps_the_strip_under_conditions(qt, tmp_path):
    from PySide6.QtCore import Qt
    from PySide6.QtWidgets import QToolBar
    from test_phase2_pacing_layout import _ws_host
    from marine_sat_sim.gui.workspace import DEFAULT_ORDER, SettingsStore, WorkspaceManager, toolbars
    host = _ws_host(qt); store = SettingsStore(str(tmp_path/'settings.ini')); manager = WorkspaceManager(host, store); host.workspaces = manager
    manager.apply('SIMULATION'); qt.processEvents()
    old_state = host.saveState()
    bar = QToolBar('Active configuration', host); bar.setObjectName('activeConfigToolbar')
    host.addToolBarBreak(); host.addToolBar(bar); qt.processEvents()
    conditions = host.findChild(QToolBar, 'conditionsToolbar')
    assert bar in toolbars(host) and bar.y() > conditions.y()
    manager.reorder(list(DEFAULT_ORDER)); qt.processEvents()
    assert bar.isVisible() and bar.y() > conditions.y()
    host.restoreState(old_state); qt.processEvents()               # a layout saved before the strip existed
    assert bar.isVisible() and host.toolBarArea(bar) == Qt.ToolBarArea.TopToolBarArea
    host.close()

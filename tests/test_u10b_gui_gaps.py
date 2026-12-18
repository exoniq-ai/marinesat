"""U10b GUI gaps (offscreen Qt, no MainWindow, no 3D view): G-057/G-072 engineering presentation of the Component Inspector and run queue,
G-040 run activity from the manifest, G-055 command search additions, G-056 workspace reset / dock-state version, G-058 cancellation, G-073 camera binding."""
import inspect
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from marine_sat_sim.application.project import new_project

SRC = Path(__file__).resolve().parents[1] / 'src/marine_sat_sim'


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path / 'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _workspace(qt, project=None):
    from marine_sat_sim.gui.components import ComponentsWorkspace
    main = SimpleNamespace(project=project or new_project(), locked=False)
    workspace = ComponentsWorkspace(main); main.select_component = workspace.select; main.components_workspace = workspace
    return workspace, main


def _texts(widget):
    from PySide6.QtWidgets import QLabel, QPlainTextEdit, QTableWidget
    out = [w.text() for w in widget.findChildren(QLabel)] + [w.toPlainText() for w in widget.findChildren(QPlainTextEdit)]
    for table in widget.findChildren(QTableWidget):
        out += [table.horizontalHeaderItem(c).text() for c in range(table.columnCount())]
        out += [table.item(r, c).text() for r in range(table.rowCount()) for c in range(table.columnCount()) if table.item(r, c)]
    return out


# ------------------------------------------------------------------------------------------------ G-057 / G-072
def test_provenance_labels_and_unknown_for_null():
    from marine_sat_sim.components.models import ComponentParameter, Provenance
    from marine_sat_sim.gui.engineering_view import provenance_label, readable_text, show

    def parameter(origin='SYNTHETIC', source='x', value=1.0):
        return ComponentParameter(key='k', value=value, unit='1', effect='METADATA-ONLY', description='d', provenance=Provenance(origin=origin, source=source))
    assert provenance_label(parameter('MANUFACTURER SPECIFIED')) == 'VERIFIED'
    assert provenance_label(parameter('IDENTIFIED')) == 'DERIVED' and provenance_label(parameter('MANUFACTURER SPECIFIED', 'DERIVED from rows')) == 'DERIVED'
    assert provenance_label(parameter('MANUFACTURER SPECIFIED', 'MODEL SETTING of the run')) == 'ASSUMED' and provenance_label(parameter('USER PROVIDED')) == 'ASSUMED'
    assert provenance_label(parameter('SYNTHETIC')) == 'SYNTHETIC' and provenance_label(parameter(value=None)) == 'UNKNOWN'
    assert show(None) == 'UNKNOWN'
    text = readable_text(dict(kind='MECHANICAL', limit=None, nested=dict(a=1.5, b=[1, 2]), rows=[dict(x=None)]))
    assert 'limit: UNKNOWN' in text and '{' not in text and 'x: UNKNOWN' in text and 'a: 1.5' in text


def test_inspector_shows_interface_table_with_units_not_json(qt):
    from PySide6.QtWidgets import QTableWidget
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.gui.components import inspector
    workspace, main = _workspace(qt)
    frame = inspector(main, SimpleNamespace(id='az_motor', label='AZ motor', type='az_motor'))
    joined = '\n'.join(_texts(frame))
    assert '"schema_version"' not in joined and '{"' not in joined and 'schema_version' not in joined
    table = frame.findChild(QTableWidget, 'componentInterfaces')
    d = assembly_for(main.project).definitions[assembly_for(main.project).instances['az_motor'].definition_id]
    assert table.rowCount() == len(d.interfaces) > 0
    headers = [table.horizontalHeaderItem(c).text() for c in range(table.columnCount())]
    assert 'V max [V]' in headers and 'I required [A]' in headers
    assert any(label in joined for label in ('SYNTHETIC', 'VERIFIED')) and 'Provenance: VERIFIED' in joined
    workspace.close()


def test_missing_interface_value_reads_unknown(qt):
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.gui.components import interface_table
    d = assembly_for(new_project()).definitions['generic.motor.baseline']
    d = d.model_copy(update=dict(interfaces=[i.model_copy(update=dict(maximum_voltage_V=None, semantics=None)) for i in d.interfaces]))
    table = interface_table(d)
    cells = [table.item(r, c).text() for r in range(table.rowCount()) for c in range(table.columnCount())]
    assert 'UNKNOWN' in cells


def test_definition_detail_has_no_raw_json_and_parameter_provenance_column(qt):
    from PySide6.QtWidgets import QTableWidget
    from marine_sat_sim.application.component_extension import real_definitions
    from marine_sat_sim.gui.components import DefinitionDetail
    from marine_sat_sim.components.bench import compatibility
    from marine_sat_sim.components.catalog import assembly_for
    real = real_definitions()['real.reference.neugart.ple080-i-5']
    a = assembly_for(new_project())
    detail = DefinitionDetail(real, result=compatibility(real, a.slots[a.instances['gearbox'].slot_id]))
    joined = '\n'.join(_texts(detail))
    assert 'schema_version' not in joined and 'INTERFACES' in joined
    params = [t for t in detail.findChildren(QTableWidget) if t.objectName() != 'componentInterfaces'][0]
    headers = [params.horizontalHeaderItem(c).text() for c in range(params.columnCount())]
    assert headers[:2] == ['Parameter', 'Value [unit]'] and 'Provenance' in headers
    column = headers.index('Provenance')
    assert {params.item(r, column).text() for r in range(params.rowCount())} <= {'VERIFIED', 'DERIVED', 'ASSUMED', 'SYNTHETIC', 'UNKNOWN'}


def test_run_queue_gets_swept_columns_with_units_and_full_hashes():
    from marine_sat_sim.gui import experiments as ex
    a = SimpleNamespace(overrides={'gearbox.ratio': 8.}, scenario=SimpleNamespace(hs_m=1., tp_s=8., heading_rad=0., wind_speed_m_s=4.))
    b = SimpleNamespace(overrides={'gearbox.ratio': 12.}, scenario=SimpleNamespace(hs_m=1., tp_s=8., heading_rad=0., wind_speed_m_s=10.))
    columns = ex.swept_columns([a, b])
    assert columns == [('gearbox.ratio', '1'), ('scenario.wind_speed_m_s', 'm/s')]
    assert [ex.swept_value(b, path) for path, _ in columns] == [12., 10.]
    assert ex.swept_value(SimpleNamespace(overrides={}, scenario=a.scenario), 'gearbox.ratio') is None
    source = inspect.getsource(ex.ExperimentsWidget)
    assert 'configuration_hash[:12]' not in source and "['configuration_hash'][:12]" not in source


def test_raw_channel_label_carries_its_unit(qt):
    from PySide6.QtWidgets import QLabel, QLineEdit
    from marine_sat_sim.gui.experiments import ExperimentsWidget
    fake = SimpleNamespace(channel=QLineEdit('pointing_error_deg'), channel_label=QLabel())
    ExperimentsWidget.show_channel_unit(fake)
    assert fake.channel_label.text() == 'Raw channel [deg]'
    fake.channel.setText('az_motor_current_A'); ExperimentsWidget.show_channel_unit(fake)
    assert fake.channel_label.text() == 'Raw channel [A]'
    fake.channel.setText('mystery'); ExperimentsWidget.show_channel_unit(fake)
    assert fake.channel_label.text() == 'Raw channel [unit UNKNOWN]'


def test_library_run_folder_is_not_named_after_a_work_package():
    from marine_sat_sim.gui.parametric import ParametricDialog
    source = inspect.getsource(ParametricDialog.run_config)
    assert 'component_library_run_' in source and 'next8_' not in source


# ------------------------------------------------------------------------------------------------ G-040
def test_run_activity_comes_from_the_manifest_not_the_widgets():
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.gui.engineering_view import run_activity
    project = new_project(); a = assembly_for(project)
    motor = a.definitions[a.instances['az_motor'].definition_id]; gearbox = a.definitions[a.instances['gearbox'].definition_id]
    manifest = dict(manifest_id='f' * 64, drive=dict(source='BASELINE', az_motor=motor.id, el_motor='real.other.motor', gearbox=gearbox.id),
                    run=dict(run_id='run-1', status='COMPLETED'))
    main = SimpleNamespace(project=project, active_run=SimpleNamespace(state='COMPLETED', manifest=manifest))
    word, text = run_activity(main, 'az_motor', motor)
    assert word == 'YES' and 'f' * 64 in text and 'run-1' in text                     # the full manifest id, never a prefix
    assert run_activity(main, 'el_motor', motor)[0] == 'NO' and 'did not run' in run_activity(main, 'el_motor', motor)[1]
    assert run_activity(main, 'encoder', motor)[0].startswith('NOT RECORDED')
    main.active_run = SimpleNamespace(state='NONE', manifest=None)
    assert run_activity(main, 'az_motor', motor)[0] == 'NO RUN RECORDED'
    project.display['last_run_manifest'] = manifest                                      # the project's last record is read when no run is active
    assert run_activity(main, 'az_motor', motor)[0] == 'YES' and 'last recorded run' in run_activity(main, 'az_motor', motor)[1]
    main.active_run = SimpleNamespace(state='REPLAY', manifest=None)
    assert run_activity(main, 'az_motor', motor)[0] == 'NO RUN RECORDED'


def test_inspector_states_follow_the_run_record_and_refresh(qt):
    from PySide6.QtWidgets import QLabel
    from marine_sat_sim.application import run_manifest
    from marine_sat_sim.gui.components import inspector
    from marine_sat_sim.drive_design.capability import STATES
    project = new_project()
    workspace, main = _workspace(qt, project)
    main.active_run = SimpleNamespace(state='NONE', manifest=None)
    frame = inspector(main, SimpleNamespace(id='az_motor', label='AZ motor', type='az_motor'))
    label = frame.findChild(QLabel, 'componentLifecycle')
    assert label.text().startswith('CAPABILITY: ') and label.text().split('\n')[0].split(': ')[1].split(' ')[0] in {s.split(' ')[0] for s in STATES}
    assert 'INSTALLED: yes' in label.text() and 'ACTIVE IN CURRENT RUN: NO RUN RECORDED' in label.text()
    main.active_run = SimpleNamespace(state='RUNNING', manifest=run_manifest.build(project))       # a run was captured: what the manifest records ran
    frame.refresh_lifecycle()
    assert 'ACTIVE IN CURRENT RUN: YES' in label.text() and label.property('activeInRun') == 'YES'
    workspace.close()


def test_main_window_refreshes_the_inspector_state_on_run_changes():
    source = (SRC / 'gui/main.py').read_text(encoding='utf-8')
    assert 'def refresh_component_activity' in source and '_activity_signature' in source


# ------------------------------------------------------------------------------------------------ G-055
def _fake_main(qt):
    from PySide6.QtWidgets import QComboBox, QDockWidget, QMainWindow, QPushButton, QScrollArea, QTabWidget, QVBoxLayout, QWidget
    host = QMainWindow(); calls = SimpleNamespace(estimator=0, clicked=[], experiment=0, cancel=0)
    panel = QWidget(); layout = QVBoxLayout(panel)
    for name in ('advancedModeToggle', 'azController'):
        box = QComboBox(); box.setObjectName(name); box.addItems(['A', 'B']); layout.addWidget(box)
    panel.review_estimator = lambda: setattr(calls, 'estimator', calls.estimator + 1)
    scroll = QScrollArea(); scroll.setWidget(panel); host.advanced_panel = panel
    host.advanced_dock = QDockWidget('ADVANCED', host); host.advanced_dock.setWidget(scroll)
    drive = QWidget(); drive_layout = QVBoxLayout(drive)
    for name in ('apply_button', 'compare_button', 'revert'):
        button = QPushButton(name); button.clicked.connect(lambda _=False, n=name: calls.clicked.append(n)); setattr(drive, name, button); drive_layout.addWidget(button)
    host.drive_design = drive; host.drive_dock = QDockWidget('DRIVE', host); host.drive_dock.setWidget(drive)
    host.drive_design_busy = lambda: False
    host.cancel_drive_comparison = lambda: setattr(calls, 'cancel', calls.cancel + 1)
    host.tabs = QTabWidget(); host.experiments = QWidget(); host.components_workspace = SimpleNamespace(tabs=QTabWidget())
    host.tabs.addTab(host.experiments, 'Experiments')
    host.experiments.new = lambda: setattr(calls, 'experiment', calls.experiment + 1)
    host.safe = lambda fn: fn(); host.message = lambda level, text: None; host.show(); qt.processEvents()
    return host, calls


def test_engineering_commands_open_or_focus_and_change_nothing(qt, monkeypatch):
    from marine_sat_sim.gui import commands, run_gate
    host, calls = _fake_main(qt); shown = []
    monkeypatch.setattr(run_gate, 'show_manifest', lambda main: shown.append(main))
    reg = commands.CommandRegistry(host)
    commands.add_engineering_commands(reg, host, lambda dock: (dock.show(), dock.raise_()), lambda: True)
    for cid in ('advanced.panel', 'advanced.mode', 'advanced.estimator', 'advanced.controller', 'run.manifest', 'experiments.new', 'experiments.component',
                'drive.apply', 'drive.compare', 'drive.revert', 'drive.cancel', 'library.cancel'):
        assert reg.get(cid) is not None, cid
    from PySide6.QtWidgets import QComboBox
    host.advanced_dock.hide(); reg.run('advanced.panel'); assert host.advanced_dock.isVisible()
    reg.run('advanced.mode'); qt.processEvents()
    mode = host.advanced_panel.findChild(QComboBox, 'advancedModeToggle')
    assert mode.hasFocus() and mode.currentIndex() == 0                                  # focused, not changed
    reg.run('advanced.controller'); assert host.advanced_panel.findChild(QComboBox, 'azController').currentIndex() == 0
    reg.run('advanced.estimator'); assert calls.estimator == 1
    reg.run('run.manifest'); assert shown == [host]
    reg.run('experiments.new'); assert calls.experiment == 1 and host.tabs.currentWidget() is host.experiments
    for cid in ('drive.apply', 'drive.compare', 'drive.revert'):
        reg.run(cid)
    assert calls.clicked == []                                                           # the buttons were focused, never pressed
    assert host.drive_design.revert.hasFocus()
    with pytest.raises(ValueError, match='not available now'):
        reg.run('drive.cancel')                                                          # no comparison is running
    host.drive_design_busy = lambda: True
    reg.run('drive.cancel'); assert calls.cancel == 1
    host.close()


def test_engineering_commands_are_found_by_search_and_help_lists_them(qt):
    from marine_sat_sim.gui import commands
    host, _ = _fake_main(qt)
    reg = commands.CommandRegistry(host)
    commands.add_engineering_commands(reg, host, lambda dock: dock.show(), lambda: True)
    reg.add('help.commands', 'Help: commands', 'Help > Commands', 'PANEL', lambda: commands.show_help(host, reg))
    assert reg.search('estimator')[0].id == 'advanced.estimator'
    assert reg.search('controller')[0].id == 'advanced.controller'
    assert reg.search('manifest')[0].id == 'run.manifest' and reg.search('verdict')[0].id == 'run.manifest'
    assert reg.search('advanced')[0].id in ('advanced.panel', 'advanced.mode', 'advanced.estimator', 'advanced.controller')
    assert reg.search('compare baseline')[0].id == 'drive.compare'
    dialog = reg.run('help.commands')
    text = dialog.text.toPlainText()
    assert 'COMMAND SEARCH' in text and 'only opens its editor' in text and 'ADVANCED ENGINEERING MODE panel' in text
    host.close()


def test_real_registry_registers_the_engineering_commands_and_help():
    source = (SRC / 'gui/commands.py').read_text(encoding='utf-8')
    assert 'add_engineering_commands(reg, main, show_panel, idle)' in source and "reg.add('help.commands'" in source
    assert 'drive.design' in source


# ------------------------------------------------------------------------------------------------ G-056
def _manager(qt, tmp_path):
    from marine_sat_sim.gui.workspace import SettingsStore, WorkspaceManager
    from test_master_gui_a import _host
    host = _host(qt); store = SettingsStore(str(tmp_path / 'settings.ini')); manager = WorkspaceManager(host, store); host.workspaces = manager
    manager.apply('SIMULATION'); qt.processEvents()
    return host, store, manager


def test_reset_of_a_custom_workspace_applies_its_saved_arrangement_and_says_so(qt, tmp_path):
    host, store, manager = _manager(qt, tmp_path)
    manager.create('Bench A'); restored = []
    real_restore = host.restoreState
    host.restoreState = lambda state, *a: (restored.append(bytes(state.toBase64()).decode('ascii')), real_restore(state, *a))[1]
    store.set('layout:Bench A', dict(state=manager.custom['Bench A']['state'], version=1))          # an arrangement remembered after saving
    assert manager.reset_layout('Bench A') is True
    assert restored == [manager.custom['Bench A']['state']]                                            # the saved arrangement was applied, nothing else claimed
    assert not store.get('layout:Bench A')
    host.close()


def test_reset_of_a_custom_workspace_without_a_saved_arrangement_reports_failure(qt, tmp_path):
    host, store, manager = _manager(qt, tmp_path)
    manager.create('Bench B'); manager.custom['Bench B'].pop('state')
    shown = []
    host.motion = SimpleNamespace(feedback=SimpleNamespace(show=lambda text, colour, ms: shown.append(text)))
    assert manager.reset_layout('Bench B') is False
    assert shown and 'NOT RESET' in shown[-1] and 'RESET ·' not in shown[-1].replace('NOT RESET', '')
    assert any('was not reset' in text for _, text in host.messages)
    host.close()


def test_reset_all_clears_the_remembered_layout_of_custom_workspaces_too(qt, tmp_path):
    host, store, manager = _manager(qt, tmp_path)
    manager.create('Bench C')
    store.set('layout:Bench C', dict(state='AAAA', version=1)); store.set('layout:SIMULATION', dict(state='AAAA', version=1))
    names = manager.reset()
    assert 'Bench C' in names and not store.get('layout:Bench C') and not store.get('layout:SIMULATION')
    assert 'Bench C' in manager.custom                                                               # the saved workspace itself is kept
    host.close()


def test_dock_state_is_versioned_and_a_foreign_version_is_not_restored(qt, tmp_path):
    from marine_sat_sim.gui.workspace import DOCK_STATE_VERSION
    host, store, manager = _manager(qt, tmp_path)
    assert manager.create('Bench D') and manager.custom['Bench D']['version'] == DOCK_STATE_VERSION
    state = bytes(host.saveState().toBase64()).decode('ascii')
    store.set('layout:SIMULATION', dict(state=state, version=DOCK_STATE_VERSION + 1))
    assert manager.restore_layout('SIMULATION') is False and not store.get('layout:SIMULATION')
    assert any('dock layout version' in text for _, text in host.messages)
    store.set('layout:SIMULATION', dict(state=state))                                                # unversioned = foreign too
    assert manager.restore_layout('SIMULATION') is False
    store.set('layout:SIMULATION', dict(state=state, version=DOCK_STATE_VERSION))
    assert manager.restore_layout('SIMULATION') is True
    manager._write_layout('layout:ANALYSIS', state)
    assert store.get('layout:ANALYSIS')['version'] == DOCK_STATE_VERSION
    host.close()


# ------------------------------------------------------------------------------------------------ G-058
def test_library_run_worker_cancel_stops_a_real_run_and_reports_no_result(qt, tmp_path):
    from marine_sat_sim.gui.parametric import RunWorker
    from marine_sat_sim.parametric.assembly import from_project
    project = new_project(); project.duration_s = 120.
    worker = RunWorker(from_project(project), tmp_path / 'component_library_run_x', None); results = []
    worker.result.connect(results.append, Qt_direct())
    worker.start(); time.sleep(.5); assert worker.isRunning()
    worker.cancel()
    assert worker.wait(20000)
    assert results and results[0].get('cancelled') is True and 'error' not in results[0]
    folder = tmp_path / 'component_library_run_x'
    if (folder / 'manifest.json').is_file():                                                           # an incomplete run is recorded as such, never COMPLETED
        import json
        assert json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))['state'] != 'COMPLETED'
    assert not (folder / 'results.csv').exists()


def Qt_direct():
    from PySide6.QtCore import Qt
    return Qt.ConnectionType.DirectConnection


def test_a_run_finished_before_the_cancel_arrived_is_still_reported_cancelled(qt, tmp_path, monkeypatch):
    from marine_sat_sim.engineering import runner
    from marine_sat_sim.gui.parametric import RunWorker
    monkeypatch.setattr(runner, 'execute_parametric_run', lambda config, folder: None)
    worker = RunWorker(SimpleNamespace(model_copy=lambda deep: None), tmp_path / 'f', None); results = []
    worker.result.connect(results.append, Qt_direct())
    worker.cancel_token.set(); worker.start(); assert worker.wait(5000)
    assert results == [dict(cancelled=True, folder=str(tmp_path / 'f'))]


def test_cancelled_library_run_is_recorded_stopped_and_not_presented(qt, tmp_path, monkeypatch):
    from PySide6.QtWidgets import QPlainTextEdit
    from marine_sat_sim.gui import parametric, run_gate
    seen = []
    monkeypatch.setattr(run_gate, 'library_finished', lambda host, folder, state: seen.append((folder, state)))
    dialog = SimpleNamespace(set_busy=lambda *a: None, show_cancel=lambda *a: None, text=QPlainTextEdit(), host=SimpleNamespace(message=lambda *a: None),
                             last_run=None, worker=None, show_results=lambda: seen.append('RESULTS SHOWN'))
    parametric.ParametricDialog.done_run(dialog, dict(cancelled=True, folder=str(tmp_path / 'component_library_run_y')))
    assert seen == [(str(tmp_path / 'component_library_run_y'), run_gate.STOPPED)] and dialog.last_run is None
    assert 'CANCELLED' in dialog.text.toPlainText() and 'not a result' in dialog.text.toPlainText()


def test_library_dialog_has_a_cancel_button_enabled_only_while_running(qt):
    from PySide6.QtWidgets import QPushButton, QWidget
    from marine_sat_sim.gui.parametric import ParametricDialog
    from marine_sat_sim.parametric.assembly import from_project
    host = QWidget(); host.project = from_project(new_project()).project
    dialog = ParametricDialog(host)
    try:
        button = dialog.findChild(QPushButton, 'cancelConfigurationRun')
        assert button is not None and not button.isEnabled() and button.toolTip().startswith('Disabled:')
        with pytest.raises(ValueError, match='No configuration run'):
            dialog.cancel_run()
        cancelled = []
        dialog.worker = SimpleNamespace(isRunning=lambda: True, cancel=lambda: cancelled.append(1))
        dialog.show_cancel(True); assert button.isEnabled()
        dialog.cancel_run(); assert cancelled == [1] and not button.isEnabled()
        dialog.worker = None
    finally:
        dialog.close(); host.close()


def test_drive_design_comparison_cancel_returns_no_result():
    from marine_sat_sim.drive_design import experiment as ex
    assert ex.cancel_comparison() is False and not ex.COMPARISON_CANCEL.is_set()                      # idle: nothing is set for a later comparison
    with pytest.raises(ex.ComparisonCancelled):
        ex.run_spec(ex.scenario_spec('MODERATE', 6., 45., None, 4.), None, None, _set_event())
    started, outcome = threading.Event(), {}

    def fake(spec, record=None, base_project=None, cancel=None):
        assert cancel is ex.COMPARISON_CANCEL
        started.set()
        while not cancel.is_set():
            time.sleep(.005)
        raise ex.ComparisonCancelled('stopped')
    original, ex.run_spec = ex.run_spec, fake
    try:
        def work():
            try:
                outcome['result'] = ex.compare({}, None)
            except ex.ComparisonCancelled as exc:
                outcome['cancelled'] = exc
        thread = threading.Thread(target=work); thread.start()
        assert started.wait(5) and ex.comparison_running() and ex.cancel_comparison() is True
        thread.join(5)
    finally:
        ex.run_spec = original
    assert 'cancelled' in outcome and 'result' not in outcome
    assert not ex.comparison_running() and not ex.COMPARISON_CANCEL.is_set()                          # the next comparison starts clean


def _set_event():
    event = threading.Event(); event.set(); return event


def test_main_window_offers_the_drive_comparison_cancel():
    source = (SRC / 'gui/main.py').read_text(encoding='utf-8')
    assert 'def cancel_drive_comparison' in source and "'Cancel DRIVE DESIGN comparison'" in source


# ------------------------------------------------------------------------------------------------ G-073
def test_scene_never_projects_a_point_without_a_camera():
    import re
    source = (SRC / 'gui/scene.qml').read_text(encoding='utf-8')
    calls = [m.start() for m in re.finditer(r'mapFrom3DScene\(', source)]
    assert len(calls) == 1                                                                              # one place projects, every reticle / marker uses it
    body = source[source.index('function viewPoint'):source.index('function componentPoint')]
    assert 'sceneView.camera ?' in body and 'sceneView.mapFrom3DScene(scenePoint)' in body and 'Qt.vector3d(0,0,-1)' in body
    assert source.count('root.viewPoint(') >= 4

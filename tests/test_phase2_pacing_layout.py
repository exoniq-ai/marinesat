"""Phase 2 frame pacing + low-resolution layout (presentation only).

B4 bridge split: static keys reach QML only through SceneBridge.statics (re-sent on change), every other key
through SceneBridge.frame; B1 layout memory never writes to disk during a run; B2 plots show the same values;
B5 Feedback/Heartbeat restyle only on change; L1-L5 responsive levels keep every control reachable and change
nothing at large windows."""
import ast
import math
import re
from pathlib import Path
from types import SimpleNamespace

import pytest

GUI = Path(__file__).resolve().parents[1]/'src'/'marine_sat_sim'/'gui'


def _static_keys():
    tree = ast.parse((GUI/'viewport.py').read_text(encoding='utf-8'))
    for node in tree.body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], 'id', '') == 'STATIC_FRAME_KEYS':
            return set(ast.literal_eval(node.value.args[0]))
    raise AssertionError('STATIC_FRAME_KEYS not found in gui/viewport.py')


# ---------------------------------------------------------------- B4 key partition (no Qt needed)
def test_qml_reads_static_keys_only_through_statics_and_dynamic_keys_only_through_frame():
    static = _static_keys()
    scene = (GUI/'scene.qml').read_text(encoding='utf-8'); assembly = (GUI/'EngineeringAssembly.qml').read_text(encoding='utf-8')
    text = scene + '\n' + assembly
    via_frame = set(re.findall(r'(?:root\.f|(?<![\w.])f|assembly\.frame)\.(\w+)', text))
    via_statics = set(re.findall(r'(?:root\.s|assembly\.statics)\.(\w+)', text))
    assert not (via_frame & static), sorted(via_frame & static)            # a static key read via f would never update
    assert via_statics <= static, sorted(via_statics - static)             # a dynamic key read via s would be stale
    assert 'property var f: sceneBridge.frame' in scene and 'property var s: sceneBridge.statics' in scene
    assert 'EngineeringAssembly {frame:root.f;statics:root.s}' in scene
    assert 'required property var statics' in assembly
    # HUD / tracking / heading texts keep their sources (content unchanged)
    for key in ('hud_text', 'tracking_text', 'heading_deg', 'los_az_ned_deg', 'propeller_angle_rad'):
        assert 'root.f.' + key in scene
    assert 'shaftQuaternion(modelData.axis, root.f.propeller_angle_rad || 0)' in scene
    # B3: no hidden air-flow delegates, slot markers are their own property, one node index per frame
    assert 'model: airflow.visible ? 84 : 0' in scene and 'model: root.slotMarkers' in scene and 'property var nodesByKind' in scene


# ---------------------------------------------------------------- Qt fixtures
@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _wait(qt, ms):
    from PySide6.QtTest import QTest
    QTest.qWait(ms); qt.processEvents()


def test_production_qml_still_parses(qt):
    from PySide6.QtQml import QQmlEngine, QQmlComponent
    from PySide6.QtCore import QUrl
    engine = QQmlEngine()
    for name in ('scene.qml', 'EngineeringAssembly.qml'):
        component = QQmlComponent(engine, QUrl.fromLocalFile(str(GUI/name)))
        assert not component.errors(), (name, [e.toString() for e in component.errors()])


def test_bridge_resends_statics_only_when_they_change(qt):
    from marine_sat_sim.gui.viewport import SceneBridge, STATIC_FRAME_KEYS
    bridge = SceneBridge(); seen = {'s': 0, 'f': 0}
    bridge.staticsChanged.connect(lambda: seen.__setitem__('s', seen['s']+1))
    bridge.frameChanged.connect(lambda: seen.__setitem__('f', seen['f']+1))
    assert not (set(bridge.frame) & STATIC_FRAME_KEYS) and set(bridge.statics) <= STATIC_FRAME_KEYS
    assert set(bridge.frame) | set(bridge.statics) == set(bridge.value)
    for k in range(5):                                      # per-frame dynamic change only
        bridge.value['position'] = [k, 0, 0]; bridge.changed.emit()
    assert seen == {'s': 0, 'f': 5} and bridge.frame['position'] == [4, 0, 0]
    bridge.value['camera'] = 'BOW'; bridge.changed.emit()   # operator action
    assert seen == {'s': 1, 'f': 6} and bridge.statics['camera'] == 'BOW' and 'camera' not in bridge.frame
    bridge.value['slot_markers'].append(dict(slotId='x', label='x', position=[0, 0, 0])); bridge.changed.emit()   # in-place mutation
    assert seen['s'] == 2 and bridge.statics['slot_markers'][-1]['slotId'] == 'x'
    bridge.value = dict(bridge.value); bridge.changed.emit()  # new dict, same content (present() pattern)
    assert seen['s'] == 2


def _row(t=1.0, **kw):
    row = dict(time_s=t, vessel_surge_m=0., vessel_sway_m=0., vessel_heave_m=0., vessel_roll_rad=0., vessel_pitch_rad=0.,
               vessel_yaw_rad=0., antenna_azimuth_rad=.3, antenna_elevation_rad=.7, target_azimuth_rad=.3, target_elevation_rad=.7,
               az_motor_current_A=1., el_motor_current_A=1., pointing_error_deg=.1, satellite_visible=True,
               az_limit_hit=False, el_limit_hit=False, az_current_limit_active=False, el_current_limit_active=False)
    row.update(kw); return row


def test_steady_presentation_sends_statics_once_and_keeps_hud_text(qt):
    from marine_sat_sim.gui.viewport import Viewport
    vp = Viewport(); vp.bridge.value['hud_mode'] = 'ENGINEERING'; vp.bridge.value['mode'] = 'RUNNING'
    vp.present(_row(t=1.)); first = vp.bridge.static_emits
    for k in range(2, 12):
        vp.present(_row(t=k*.1, antenna_azimuth_rad=.3+k*.01, vessel_roll_rad=.01*k))
    assert vp.bridge.static_emits == first                        # nothing static changed during the run
    assert vp.bridge.frame['hud_text'] == vp.bridge.value['hud_text'] and 'AZ (body)' in vp.bridge.frame['hud']
    vp.set_camera('ANTENNA TRACKING')
    assert vp.bridge.static_emits > first and vp.bridge.statics['camera'] == 'ANTENNA TRACKING'


# ---------------------------------------------------------------- B2 plots: same displayed values
def test_analysis_plots_show_the_same_values_as_the_per_point_conversion(qt):
    import numpy as np
    from marine_sat_sim.gui.main import Analysis
    from marine_sat_sim.application.service import unit_for
    from marine_sat_sim.application.presentation import to_display
    page = Analysis()
    rows = [_row(t=.002*i, vessel_roll_rad=math.sin(i*.01), antenna_azimuth_rad=.3+1e-4*i, pointing_error_deg=.05+.001*i,
                 az_motor_torque_Nm=.1*i) for i in range(400)]
    for r in rows[::7]:
        r.pop('el_motor_current_A')                                # missing channel -> NaN as before
    page.present(rows)
    for curve, key in page.curves:
        x, y = curve.getData()
        expect_x = [r['time_s'] for r in rows]; expect_y = np.array([to_display(r.get(key, float('nan')), unit_for(key)) for r in rows], dtype=float)
        assert list(x) == expect_x
        assert np.array_equal(np.asarray(y, dtype=float), expect_y, equal_nan=True), key
    page.deleteLater()


# ---------------------------------------------------------------- B1 layout memory never writes during a run
def _ws_host(qt):
    from PySide6.QtCore import Qt
    from PySide6.QtWidgets import QMainWindow, QTabWidget, QLabel, QToolBar
    from marine_sat_sim.gui.main import MainWindow
    host = QMainWindow(); host.resize(1400, 900)
    host.tabs = QTabWidget(); host.setCentralWidget(host.tabs)
    for name in ('Start', '2D Model', '3D Workspace', 'Plots', 'Telemetry', 'Validation', 'Experiments', 'Components'):
        host.tabs.addTab(QLabel(name), name)
    host.view_menu = host.menuBar().addMenu('View'); host.safe = lambda fn: fn()
    host.dock = lambda title, widget, area: MainWindow.dock(host, title, widget, area)
    host.tree_dock = host.dock('SYSTEM / ASSEMBLY', QLabel('a'), Qt.DockWidgetArea.LeftDockWidgetArea); host.tree_dock.setObjectName('tree')
    host.inspector_dock = host.dock('COMPONENT INSPECTOR', QLabel('i'), Qt.DockWidgetArea.RightDockWidgetArea); host.inspector_dock.setObjectName('inspector')
    host.engineering_panel = SimpleNamespace(tabs=QTabWidget())
    host.engineering_dock = host.dock('ENGINEERING / RESULTS', host.engineering_panel.tabs, Qt.DockWidgetArea.BottomDockWidgetArea); host.engineering_dock.setObjectName('eng')
    host.catalog_dock = host.dock('Component Catalog', QLabel('c'), Qt.DockWidgetArea.BottomDockWidgetArea); host.catalog_dock.setObjectName('catalog')
    host.components_workspace = host.tabs.widget(7); host.analysis = host.tabs.widget(3)
    for name in ('runToolbar', 'quickAccessToolbar', 'workspaceToolbar', 'conditionsToolbar'):
        bar = QToolBar(name, host); bar.setObjectName(name); host.addToolBar(bar)
    host.controller = SimpleNamespace(state='READY', ACTIVE=('RUNNING', 'PAUSED')); host.replay = None
    host.show(); qt.processEvents()
    return host


def test_layout_capture_during_a_run_is_deferred_and_written_once_when_idle(qt, tmp_path):
    from marine_sat_sim.gui.workspace import WorkspaceManager, SettingsStore
    host = _ws_host(qt); store = SettingsStore(str(tmp_path/'settings.ini')); manager = WorkspaceManager(host, store); host.workspaces = manager
    manager.apply('SIMULATION'); qt.processEvents()
    writes = []; original = store.set
    store.set = lambda key, value: (writes.append(key), original(key, value))
    host.controller.state = 'RUNNING'
    manager.remember_layout(); manager.remember_layout()
    assert writes == [] and manager._deferred and manager._idle_timer.isActive()
    manager._flush_when_idle()                                     # still running: nothing written
    assert writes == []
    host.controller.state = 'COMPLETED'
    manager._flush_when_idle()
    assert writes == ['layout:SIMULATION'] and not manager._deferred and not manager._idle_timer.isActive()
    manager.remember_layout()                                      # same arrangement: no second disk write
    assert writes == ['layout:SIMULATION']
    host.controller.state = 'RUNNING'; manager.remember_layout()   # closing flushes a pending capture
    assert manager._deferred
    from PySide6.QtGui import QCloseEvent
    manager.eventFilter(host, QCloseEvent())
    assert not manager._deferred
    host.close()


# ---------------------------------------------------------------- B5 Feedback / Heartbeat restyle only on change
def test_feedback_restyles_only_when_the_colour_changes(qt):
    from PySide6.QtWidgets import QMainWindow, QPushButton
    from marine_sat_sim.gui.motion_ux import Feedback
    host = QMainWindow(); host.actions = {}; host.report_error = lambda *a, **k: None; host.message = lambda *a: None
    host.controller = SimpleNamespace(state='RUNNING', ACTIVE=('RUNNING',)); host.replay = None
    fb = Feedback(host); calls = []
    original = fb.label.setStyleSheet
    fb.label.setStyleSheet = lambda css: (calls.append(css), original(css))
    fb.show('A', '#65d69a'); fb.show('B', '#65d69a'); fb.show('C', '#65d69a')
    assert len(calls) == 1 and fb.label.text() == 'C'
    fb.show('D', '#ff8f80')
    assert len(calls) == 2
    # buttons of a dialog opened later are acknowledged without the periodic full rescan
    from PySide6.QtWidgets import QDialog, QVBoxLayout
    dialog = QDialog(host); button = QPushButton('Apply parameters', dialog); QVBoxLayout(dialog).addWidget(button)
    _wait(qt, 30)
    assert id(button) in fb.known
    known = len(fb.known); QPushButton('late', host.centralWidget() or host); fb._idle_scan()
    assert len(fb.known) == known                                  # no rescan while a run is presented
    host.controller.state = 'READY'; fb._idle_scan()
    assert len(fb.known) == known + 1
    dialog.deleteLater(); host.deleteLater()


# ---------------------------------------------------------------- L1-L5 responsive 3D workspace
def _scene_host(qt):
    from PySide6.QtCore import Qt
    from PySide6.QtWidgets import (QMainWindow, QTabWidget, QWidget, QVBoxLayout, QLabel, QToolBar, QComboBox, QPushButton,
                                   QCheckBox, QDoubleSpinBox, QSizePolicy)
    from marine_sat_sim.gui.main import MainWindow
    from marine_sat_sim.gui.workstation import FlowLayout
    host = QMainWindow(); host.safe = lambda fn: fn(); host.fullscreen_snapshot = None
    host.tabs = QTabWidget(); host.setCentralWidget(host.tabs); host.tabs.setMinimumSize(420, 360)
    host.view_menu = host.menuBar().addMenu('View')
    host.dock = lambda title, widget, area: MainWindow.dock(host, title, widget, area)
    for name in ('Start', '2D Model'):
        host.tabs.addTab(QLabel(name), name)
    scene = QWidget(); sl = QVBoxLayout(scene); tools = FlowLayout(); sl.addLayout(tools)
    host.camera = QComboBox(); host.camera.addItems(['FOLLOW', 'BOW', 'TRACKING']); tools.addWidget(host.camera)
    for text in ('Fit vessel', 'Fit antenna', 'Focus selected'):
        tools.addWidget(QPushButton(text))
    host.scene_labels = QCheckBox('Labels'); tools.addWidget(host.scene_labels)
    hud = QComboBox(); hud.addItems(['ENGINEERING']); tools.addWidget(hud)
    host.overlays = QCheckBox('Overlays'); tools.addWidget(host.overlays)
    quality = QComboBox(); quality.addItems(['STANDARD']); tools.addWidget(quality)
    host.draft = QDoubleSpinBox(); host.draft.setRange(-2., 2.); host.draft.setSuffix(' m vis. draft'); tools.addWidget(host.draft)
    tools.addWidget(QPushButton('Display'))
    host.scene_fullscreen = QPushButton('Full screen'); tools.addWidget(host.scene_fullscreen)
    host.scene_capture = QPushButton('Capture'); tools.addWidget(host.scene_capture)
    host.unreal_target_label = QLabel('REPRESENTATIVE GEOMETRY · NOT MATCHED   |   Drag: orbit · Right drag: pan · Wheel: zoom')
    host.unreal_target_label.setWordWrap(True); sl.addWidget(host.unreal_target_label)
    host.viewport = QWidget(); host.viewport.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding); sl.addWidget(host.viewport, 1)
    host.tabs.addTab(scene, '3D Workspace'); host.scene_page = scene; host.scene_tools = tools
    panel = QWidget(); pl = QVBoxLayout(panel); pl.setContentsMargins(0, 0, 0, 0); bar = FlowLayout(); pl.addLayout(bar)
    mode = QComboBox(); mode.addItems(['NORMAL', 'SERVICE', 'EXPLODED']); bar.addWidget(mode)
    for text in ('Target / tracking view', 'Play', 'Pause', 'Skip / Finish', 'Cancel / Rollback', 'Reset view'):
        bar.addWidget(QPushButton(text))
    status = QLabel('SERVICE VISUALIZATION · representative geometry; no contact / thread mechanics'); status.setWordWrap(True); pl.addWidget(status)
    sl.insertWidget(1, panel)
    host.installation = SimpleNamespace(panel=panel, status=status, mode=mode, active=False, reset_view=lambda: None)
    results = QLabel('results'); results.setMinimumHeight(170)
    host.engineering_dock = host.dock('ENGINEERING / RESULTS', results, Qt.DockWidgetArea.BottomDockWidgetArea)
    host.engineering_dock.setObjectName('engineeringResultsDock'); host.engineering_dock.setMinimumHeight(120)
    host.catalog_dock = host.dock('Component Catalog', QLabel('catalog'), Qt.DockWidgetArea.BottomDockWidgetArea); host.catalog_dock.hide()
    host.tree_dock = host.dock('SYSTEM / ASSEMBLY', QLabel('assembly'), Qt.DockWidgetArea.LeftDockWidgetArea)
    host.inspector_dock = host.dock('COMPONENT INSPECTOR', QLabel('inspector'), Qt.DockWidgetArea.RightDockWidgetArea)
    for name in ('runToolbar', 'quickAccessToolbar'):
        tb = QToolBar(name, host); tb.setObjectName(name); tb.addWidget(QPushButton(name)); host.addToolBar(tb)
    host.addToolBarBreak()
    conditions = QToolBar('Sea state / heading maneuver', host); conditions.setObjectName('conditionsToolbar'); conditions.addWidget(QPushButton('Apply sea'))
    host.addToolBar(conditions)
    host.motion = SimpleNamespace(conditions=SimpleNamespace(toolbar=conditions))
    host.tabs.setCurrentIndex(2)
    from marine_sat_sim.gui.responsive import configure
    configure(host)
    return host


def _settle(qt, host, size, rounds=40):
    host.resize(*size); host.responsive.schedule('resize')
    last = None
    for _ in range(rounds):
        _wait(qt, 60)
        state = (host.responsive.level, host.viewport.height(), host.responsive._pending)
        if state == last and state[2] is None:
            break
        last = state


def test_large_windows_change_nothing(qt):
    from marine_sat_sim.gui.responsive import VIEWPORT_TARGET_PX
    host = _scene_host(qt); host.show()
    for size in ((1540, 960), (1920, 1080)):
        _settle(qt, host, size)
        r = host.responsive
        if host.viewport.height() < VIEWPORT_TARGET_PX:
            pytest.skip(f'offscreen platform could not give {size}: window {host.width()}x{host.height()}')
        assert r.level == 0 and not r._collapsed and not r._folded_conditions
        assert host.installation.panel.isVisible() and host.unreal_target_label.isVisible() and not r.line.isVisible()
        assert all(w.isVisible() for w in r.secondary) and not r.more.isVisible() and not r.conditions_button.isVisible()
    host.close()


def test_small_windows_reach_the_target_or_the_last_level_and_every_control_stays_reachable(qt):
    from marine_sat_sim.gui.responsive import VIEWPORT_TARGET_PX, MAX_LEVEL
    host = _scene_host(qt); host.show(); _settle(qt, host, (1540, 960)); r = host.responsive
    baseline = host.viewport.height()
    _settle(qt, host, (1366, 768))
    assert host.viewport.height() >= VIEWPORT_TARGET_PX or r.level == MAX_LEVEL, (host.viewport.height(), r.level, r.history)
    if r.level >= 1:
        assert not host.installation.panel.isVisible() and r.line.isVisible() and r.more.isVisible()
        assert 'REPRESENTATIVE GEOMETRY' in r.line.toolTip() and 'SERVICE VISUALIZATION' in r.line.toolTip()   # merged, full text
        r._populate()
        texts = [a.text() for a in r.menu.actions()]
        for needed in ('Labels', 'Full screen', 'Capture', 'Target / tracking view', 'Reset view'):
            assert any(t.startswith(needed) for t in texts), (needed, texts)
        assert any(t.startswith('Overlays') for t in texts) and any(t.startswith('Visual draft offset') for t in texts)
        service = next(a.menu() for a in r.menu.actions() if a.text() == 'Service view')
        assert [a.text() for a in service.actions()] == ['NORMAL', 'SERVICE', 'EXPLODED']
        next(a for a in r.menu.actions() if a.text() == 'Labels').trigger()        # same handler: drives the widget
        assert host.scene_labels.isChecked()
    # a service mode brings the row back even while folded
    host.installation.mode.setCurrentText('SERVICE'); r.sync(); qt.processEvents()
    assert host.installation.panel.isVisible()
    host.installation.mode.setCurrentText('NORMAL'); r.sync(); qt.processEvents()
    if r.level >= 5:
        assert r._collapsed and r.blocks_layout_memory()
        host.engineering_dock.raise_(); r.expand(); qt.processEvents()                 # operator request expands
        assert not r._collapsed and r.user_expanded and r.level == 4
    # enlarging drops every level again (hysteresis) and restores the original page
    _settle(qt, host, (1540, 960))
    assert r.level == 0 and host.installation.panel.isVisible() and host.unreal_target_label.isVisible()
    assert all(w.isVisible() for w in r.secondary) and host.motion.conditions.toolbar.isVisible() and not r._collapsed
    assert host.viewport.height() >= baseline - 2
    host.close()


def test_folded_conditions_toolbar_is_persisted_as_visible(qt):
    host = _scene_host(qt); host.show(); r = host.responsive
    _settle(qt, host, (1540, 960))
    r.timer.stop(); r._pending = None
    r._set_level(4); qt.processEvents()
    bar = host.motion.conditions.toolbar
    assert r._folded_conditions and bar.isHidden() and r.conditions_button.isVisible()
    assert r.toolbar_visible(bar) and r.blocks_layout_memory()
    assert r.persistable_state() is not None
    assert bar.isHidden()                                           # saving does not unfold the live layout
    r.show_conditions(); qt.processEvents()
    assert bar.isVisible() and r.user_conditions and not r.conditions_button.isVisible()
    host.close()

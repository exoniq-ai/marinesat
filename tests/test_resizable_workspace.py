"""Resizable engineering workspace: real separator drags, minimum sizes, persistence per workspace, reset."""
from types import SimpleNamespace

import pytest


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _host(qt):
    """A QMainWindow with the panels the workspace manager drives (no 3D view)."""
    from PySide6.QtCore import Qt
    from PySide6.QtWidgets import QMainWindow, QDockWidget, QTabWidget, QWidget, QLabel, QToolBar, QMenuBar, QVBoxLayout
    from marine_sat_sim.gui.main import MainWindow
    host = QMainWindow(); host.resize(1400, 900)
    host.tabs = QTabWidget(); host.setCentralWidget(host.tabs)
    big = QWidget(); layout = QVBoxLayout(big); tall = QLabel('page'); tall.setMinimumHeight(650); layout.addWidget(tall)   # a page that wants 650 px
    for name in ('Start', '2D Model', '3D Workspace', 'Analysis', 'Telemetry', 'Validation', 'Experiments', 'Components'):
        host.tabs.addTab(big if name == 'Start' else QLabel(name), name)
    host.tabs.setMinimumSize(420, 220)
    host.view_menu = host.menuBar().addMenu('View'); host.safe = lambda fn: fn()
    host.dock = lambda title, widget, area: MainWindow.dock(host, title, widget, area)
    left = QLabel('assembly'); left.setMinimumWidth(150); host.tree_dock = host.dock('SYSTEM / ASSEMBLY', left, Qt.DockWidgetArea.LeftDockWidgetArea); host.tree_dock.setObjectName('tree')
    right = QLabel('inspector'); right.setMinimumWidth(200); host.inspector_dock = host.dock('COMPONENT INSPECTOR', right, Qt.DockWidgetArea.RightDockWidgetArea); host.inspector_dock.setObjectName('inspector')
    host.engineering_panel = SimpleNamespace(tabs=QTabWidget())
    host.engineering_dock = host.dock('ENGINEERING / RESULTS', host.engineering_panel.tabs, Qt.DockWidgetArea.BottomDockWidgetArea); host.engineering_dock.setObjectName('eng'); host.engineering_dock.setMinimumHeight(120)
    host.catalog_dock = host.dock('Component Catalog', QLabel('catalog'), Qt.DockWidgetArea.BottomDockWidgetArea); host.catalog_dock.setObjectName('catalog'); host.catalog_dock.setMinimumHeight(200)
    host.components_workspace = host.tabs.widget(7); host.analysis = host.tabs.widget(3)
    for name in ('runToolbar', 'quickAccessToolbar', 'workspaceToolbar', 'conditionsToolbar'):
        bar = QToolBar(name, host); bar.setObjectName(name); host.addToolBar(bar)
    host.show(); qt.processEvents()
    return host


def _drag(qt, host, start, end, steps=6):
    from PySide6.QtCore import Qt, QPoint
    from PySide6.QtTest import QTest
    QTest.mousePress(host, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, start)
    for k in range(1, steps+1):
        QTest.mouseMove(host, QPoint(int(start.x()+(end.x()-start.x())*k/steps), int(start.y()+(end.y()-start.y())*k/steps)), 20); qt.processEvents()
    QTest.mouseRelease(host, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, end); qt.processEvents()


def test_docks_never_float_and_central_minimum_is_explicit(qt):
    from PySide6.QtWidgets import QDockWidget
    host = _host(qt)
    for dock in host.findChildren(QDockWidget):
        assert not (dock.features() & QDockWidget.DockWidgetFeature.DockWidgetFloatable)
        assert dock.features() & QDockWidget.DockWidgetFeature.DockWidgetMovable
    assert host.centralWidget().minimumHeight() == 220 and host.centralWidget().minimumWidth() == 420
    host.close()


def test_separator_drags_resize_left_right_bottom_and_persist_per_workspace(qt, tmp_path):
    from PySide6.QtCore import QPoint
    from marine_sat_sim.gui.workspace import WorkspaceManager, SettingsStore, DEFAULT_SIZES
    host = _host(qt); store = SettingsStore(str(tmp_path/'settings.ini')); manager = WorkspaceManager(host, store); host.workspaces = manager
    manager.apply('COMPONENT LAB'); qt.processEvents()
    assert host.engineering_dock.isHidden() and not host.catalog_dock.isHidden()
    # BOTTOM separator dragged upward: the catalog panel grows despite the 650 px page.
    g = host.catalog_dock.geometry(); before = g.height()
    _drag(qt, host, QPoint(g.center().x(), g.top()-3), QPoint(g.center().x(), g.top()-200))
    up = host.catalog_dock.geometry().height()
    assert up >= before+150, (before, up)
    # … and downward again.
    g = host.catalog_dock.geometry()
    _drag(qt, host, QPoint(g.center().x(), g.top()-3), QPoint(g.center().x(), g.top()+120))
    assert host.catalog_dock.geometry().height() <= up-90
    # LEFT separator: wider by 150 px, then narrower; RIGHT likewise (no maximum caps).
    g = host.tree_dock.geometry(); w0 = g.width()
    _drag(qt, host, QPoint(g.right()+3, g.center().y()), QPoint(g.right()+153, g.center().y()))
    assert host.tree_dock.geometry().width() >= w0+120
    g = host.tree_dock.geometry()
    _drag(qt, host, QPoint(g.right()+3, g.center().y()), QPoint(g.right()-100, g.center().y()))
    assert host.tree_dock.geometry().width() <= w0+60
    g = host.inspector_dock.geometry(); r0 = g.width()
    _drag(qt, host, QPoint(g.left()-3, g.center().y()), QPoint(g.left()-180, g.center().y()))
    wide = host.inspector_dock.geometry().width()
    assert wide >= r0+140
    # Persistence: the adjusted COMPONENT LAB layout survives a "restart" (new manager on the same store).
    manager.remember_layout()
    assert store.get('layout:COMPONENT LAB', {}).get('state')
    manager.apply('SIMULATION'); qt.processEvents()
    assert host.catalog_dock.isHidden() and not host.engineering_dock.isHidden()
    again = WorkspaceManager(host, SettingsStore(str(tmp_path/'settings.ini')))
    again.apply('COMPONENT LAB'); qt.processEvents()
    assert abs(host.inspector_dock.geometry().width()-wide) <= 12
    # Reset Workspace Layout: back to the workspace defaults, persisted layout forgotten.
    again.reset_layout(); qt.processEvents()
    assert abs(host.inspector_dock.geometry().width()-DEFAULT_SIZES['COMPONENT LAB'][1]) <= 12
    assert not store.get('layout:COMPONENT LAB', {}).get('state')
    host.close()

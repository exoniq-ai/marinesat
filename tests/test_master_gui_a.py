"""Master audit — GUI specialist A: experiments seeding (A1-01 / A1-12), command search (A6-05 / A6-06),
workspace persistence + delete (A6-07 / A6-08 / A6-09), disabled reasons (A6-11), focus style (A6-12),
plots (A6-22 / A2-09), display dirtiness (A6-21), export orphan text (A6-20), audio routing (A6-04).
Qt offscreen; no MainWindow / 3D view is instantiated (pattern of tests/test_drive_design_gui.py)."""
import math
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


# ---------------------------------------------------------------- A1-01 / A1-12 experiments
def _project_with_overrides():
    from marine_sat_sim.application.project import new_project
    p = new_project()
    p.experiment_overrides = {'scenario.wind_heading_rad': 1.0, 'gearbox.ratio': 15.0, 'scenario.maneuver.type': 2, 'scenario.maneuver.change_rad': 0.3}
    for c in p.graph.components:
        if c.type == 'ocean':
            c.parameters.update(hs_m=2.5, tp_s=9.)
        if c.type == 'wind':
            c.parameters['speed'] = 12.
    return p.validate_project(True)


def test_experiment_baseline_carries_project_overrides_into_every_run(qt):
    from marine_sat_sim.gui.experiments import experiment_from_project
    from marine_sat_sim.experiments.models import compile_runs
    project = _project_with_overrides()
    experiment, note = experiment_from_project(project)
    assert set(experiment.baseline.overrides) == set(project.experiment_overrides)
    records = compile_runs(experiment)
    assert records
    for record in records:
        for key, value in project.experiment_overrides.items():
            assert record.project.experiment_overrides[key] == value, (key, record.project.experiment_overrides)
        assert record.scenario.hs_m == 2.5 and record.scenario.tp_s == 9. and record.scenario.wind_speed_m_s == 12.
        assert record.scenario.wind_heading_rad == 1.0
    assert 'seeded from the current project' in note


def test_wizard_lists_the_overrides_actually_carried_and_seeds_scenario_row(qt):
    from PySide6.QtWidgets import QPlainTextEdit, QLabel
    from marine_sat_sim.gui.experiments import ExperimentWizard
    project = _project_with_overrides()
    wizard = ExperimentWizard(project)
    text = wizard.findChild(QPlainTextEdit, 'baselineOverrides').toPlainText()
    for key in project.experiment_overrides:
        assert key in text
    carried = wizard.findChild(QLabel, 'carriedOverrides').text()
    assert 'EVERY batch run' in carried and 'gearbox.ratio' in carried and 'scenario.maneuver.type' in carried
    assert wizard.scenarios.rowCount() == 1
    assert float(wizard.scenarios.item(0, 1).text()) == 2.5 and float(wizard.scenarios.item(0, 2).text()) == 9.
    assert float(wizard.scenarios.item(0, 5).text()) == 12.
    definition = wizard.collect()
    assert definition.baseline.overrides == dict(project.experiment_overrides)
    wizard.deleteLater()


def test_scenario_seed_refuses_out_of_range_values_instead_of_clamping(qt):
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.gui.experiments import scenario_from_project
    p = new_project(); p.duration_s = 300.
    scenario, note = scenario_from_project(p)
    assert scenario.duration_s == 20. and 'static defaults' in note and 'duration_s' in note


# ---------------------------------------------------------------- A6-05 / A6-06 command search
def _registry(busy=''):
    from marine_sat_sim.gui.commands import CommandRegistry
    reg = CommandRegistry(); hits = []
    idle = lambda: busy == ''
    for cid, title, path, kind, aliases, enabled in [
        ('showcase', 'Showcase: Rough sea + Course change + Antenna tracking (changes the scenario)', 'Scenario > Showcase', 'EXECUTE', ('demo', 'rough', 'course', 'change', 'tracking', 'antenna'), idle),
        ('sea.rough', 'Rough sea (Hs 2.5 m / Tp 9 s)', 'Scenario > Sea State > Rough', 'SELECT', ('sea state',), idle),
        ('maneuver.port', 'Port turn (prescribed heading)', 'Vessel > Maneuver > Port turn', 'SELECT', ('maneuver', 'turn'), idle),
        ('camera.antenna_tracking', 'Antenna tracking view', 'View > Camera > Antenna tracking view', 'SELECT', ('camera', 'view', 'antenna tracking'), None),
        ('camera.tracking', 'Target / LOS view', 'View > Camera > Target / LOS view', 'SELECT', ('camera', 'view', 'tracking'), None),
        ('view.fit_antenna', 'Fit antenna', 'View > Fit Antenna', 'EXECUTE', ('dish',), None),
        ('drive.design', 'Drive design panel (antenna drive sizing)', 'Components > Drive Design', 'PANEL', ('drive design', 'sizing', 'motor sizing', 'gearbox'), None),
        ('components.install', 'Open Install / Change panel', 'Components > Install / Change panel', 'PANEL', ('install', 'replace'), None),
        ('tab.plots', 'Plots tab', 'Window > Tabs > Plots', 'TAB', ('analysis', 'charts', 'graphs'), None),
        ('tab.experiments', 'Experiments tab', 'Window > Tabs > Experiments', 'TAB', ('batch', 'sweep'), None),
        ('workspace.delete', 'Delete workspace… (custom workspaces only)', 'Window > Workspace > Delete', 'PANEL', ('workspace', 'layout'), idle),
        ('sim.run', 'Run', 'Simulation > Run', 'EXECUTE', ('start',), None)]:
        reg.add(cid, title, path, kind, lambda c=cid: hits.append(c), aliases, enabled)
    return reg, hits


def test_tracking_query_ranks_the_camera_above_the_mutating_showcase(qt):
    reg, _ = _registry()
    assert reg.search('tracking')[0].id in ('camera.antenna_tracking', 'camera.tracking')
    assert reg.search('tracking')[0].kind == 'SELECT'
    assert reg.search('rough course tracking')[0].id == 'showcase'            # a showcase-shaped query still finds it
    assert reg.search('drive design')[0].id == 'drive.design'
    assert reg.search('sizing')[0].id == 'drive.design'
    assert [c.id for c in reg.search('experiment')] == ['tab.experiments']    # no analysis.* duplicate
    assert [c.id for c in reg.search('plot')] == ['tab.plots']
    assert reg.search('install')[0].id == 'components.install' and 'Install selected' not in reg.search('install')[0].title


def test_scenario_commands_flag_not_available_while_busy(qt):
    reg, hits = _registry(busy='Stop the simulation first.')
    for cid in ('showcase', 'sea.rough', 'maneuver.port', 'workspace.delete'):
        assert not reg.get(cid).enabled()
        with pytest.raises(ValueError, match='not available now'):
            reg.run(cid)
    assert reg.get('camera.antenna_tracking').enabled()
    reg.run('camera.antenna_tracking'); assert hits == ['camera.antenna_tracking']
    idle, hits = _registry()
    idle.run('sea.rough'); assert hits == ['sea.rough']


def test_real_registry_contents_from_source():
    """Static contract on gui/commands.py: drive.design registered, no analysis.* tab duplicates, enabled predicates."""
    source = (Path(__file__).resolve().parents[1]/'src/marine_sat_sim/gui/commands.py').read_text(encoding='utf-8')
    assert "reg.add('drive.design'" in source and "'Open Install / Change panel'" in source
    for dead in ("reg.add('analysis.plots'", "reg.add('analysis.telemetry'", "reg.add('analysis.experiments'"):
        assert dead not in source
    assert "('sea state', 'ocean', 'waves', key.lower()), editable)" in source
    assert "('workspace', 'layout', 'perspective'), idle)" in source
    assert 'VIEW_WORDS' in source


# ---------------------------------------------------------------- A6-07 / A6-08 / A6-09 workspace
def _host(qt):
    from PySide6.QtCore import Qt
    from PySide6.QtWidgets import QMainWindow, QTabWidget, QWidget, QLabel, QToolBar, QVBoxLayout
    from marine_sat_sim.gui.main import MainWindow
    host = QMainWindow(); host.resize(1400, 900)
    host.tabs = QTabWidget(); host.setCentralWidget(host.tabs)
    for name in ('Start', '2D Model', '3D Workspace', 'Plots', 'Telemetry', 'Validation', 'Experiments', 'Components'):
        host.tabs.addTab(QLabel(name), name)
    host.tabs.setMinimumSize(420, 220)
    host.view_menu = host.menuBar().addMenu('View'); host.safe = lambda fn: fn(); host.messages = []
    host.message = lambda level, text: host.messages.append((level, text))
    host.dock = lambda title, widget, area: MainWindow.dock(host, title, widget, area)
    left = QLabel('assembly'); left.setMinimumWidth(150); host.tree_dock = host.dock('SYSTEM / ASSEMBLY', left, Qt.DockWidgetArea.LeftDockWidgetArea); host.tree_dock.setObjectName('tree')
    right = QLabel('inspector'); right.setMinimumWidth(200); host.inspector_dock = host.dock('COMPONENT INSPECTOR', right, Qt.DockWidgetArea.RightDockWidgetArea); host.inspector_dock.setObjectName('inspector')
    host.engineering_panel = SimpleNamespace(tabs=QTabWidget())
    host.engineering_dock = host.dock('ENGINEERING / RESULTS', host.engineering_panel.tabs, Qt.DockWidgetArea.BottomDockWidgetArea); host.engineering_dock.setObjectName('eng'); host.engineering_dock.setMinimumHeight(120)
    host.catalog_dock = host.dock('Component Catalog', QLabel('catalog'), Qt.DockWidgetArea.BottomDockWidgetArea); host.catalog_dock.setObjectName('catalog'); host.catalog_dock.setMinimumHeight(200)
    host.components_workspace = host.tabs.widget(7); host.analysis = host.tabs.widget(3)
    for name in ('runToolbar', 'quickAccessToolbar', 'workspaceToolbar', 'conditionsToolbar'):
        bar = QToolBar(name, host); bar.setObjectName(name); host.addToolBar(bar)
    host.fullscreen_snapshot = None
    host.show_bottom_panel = lambda dock: MainWindow.show_bottom_panel(host, dock)
    from marine_sat_sim.gui.workstation import page_changed
    host.tabs.currentChanged.connect(lambda index: page_changed(host, index))
    host.show(); qt.processEvents()
    return host


def test_program_driven_dock_hides_are_not_persisted_and_side_docks_return(qt, tmp_path):
    from marine_sat_sim.gui.workspace import WorkspaceManager, SettingsStore
    host = _host(qt); store = SettingsStore(str(tmp_path/'settings.ini')); manager = WorkspaceManager(host, store); host.workspaces = manager
    manager.apply('SIMULATION'); qt.processEvents()
    assert not host.tree_dock.isHidden() and not host.inspector_dock.isHidden()
    host.tabs.setCurrentIndex(3); qt.processEvents()            # Plots page rule hides the docks (program-driven)
    assert host.tree_dock.isHidden() and host.inspector_dock.isHidden() and host.engineering_dock.isHidden()
    assert not manager.capture_allowed()
    manager.remember_layout()
    assert not store.get('layout:SIMULATION', {}).get('state')   # nothing recorded while the page rule holds
    # Even a state that WAS stored with hidden side docks is corrected by the built-in page rule.
    store.set('layout:SIMULATION', dict(state=bytes(host.saveState().toBase64()).decode('ascii')))
    again = WorkspaceManager(host, SettingsStore(str(tmp_path/'settings.ini'))); host.workspaces = again
    again.apply('SIMULATION'); qt.processEvents()
    assert host.tabs.currentIndex() == 2
    assert not host.tree_dock.isHidden() and not host.inspector_dock.isHidden() and not host.engineering_dock.isHidden()
    # Full screen: program-driven hides are not captured either.
    host.fullscreen_snapshot = object(); host.tree_dock.hide(); qt.processEvents()
    assert not again.capture_allowed()
    host.fullscreen_snapshot = None; host.tree_dock.show(); qt.processEvents()
    assert again.capture_allowed()
    assert 'window' not in (store.get('layout:SIMULATION') or {})
    host.close()


def test_tabified_bottom_docks_keep_each_other_when_raised(qt, tmp_path):
    from PySide6.QtCore import Qt
    from marine_sat_sim.gui.workspace import WorkspaceManager, SettingsStore
    host = _host(qt); manager = WorkspaceManager(host, SettingsStore(str(tmp_path/'settings.ini'))); host.workspaces = manager
    manager.apply('SIMULATION'); qt.processEvents()
    host.catalog_dock.show(); host.tabifyDockWidget(host.engineering_dock, host.catalog_dock); qt.processEvents()
    host.show_bottom_panel(host.catalog_dock); qt.processEvents()
    assert host.engineering_dock in host.tabifiedDockWidgets(host.catalog_dock)
    assert not host.engineering_dock.isHidden() or host.engineering_dock in host.tabifiedDockWidgets(host.catalog_dock)
    host.show_bottom_panel(host.engineering_dock); qt.processEvents()
    assert host.catalog_dock in host.tabifiedDockWidgets(host.engineering_dock)     # still in the tab bar
    # Non-tabified: the exclusive rule applies (catalog opens -> engineering hides) — a page rule, not visibilityChanged.
    manager.apply('SIMULATION'); qt.processEvents()
    host.removeDockWidget(host.catalog_dock); host.addDockWidget(Qt.DockWidgetArea.BottomDockWidgetArea, host.catalog_dock)
    host.catalog_dock.hide(); qt.processEvents()
    host.show_bottom_panel(host.catalog_dock); qt.processEvents()
    assert not host.catalog_dock.isHidden() and host.engineering_dock.isHidden()
    host.close()


def test_delete_workspace_removes_custom_only_and_falls_back_to_simulation(qt, tmp_path):
    from marine_sat_sim.gui.workspace import WorkspaceManager, SettingsStore, BUILT_IN
    host = _host(qt); store = SettingsStore(str(tmp_path/'settings.ini')); manager = WorkspaceManager(host, store); host.workspaces = manager
    manager.apply('SIMULATION'); qt.processEvents()
    manager.create('Bench A'); assert 'Bench A' in manager.names() and manager.current == 'Bench A'
    manager.remember_layout()
    with pytest.raises(ValueError):
        manager.delete_current('SIMULATION', confirm=False)
    assert manager.delete_current('Bench A', confirm=False)
    assert 'Bench A' not in manager.names() and manager.current == 'SIMULATION'
    assert 'Bench A' not in (store.get('workspaces') or {}) and not store.get('layout:Bench A')
    assert set(BUILT_IN) <= set(manager.names())
    labels = [a.text() for a in manager.menu.actions()]
    assert 'Delete workspace…' in labels
    assert any(t.startswith('Reset layout of this workspace') for t in labels) and any(t.startswith('Reset ALL workspaces') for t in labels)
    host.close()


# ---------------------------------------------------------------- A6-11 / A6-12 control states
def test_disabled_controls_carry_a_reason_and_restore_their_tooltip(qt):
    from PySide6.QtGui import QAction
    from PySide6.QtWidgets import QPushButton
    from marine_sat_sim.gui.main import MainWindow
    action = QAction('Run'); action.setToolTip('Start the solver')
    MainWindow._enable(action, False, 'Stop the simulation first.')
    assert not action.isEnabled() and action.toolTip() == 'Disabled: Stop the simulation first.' and action.statusTip().startswith('Disabled:')
    MainWindow._enable(action, True, '')
    assert action.isEnabled() and action.toolTip() == 'Start the solver' and action.statusTip() == ''
    button = QPushButton('Apply parameters')
    MainWindow._enable(button, False, '')
    assert button.toolTip() == 'Disabled: not available now'
    # parametric dialog busy state on a stand-in object
    from marine_sat_sim.gui.parametric import ParametricDialog
    fake = SimpleNamespace(buttons=[QPushButton('Run'), QPushButton('Save')], library=QPushButton('lib'))
    ParametricDialog.set_busy(fake, True, 'Disabled: configuration run in progress')
    assert all(not w.isEnabled() and w.toolTip().startswith('Disabled:') for w in fake.buttons + [fake.library])
    ParametricDialog.set_busy(fake, False)
    assert all(w.isEnabled() and w.toolTip() == '' for w in fake.buttons + [fake.library])


def test_theme_has_focus_rules_and_one_version(qt):
    from marine_sat_sim.gui.theme import THEME, VERSION
    from marine_sat_sim import __version__
    assert ':focus' in THEME
    for widget in ('QPushButton', 'QToolButton', 'QComboBox', 'QLineEdit', 'QDoubleSpinBox', 'QSpinBox'):
        assert f'{widget}:focus' in THEME
    assert VERSION == __version__
    source = (Path(__file__).resolve().parents[1]/'src/marine_sat_sim/gui/main.py').read_text(encoding='utf-8')
    assert '0.4.1\')' not in source and "available in 0.4." not in source and 'Digital Twin Platform' not in source
    assert "insertTab(3,self.analysis,'Plots')" in source and "addTab(self.analysis,'Plots')" in source
    assert 'NOT a physically validated digital twin' in source


# ---------------------------------------------------------------- A6-22 / A2-09 plots
def test_analysis_plots_are_x_linked_single_curve_plots_have_no_legend(qt):
    from marine_sat_sim.gui.main import Analysis, PLOTS, PLOT_CAPTION
    page = Analysis()
    assert [t for t, _, _ in PLOTS][1] == 'Heave (NED, +down)'
    first = page.plots[0]
    for plot in page.plots[1:]:
        assert plot.vb.linkedView(0) is first.vb
    for (title, unit, keys), plot in zip(PLOTS, page.plots):
        assert (plot.legend is not None) == (len(keys) > 1), title
        assert plot.getAxis('bottom').autoSIPrefix is False and plot.getAxis('left').autoSIPrefix is False
    assert page.caption.text() == PLOT_CAPTION and 'raw' in PLOT_CAPTION.lower()
    page.add_signal('az_current_limit_active')
    assert page.plots[-1].legend is None and page.plots[-1].vb.linkedView(0) is first.vb
    page.deleteLater()


# ---------------------------------------------------------------- A6-21 display dirtiness
def test_display_changes_dirty_only_when_a_persisted_key_really_changes(qt):
    from marine_sat_sim.gui.main import MainWindow
    from marine_sat_sim.application.presentation import DISPLAY_DEFAULTS
    fake = SimpleNamespace(project=SimpleNamespace(display={'camera': 'FOLLOW', 'overlays': False}), dirty=0)
    fake.mark_dirty = lambda: setattr(fake, 'dirty', fake.dirty+1)
    assert MainWindow._set_display(fake, 'camera', 'FOLLOW') is False and fake.dirty == 0
    assert MainWindow._set_display(fake, 'radome_visible', DISPLAY_DEFAULTS['radome_visible']) is False and fake.dirty == 0
    assert MainWindow._set_display(fake, 'camera', 'BOW') is True and fake.dirty == 1 and fake.project.display['camera'] == 'BOW'
    assert MainWindow._set_display(fake, 'radome_visible', False) is True and fake.dirty == 2


def test_change_camera_restores_radome_after_antenna_tracking(qt):
    from PySide6.QtGui import QAction
    from PySide6.QtWidgets import QCheckBox
    from marine_sat_sim.gui.main import MainWindow
    calls = []
    viewport = SimpleNamespace(set_camera=lambda n: calls.append(('camera', n)), set_option=lambda k, v: calls.append((k, v)),
                               set_overlays=lambda v: calls.append(('overlays', v)), rootObject=lambda: None)
    actions = {k: QAction(k) for k in ('target_visible', 'boresight_visible', 'satellite_marker', 'radome_visible')}
    for a in actions.values():
        a.setCheckable(True)
    actions['radome_visible'].setChecked(True)
    fake = SimpleNamespace(project=SimpleNamespace(display={'camera': 'FOLLOW', 'overlays': False, 'radome_visible': True}), dirty=0,
                           viewport=viewport, overlays=QCheckBox(), display_actions=actions)
    fake.mark_dirty = lambda: setattr(fake, 'dirty', fake.dirty+1)
    fake._set_display = lambda k, v: MainWindow._set_display(fake, k, v)
    MainWindow.change_camera(fake, 'ANTENNA TRACKING')
    assert fake.project.display['radome_visible'] is False and not actions['radome_visible'].isChecked()
    assert fake.project.display['camera'] == 'ANTENNA TRACKING' and fake.project.display['overlays'] is True
    MainWindow.change_camera(fake, 'FOLLOW')
    assert fake.project.display['radome_visible'] is True and actions['radome_visible'].isChecked()
    assert ('radome_visible', True) in calls
    dirty = fake.dirty
    MainWindow.change_camera(fake, 'FOLLOW')                     # same camera again: nothing dirtied
    assert fake.dirty == dirty


# ---------------------------------------------------------------- A6-20 export orphan
def test_failed_csv_export_names_the_orphan_file(qt, tmp_path, monkeypatch):
    from marine_sat_sim.gui import main as gui_main
    target = tmp_path/'results.csv'
    reports = []

    def broken_export(path, rows, metadata):
        Path(path).write_text('time_s\n0\n', encoding='utf-8')          # CSV written, sidecar fails (service.py order)
        raise ValueError('Out of range float values are not JSON compliant')
    monkeypatch.setattr(gui_main, 'export_csv', broken_export)
    monkeypatch.setattr(gui_main.QFileDialog, 'getSaveFileName', staticmethod(lambda *a, **k: (str(target), 'CSV')))
    fake = SimpleNamespace(replay=None, controller=SimpleNamespace(bus=SimpleNamespace(all_rows=lambda: [dict(time_s=0.)]), metadata={}),
                           message=lambda level, text: None, report_error=lambda context, error, action=None: reports.append((context, action)))
    gui_main.MainWindow.export(fake, 'csv')
    assert reports and 'ORPHAN FILE WITHOUT PROVENANCE SIDECAR' in reports[0][1] and str(target) in reports[0][1]
    assert reports[0][0] == 'Export could not be written completely'


# ---------------------------------------------------------------- A6-04 audio routing from metadata
def test_apply_audio_passes_metadata_hs_and_gear_ratios(qt):
    from marine_sat_sim.gui.main import MainWindow
    received = []
    audio = SimpleNamespace(telemetry=lambda row, active, tracking=None, hs_m=None, gear_ratios=None: received.append((row, active, hs_m, gear_ratios)))
    configuration = dict(waves=dict(hs_m=2.5, tp_s=9.), axes=[dict(gearbox=dict(ratio=15.)), dict(gearbox=dict(ratio=15.))])
    fake = SimpleNamespace(audio=audio, replay=None, controller=SimpleNamespace(state='READY', metadata=dict(configuration=configuration)),
                           viewport=SimpleNamespace(tracking_policy={}))
    MainWindow._apply_audio(fake, None, True)
    assert received == [(None, False, 2.5, {'az': 15., 'el': 15.})]
    fake.controller.metadata = None
    MainWindow._apply_audio(fake, None, True)
    assert received[-1] == (None, False, None, None)

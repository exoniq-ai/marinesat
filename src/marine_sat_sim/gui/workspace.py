"""Controlled workspaces, toolbar customisation and persistence. UI ONLY.

Built-in workspaces (SIMULATION, COMPONENT LAB, ANALYSIS) are applied programmatically
from the existing widgets; custom workspaces save the QMainWindow state (toolbars, docks),
the current tab and toolbar order. Everything persists in a per-user QSettings store
(MARINESAT_SETTINGS_PATH selects an INI file, e.g. for tests). Reset Workspace always
returns to the built-in SIMULATION layout. No project or scientific data is touched.
"""
from __future__ import annotations
import json
import os

from PySide6.QtCore import QByteArray, QEvent, QObject, QSettings, Qt, QTimer
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDialog, QDialogButtonBox, QDockWidget, QHBoxLayout, QInputDialog, QLabel,
                               QListWidget, QListWidgetItem, QMenu, QMessageBox, QPushButton, QToolBar, QVBoxLayout)

BUILT_IN = ('SIMULATION', 'COMPONENT LAB', 'ANALYSIS')
# Version of the dock arrangement a saved state belongs to (the set of docks and their object names). Raise it when a dock is added, removed or renamed:
# a state saved under another version (or none) is not restored, its workspace falls back to the defaults of this version.
DOCK_STATE_VERSION = 1
# Default panel sizes per built-in workspace: (left width, right width, bottom height). COMPONENT LAB gives the
# component library more height, SIMULATION the 3D viewport, ANALYSIS the plots/results.
DEFAULT_SIZES = {'SIMULATION': (220, 285, 180), 'COMPONENT LAB': (200, 300, 340), 'ANALYSIS': (200, 260, 320)}
COMPACT = ('quickAccessToolbar', 'workspaceToolbar')
# Presentation-only: how often a layout capture deferred during a run checks for idle (ms).
DEFERRED_FLUSH_POLL_MS = 1000
DEFAULT_ORDER = ('runToolbar', 'quickAccessToolbar', 'workspaceToolbar', 'conditionsToolbar')


class SettingsStore:
    """Thin JSON-on-QSettings store (portable, testable)."""

    def __init__(self, path=None):
        path = path or os.environ.get('MARINESAT_SETTINGS_PATH')
        self.settings = QSettings(path, QSettings.Format.IniFormat) if path else QSettings('MarineSat', 'EngineeringSimulator')

    def get(self, key, default=None):
        raw = self.settings.value(key)
        if raw is None:
            return default
        try:
            return json.loads(raw)
        except (TypeError, ValueError):
            return default

    def set(self, key, value):
        self.settings.setValue(key, json.dumps(value)); self.settings.sync()

    def quick_access(self, default):
        value = self.get('quick_access')
        return list(value) if isinstance(value, list) else list(default)

    def set_quick_access(self, ids):
        self.set('quick_access', list(ids))


def toolbars(main):
    """Customisable toolbars (the hidden developer/legacy visual tools bar is excluded)."""
    found = [t for t in main.findChildren(QToolBar) if t.objectName() not in ('visualToolsToolbar', '')]
    order = {name: i for i, name in enumerate(DEFAULT_ORDER)}
    return sorted(found, key=lambda t: order.get(t.objectName(), 99))


class WorkspaceManager(QObject):
    def __init__(self, main, store):
        super().__init__(main); self.main, self.store = main, store
        self.custom = self.store.get('workspaces', {}) or {}
        self.current = self.store.get('current_workspace', 'SIMULATION') or 'SIMULATION'
        bar = QToolBar('Workspace'); bar.setObjectName('workspaceToolbar'); bar.setMovable(False)
        bar.addWidget(QLabel(' Workspace '))
        self.combo = QComboBox(); self.combo.setObjectName('workspaceSelector'); self.combo.setMinimumWidth(150)
        self.combo.setToolTip('SIMULATION · COMPONENT LAB · ANALYSIS or a saved custom workspace')
        bar.addWidget(self.combo)
        for text, fn, name, tip in (('Save', self.save_current, 'workspaceSave', 'Save the current panel/toolbar arrangement as the current (custom) workspace'),
                                    ('New…', self.create, 'workspaceNew', 'Create a custom workspace from the current arrangement'),
                                    ('Rename…', self.rename, 'workspaceRename', 'Rename the current custom workspace'),
                                    ('Delete…', self.delete_current, 'workspaceDelete', 'Delete the current custom workspace (built-in workspaces cannot be deleted)'),
                                    ('Reset', self.reset, 'workspaceReset', 'Reset ALL workspaces: back to built-in SIMULATION, default toolbars and default panel layouts'),
                                    ('Toolbars…', self.customize_toolbars, 'toolbarCustomize', 'Show / hide / order toolbars')):
            b = QPushButton(text); b.setObjectName(name); b.setToolTip(tip); b.clicked.connect(lambda _=False, f=fn: main.safe(f)); bar.addWidget(b)
        self.toolbar = bar
        self.refresh_combo()
        self.combo.activated.connect(lambda _i: main.safe(lambda: self.apply(self.combo.currentText())))
        self.menu = main.view_menu.addMenu('Workspace')
        self.toolbar_menu = main.view_menu.addMenu('Toolbars')
        self.toolbar_menu.aboutToShow.connect(self.populate_toolbar_menu)
        # Layout persistence: panel widths / heights / visibility / dock position are remembered per workspace
        # (debounced after every user resize or close) and restored with the workspace at the next start.
        self._layout_timer = QTimer(self); self._layout_timer.setSingleShot(True); self._layout_timer.setInterval(700)
        self._layout_timer.timeout.connect(self.remember_layout)
        # A capture that falls during a live run / playing replay is NOT written then (each QSettings sync is a
        # synchronous disk write on the GUI thread, measured ~100 ms per write on the real machine): it is kept
        # pending and persisted once the presentation is idle, or when the window closes.
        self._deferred = None
        self._idle_timer = QTimer(self); self._idle_timer.setInterval(DEFERRED_FLUSH_POLL_MS)
        self._idle_timer.timeout.connect(self._flush_when_idle)
        self._applying = False
        for dock in main.findChildren(QDockWidget):
            dock.installEventFilter(self)
        main.installEventFilter(self)

    # ---------------------------------------------------------------- list
    def names(self):
        return list(BUILT_IN) + sorted(self.custom)

    def refresh_combo(self):
        self.combo.blockSignals(True); self.combo.clear(); self.combo.addItems(self.names())
        self.combo.setCurrentText(self.current if self.current in self.names() else 'SIMULATION'); self.combo.blockSignals(False)
        if hasattr(self, 'menu'):
            self.menu.clear()
            for name in self.names():
                self.menu.addAction(name, lambda n=name: self.main.safe(lambda: self.apply(n)))
            self.menu.addSeparator()
            for text, fn in (('Save workspace', self.save_current), ('Create workspace…', self.create),
                             ('Rename workspace…', self.rename), ('Delete workspace…', self.delete_current),
                             ('Reset layout of this workspace (panel sizes)', self.reset_layout),
                             ('Reset ALL workspaces (built-in SIMULATION, toolbars, layouts)', self.reset),
                             ('Customize toolbars…', self.customize_toolbars)):
                self.menu.addAction(text, lambda f=fn: self.main.safe(f))

    def populate_toolbar_menu(self):
        self.toolbar_menu.clear()
        for bar in toolbars(self.main):
            action = self.toolbar_menu.addAction(bar.windowTitle()); action.setCheckable(True); action.setChecked((not bar.isHidden()))
            action.toggled.connect(lambda checked, b=bar: (b.setVisible(checked), self.remember_visibility()))
        self.toolbar_menu.addSeparator()
        lock = self.toolbar_menu.addAction('Allow dragging toolbars (top/bottom only)'); lock.setCheckable(True)
        lock.setChecked(any(b.isMovable() for b in toolbars(self.main)))
        lock.toggled.connect(self.set_movable)

    def set_movable(self, movable):
        for bar in toolbars(self.main):
            bar.setMovable(bool(movable)); bar.setAllowedAreas(Qt.ToolBarArea.TopToolBarArea | Qt.ToolBarArea.BottomToolBarArea)

    def remember_visibility(self):
        responsive = getattr(self.main, 'responsive', None)
        visible = (lambda bar: responsive.toolbar_visible(bar)) if responsive is not None else (lambda bar: not bar.isHidden())
        self.store.set('toolbar_visibility', {b.objectName(): visible(b) for b in toolbars(self.main)})

    # ---------------------------------------------------------------- layout persistence
    def capture_allowed(self):
        """Layout memory records USER arrangements only: never while a program rule has hidden the panels
        (full screen, a page whose rule hides the docks, a workspace being applied, or the low-resolution
        layout policy having folded a toolbar / collapsed a bottom panel)."""
        main = self.main
        if self._applying or not main.isVisible() or getattr(main, 'fullscreen_snapshot', None) is not None:
            return False
        responsive = getattr(main, 'responsive', None)
        if responsive is not None and responsive.blocks_layout_memory():
            return False
        tabs = getattr(main, 'tabs', None)
        if tabs is None:
            return True
        if self.current == 'SIMULATION':
            return tabs.currentIndex() == 2
        if self.current == 'COMPONENT LAB':
            return tabs.currentWidget() is getattr(main, 'components_workspace', None)
        if self.current == 'ANALYSIS':
            return tabs.currentWidget() is getattr(main, 'analysis', None)
        return True

    def eventFilter(self, obj, event):
        if obj is self.main:
            if event.type() == QEvent.Type.Close and self._deferred:
                self.flush_layout()
            return False
        if isinstance(obj, QDockWidget) and event.type() in (QEvent.Type.Resize, QEvent.Type.Hide, QEvent.Type.Show, QEvent.Type.Move):
            if self.capture_allowed():
                self._layout_timer.start()
        return False

    def layout_key(self, name=None):
        return 'layout:' + (name or self.current)

    def presentation_active(self):
        """A live run or a playing replay owns the GUI thread's frame budget."""
        main = self.main
        controller = getattr(main, 'controller', None)
        if controller is not None and getattr(controller, 'state', None) in getattr(controller, 'ACTIVE', ()):
            return True
        replay = getattr(main, 'replay', None)
        return bool(replay is not None and getattr(replay, 'playing', False))

    def remember_layout(self):
        """Persist the current panel layout (QMainWindow state) for the current workspace. During a run the
        captured arrangement is kept in memory (coalesced: newest wins) and written once the presentation is
        idle or the window closes (flush_layout); an unchanged state is never rewritten."""
        if not self.capture_allowed():
            return
        capture = (self.layout_key(), bytes(self.main.saveState().toBase64()).decode('ascii'))
        if self.presentation_active():
            self._deferred = capture
            if not self._idle_timer.isActive():
                self._idle_timer.start()
            return
        self._deferred = None
        self._write_layout(*capture)

    def _write_layout(self, key, state):
        stored = self.store.get(key) or {}
        if stored.get('state') == state and stored.get('version') == DOCK_STATE_VERSION:
            return                                   # same arrangement: no disk write
        self.store.set(key, dict(state=state, version=DOCK_STATE_VERSION))

    def _flush_when_idle(self):
        if not self._deferred:
            self._idle_timer.stop(); return
        if self.presentation_active():
            return
        self._idle_timer.stop()
        self.flush_layout()

    def flush_layout(self):
        """Write a capture deferred during a run (idle or closing): the arrangement the user made then."""
        capture, self._deferred = self._deferred, None
        if capture:
            self._write_layout(*capture)

    def _tell(self, level, text):
        message = getattr(self.main, 'message', None)
        if callable(message):
            message(level, text)

    def state_usable(self, spec, what):
        """True when a stored dock state carries this version's dock arrangement; otherwise says why it is left out."""
        if (spec or {}).get('version') == DOCK_STATE_VERSION:
            return True
        found = (spec or {}).get('version')
        self._tell('WARNING', f"{what}: its saved panel arrangement is from dock layout version {'NONE (unversioned)' if found is None else found}, this program is version {DOCK_STATE_VERSION}; "
                              'it is not restored and the defaults apply.')
        return False

    def restore_layout(self, name=None):
        key = self.layout_key(name)
        spec = self.store.get(key)
        if spec and spec.get('state'):
            if not self.state_usable(spec, f'Workspace {name or self.current}'):
                self.store.set(key, {})
                return False
            return self.main.restoreState(QByteArray.fromBase64(spec['state'].encode('ascii')))
        return False

    def default_sizes(self, name):
        main = self.main; left, right, bottom = DEFAULT_SIZES.get(name, DEFAULT_SIZES['SIMULATION'])
        main.resizeDocks([main.tree_dock, main.inspector_dock], [left, right], Qt.Orientation.Horizontal)
        bottoms = [d for d in (main.engineering_dock, main.catalog_dock) if not d.isHidden()] or [main.engineering_dock]
        main.resizeDocks(bottoms, [bottom]*len(bottoms), Qt.Orientation.Vertical)

    def reset_layout(self, name=None):
        """Reset Workspace Layout: forget the remembered panel layout of this workspace. A built-in workspace returns to its defaults, a custom one to the arrangement
        it was saved with. True when the arrangement was applied; False, with the reason shown, when there is nothing to return to."""
        name = name or self.current
        self.store.set(self.layout_key(name), {})
        done, detail = True, ''
        if name in BUILT_IN:
            self._applying = True
            try:
                self._built_in(name); self.default_sizes(name)
            finally:
                self._applying = False
            detail = 'defaults'
        elif name in self.custom:
            spec = self.custom[name]
            if spec.get('state') and self.state_usable(dict(version=spec.get('version')), f'Workspace {name}'):
                self._applying = True
                try:
                    self._apply_custom(name, remembered=False)
                finally:
                    self._applying = False
                detail = 'the arrangement it was saved with'
            else:
                done, detail = False, 'no usable saved arrangement to return to (use Save workspace to store the current one)'
        else:
            done, detail = False, 'unknown workspace'
        feedback = getattr(getattr(self.main, 'motion', None), 'feedback', None)
        if feedback:
            feedback.show(f'WORKSPACE LAYOUT RESET · {name} · {detail} ✓' if done else f'WORKSPACE LAYOUT NOT RESET · {name} · {detail}', '#65d69a' if done else '#efc56a', 2600)
        if not done:
            self._tell('WARNING', f'Workspace layout of {name} was not reset: {detail}.')
        return done

    # ---------------------------------------------------------------- apply
    def apply(self, name, quiet=False):
        main = self.main
        responsive = getattr(main, 'responsive', None)
        if responsive is not None:
            responsive.forget_folds()
        self._applying = True
        try:
            self._apply(name)
        finally:
            self._applying = False
        self.current = name; self.store.set('current_workspace', name); self.refresh_combo()
        if responsive is not None:
            responsive.schedule()                    # a restored panel layout may change the 3D view height
        feedback = getattr(getattr(main, 'motion', None), 'feedback', None)
        if feedback and not quiet:
            feedback.show(f'WORKSPACE · {name} ✓', '#65d69a', 2200)

    def _apply(self, name):
        main = self.main
        if name in BUILT_IN:
            self._built_in(name)
            self.default_sizes(name)
            self.restore_layout(name)                    # user-adjusted panel sizes of this workspace, if any
            self._built_in_pages(name)
        elif name in self.custom:
            self._apply_custom(name)
        else:
            raise ValueError(f'Unknown workspace: {name}')

    def _apply_custom(self, name, remembered=True):
        main = self.main; spec = self.custom[name]
        self.reorder(spec.get('toolbar_order', []))
        state = spec.get('state')
        if state and self.state_usable(dict(version=spec.get('version')), f'Workspace {name}'):
            main.restoreState(QByteArray.fromBase64(state.encode('ascii')))
        for bar in toolbars(main):
            if bar.objectName() in spec.get('toolbar_visibility', {}):
                bar.setVisible(bool(spec['toolbar_visibility'][bar.objectName()]))
        main.tabs.setCurrentIndex(int(spec.get('tab', 2)))
        if remembered:
            self.restore_layout(name)

    def _built_in_pages(self, name):
        """Visibility rules of the built-in workspace win over a restored dock state (side docks included)."""
        main = self.main
        if name == 'SIMULATION':
            main.catalog_dock.hide(); main.engineering_dock.show()
            main.tree_dock.show(); main.inspector_dock.show()
        elif name == 'COMPONENT LAB':
            main.engineering_dock.hide(); main.catalog_dock.show(); main.catalog_dock.raise_()
            if hasattr(main, 'inspector_dock'):
                main.inspector_dock.show()
        elif name == 'ANALYSIS':
            main.catalog_dock.hide(); main.engineering_dock.show()

    def _built_in(self, name):
        main = self.main
        self.reorder(list(DEFAULT_ORDER))
        for bar in toolbars(main):
            bar.setVisible(True)
        if name == 'SIMULATION':
            main.tabs.setCurrentIndex(2)
            main.catalog_dock.hide(); main.engineering_dock.show(); main.engineering_panel.tabs.setCurrentIndex(0)
        elif name == 'COMPONENT LAB':
            main.tabs.setCurrentWidget(main.components_workspace)
            main.engineering_dock.hide(); main.catalog_dock.show(); main.catalog_dock.raise_()
            if hasattr(main, 'inspector_dock'):
                main.inspector_dock.show()
        elif name == 'ANALYSIS':
            main.tabs.setCurrentWidget(main.analysis)
            main.catalog_dock.hide(); main.engineering_dock.show(); main.engineering_panel.tabs.setCurrentIndex(1)
            self.main.findChild(QToolBar, 'conditionsToolbar').setVisible(False)

    # ---------------------------------------------------------------- custom
    def snapshot(self):
        main = self.main; responsive = getattr(main, 'responsive', None)
        # A toolbar folded / panels collapsed by the low-resolution policy are saved as the user arranged them.
        state = responsive.persistable_state() if responsive is not None else main.saveState()
        visible = (lambda bar: responsive.toolbar_visible(bar)) if responsive is not None else (lambda bar: not bar.isHidden())
        return dict(state=bytes(state.toBase64()).decode('ascii'), version=DOCK_STATE_VERSION, tab=main.tabs.currentIndex(),
                    toolbar_order=[b.objectName() for b in toolbars(main)],
                    toolbar_visibility={b.objectName(): visible(b) for b in toolbars(main)})

    def save_current(self, name=None):
        name = name or self.current
        if name in BUILT_IN:
            name = self._ask_name('Save as custom workspace', f'{name.title()} (custom)')
            if not name:
                return
        self.custom[name] = self.snapshot(); self.store.set('workspaces', self.custom)
        self.current = name; self.store.set('current_workspace', name); self.refresh_combo()
        feedback = getattr(getattr(self.main, 'motion', None), 'feedback', None)
        if feedback:
            feedback.show(f'WORKSPACE · {name} SAVED ✓', '#65d69a', 2400)
        return name

    def create(self, name=None):
        name = name or self._ask_name('Create workspace', 'My workspace')
        if not name:
            return
        if name in self.names():
            raise ValueError('A workspace with this name already exists')
        return self.save_current(name)

    def rename(self, old=None, new=None):
        old = old or self.current
        if old in BUILT_IN:
            raise ValueError('Built-in workspaces cannot be renamed; save a custom copy first')
        new = new or self._ask_name('Rename workspace', old)
        if not new or new == old:
            return
        if new in self.names():
            raise ValueError('A workspace with this name already exists')
        self.custom[new] = self.custom.pop(old); self.store.set('workspaces', self.custom)
        if self.current == old:
            self.current = new; self.store.set('current_workspace', new)
        self.refresh_combo(); return new

    def delete(self, name):
        if name in BUILT_IN:
            raise ValueError('Built-in workspaces cannot be deleted')
        if name in self.custom:
            self.custom.pop(name); self.store.set('workspaces', self.custom)
            self.store.set(self.layout_key(name), {})
            if self.current == name:
                self.current = 'SIMULATION'; self.store.set('current_workspace', self.current)
            self.refresh_combo()
            return True
        return False

    def delete_current(self, name=None, confirm=True):
        """Delete workspace… (menu / toolbar): custom workspaces only, after an explicit confirmation."""
        name = name or self.current
        if name in BUILT_IN:
            raise ValueError('Built-in workspaces cannot be deleted; select a custom workspace first')
        if name not in self.custom:
            raise ValueError(f'Unknown workspace: {name}')
        if confirm and QMessageBox.question(self.main, 'Delete workspace', f'Delete the custom workspace "{name}"? Its saved panel/toolbar arrangement is removed.',
                                            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel) != QMessageBox.StandardButton.Yes:
            return False
        switched = self.current == name
        self.delete(name)
        if switched:
            self.apply('SIMULATION', quiet=True)
        feedback = getattr(getattr(self.main, 'motion', None), 'feedback', None)
        if feedback:
            feedback.show(f'WORKSPACE · {name} DELETED', '#efc56a', 2400)
        return True

    def reset(self):
        """Safe default: built-in SIMULATION, all toolbars visible and fixed, default order, default panel layout."""
        self.set_movable(False)
        names = [*BUILT_IN, *sorted(self.custom)]
        for name in names:
            self.store.set(self.layout_key(name), {})       # every workspace, custom ones included; a custom workspace keeps the arrangement it was saved with
        self.apply('SIMULATION')
        self.store.set('toolbar_visibility', {})
        return names

    def _ask_name(self, title, default):
        name, ok = QInputDialog.getText(self.main, title, 'Workspace name:', text=default)
        name = name.strip() if ok else ''
        return name or None

    # ---------------------------------------------------------------- toolbar order
    def reorder(self, order):
        """Re-insert toolbars in the given order, one per row (controlled layout)."""
        main = self.main; bars = toolbars(main)
        by_name = {b.objectName(): b for b in bars}
        sequence = [by_name[n] for n in order if n in by_name] + [b for b in bars if b.objectName() not in order]
        if getattr(self, '_laid_out', None) == [b.objectName() for b in sequence]:
            return
        self._laid_out = [b.objectName() for b in sequence]
        visible = {b.objectName(): (not b.isHidden()) for b in sequence}
        for bar in sequence:
            main.removeToolBar(bar)
        hidden = main.findChild(QToolBar, 'visualToolsToolbar')
        if hidden is not None:
            main.removeToolBar(hidden)
        previous = None
        for i, bar in enumerate(sequence):
            # Compact bars (Quick Access, Workspace) share one row; the others get their own row.
            if i and not (bar.objectName() in COMPACT and previous in COMPACT):
                main.addToolBarBreak(Qt.ToolBarArea.TopToolBarArea)
            main.addToolBar(Qt.ToolBarArea.TopToolBarArea, bar); bar.setVisible(visible.get(bar.objectName(), True))
            previous = bar.objectName()
        if hidden is not None:
            main.addToolBarBreak(Qt.ToolBarArea.TopToolBarArea); main.addToolBar(Qt.ToolBarArea.TopToolBarArea, hidden); hidden.hide()
        self.store.set('toolbar_order', [b.objectName() for b in sequence])

    def customize_toolbars(self):
        ToolbarDialog(self).exec()

    def restore_on_start(self):
        order = self.store.get('toolbar_order', [])
        if order:
            self.reorder(order)
        visibility = self.store.get('toolbar_visibility', {}) or {}
        for bar in toolbars(self.main):
            if bar.objectName() in visibility:
                bar.setVisible(bool(visibility[bar.objectName()]))
        if self.current in self.custom:
            self.apply(self.current, quiet=True)


class ToolbarDialog(QDialog):
    def __init__(self, manager):
        super().__init__(manager.main); self.manager = manager; self.setWindowTitle('Customize toolbars')
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel('Show / hide and order the toolbars (one row each). Floating toolbars are not offered.'))
        body = QHBoxLayout(); layout.addLayout(body)
        self.list = QListWidget(); self.list.setObjectName('toolbarList'); body.addWidget(self.list, 1)
        side = QVBoxLayout(); body.addLayout(side)
        for text, fn, name in (('Move up', lambda: self.move(-1), 'toolbarUp'), ('Move down', lambda: self.move(1), 'toolbarDown')):
            b = QPushButton(text); b.setObjectName(name); b.clicked.connect(fn); side.addWidget(b)
        side.addStretch(1)
        for bar in toolbars(manager.main):
            item = QListWidgetItem(bar.windowTitle()); item.setData(Qt.ItemDataRole.UserRole, bar.objectName())
            item.setFlags(item.flags() | Qt.ItemFlag.ItemIsUserCheckable)
            item.setCheckState(Qt.CheckState.Checked if (not bar.isHidden()) else Qt.CheckState.Unchecked)
            self.list.addItem(item)
        box = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        box.accepted.connect(self.apply); box.rejected.connect(self.reject); layout.addWidget(box)
        self.resize(460, 340)

    def move(self, delta):
        row = self.list.currentRow()
        if row < 0:
            return
        target = max(0, min(self.list.count() - 1, row + delta)); item = self.list.takeItem(row)
        self.list.insertItem(target, item); self.list.setCurrentRow(target)

    def apply(self):
        order = [self.list.item(i).data(Qt.ItemDataRole.UserRole) for i in range(self.list.count())]
        self.manager.reorder(order)
        for i in range(self.list.count()):
            item = self.list.item(i); bar = self.manager.main.findChild(QToolBar, item.data(Qt.ItemDataRole.UserRole))
            if bar is not None:
                bar.setVisible(item.checkState() == Qt.CheckState.Checked)
        self.manager.remember_visibility(); self.accept()


def configure(main):
    store = SettingsStore(); main.settings_store = store
    manager = WorkspaceManager(main, store); main.workspaces = manager
    return store, manager

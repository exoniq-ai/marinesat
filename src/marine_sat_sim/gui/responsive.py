"""Low-resolution layout policy for the 3D workspace. PRESENTATION ONLY.

At small windows the 3D page stacked a wrapping tools row, the installation / service row, an info line and
the viewport (measured 1366x768: page 375 px -> viewport 170 px; 1100x650: viewport 83 px). ResponsiveLayout
measures the viewport height after every window resize (and tab / workspace change) and applies the levels
below, one at a time, until the viewport reaches VIEWPORT_TARGET_PX; it drops them again (highest first) when
the measured gain of a level is no longer needed (+ HYSTERESIS_PX). Nothing is hidden permanently: every control
stays one click away (the '⋯' button, the Display menu, a tab click) and in the command search (Ctrl+K).

  L1  installation / service row folded unless a service mode or an installation is active; its status is
      merged with the info line into ONE elided line (full text in the tooltip); the service-mode selector,
      'Target / tracking view' and 'Reset view' are in the '⋯' menu (and Ctrl+K service.* / camera.*).
      G-006: the Quick Access / Workspace toolbar row is folded too: it only repeats Run / Pause / Stop (run
      toolbar) and the workspace selector (View > Workspace); View > Toolbars, Ctrl+K and the '⋯' menu
      ('Show Quick Access / Workspace toolbars') re-show it, and a user re-show is respected
  L2  compact page margins / spacing
  L3  secondary 3D tools (Labels, Overlays, visual draft, Full screen, Capture) only in the '⋯' menu
      (same handlers: the menu drives the original widgets)
  L4  sea / wind / heading toolbar folded behind a 'Conditions' button in the tools row (Ctrl+K sea.* / wind.*
      re-shows it; a user re-show is respected)
  L5  bottom panels collapsed to their header; clicking the header or a panel tab expands them again
      (never persisted while collapsed: workspace layout memory is blocked, saves use the pre-collapse state)

A bottom panel the OPERATOR opens (tab, menu, 'NEXT' button) in a small window first lets the levels it may use
apply (L1-L4; L5 would fold it again) and then, if the 3D view is still below target, gives up height down to its
own floor (BOTTOM_PANEL_FLOOR_PX; its content scrolls), the rule a window resize already applied (G-006). After a
window resize or such a request, an open bottom panel squeezed below OPERATOR_PANEL_PX gets back what the 3D view has
above target + HYSTERESIS_PX. A panel the operator drags is left as dragged until the next window resize / panel request.
At large windows (viewport >= target, e.g. 1540x960, 1920x1080) the level stays 0 and nothing changes.
All numbers in this module are presentation-only layout constants; none feeds the solver, data or exports.
"""
from __future__ import annotations

from PySide6.QtCore import QEvent, QObject, Qt, QTimer
from PySide6.QtWidgets import QDockWidget, QInputDialog, QLabel, QMenu, QSizePolicy, QTabBar, QToolBar, QToolButton

# ---------------------------------------------------------------- presentation-only constants
VIEWPORT_TARGET_PX = 300      # 3D view height the policy works towards (== MainWindow.VIEWPORT_MIN_HEIGHT)
HYSTERESIS_PX = 24            # a level is dropped only if the view keeps target + this after losing its gain
BOTTOM_PANEL_FLOOR_PX = 120   # existing guard: bottom panels never shrink below this by window resize
SETTLE_MS = 40                # wait for the dock / box layouts to settle before measuring
LINE_REFRESH_MS = 250         # merged info line follows its sources at <= 4 Hz
COMPACT_MARGIN_PX = 3
COMPACT_SPACING_PX = 3
MAX_LEVEL = 5
CENTRAL_MIN_PX = 360          # = the minimum height MainWindow gives the central tab widget (main.py: tabs.setMinimumSize(420, 360))
CENTRAL_FLOOR_PX = 180        # lowest minimum the tab widget gets while bottom panels are open in a small window
OPERATOR_PANEL_PX = 180       # height an operator-opened bottom panel grows back to while the 3D view keeps target + hysteresis
                              # (= workspace.DEFAULT_SIZES['SIMULATION'] bottom height)
COMPACT_TOOLBARS = ('quickAccessToolbar', 'workspaceToolbar')     # the row L1 folds (duplicates of the run toolbar / View > Workspace)
LEVELS = {1: 'installation / service row folded · status merged into the info line · Quick Access / Workspace row folded',
          2: 'compact page margins',
          3: 'secondary 3D tools in the ⋯ menu',
          4: 'sea / wind / heading toolbar folded (Conditions button)',
          5: 'bottom panels collapsed to their header'}


def bottom_panels(main):
    """Visible bottom-area engineering panels (results / drive design / component catalog)."""
    docks = (getattr(main, 'engineering_dock', None), getattr(main, 'catalog_dock', None), getattr(main, 'drive_dock', None))
    return [d for d in docks if d is not None and d.isVisible() and main.dockWidgetArea(d) == Qt.DockWidgetArea.BottomDockWidgetArea]


def shrink_bottom_panels(main, target=VIEWPORT_TARGET_PX):
    """The former MainWindow._protect_viewport_height rule (unchanged): when the 3D view is below target,
    the bottom panels give up height down to their own minimum. Returns True when it resized them."""
    view = getattr(main, 'viewport', None)
    if view is None or not view.isVisible() or main.isFullScreen():
        return False
    deficit = target - view.height()
    if deficit <= 0:
        return False
    bottoms = bottom_panels(main)
    if not bottoms:
        return False
    current = max(d.height() for d in bottoms); floor = max(d.minimumSizeHint().height() for d in bottoms)
    goal = max(floor, BOTTOM_PANEL_FLOOR_PX, current - deficit)
    if goal < current:
        main.resizeDocks(bottoms, [goal]*len(bottoms), Qt.Orientation.Vertical)
        return True
    return False


def grow_bottom_panels(main, view_height, target=VIEWPORT_TARGET_PX):
    """G-006: an operator-opened bottom panel squeezed to its minimum gets height back, up to OPERATOR_PANEL_PX, from what the
    3D view has above target + HYSTERESIS_PX. Returns True when it resized them."""
    room = view_height - (target + HYSTERESIS_PX)
    bottoms = bottom_panels(main)
    if room <= 0 or not bottoms or any(d.widget() is None or not d.widget().isVisible() for d in bottoms):
        return False
    current = max(d.height() for d in bottoms)
    goal = min(OPERATOR_PANEL_PX, current + room)
    if goal > current + 2:
        # one dock of the (tabified) bottom group: the raised one. resizeDocks sizes the dock-area item, which for a tab
        # group includes its tab bar (measured: 30 px at 1366x768), so that height is added to reach `goal` for the dock.
        shown = next((d for d in bottoms if not d.visibleRegion().isEmpty()), bottoms[0])
        tabs = [b for b in main.findChildren(QTabBar) if b.parent() is main and b.isVisible() and main.tabifiedDockWidgets(shown)
                and b.geometry().top() >= shown.geometry().bottom() - 2]
        main.resizeDocks([shown], [goal + (min(b.height() for b in tabs) if tabs else 0)], Qt.Orientation.Vertical)
        return True
    return False


def fit_central(main):
    """The central tab widget keeps CENTRAL_MIN_PX (MainWindow.tabs.setMinimumSize) so the 3D view keeps its height, but never more than leaves the open
    bottom panels their own minimum: above that QMainWindow lays the tab widget over them (1100x650 with DRIVE DESIGN open: the buttons were covered).
    Collapsed panels and large windows leave the full minimum. Returns the minimum set, None when it cannot be measured (not shown yet)."""
    tabs, status = main.tabs, main.statusBar()
    if not main.isVisible() or not tabs.isVisible():
        return None
    top = tabs.mapTo(main, tabs.rect().topLeft()).y()
    limit = status.y() if status.isVisible() else main.height()
    bars = sum(b.height() for b in main.findChildren(QTabBar) if b.parent() is main and b.isVisible())
    need = max((d.minimumSizeHint().height() for d in bottom_panels(main)), default=0)
    minimum = max(CENTRAL_FLOOR_PX, min(CENTRAL_MIN_PX, limit - top - bars - need))
    if tabs.minimumHeight() != minimum:
        tabs.setMinimumHeight(minimum)
    return minimum


class ResponsiveLayout(QObject):
    def __init__(self, main):
        super().__init__(main); self.main = main
        self.page = main.scene_page; self.box = self.page.layout(); self.tools = main.scene_tools
        self.info = main.unreal_target_label; self.install = getattr(main, 'installation', None)
        self.secondary = [w for w in (getattr(main, 'scene_labels', None), getattr(main, 'overlays', None), getattr(main, 'draft', None),
                                      getattr(main, 'scene_fullscreen', None), getattr(main, 'scene_capture', None)) if w is not None]
        m = self.box.contentsMargins(); self._margins = (m.left(), m.top(), m.right(), m.bottom()); self._spacing = self.box.spacing()
        self.level = 0; self.gains = {}; self.history = []
        self._pending = None; self._direction = None; self._new_session = True; self._resize_session = True; self._busy = False
        self._folded_conditions = False; self.user_conditions = False
        self._folded_compact = []; self.user_compact = False      # toolbars of COMPACT_TOOLBARS this policy hid (never one the user hid)
        self._panel_session = False                                # an operator-opened bottom panel is being fitted
        self._settled = False
        self._collapsed = []; self._pre_collapse_state = None; self.user_expanded = False
        # '⋯' overflow button (same handlers as the widgets it stands for)
        self.more = QToolButton(); self.more.setObjectName('sceneMoreTools'); self.more.setText('⋯')
        self.more.setToolTip('More 3D tools: Labels, Overlays, visual draft, Full screen, Capture, service view, reset view')
        self.more.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        self.menu = QMenu(self.more); self.more.setMenu(self.menu); self.menu.aboutToShow.connect(self._populate)
        self.more.hide(); self.tools.addWidget(self.more)
        self.conditions_button = QToolButton(); self.conditions_button.setObjectName('showConditions')
        self.conditions_button.setText('Conditions ▾'); self.conditions_button.setToolTip('Show the sea / wind / heading toolbar')
        self.conditions_button.clicked.connect(self.show_conditions); self.conditions_button.hide(); self.tools.addWidget(self.conditions_button)
        # merged single info line (L1+)
        self.line = QLabel(); self.line.setObjectName('sceneInfoLine')
        self.line.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed); self.line.hide()
        self.box.insertWidget(self.box.indexOf(self.info) + 1, self.line)
        self.line.installEventFilter(self)
        self._line_full = None
        self.line_timer = QTimer(self); self.line_timer.setInterval(LINE_REFRESH_MS); self.line_timer.timeout.connect(self.refresh_line)
        self.timer = QTimer(self); self.timer.setSingleShot(True); self.timer.setInterval(SETTLE_MS); self.timer.timeout.connect(self._tick)
        main.tabs.currentChanged.connect(lambda _i: self.schedule('tab'))
        for dock in (getattr(main, 'engineering_dock', None), getattr(main, 'catalog_dock', None), getattr(main, 'drive_dock', None)):
            if dock is not None:
                dock.installEventFilter(self)

    # ---------------------------------------------------------------- public
    def schedule(self, reason='resize'):
        """Coalesced re-evaluation after the layouts settle. A window resize starts a new decision session."""
        if reason == 'resize':
            self.user_expanded = False
            if self._folded_conditions is False:
                self.user_conditions = False
            if not self._folded_compact:
                self.user_compact = False
        elif reason == 'panel':
            self._panel_session = True
        self._new_session = True                # direction is re-decided once a pending measurement is taken
        if reason == 'resize' or not self._resize_session:
            self._resize_session = reason == 'resize'
        self.timer.start()

    def blocks_layout_memory(self):
        """Workspace layout memory must not record a program-folded toolbar or collapsed bottom panels."""
        return bool(self._folded_conditions or self._collapsed or self._folded_compact)

    def persistable_state(self):
        """QMainWindow state to persist: never the program-folded toolbar or the collapsed bottom panels
        (pre-collapse state while collapsed; the folded conditions toolbar counted as visible)."""
        if self._collapsed and self._pre_collapse_state is not None:
            return self._pre_collapse_state
        return self._unfolded_state()

    def toolbar_visible(self, bar):
        """Visibility to persist for a toolbar (a program-folded toolbar counts as visible)."""
        return (not bar.isHidden()) or (self._folded_conditions and bar is self._conditions()) or bar in self._folded_compact

    def _unfolded_state(self):
        toolbar = self._conditions(); refold = bool(self._folded_conditions and toolbar is not None)
        compact = [b for b in self._folded_compact if _alive(b)]
        self._busy = True
        try:
            if refold:
                toolbar.setVisible(True)
            for bar in compact:
                bar.setVisible(True)
            return self.main.saveState()
        finally:
            if refold:
                toolbar.setVisible(False)
            for bar in compact:
                bar.setVisible(False)
            self._busy = False

    def sync(self):
        """Installation / service mode changed: re-apply the row rule now, re-measure later."""
        self._apply(self.level); self.schedule('installation')

    def forget_folds(self):
        """A workspace is about to be applied: it decides toolbar visibility and panel sizes itself; the policy
        re-applies its folds afterwards (schedule) only where still needed."""
        self._folded_conditions = False; self.conditions_button.hide()
        self._folded_compact = []
        self._expand()

    def expand(self):
        """Operator asked for a bottom panel: show collapsed panels (until the next window resize) and fit the opened panel."""
        self._expand(user=True)
        self.schedule('panel')

    def show_conditions(self):
        self.user_conditions = True
        self._set_conditions_folded(False); self.schedule('panel')      # an open bottom panel may give the row's height back (G-006)

    def show_compact(self):
        """'⋯' menu: the operator wants the Quick Access / Workspace row back (kept until the next window resize)."""
        self.user_compact = True
        self._set_compact_folded(False); self.schedule('panel')

    # ---------------------------------------------------------------- decision
    def _measurable(self):
        main = self.main; view = getattr(main, 'viewport', None)
        if view is None or main.isFullScreen() or getattr(main, 'fullscreen_snapshot', None) is not None:
            return False
        return main.tabs.currentWidget() is self.page and view.isVisible()

    def _max_level(self):
        # L5 folds the bottom panels: never while the operator works with one (opened it, or re-laid the page out: G-006)
        return MAX_LEVEL - (1 if self.user_expanded or self._panel_session else 0)

    def _tick(self):
        try:
            self._evaluate()
        except Exception:
            self._pending = None   # presentation convenience only; never interrupt a resize
        if self._pending is None:
            self._resize_session = False         # session finished
            self._panel_session = False
            if self._measurable():
                self._settled = True             # start-up layout done: later dock Show events are operator / page actions

    def _evaluate(self):
        if not self._measurable():
            self._pending = None; return
        h = self.main.viewport.height()
        pending = self._pending; self._pending = None
        if pending is not None:
            kind, level, before = pending
            if kind == 'up':
                self.gains[level] = h - before
            elif kind == 'down' and h < VIEWPORT_TARGET_PX:
                self.gains[level] = before - h                 # measured cost of dropping it: put it back, stop
                self._set_level(level); self._direction = 'stop'; return
        if self._new_session:
            self._new_session = False; self._direction = None
        self._apply(self.level)                                # re-assert (a workspace apply may have undone a fold)
        fit_central(self.main)
        for bar in self.main.findChildren(QTabBar):            # dock tab bars are created lazily: a tab click is an operator panel request
            if bar.parent() is self.main:
                bar.installEventFilter(self)
        if ((self._panel_session or self._resize_session) and (pending is None or pending[0] == 'shrink') and not self._collapsed
                and grow_bottom_panels(self.main, h)):
            self._pending = ('grow', 0, h); self.timer.start(); return       # an open panel gets back what the 3D view can spare
        if self._direction in (None, 'up') and h < VIEWPORT_TARGET_PX:
            # the former window-resize rule first (bottom panels to their minimum); never on tab / workspace changes.
            # A panel the operator opened (G-006): only once the levels it may use are applied, once per session.
            fit_panel = (self._panel_session and self.level >= self._max_level() and (pending is None or pending[0] != 'shrink'))
            if ((pending is None and self._resize_session) or fit_panel) and shrink_bottom_panels(self.main):
                self._direction = 'up'; self._pending = ('shrink', 0, h); self.timer.start(); return
            if self.level < self._max_level():
                self._direction = 'up'; self._pending = ('up', self.level + 1, h)
                self._set_level(self.level + 1); self.timer.start(); return
            return
        if self._direction in (None, 'down') and self.level > 0:
            gain = max(0, self.gains.get(self.level, 0))
            if h - gain >= VIEWPORT_TARGET_PX + HYSTERESIS_PX:
                self._direction = 'down'; self._pending = ('down', self.level, h)
                self._set_level(self.level - 1); self.timer.start()

    def _set_level(self, level):
        level = max(0, min(MAX_LEVEL, int(level)))
        if level != self.level:
            self.history.append((self.level, level))
            self.history = self.history[-40:]
        self.level = level; self._apply(level)

    # ---------------------------------------------------------------- levels
    def _row_needed(self):
        install = self.install
        return install is not None and (install.active or install.mode.currentText() != 'NORMAL')

    def _apply(self, level):
        if self._busy:
            return
        self._busy = True
        try:
            install = self.install
            row_folded = level >= 1 and not self._row_needed()
            if install is not None:
                install.panel.setVisible(not row_folded)
                install.status.setVisible(level < 1)
            merged = level >= 1
            self.info.setVisible(not merged); self.line.setVisible(merged)
            if merged:
                self.refresh_line()
                if not self.line_timer.isActive():
                    self.line_timer.start()
            else:
                self.line_timer.stop()
            if level >= 2:
                self.box.setContentsMargins(COMPACT_MARGIN_PX, COMPACT_MARGIN_PX, COMPACT_MARGIN_PX, COMPACT_MARGIN_PX)
                self.box.setSpacing(COMPACT_SPACING_PX)
            else:
                self.box.setContentsMargins(*self._margins); self.box.setSpacing(self._spacing)
            for widget in self.secondary:
                widget.setVisible(level < 3)
            self.more.setVisible(level >= 1)
            self._set_compact_folded(level >= 1 and not self.user_compact)
            self._set_conditions_folded(level >= 4 and not self.user_conditions)
            if level >= 5:
                self._collapse()
            else:
                self._expand()
        finally:
            self._busy = False

    def _conditions(self):
        conditions = getattr(getattr(self.main, 'motion', None), 'conditions', None)
        return getattr(conditions, 'toolbar', None)

    def _set_conditions_folded(self, fold):
        toolbar = self._conditions()
        if toolbar is None:
            return
        if self._folded_conditions and toolbar.isVisible():
            self.user_conditions = True; self._folded_conditions = False      # re-shown by the user (Ctrl+K / Toolbars)
            fold = False
        if fold and not self._folded_conditions:
            if toolbar.isVisible():
                toolbar.hide(); self._folded_conditions = True
        elif not fold and self._folded_conditions:
            self._folded_conditions = False
            workspace = getattr(getattr(self.main, 'workspaces', None), 'current', '')
            if workspace != 'ANALYSIS':                                      # ANALYSIS hides it by its own rule
                toolbar.show()
        self.conditions_button.setVisible(self._folded_conditions)

    def _compact_bars(self):
        return [b for b in (self.main.findChild(QToolBar, name) for name in COMPACT_TOOLBARS) if b is not None]

    def _set_compact_folded(self, fold):
        """Fold / unfold the Quick Access / Workspace row. Only bars that are shown are folded, and only those come back."""
        self._folded_compact = [b for b in self._folded_compact if _alive(b)]
        if self._folded_compact and any(not b.isHidden() for b in self._folded_compact):
            self.user_compact = True; fold = False                          # re-shown by the user (View > Toolbars, Toolbars…)
            folded, self._folded_compact = self._folded_compact, []
            for bar in folded:
                bar.setVisible(True)
            return
        if fold and not self._folded_compact:
            shown = [b for b in self._compact_bars() if not b.isHidden()]
            for bar in shown:
                bar.hide()
            self._folded_compact = shown
        elif not fold and self._folded_compact:
            folded, self._folded_compact = self._folded_compact, []
            for bar in folded:
                bar.show()

    def _collapse(self):
        if self._collapsed:
            return
        docks = bottom_panels(self.main)
        if not docks:
            return
        self._pre_collapse_state = self._unfolded_state()
        for dock in docks:
            widget = dock.widget()
            if widget is None or not widget.isVisible():
                continue
            self._collapsed.append((dock, widget, dock.minimumHeight(), dock.height()))
            dock.setMinimumHeight(0); widget.hide()
            dock.setToolTip('Collapsed to give the 3D view room · click the title or its tab to expand')
        if self._collapsed:
            docks = [d for d, *_ in self._collapsed]
            self.main.resizeDocks(docks, [max(1, d.minimumSizeHint().height()) for d in docks], Qt.Orientation.Vertical)
            for bar in self.main.findChildren(QTabBar):
                if bar.parent() is self.main:
                    bar.installEventFilter(self)
            fit_central(self.main)

    def _expand(self, user=False):
        if not self._collapsed:
            return
        collapsed, self._collapsed = self._collapsed, []
        for dock, widget, minimum, _height in collapsed:
            try:
                widget.show(); dock.setMinimumHeight(minimum); dock.setToolTip('')
            except RuntimeError:
                pass
        alive = [(d, h) for d, _w, _m, h in collapsed if _alive(d)]
        if alive:
            self.main.resizeDocks([d for d, _ in alive], [h for _, h in alive], Qt.Orientation.Vertical)
        fit_central(self.main)
        self._pre_collapse_state = None
        if user:
            self.user_expanded = True
            if self.level >= 5:
                self.level = 4; self.history.append((5, 4))

    def eventFilter(self, obj, event):
        kind = event.type()
        if obj is self.line:
            if kind == QEvent.Type.Resize and self.line.isVisible():
                self._elide()
            return False
        if self._collapsed and not self._busy:
            clicked = kind in (QEvent.Type.MouseButtonPress, QEvent.Type.MouseButtonDblClick)
            if (isinstance(obj, QDockWidget) and clicked) or (isinstance(obj, QTabBar) and clicked):
                self._expand(user=True); self.schedule('panel')
            elif isinstance(obj, QDockWidget) and kind == QEvent.Type.Show:
                # shown by a page / workspace rule: expand now, the next evaluation may collapse again;
                # shown by the operator (menu, tab): stays expanded until the next window resize
                program = bool(getattr(getattr(self.main, 'workspaces', None), '_applying', False))
                self._expand(user=not program)
                if not program:
                    self.schedule('panel')
        elif not self._busy and isinstance(obj, QTabBar) and kind == QEvent.Type.MouseButtonPress:
            # a bottom-panel tab clicked while nothing is collapsed: the operator works with that panel (G-006)
            self.user_expanded = True; self.schedule('panel')
        elif isinstance(obj, QDockWidget) and kind == QEvent.Type.Show and not self._busy and self._settled:
            # a bottom panel shown by the operator while nothing is collapsed (View menu, 'NEXT'): fit it (G-006)
            if not getattr(getattr(self.main, 'workspaces', None), '_applying', False):
                self.schedule('panel')
        return False

    # ---------------------------------------------------------------- merged info line
    def line_text(self):
        parts = [self.info.text().strip()]
        install = self.install
        if install is not None:
            status = install.status.text().strip()
            if status:
                parts.append(status)
        return [p for p in parts if p]

    def refresh_line(self):
        parts = self.line_text()
        full = '   |   '.join(parts)
        if full != self._line_full:
            self._line_full = full; self.line.setToolTip('\n'.join(parts)); self._elide()

    def _elide(self):
        width = max(40, self.line.width())
        self.line.setText(self.line.fontMetrics().elidedText(self._line_full or '', Qt.TextElideMode.ElideRight, width))

    # ---------------------------------------------------------------- '⋯' menu
    def _populate(self):
        main = self.main; menu = self.menu; menu.clear(); install = self.install
        labels = getattr(main, 'scene_labels', None)
        if labels is not None:
            a = menu.addAction('Labels'); a.setCheckable(True); a.setChecked(labels.isChecked()); a.toggled.connect(labels.setChecked)
        overlays = getattr(main, 'overlays', None)
        if overlays is not None:
            a = menu.addAction('Overlays (LOS / boresight)'); a.setCheckable(True); a.setChecked(overlays.isChecked()); a.toggled.connect(overlays.setChecked)
        draft = getattr(main, 'draft', None)
        if draft is not None:
            menu.addAction(f'Visual draft offset… ({draft.value():.2f} m, visual only)', lambda _c=False: self._edit_draft())
        for attr, text in (('scene_fullscreen', 'Full screen'), ('scene_capture', 'Capture')):
            button = getattr(main, attr, None)
            if button is not None:
                menu.addAction(text, lambda _c=False, b=button: b.click())
        if install is not None:
            menu.addSeparator()
            service = menu.addMenu('Service view')
            for mode in ('NORMAL', 'SERVICE', 'EXPLODED'):
                a = service.addAction(mode); a.setCheckable(True); a.setChecked(install.mode.currentText() == mode)
                a.setEnabled(not install.active); a.triggered.connect(lambda _c=False, m=mode: install.mode.setCurrentText(m))
            menu.addAction('Target / tracking view', lambda _c=False: main.camera.setCurrentText('TRACKING'))
            reset = menu.addAction('Reset view', lambda _c=False: main.safe(install.reset_view)); reset.setEnabled(not install.active)
            if not install.panel.isVisible():
                menu.addAction('Show installation / service controls', lambda _c=False: self._show_row())
        if self._folded_compact:
            menu.addSeparator()
            menu.addAction('Show Quick Access / Workspace toolbars', lambda _c=False: self.show_compact())

    def _edit_draft(self):
        draft = self.main.draft
        value, ok = QInputDialog.getDouble(self.main, 'Visual draft offset', 'Visual waterline offset [m] (presentation only; no hydrodynamics):',
                                           draft.value(), draft.minimum(), draft.maximum(), draft.decimals())
        if ok:
            draft.setValue(value)

    def _show_row(self):
        if self.install is not None:
            self.install.panel.show(); self.install.status.show()


def _alive(widget):
    try:
        widget.objectName(); return True
    except RuntimeError:
        return False


def configure(main):
    main.responsive = ResponsiveLayout(main)
    main.responsive.schedule('resize')
    return main.responsive

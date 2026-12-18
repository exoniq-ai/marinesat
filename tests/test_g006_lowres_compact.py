"""G-006 low-resolution layout (presentation only), on the responsive page of tests/test_phase2_pacing_layout.py.

L1 also folds the Quick Access / Workspace toolbar row (its commands stay in the run toolbar, View > Workspace / Toolbars, Ctrl+K;
the '⋯' menu re-shows it); a folded row is persisted as the user arranged it. A bottom panel the operator opens in a small window
gives up height (down to its floor) once the levels it may use are applied, so the 3D view keeps its target height."""
import pytest


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _host(qt):
    from PySide6.QtWidgets import QPushButton, QToolBar
    from test_phase2_pacing_layout import _scene_host
    host = _scene_host(qt)
    ws = QToolBar('Workspace', host); ws.setObjectName('workspaceToolbar'); ws.addWidget(QPushButton('SIMULATION')); host.addToolBar(ws)
    return host


def _bars(host):
    from PySide6.QtWidgets import QToolBar
    return host.findChild(QToolBar, 'quickAccessToolbar'), host.findChild(QToolBar, 'workspaceToolbar')


def _stop(qt, r):
    r.timer.stop(); r._pending = None; qt.processEvents()


def test_level_one_folds_the_compact_toolbar_row_and_persists_it_as_arranged(qt):
    from test_phase2_pacing_layout import _settle
    host = _host(qt); host.show(); _settle(qt, host, (1540, 960)); r = host.responsive; _stop(qt, r)
    qa, ws = _bars(host)
    assert r.level == 0 and not qa.isHidden() and not ws.isHidden() and not r.blocks_layout_memory()
    r._set_level(1); qt.processEvents()
    assert qa.isHidden() and ws.isHidden() and r.blocks_layout_memory()
    assert r.toolbar_visible(qa) and r.toolbar_visible(ws)            # saved as the user arranged them, not as folded
    assert r.persistable_state() is not None and qa.isHidden()       # saving does not unfold the live layout
    r._populate()
    show = next(a for a in r.menu.actions() if a.text().startswith('Show Quick Access'))
    show.trigger(); qt.processEvents()
    assert not qa.isHidden() and not ws.isHidden() and r.user_compact and not r._folded_compact
    r._set_level(2); qt.processEvents()
    assert not qa.isHidden(), 'a row the user re-showed stays until the next window resize'
    r.schedule('resize'); _stop(qt, r)
    assert not r.user_compact
    r._set_level(0); qt.processEvents()
    assert not qa.isHidden() and not ws.isHidden()
    host.close()


def test_a_row_the_user_hid_stays_hidden_after_the_fold_is_dropped(qt):
    from test_phase2_pacing_layout import _settle
    host = _host(qt); host.show(); _settle(qt, host, (1540, 960)); r = host.responsive; _stop(qt, r)
    qa, ws = _bars(host)
    ws.hide()
    r._set_level(1); qt.processEvents()
    assert qa.isHidden() and r._folded_compact == [qa] and not r.toolbar_visible(ws)
    r._set_level(0); qt.processEvents()
    assert not qa.isHidden() and ws.isHidden()
    host.close()


def test_toolbar_reshown_by_the_user_is_respected(qt):
    from test_phase2_pacing_layout import _settle
    host = _host(qt); host.show(); _settle(qt, host, (1540, 960)); r = host.responsive; _stop(qt, r)
    qa, _ws = _bars(host)
    r._set_level(1); qt.processEvents()
    qa.setVisible(True)                                              # View > Toolbars / Toolbars… by the user
    r._apply(r.level); qt.processEvents()
    assert not qa.isHidden() and r.user_compact
    host.close()


def test_workspace_apply_forgets_the_fold(qt):
    from test_phase2_pacing_layout import _settle
    host = _host(qt); host.show(); _settle(qt, host, (1540, 960)); r = host.responsive; _stop(qt, r)
    qa, ws = _bars(host)
    r._set_level(1); qt.processEvents()
    assert r._folded_compact
    r.forget_folds()                                                 # the workspace decides toolbar visibility itself
    assert not r._folded_compact and r.toolbar_visible(qa) == (not qa.isHidden())
    host.close()


def test_operator_opened_bottom_panel_gives_up_height_in_a_small_window(qt):
    from PySide6.QtCore import Qt
    from test_phase2_pacing_layout import _settle
    from marine_sat_sim.gui.responsive import VIEWPORT_TARGET_PX, BOTTOM_PANEL_FLOOR_PX, MAX_LEVEL
    host = _host(qt); host.show(); _settle(qt, host, (1540, 960))
    _settle(qt, host, (1100, 650)); r = host.responsive
    if host.height() > 700:
        pytest.skip(f'offscreen platform could not give 1100x650: {host.width()}x{host.height()}')
    if not r._collapsed:
        r._set_level(MAX_LEVEL); qt.processEvents()
    dock = host.engineering_dock
    r.expand(); qt.processEvents()                                   # the operator opens the panel (tab / menu)
    assert not r._collapsed and r.user_expanded
    host.resizeDocks([dock], [420], Qt.Orientation.Vertical)         # a tall panel squeezes the 3D view
    r.expand()                                                       # opened again by the operator
    for _ in range(40):
        from test_phase2_pacing_layout import _wait
        _wait(qt, 60)
        if r._pending is None and not r.timer.isActive():
            break
    assert r.level <= MAX_LEVEL - 1
    floor = max(BOTTOM_PANEL_FLOOR_PX, dock.minimumSizeHint().height())
    assert host.viewport.height() >= VIEWPORT_TARGET_PX or dock.height() <= floor + 2, (host.viewport.height(), dock.height(), r.level, r.history)
    host.close()


def test_bottom_tab_click_marks_operator_panel_and_never_collapses_it(qt):
    from PySide6.QtCore import QEvent, QPointF, Qt
    from PySide6.QtGui import QMouseEvent
    from PySide6.QtWidgets import QTabBar
    from test_phase2_pacing_layout import _settle
    from marine_sat_sim.gui.responsive import MAX_LEVEL
    host = _host(qt); host.show(); _settle(qt, host, (1540, 960)); r = host.responsive; _stop(qt, r)
    bar = QTabBar(host); bar.addTab('ENGINEERING / RESULTS'); bar.addTab('DRIVE DESIGN')
    assert not r._collapsed and not r.user_expanded
    press = QMouseEvent(QEvent.Type.MouseButtonPress, QPointF(5, 5), QPointF(5, 5), Qt.MouseButton.LeftButton, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
    r.eventFilter(bar, press)
    assert r.user_expanded and r._panel_session and r._max_level() == MAX_LEVEL - 1
    _stop(qt, r)
    r.schedule('resize')                                             # a window resize forgets it
    assert not r.user_expanded
    host.close()


def test_operator_panel_squeezed_to_its_minimum_grows_back_from_spare_view_height(qt):
    from PySide6.QtCore import Qt
    from test_phase2_pacing_layout import _settle, _wait
    from marine_sat_sim.gui import responsive as R
    host = _host(qt); host.show(); _settle(qt, host, (1540, 960)); r = host.responsive
    dock = host.engineering_dock
    dock.widget().setMinimumHeight(20); dock.setMinimumHeight(30)
    host.resizeDocks([dock], [40], Qt.Orientation.Vertical); _wait(qt, 100)
    if host.viewport.height() < R.VIEWPORT_TARGET_PX + R.HYSTERESIS_PX + 20 or dock.height() > 60:
        pytest.skip(f'offscreen layout did not give the squeezed state: view {host.viewport.height()} dock {dock.height()}')
    r.expand()
    for _ in range(40):
        _wait(qt, 60)
        if r._pending is None and not r.timer.isActive():
            break
    assert 60 < dock.height() <= R.OPERATOR_PANEL_PX + 2, dock.height()
    assert host.viewport.height() >= R.VIEWPORT_TARGET_PX
    host.close()


def test_large_window_keeps_both_compact_toolbars(qt):
    from test_phase2_pacing_layout import _settle
    from marine_sat_sim.gui.responsive import VIEWPORT_TARGET_PX
    host = _host(qt); host.show(); _settle(qt, host, (1920, 1080)); r = host.responsive
    if host.viewport.height() < VIEWPORT_TARGET_PX:
        pytest.skip('offscreen platform could not give 1920x1080')
    qa, ws = _bars(host)
    assert r.level == 0 and not qa.isHidden() and not ws.isHidden() and not r._folded_compact
    host.close()

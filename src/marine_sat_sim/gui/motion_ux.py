"""Real-time presentation layer for the main window. PRESENTATION ONLY.

* RenderLoop: a 16 ms render tick that presents an interpolated VISUAL POSE between the
  two bracketing scientific samples (visualization/playback.py). The scientific tick
  (main.tick, 33 ms) keeps owning data, plots, tables, audio and exports.
* Heartbeat: always-moving liveness indicator, measured state and real-time factor.
* Conditions toolbar: sea-state presets (application/sea_presets.py) and PRESCRIBED
  HEADING maneuvers (application/maneuvers.py) written to the project's existing inputs.
* Feedback: hover / pressed / acknowledged / disabled styles for every button plus
  BUSY -> SUCCESS / ERROR sequences for long operations.
"""
from __future__ import annotations
import math
import os
import time
from collections import deque

import numpy as np
from PySide6.QtCore import QObject, QEvent, QTimer, Qt
from PySide6.QtWidgets import (QAbstractButton, QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox, QFormLayout,
                               QLabel, QPushButton, QToolButton, QWidget)

from marine_sat_sim.visualization.playback import PlaybackClock, visual_row
from .numbers import DecimalSpinBox, announce

# Presentation-only cadence of the Feedback button rescan while idle (ms); never runs during a run / replay.
RESCAN_IDLE_MS = 5000

FEEDBACK_QSS = '''
QPushButton:hover, QToolButton:hover {background:#30536a;border-color:#5b8ca3;}
QPushButton:pressed, QToolButton:pressed {background:#132a3a;border-color:#7fb6cf;padding-top:8px;padding-bottom:6px;}
QToolButton:pressed {padding-top:2px;padding-bottom:0px;}
QPushButton:disabled, QToolButton:disabled {color:#5d6f7c;background:#172534;border-color:#26394a;}
QPushButton[fb="ack"], QToolButton[fb="ack"] {border:1px solid #9fd3ea;background:#1f4458;}
QPushButton[fb="busy"], QToolButton[fb="busy"] {border:1px solid #efc56a;color:#ffe3a1;}
QPushButton[fb="success"], QToolButton[fb="success"] {border:1px solid #65d69a;}
QPushButton[fb="error"], QToolButton[fb="error"] {border:1px solid #ff7a6b;color:#ffb3a8;}
QToolButton {border:1px solid transparent;border-radius:3px;padding:3px 7px 1px 7px;}
QComboBox:hover, QLineEdit:hover, QDoubleSpinBox:hover {border-color:#5b8ca3;}
QCheckBox:hover {color:#f2f8fb;}
QCheckBox::indicator:pressed {background:#132a3a;border:1px solid #7fb6cf;}
QDockWidget::close-button:hover, QDockWidget::float-button:hover {background:#30536a;}
QDockWidget::close-button:pressed, QDockWidget::float-button:pressed {background:#132a3a;padding:1px 0 0 1px;}
QLabel#heartbeat {font-family:"Consolas";font-size:11px;color:#cfe0e8;padding:0 6px;}
QLabel#feedback {font-size:11px;font-weight:600;padding:0 6px;}
'''

# Long operations: button/action text -> (busy text, success text). Async ones finish on state.
LONG_OPERATIONS = {
    'Run': ('STARTING…', 'RUNNING'), 'Stop': ('STOPPING…', 'STOPPED'), 'Pause': ('PAUSING…', 'PAUSED'),
    'Resume': ('RESUMING…', 'RUNNING'), 'Save': ('SAVING…', 'SAVED'), 'Open': ('OPENING…', 'OPENED'),
    'New': ('CREATING…', 'NEW PROJECT'), 'Reset': ('RESETTING…', 'READY'),
    'Replay': ('LOADING REPLAY…', 'REPLAY LOADED'),   # synchronous CSV parse of 10-30 k rows on the UI thread
}
ASYNC_TARGET = {'Run': ('RUNNING', 'COMPLETED'), 'Stop': ('STOPPED', 'COMPLETED', 'READY'), 'Pause': ('PAUSED',),
                'Resume': ('RUNNING', 'COMPLETED')}
KEYWORDS = (('Install', 'INSTALLING…', 'INSTALLED'), ('Check', 'CHECKING…', 'CHECKED'), ('Export', 'EXPORTING…', 'EXPORTED'),
            ('Compare', 'COMPARING…', 'COMPARED'), ('Apply', 'APPLYING…', 'APPLIED'), ('Capture', 'CAPTURING…', 'CAPTURED'),
            ('Replace', 'REPLACING…', 'REPLACED'), ('Fit', 'FITTING…', 'VIEW SET'), ('Focus', 'FOCUSING…', 'VIEW SET'))


class Feedback(QObject):
    """Acknowledgement and BUSY/SUCCESS/ERROR states. Never changes what a control does."""

    def __init__(self, main):
        super().__init__(main); self.main = main; self.errors = 0; self.pending = None; self.known = set()
        self.before = None  # (monotonic, error count) captured when a press is released
        self.label = QLabel(''); self.label.setObjectName('feedback'); self.label.setMinimumWidth(170)
        self.clear_timer = QTimer(self); self.clear_timer.setSingleShot(True); self.clear_timer.timeout.connect(self._clear_label)
        self.audit = []  # (control, event) acknowledgement log used by the GUI audit
        original_report, original_message = main.report_error, main.message

        def report_error(*a, **k):
            self.errors += 1; return original_report(*a, **k)

        def message(level, text):
            if level == 'ERROR':
                self.errors += 1
            return original_message(level, text)
        main.report_error = report_error; main.message = message
        main.setStyleSheet(main.styleSheet() + FEEDBACK_QSS)
        for name, action in main.actions.items():
            action.triggered.connect(lambda checked=False, n=name: self.action_done(n))
        self.scan()
        # New dialogs (parented to the main window) are scanned when they are added (coalesced, after their
        # constructor has built the buttons); a slow rescan catches buttons created inside existing pages and is
        # skipped while a run / replay is presented (the former 1.5 s full findChildren walk ran on the GUI
        # thread during runs).
        self._scan_soon = QTimer(self); self._scan_soon.setSingleShot(True); self._scan_soon.setInterval(0)
        self._pending_children = []
        self._scan_soon.timeout.connect(self._scan_added)
        main.installEventFilter(self)
        self.rescan = QTimer(self); self.rescan.setInterval(RESCAN_IDLE_MS); self.rescan.timeout.connect(self._idle_scan); self.rescan.start()
        self._label_color = None

    # ---------------------------------------------------------------- widgets
    def scan(self, root=None):
        """Attach to every QAbstractButton (including tool buttons of QActions)."""
        roots = [root] if root is not None else [self.main] + [w for w in self.main.findChildren(QDialog)]
        for r in roots:
            for button in r.findChildren(QAbstractButton):
                self._attach(button)

    def _attach(self, button):
        if id(button) in self.known:
            return
        self.known.add(id(button)); button.installEventFilter(self)
        button.destroyed.connect(lambda _=None, k=id(button): self.known.discard(k))
        button.clicked.connect(lambda checked=False, b=button: self.clicked(b))

    def _scan_added(self):
        # ChildAdded is delivered while the child's C++ constructor is still running, so the Python wrapper handed to
        # the filter may carry only the QObject/QWidget base type. Nothing is decided from that wrapper; instead,
        # after the constructor has built its buttons the direct dialog/button children are re-fetched as properly typed objects.
        pending, self._pending_children = self._pending_children, []
        if not pending:
            return
        direct = Qt.FindChildOption.FindDirectChildrenOnly
        for dialog in self.main.findChildren(QDialog, options=direct):
            self.scan(dialog)                                   # already-known buttons are skipped (id set)
        for button in self.main.findChildren(QAbstractButton, options=direct):
            self._attach(button)

    def _idle_scan(self):
        if not _presenting(self.main):
            self.scan()

    def _operation(self, text):
        text = (text or '').replace('&', '').strip()
        if text in LONG_OPERATIONS:
            return text, LONG_OPERATIONS[text]
        for word, busy, done in KEYWORDS:
            if text.startswith(word) or (' '+word.lower()) in (' '+text.lower()):
                return text, (busy, done)
        return text, None

    def eventFilter(self, obj, event):
        # BUSY must be painted *before* a synchronous handler runs: mark on release/keypress.
        kind = event.type()
        if obj is self.main:
            if kind == QEvent.Type.ChildAdded:
                child = event.child() if hasattr(event, 'child') else None
                if child is not None and child.isWidgetType():
                    self._pending_children.append(True); self._scan_soon.start()   # no ctor-time wrapper is kept
            return False
        if kind in (QEvent.Type.MouseButtonRelease, QEvent.Type.KeyPress) and isinstance(obj, QAbstractButton) and obj.isEnabled():
            inside = kind != QEvent.Type.MouseButtonRelease or obj.rect().contains(event.position().toPoint())
            key_ok = kind != QEvent.Type.KeyPress or event.key() in (Qt.Key.Key_Space, Qt.Key.Key_Return, Qt.Key.Key_Enter)
            if inside and key_ok:
                self.before = (time.monotonic(), self.errors)
                name, op = self._operation(obj.text())
                if op is not None and not (name in ASYNC_TARGET):
                    self._state(obj, 'busy'); self.show(f'{name.upper()} · {op[0]}', '#efc56a')
                    obj.repaint(); self.label.repaint()
        return False

    def _state(self, widget, state):
        widget.setProperty('fb', state); widget.style().unpolish(widget); widget.style().polish(widget)

    def flash(self, widget, state='ack', ms=240):
        if widget is None:
            return
        self._state(widget, state)
        QTimer.singleShot(ms, lambda w=widget: self._state(w, '') if _alive(w) else None)

    def clicked(self, button):
        name, op = self._operation(button.text())
        errors = self._baseline()
        self.audit.append((name or button.objectName() or type(button).__name__, 'clicked', time.monotonic()))
        if name in ASYNC_TARGET or op is None:
            if name not in ASYNC_TARGET:
                self.flash(button)
            return
        # Synchronous handler has already run (this slot is connected last).
        failed = self.errors > errors; self._seen = self.errors
        self.flash(button, 'error' if failed else 'success', 900)
        self.show(f'{name.upper()} · ' + ('FAILED — see log' if failed else op[1] + ' ✓'), '#ff8f80' if failed else '#65d69a', 2600)

    def _baseline(self):
        """Error count before the handler ran (captured at release), else the last seen."""
        before = self.before; self.before = None
        if before is not None and time.monotonic() - before[0] < 30.:
            return before[1]
        return getattr(self, '_seen', self.errors)

    def action_done(self, name):
        """QAction (toolbar button, menu or keyboard shortcut) acknowledgement."""
        toolbar = getattr(self.main, 'run_toolbar', None)
        widget = toolbar.widgetForAction(self.main.actions[name]) if toolbar is not None else None
        self.audit.append((name, 'triggered', time.monotonic()))
        op = LONG_OPERATIONS.get(name)
        if name in ASYNC_TARGET and self.main.replay is not None:
            self._seen = self.errors; self.flash(widget, 'success', 700)
            self.show(f'REPLAY · {name.upper()} ✓', '#65d69a', 2000); return
        if name in ASYNC_TARGET:
            errors = self._baseline(); self._seen = self.errors
            if self.errors > errors:
                self.flash(widget, 'error', 1200); self.show(f'{name.upper()} · FAILED — see log', '#ff8f80', 4000); return
            self.flash(widget, 'busy', 400)
            self.pending = (name, ASYNC_TARGET[name], time.monotonic(), self.errors, widget)
            self.show(f'{name.upper()} · {op[0]}', '#efc56a')
            return
        errors = self._baseline(); self._seen = self.errors
        if op is not None:
            if self.errors > errors:
                self.flash(widget, 'error', 1200); self.show(f'{name.upper()} · FAILED — see log', '#ff8f80', 4000); return
            if name == 'Save' and self.main.dirty:
                self.flash(widget); self.show('SAVE · CANCELLED · not saved', '#efc56a', 2600); return
            if name == 'Replay' and getattr(self.main, 'replay', None) is None:
                self.flash(widget); self.show('REPLAY · CANCELLED · nothing loaded', '#efc56a', 2600); return
            self.flash(widget, 'success', 700)
            self.show(f'{name.upper()} · {op[1]} ✓', '#65d69a', 2400)
            return
        self.flash(widget)

    def poll(self, state):
        """Finish async acknowledgements on the real lifecycle state (no fake timing)."""
        if self.pending is None:
            return
        name, targets, started, errors, widget = self.pending
        if self.errors > errors or state == 'ERROR':
            self.pending = None; self.flash(widget, 'error', 1200)
            self.show(f'{name.upper()} · FAILED — see log', '#ff8f80', 4000); return
        if state in targets or (name == 'Run' and self.main.replay is not None and self.main.replay.playing):
            self.pending = None; self.flash(widget, 'success', 900)
            self.show(f'{name.upper()} · {state if state in targets else "REPLAY PLAYING"} ✓', '#65d69a', 2400); return
        if (time.monotonic() - started > 1.5 and name == 'Run' and state in ('READY',) and self.main.replay is None
                and not getattr(self.main, '_starting_science', False)):
            # Run was refused by a validation dialog/guard: say so instead of pretending.
            self.pending = None; self.show('RUN · NOT STARTED — see message', '#ff8f80', 3500)

    def show(self, text, color='#cfe0e8', clear_ms=None):
        # A style sheet change re-polishes the label: only when the colour really changes.
        if self.label.text() != text:
            self.label.setText(text)
        if color != getattr(self, '_label_color', None):
            self._label_color = color; self.label.setStyleSheet(f'color:{color};')
        if clear_ms:
            self.clear_timer.start(clear_ms)
        else:
            self.clear_timer.stop()

    def _clear_label(self):
        self.label.setText('')


def _presenting(main):
    """True while a live run is active or a replay is playing (periodic housekeeping is deferred)."""
    controller = getattr(main, 'controller', None)
    if controller is not None and getattr(controller, 'state', None) in getattr(controller, 'ACTIVE', ()):
        return True
    replay = getattr(main, 'replay', None)
    return bool(replay is not None and getattr(replay, 'playing', False))


def _alive(widget):
    try:
        widget.objectName(); return True
    except RuntimeError:
        return False


class RenderLoop(QObject):
    """Render-rate presentation of scientific samples (live and replay)."""

    def __init__(self, main):
        super().__init__(main); self.main = main; self.clock = PlaybackClock()
        self._direct = os.environ.get('MARINESAT_DIRECT_PRESENT') == '1'
        self.enabled = not self._direct
        self.failed = False          # set by _safe after an exception; cleared by reset()
        self.resyncs = 0             # visual clock re-anchored behind the tail window (diagnostics)
        main.smooth_playback = self.enabled
        self.components = None; self.last_t = None; self.run_key = None; self.state = 'READY'
        self.frame_walls = deque(maxlen=600); self.present_ms = deque(maxlen=600); self.stall = (0., 0.)
        self.last_render_wall = None; self.last_newest_wall = None; self.newest = None
        # Frame pacing: present right after each rendered frame (vsync-paced by the swap),
        # so Python work and rendering share one frame budget instead of beating against a
        # free-running timer. The 16 ms timer only restarts the chain when the scene was idle.
        self.timer = QTimer(self); self.timer.setTimerType(Qt.TimerType.PreciseTimer); self.timer.setInterval(16)
        self.timer.timeout.connect(self._timer_tick); self.timer.start()
        self.last_present_wall = 0.
        self._connected = False
        self._connect_frames()

    def _connect_frames(self):
        if self._connected:
            return
        try:
            self.main.viewport.quickWindow().afterRendering.connect(self._after_frame, Qt.ConnectionType.QueuedConnection)
            self._connected = True
        except Exception:
            pass

    def _disconnect_frames(self):
        if not self._connected:
            return
        self._connected = False
        try:
            self.main.viewport.quickWindow().afterRendering.disconnect(self._after_frame)
        except Exception:
            pass

    def _after_frame(self):
        # One presentation per rendered frame.
        self._safe()

    def _timer_tick(self):
        # Fallback only: restart the frame chain when nothing was presented recently
        # (idle scene, paused playback, tab switch). Never doubles the frame-driven path.
        if time.perf_counter() - self.last_present_wall > .034:
            self._safe()

    def _safe(self):
        if self.failed:
            return
        try:
            self.render()
        except Exception as exc:  # never kill the scientific tick; report ONCE and stop the loop
            # Both frame sources are cut (timer + afterRendering): a scene that keeps rendering
            # (rotor animation, reticle timers) must not re-raise at frame rate. reset() re-arms.
            self.failed = True; self.enabled = False; self.timer.stop(); self._disconnect_frames()
            self.main.report_error('Smooth 3D presentation stopped', exc,
                'Scientific results are unaffected. Use Reset to restore the display.')

    def reset(self):
        self.clock.reset(); self.last_t = None; self.newest = None; self.last_newest_wall = None
        if self.failed:
            self.failed = False; self.enabled = not self._direct
            self._connect_frames(); self.timer.start()
        # Back to READY (main.reset): the heading display returns to the editor's project settings.
        motion = getattr(self.main, 'motion', None); conditions = getattr(motion, 'conditions', None)
        if conditions is not None and conditions.run_display_active() is False and \
                getattr(self.main.viewport, 'maneuver_display_source', 'PROJECT') == 'RUN METADATA':
            conditions.sync_from_project()

    def render(self):
        wall = time.perf_counter()
        if self.last_render_wall is not None:
            gap = wall - self.last_render_wall
            if gap > .25:
                self.stall = (gap, wall)
        self.last_render_wall = wall
        main = self.main
        if not self.enabled:
            return
        # The visual clock keeps observing/advancing while another tab is current; only the
        # presentation itself is skipped, so returning to the 3D tab never shows a stepped
        # catch-up (the clock would otherwise be seconds behind the newest sample).
        present = main.tabs.currentIndex() == 2
        if main.replay is not None:
            self._render_replay(wall, present)
        else:
            self._render_live(wall, present)

    def _present(self, row, wall):
        components = self.components
        started = time.perf_counter(); self.last_present_wall = started
        self.main.viewport.present(row, components)
        self.present_ms.append((time.perf_counter() - started)*1000.); self.frame_walls.append(wall)

    def _render_live(self, wall, present=True):
        controller = self.main.controller; bus = controller.bus
        with bus.lock:
            count = len(bus.rows); tail = bus.rows[-96:] if count else []
        key = str(controller.run_folder)  # one run = one folder (metadata dict may be replaced)
        if key != self.run_key or count == 0 or count < getattr(self, 'last_count', 0):
            if key != self.run_key or self.newest is not None:
                self.reset()
            self.run_key = key
        self.last_count = count
        state = controller.state
        if count == 0:
            self.state = 'CALCULATING' if state in controller.ACTIVE else state
            return
        newest = float(tail[-1]['time_s'])
        if newest != self.newest:
            self.newest = newest; self.last_newest_wall = wall
        self.clock.observe(wall, newest)
        producing = state in ('RUNNING', 'STOPPING')
        t, playback = self.clock.advance_live(wall, producing=producing, paused=state == 'PAUSED')
        if t is None:
            self.state = 'BUFFERING'; return
        times = [float(r['time_s']) for r in tail]
        if producing and len(times) > 1 and t < times[0] - 1e-9:
            # The visual time fell behind the buffered tail (the loop was not advanced for a
            # while, e.g. a UI stall): presenting tail[0] would step at batch cadence, so
            # re-anchor just behind the newest sample instead. Reported in the heartbeat.
            t, playback = self.clock.resync(wall, newest, producing=True); self.resyncs += 1
        self.state = playback if state in controller.ACTIVE or playback != 'COMPLETE' else ('COMPLETE' if state == 'COMPLETED' else state)
        if not present:
            self.last_t = None; return   # clock advanced; nothing shown (3D tab not current)
        if self.last_t is not None and abs(t - self.last_t) < 1e-12:
            return
        i = max(0, min(len(tail) - 1, int(np.searchsorted(times, t, side='right')) - 1))
        if t < times[0]:
            i, u = 0, 0.
        else:
            span = times[i+1] - times[i] if i + 1 < len(times) else 0.
            u = (t - times[i])/span if span > 0 else 0.
        b = tail[i+1] if i + 1 < len(tail) and u > 0 else None
        row = visual_row(tail[i], b, u, t if b is not None else times[i])
        self.last_t = t; self._present(row, wall)

    def _render_replay(self, wall, present=True):
        main = self.main; replay = main.replay; times = replay.times
        speed = 10. if main.speed.currentText() == 'MAX' else float(main.speed.currentText()[:-1])
        base = float(main.replay_accumulator)
        t = base + (wall - main.last_wall)*speed if replay.playing else base
        t = float(min(max(t, times[0]), times[-1]))
        self.state = 'PLAYING' if replay.playing else ('COMPLETE' if t >= times[-1] else 'PAUSED')
        self.newest = float(times[-1])
        if not present:
            self.last_t = None; return
        if self.last_t is not None and abs(t - self.last_t) < 1e-12:
            return
        i = int(np.clip(np.searchsorted(times, t, side='right') - 1, 0, len(times) - 1))
        span = times[i+1] - times[i] if i + 1 < len(times) else 0.
        u = (t - times[i])/span if span > 0 else 0.
        b = replay.rows[i+1] if i + 1 < len(times) and u > 0 else None
        row = visual_row(replay.rows[i], b, u, t if b is not None else float(times[i]))
        self.last_t = t; self._present(row, wall)

    def fps_stats(self, window_s=5.):
        now = time.perf_counter(); walls = [w for w in self.frame_walls if now - w <= window_s]
        if len(walls) < 3:
            return None
        dt = np.diff(walls)*1000.
        return dict(fps=1000./float(np.mean(dt)), median_ms=float(np.median(dt)), p95_ms=float(np.percentile(dt, 95)),
                    max_ms=float(dt.max()), late_frames=int(np.sum(dt > 33.4)))


class Heartbeat(QObject):
    """Moving dot + real lifecycle/playback state + measured real-time factor."""

    def __init__(self, main, loop, feedback):
        super().__init__(main); self.main = main; self.loop = loop; self.feedback = feedback
        self.label = QLabel('○ READY'); self.label.setObjectName('heartbeat'); self.label.setMinimumWidth(420)
        self.label.setToolTip('Heartbeat: the dot moves while the interface is responsive.\n'
                              'RTF = simulated seconds / wall seconds, measured from received samples.\n'
                              'BUFFERING = the display reached the newest scientific sample and holds (no extrapolation).')
        self.phase = 0
        self.timer = QTimer(self); self.timer.setInterval(250); self.timer.timeout.connect(self.update); self.timer.start()

    def update(self):
        main = self.main; loop = self.loop; self.phase = (self.phase + 1) % 4
        dot = '◐◓◑◒'[self.phase]
        controller = main.controller; state = controller.state
        if main.replay is not None:
            text = f'REPLAY · {loop.state}'
            if loop.last_t is not None:
                text += f' · t {loop.last_t:7.2f} s'
        else:
            visual = loop.state if state in controller.ACTIVE or loop.state in ('COMPLETE',) else state
            if getattr(main, '_starting_science', False):
                visual = 'STARTING · compiling configuration and starting the solver process'
            elif state == 'RUNNING' and loop.newest is None:
                visual = 'CALCULATING'
            text = visual
            rtf = loop.clock.real_time_factor(time.perf_counter()) if loop.newest is not None else None
            if rtf is not None and state in controller.ACTIVE:
                text += f' · RTF {rtf:.2f}× (measured)'
            if loop.newest is not None and loop.last_t is not None:
                text += f' · sim {loop.newest:6.2f} s · shown {loop.last_t:6.2f} s'
            if state == 'RUNNING' and loop.last_newest_wall is not None:
                quiet = time.perf_counter() - loop.last_newest_wall
                if quiet > 2.:
                    text += f' · WAITING FOR SOLVER · no data {quiet:.0f} s'
            if loop.clock.underruns and state in controller.ACTIVE:
                text += f' · buffer underruns {loop.clock.underruns}'
            if loop.resyncs and state in controller.ACTIVE:
                text += f' · clock resyncs {loop.resyncs}'
        if loop.failed:
            text += ' · 3D PRESENTATION STOPPED (see log) · Reset restores it'
        gap, when = loop.stall
        if when and time.perf_counter() - when < 6.:
            text += f' · UI stall {gap:.1f} s'
        stats = loop.fps_stats()
        if stats and main.tabs.currentIndex() == 2:
            text += f' · {stats["fps"]:.0f} FPS'
        self.label.setText(f'{dot} {text}')
        color = '#ff8f80' if state == 'ERROR' else '#efc56a' if 'BUFFERING' in text or 'WAITING' in text or 'CALCULATING' in text else '#9fd3ea'
        if color != getattr(self, '_color', None):          # re-polish only when the colour changes
            self._color = color; self.label.setStyleSheet(f'color:{color};')
        self.feedback.poll(state)


class Conditions(QObject):
    """Sea-state presets and PRESCRIBED HEADING maneuvers in the project's own inputs."""

    def __init__(self, main):
        super().__init__(main); self.main = main
        from marine_sat_sim.application.sea_presets import PRESETS
        from marine_sat_sim.application.maneuvers import TYPES
        toolbar = main.addToolBar('Sea state / heading maneuver'); toolbar.setObjectName('conditionsToolbar'); toolbar.setMovable(False)
        self.toolbar = toolbar
        toolbar.addWidget(QLabel(' Sea '))
        self.sea = QComboBox(); self.sea.setObjectName('seaPreset')
        for name, p in PRESETS.items():
            label = 'HIGHEST SUPPORTED' if name == 'HIGHEST' else name
            self.sea.addItem(f'{label} · Hs {p.hs_m:g} m / Tp {p.tp_s:g} s', name)
        self.sea.addItem('CUSTOM', 'CUSTOM')
        self.sea.setToolTip('JONSWAP inputs inside the existing model range (Hs 0–4 m, Tp 2–20 s).\n'
                            'Vessel response comes only from the synthetic oscillator fixture (not a hull).\n'
                            'No survival, operability or certification claim.')
        toolbar.addWidget(self.sea)
        self.hs = DecimalSpinBox(); self.hs.setObjectName('seaHs'); self.hs.setRange(0., 4.); self.hs.setDecimals(2); self.hs.setSingleStep(.25); self.hs.setSuffix(' m Hs')
        self.tp = DecimalSpinBox(); self.tp.setObjectName('seaTp'); self.tp.setRange(2., 20.); self.tp.setDecimals(1); self.tp.setSingleStep(.5); self.tp.setSuffix(' s Tp')
        apply = QPushButton('Apply sea'); apply.setObjectName('applySea'); apply.clicked.connect(lambda: main.safe(lambda: self.apply_sea(typed=True)))
        self.apply_sea_button = apply
        for w in (self.hs, self.tp, apply):
            toolbar.addWidget(w)
        announce(main, self.hs, 'Hs'); announce(main, self.tp, 'Tp')
        toolbar.addSeparator(); toolbar.addWidget(QLabel(' Wind '))
        self.wind_speed = DecimalSpinBox(); self.wind_speed.setObjectName('windSpeed'); self.wind_speed.setRange(0., 20.)
        self.wind_speed.setDecimals(1); self.wind_speed.setSingleStep(1.); self.wind_speed.setSuffix(' m/s')
        self.wind_from = DecimalSpinBox(compass=True); self.wind_from.setObjectName('windFrom'); self.wind_from.setRange(0., 359.9)
        self.wind_from.setDecimals(0); self.wind_from.setSingleStep(15.); self.wind_from.setWrapping(True); self.wind_from.setSuffix(' ° from')
        for box in (self.wind_speed, self.wind_from):
            box.setToolTip('TRUE WIND (steady scenario input; existing SteadyWind model, acts on the antenna/radome).\n'
                           'Direction entered as FROM, clockwise from north; stored in the model convention (blowing TOWARD).\n'
                           'No apparent/relative wind is computed or recorded. VESSEL FORWARD-SPEED CONTRIBUTION NOT MODELLED.' + chr(10) +
                           'Typed numbers take "." or "," as the decimal separator. FROM is a compass bearing 0 … 360°: 360 is read as 0 (north); a value outside 0 … 360 is refused with a message.')
            toolbar.addWidget(box)
        announce(main, self.wind_speed, 'Wind speed'); announce(main, self.wind_from, 'Wind FROM')
        apply_wind = QPushButton('Apply wind'); apply_wind.setObjectName('applyWind')
        apply_wind.clicked.connect(lambda: main.safe(self.apply_wind)); toolbar.addWidget(apply_wind)
        self.apply_wind_button = apply_wind
        self.wind_status = QLabel(''); self.wind_status.setObjectName('windStatus'); toolbar.addWidget(self.wind_status)
        for box in (self.wind_speed, self.wind_from):      # typed but not applied -> PENDING label (gui/wind_status)
            box.valueChanged.connect(lambda *_: self.update_wind_status())
        self._wind_tip = self.wind_speed.toolTip()
        self.set_wind_editable(True, '')
        toolbar.addSeparator(); toolbar.addWidget(QLabel(' Ocean life '))
        self.life = QComboBox(); self.life.setObjectName('oceanLife'); self.life.addItems(['OFF', 'LOW', 'NORMAL', 'HIGH'])
        self.life.setToolTip('OCEAN LIFE · presentation-only fish under the visual sea (near / mid / far zones, small schools).\n'
                             'Never affects vessel dynamics, waves, antenna control or scientific outputs. Hidden during service close-ups.')
        self.life.setCurrentText(str(main.project.display.get('ocean_life', 'NORMAL')))
        self.life.currentTextChanged.connect(lambda value: main.safe(lambda: main.change_display('ocean_life', value)))
        toolbar.addWidget(self.life)
        toolbar.addSeparator(); toolbar.addWidget(QLabel(' Heading '))
        self.maneuver = QComboBox(); self.maneuver.setObjectName('maneuverType'); self.maneuver.addItems(TYPES)
        self.maneuver.setToolTip('PRESCRIBED HEADING MANEUVER: explicit kinematic yaw input.\n'
                                 'No rudder / propeller / MMG / manoeuvring derivatives; zero speed; no trajectory.\n'
                                 'Wave excitation is not recomputed for the changing encounter angle.')
        toolbar.addWidget(self.maneuver)
        self.params = QPushButton('Maneuver…'); self.params.setObjectName('maneuverParameters')
        self.params.clicked.connect(lambda: main.safe(self.edit_maneuver)); toolbar.addWidget(self.params)
        self.summary = QLabel(''); self.summary.setObjectName('conditionsSummary'); toolbar.addWidget(self.summary)
        showcase = QPushButton('Showcase: ROUGH + COURSE CHANGE + TRACKING'); showcase.setObjectName('showcase')
        showcase.clicked.connect(lambda: main.safe(self.showcase)); toolbar.addWidget(showcase)
        self.spec = dict(initial_heading_deg=70., change_deg=30., target_heading_deg=110., direction=0, rate_deg_s=4.,
                         start_s=3., hold_s=1., duration_s=0.)
        self.showcase_button = showcase
        self.maneuver.activated.connect(lambda _i: main.safe(lambda: self._chosen(self.apply_maneuver)))
        self.sea.activated.connect(lambda _i: main.safe(lambda: self._chosen(self.apply_sea)))
        self._tips = {}
        self.sync_from_project()

    def _chosen(self, apply):
        """A combo choice is applied at once. A refused choice (a run is going, a replay is on screen, an invalid heading) must not stay in the combo:
        the Run after it would run the project's older choice while the combo shows the new one."""
        try:
            apply()
        except Exception:
            self.sync_from_project(); raise

    # ---------------------------------------------------------------- sea
    def apply_sea(self, typed=False):
        """typed: the Apply sea button. Hs / Tp typed with a preset selected are a custom sea, applied as such (the preset would overwrite them)."""
        from marine_sat_sim.application.sea_presets import apply_sea_preset, PRESETS
        main = self.main; main.require_editable()
        name = self.sea.currentData()
        if name != 'CUSTOM' and typed and not self._preset_shown(name):
            name = 'CUSTOM'; self.sea.setCurrentIndex(self.sea.findData('CUSTOM'))
        if name != 'CUSTOM':
            self.hs.setValue(PRESETS[name].hs_m); self.tp.setValue(PRESETS[name].tp_s)
        ocean = next(c for c in main.project.graph.components if c.type == 'ocean')
        before = dict(ocean.parameters)
        apply_sea_preset(main.project, name, self.hs.value(), self.tp.value())
        ocean.parameters = dict(ocean.parameters)
        if ocean.parameters != before:
            main.mark_dirty(); main.refresh_summary(); main.viewport.ready_preview(main.project)
            main.message('INFO', f'Sea state {name}: Hs {ocean.parameters["hs_m"]:g} m / Tp {ocean.parameters["tp_s"]:g} s · next run uses it')
        self.sync_from_project()

    def _preset_shown(self, name):
        from marine_sat_sim.application.sea_presets import PRESETS
        return round(self.hs.value(), self.hs.decimals()) == round(PRESETS[name].hs_m, self.hs.decimals())             and round(self.tp.value(), self.tp.decimals()) == round(PRESETS[name].tp_s, self.tp.decimals())

    def pending_choices(self):
        """[(source, text, apply)] for a Sea or Heading choice the combo shows and the last sync from the project did not: a choice that was refused or
        failed. A change of the project itself is not a choice (sync_from_project follows it)."""
        synced = getattr(self, '_synced_choice', None)
        if synced is None:
            return []
        out = []
        typed = (round(self.hs.value(), self.hs.decimals()), round(self.tp.value(), self.tp.decimals())) != getattr(self, '_synced_sea_values', None)
        chosen_sea, chosen_kind = self.sea.currentData(), self.maneuver.currentText()

        def apply_sea():                          # each apply ends in sync_from_project, which rewrites the combos: the choice is held here
            self.sea.setCurrentIndex(self.sea.findData(chosen_sea)); self.apply_sea()

        def apply_heading():
            self.maneuver.setCurrentText(chosen_kind); self.apply_maneuver()
        if chosen_sea != synced[0] and chosen_sea != 'CUSTOM' and not typed:
            out.append(('sea', f'sea preset: selected {chosen_sea} · active {synced[0]}', apply_sea))
        if chosen_kind != synced[1]:
            out.append(('heading', f'heading: selected {chosen_kind} · active {synced[1]}', apply_heading))
        return out

    def set_scenario_editable(self, editable, reason=''):
        """The sea and heading controls are scenario inputs like the wind: locked while a run or a replay holds the project, with the reason."""
        widgets = (self.sea, self.hs, self.tp, self.apply_sea_button, self.maneuver, self.params, self.showcase_button)
        for w in widgets:
            self._tips.setdefault(w, w.toolTip())
            w.setEnabled(bool(editable)); w.setToolTip(self._tips[w] if editable else f'Disabled: {reason}')

    # ---------------------------------------------------------------- command helpers
    def focus(self, widget):
        self.toolbar.show(); widget.setFocus()
        if hasattr(widget, 'selectAll'):
            widget.selectAll()
        motion = getattr(self.main, 'motion', None)
        if motion is not None:
            motion.feedback.flash(widget, 'ack', 900)

    def select_sea(self, name):
        self.sea.setCurrentIndex(self.sea.findData(name)); self.main.safe(lambda: self._chosen(self.apply_sea))

    def select_maneuver(self, kind):
        # STRAIGHT keeps the operator's initial heading (a nonzero heading is a supported
        # "user heading" STRAIGHT run); it is never silently dropped here.
        if kind != 'STRAIGHT' and abs(self.spec['initial_heading_deg']) < 1e-9:
            self.spec['initial_heading_deg'] = 70.  # keeps the GEO target inside the existing AZ travel
            self.main.message('INFO', f'Heading {kind}: initial heading 0° changed to 70° automatically so the GEO target stays '
                                      'inside the existing AZ travel (−180°…+180° body). Operator input — edit under Maneuver….')
        self.maneuver.setCurrentText(kind); self.main.safe(lambda: self._chosen(self.apply_maneuver))

    # ---------------------------------------------------------------- wind
    def set_wind_editable(self, editable, reason=''):
        """Wind is a scenario input compiled into the run's configuration; live apply during a
        run is NOT supported (the worker process runs a frozen configuration). Disabled + reason
        instead of silent rejection."""
        for w in (self.wind_speed, self.wind_from, self.apply_wind_button):
            w.setEnabled(bool(editable))
            w.setToolTip(self._wind_tip if editable else f'Disabled: {reason}')
        self.apply_wind_button.setText('Apply wind' if editable else 'Apply wind (stop run first)')

    def update_wind_status(self):
        """Status = the ACTIVE (applied) wind of the project; the spin boxes are flagged PENDING while they differ."""
        if not hasattr(self, 'wind_status'):
            return
        from .wind_status import applied_wind, status_text, is_pending
        applied = applied_wind(self.main.project); edited = (self.wind_speed.value(), self.wind_from.value())
        self.wind_status.setText(status_text(applied, edited))
        self.wind_status.setStyleSheet('color: #ffb74d; font-weight: bold;' if is_pending(applied, edited) else '')
        self.wind_status.setToolTip(self.wind_physics_label())

    def wind_physics_label(self):
        """What the applied wind actually does in this build, from the scenario fixture."""
        return ('PHYSICS ACTIVE · steady wind drag on the dish (synthetic radome DragLoad fixture: Cd 0.6, A 1 m², '
                'dish-fixed point) loads the AZ/EL axes against the 3 A current limit; vessel motion is the recorded sea '
                '(no wind on the hull). SYNTHETIC / SOFTWARE-VERIFIED, NOT PHYSICALLY VALIDATED.')

    def apply_wind(self, speed=None, from_deg=None):
        """Write TRUE WIND speed (wind component) and direction (existing override
        scenario.wind_heading_rad, model 'toward' convention). Default direction keeps no override."""
        from marine_sat_sim.visualization.wind_instrument import toward_rad
        main = self.main; main.require_editable()
        speed = self.wind_speed.value() if speed is None else float(speed)
        from_deg = self.wind_from.value() if from_deg is None else float(from_deg) % 360.
        wind = next(c for c in main.project.graph.components if c.type == 'wind')
        toward = toward_rad(from_deg)
        if toward > math.pi: toward -= 2*math.pi
        overrides = dict(main.project.experiment_overrides)
        if abs(((toward - wind.parameters['direction'] + math.pi) % (2*math.pi)) - math.pi) < 1e-9:
            overrides.pop('scenario.wind_heading_rad', None)
        else:
            overrides['scenario.wind_heading_rad'] = float(toward)
        before = (dict(wind.parameters), dict(main.project.experiment_overrides))
        if not 0. <= speed <= 20.:
            raise ValueError('Wind speed must be 0 … 20 m/s (existing model input range)')
        wind.parameters = dict(wind.parameters, speed=float(speed))
        main.project.experiment_overrides = overrides
        try:
            main.project.validate_project()
        except Exception:
            wind.parameters, main.project.experiment_overrides = before; raise
        if (dict(wind.parameters), dict(main.project.experiment_overrides)) != before:
            main.mark_dirty(); main.refresh_summary()
            if main.controller.state not in main.controller.ACTIVE:
                main.viewport.update_wind(main.project)     # light update: no sea resampling, no frame stall
            main.message('INFO', f'WIND APPLIED {speed:.1f} m/s FROM {from_deg:.0f}° · {self.wind_physics_label()} · next run uses it')
        self.sync_from_project()
        self.update_wind_status()

    # ---------------------------------------------------------------- maneuver
    def _values(self, kind):
        s = self.spec; d = math.radians
        values = dict(type=kind, initial_heading_rad=d(s['initial_heading_deg']), rate_rad_s=d(s['rate_deg_s']), start_s=s['start_s'])
        if s['duration_s'] > 0:
            values['duration_s'] = s['duration_s']
        if kind in ('PORT', 'STARBOARD', 'S-CURVE'):
            values['change_rad'] = d(abs(s['change_deg']))
        if kind == 'S-CURVE':
            values['hold_s'] = s['hold_s']; values['direction'] = 1 if s['direction'] >= 0 else -1
        if kind == 'COURSE CHANGE':
            values['target_heading_rad'] = d(s['target_heading_deg']); values['direction'] = int(s['direction'])
        if kind == 'CUSTOM':
            values.update(seg1_delta_rad=d(s.get('seg1_deg', 20.)), seg1_start_s=s['start_s'],
                          seg2_delta_rad=d(s.get('seg2_deg', -20.)), seg2_start_s=s['start_s'] + s.get('seg2_after_s', 12.))
        return values

    def apply_maneuver(self):
        from marine_sat_sim.application.maneuvers import to_overrides, split, segments, crosses_az_limit, PREFIX
        main = self.main; main.require_editable()
        kind = self.maneuver.currentText()
        _, rest = split(main.project.experiment_overrides)
        if kind == 'STRAIGHT' and abs(self.spec['initial_heading_deg']) < 1e-12:
            overrides = {}
        else:
            overrides = to_overrides(self._values(kind))
        profile = segments({k[len(PREFIX):]: v for k, v in overrides.items()}) if overrides else None
        if profile is not None:
            az_ned = self._target_az_ned()
            if az_ned is not None and crosses_az_limit(profile, az_ned, main.project.duration_s):
                raise ValueError('This heading history moves the GEO target outside the existing AZ travel (−180°…+180° body). '
                                 'Choose another initial heading or turn direction; no AZ wrap or slip ring is modelled.')
        candidate = dict(rest, **overrides)
        if candidate != main.project.experiment_overrides:
            previous = main.project.experiment_overrides
            main.project.experiment_overrides = candidate
            try:
                main.project.validate_project()
            except Exception:
                main.project.experiment_overrides = previous; raise
            main.mark_dirty(); main.refresh_summary()
            main.message('INFO', f'Heading: {kind} (PRESCRIBED HEADING MANEUVER) · next run uses it')
        self.sync_from_project()

    def _target_az_ned(self):
        try:
            from marine_sat_sim.satellite.geo import GEOSatellite, az_el
            sat = next(c for c in self.main.project.graph.components if c.type == 'satellite')
            if self.main.project.asset_composition is not None:
                return None
            los, _ = GEOSatellite(longitude_rad=math.radians(sat.parameters['longitude_deg'])).line_of_sight(
                math.radians(36), math.radians(30), 0.)
            return az_el(los)[0]
        except Exception:
            return None

    def edit_maneuver(self):
        dialog = QDialog(self.main); dialog.setWindowTitle('PRESCRIBED HEADING MANEUVER')
        form = QFormLayout(dialog); boxes = {}
        note = QLabel('Kinematic yaw input only · no rudder/propeller/MMG · zero speed · no trajectory · '
                      'wave excitation not recomputed for the changing encounter angle. Turn rate is an operator input, '
                      'not a vessel capability.'); note.setWordWrap(True); note.setObjectName('scientificNote'); form.addRow(note)
        spec = [('initial_heading_deg', 'Initial heading', -360, 360, '°'), ('change_deg', 'Heading change (PORT/STBD/S)', 0, 180, '°'),
                ('target_heading_deg', 'Target course (COURSE CHANGE)', -360, 360, '°'),
                ('direction', 'Direction (−1 port · 0 shortest · +1 stbd)', -1, 1, ''),
                ('rate_deg_s', 'Peak turn rate', .1, 10, '°/s'), ('start_s', 'Start time', 0, 600, 's'),
                ('hold_s', 'Hold between S legs', 0, 600, 's'), ('duration_s', 'Turn duration (0 = from rate)', 0, 600, 's')]
        for key, label, low, high, unit in spec:
            box = DecimalSpinBox(); box.setRange(low, high); box.setDecimals(0 if key == 'direction' else 2); announce(self.main, box, label)
            box.setSuffix(' '+unit if unit else ''); box.setValue(self.spec[key]); box.setObjectName(key)
            form.addRow(label, box); boxes[key] = box
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(dialog.accept); buttons.rejected.connect(dialog.reject); form.addRow(buttons)
        if hasattr(self.main, 'motion') and self.main.motion is not None:
            self.main.motion.feedback.scan(dialog)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            previous = dict(self.spec)
            self.spec.update({k: b.value() for k, b in boxes.items()})
            try:
                self.apply_maneuver()
            except Exception:
                self.spec = previous; raise

    def configure(self, sea, maneuver=None, camera=None):
        """Programmatic set-up (acceptance / showcase): same path as the controls."""
        index = self.sea.findData(sea); self.sea.setCurrentIndex(index); self.apply_sea()
        if maneuver:
            spec = dict(maneuver); kind = spec.pop('type'); self.spec.update(spec)
            self.maneuver.setCurrentText(kind)
        else:
            self.spec['initial_heading_deg'] = 0.; self.maneuver.setCurrentText('STRAIGHT')
        self.apply_maneuver()
        if camera:
            self.main.camera.setCurrentText(camera)

    def showcase(self):
        self.configure('ROUGH', dict(type='COURSE CHANGE', initial_heading_deg=70., target_heading_deg=110., direction=0,
                                     rate_deg_s=5., start_s=3.), 'ANTENNA TRACKING')
        self.main.tabs.setCurrentIndex(2)

    def sync_from_project(self):
        from marine_sat_sim.application.sea_presets import classify
        from marine_sat_sim.application.maneuvers import TYPES, split, segments
        project = self.main.project
        ocean = next(c for c in project.graph.components if c.type == 'ocean').parameters
        name = classify(float(ocean['hs_m']), float(ocean['tp_s']))
        self.sea.blockSignals(True); self.sea.setCurrentIndex(self.sea.findData(name)); self.sea.blockSignals(False)
        self.hs.setValue(float(ocean['hs_m'])); self.tp.setValue(float(ocean['tp_s']))
        maneuver, _ = split(project.experiment_overrides)
        kind = TYPES[int(maneuver.get('type', 0))]
        self.maneuver.blockSignals(True); self.maneuver.setCurrentText(kind); self.maneuver.blockSignals(False)
        self._synced_choice = (self.sea.currentData(), self.maneuver.currentText())
        self._synced_sea_values = (round(self.hs.value(), self.hs.decimals()), round(self.tp.value(), self.tp.decimals()))
        display = dict(type=kind, sea=name)
        if maneuver:
            profile = segments(maneuver)
            display.update(classification='PRESCRIBED_HEADING_MANEUVER', target_deg=math.degrees(profile.final()),
                           segments=[(a, a+T) for a, _, T in profile.segments])
            # Display convention HDG 0-360 (same as the heading indicator); the unwrapped yaw stays in the data/CSV.
            text = f' {kind} · ψ0 {math.degrees(profile.initial) % 360.:.0f}° → {math.degrees(profile.final()) % 360.:.0f}°' + \
                   (f' · peak {math.degrees(profile.peak_rate()):.1f}°/s' if profile.segments else '') + ' · PRESCRIBED'
        else:
            text = ' STRAIGHT · heading 0° (project default)'
        wind = next(c for c in project.graph.components if c.type == 'wind').parameters
        toward = project.experiment_overrides.get('scenario.wind_heading_rad', wind['direction'])
        from marine_sat_sim.visualization.wind_instrument import wind_from_deg
        for box, value in ((self.wind_speed, float(wind['speed'])), (self.wind_from, wind_from_deg(toward))):
            box.blockSignals(True); box.setValue(value); box.blockSignals(False)
        self.update_wind_status()
        if hasattr(self, 'life'):
            self.life.blockSignals(True); self.life.setCurrentText(str(project.display.get('ocean_life', 'NORMAL'))); self.life.blockSignals(False)
        self.summary.setText(f' Hs {float(ocean["hs_m"]):g} m / Tp {float(ocean["tp_s"]):g} s ·' + text
                             + f' · wind {float(wind["speed"]):.0f} m/s from {wind_from_deg(toward):.0f}°')
        refresh = getattr(self.main, 'refresh_inspector', None)
        if refresh is not None:
            refresh()                    # an open Inspector page of the ocean / wind component shows what the Conditions just applied
        viewport = self.main.viewport
        if self.run_display_active():
            # The 3D heading indicator shows the maneuver the presented rows actually recorded
            # (viewport.metadata() built it from the run's configuration); the editor's
            # project settings describe the NEXT run and must not relabel this one.
            return
        viewport.maneuver_display = display
        viewport.maneuver_display_source = 'PROJECT'

    def run_display_active(self):
        """True while the heading display belongs to presented run data (replay loaded or a
        run's rows on screen), i.e. viewport.metadata() set it from the recorded configuration."""
        viewport = self.main.viewport
        if getattr(viewport, 'maneuver_display_source', 'PROJECT') != 'RUN METADATA':
            return False
        controller = getattr(self.main, 'controller', None)
        return getattr(self.main, 'replay', None) is not None or (controller is not None and controller.state != 'READY')


class MotionUX(QObject):
    def __init__(self, main):
        super().__init__(main); self.main = main; main.motion = self
        self.feedback = Feedback(main)
        self.loop = RenderLoop(main)
        self.heartbeat = Heartbeat(main, self.loop, self.feedback)
        toolbar = main.run_toolbar
        toolbar.addSeparator(); toolbar.addWidget(self.heartbeat.label); toolbar.addWidget(self.feedback.label)
        main.addToolBarBreak()
        self.conditions = Conditions(main)
        for extra in ('ANTENNA TRACKING', 'WIND INSTRUMENT', 'SEA LEVEL'):
            if main.camera.findText(extra) < 0:
                main.camera.addItem(extra)
        tips = {'FOLLOW': 'VESSEL VIEW · follows the vessel', 'ANTENNA': 'DISH CLOSE-UP',
                'TRACKING': 'TARGET / LOS VIEW · required LOS and actual boresight',
                'ANTENNA TRACKING': 'ANTENNA TRACKING VIEW · world-fixed, side-on to the TRUE LOS; the vessel turns under the stabilized dish',
                'WIND INSTRUMENT': 'WIND INSTRUMENT close-up · anemometer + vane on the mast yardarm (TRUE WIND)',
                'SEA LEVEL': 'SEA LEVEL view · camera ~3.5 m above the mean surface; wave bodies at true scale near the hull '
                             '(no exaggeration); recorded sea carried to the far field (within ~20 % to 2 km)'}
        for i in range(main.camera.count()):
            tip = tips.get(main.camera.itemText(i))
            if tip:
                main.camera.setItemData(i, tip, Qt.ItemDataRole.ToolTipRole)
        main.tabs.currentChanged.connect(lambda _i: self._invalidate())
        self.feedback.scan()
        from .workspace import configure as configure_workspace, DEFAULT_ORDER
        from .commands import configure as configure_commands
        store, self.workspaces = configure_workspace(main)
        configure_commands(main, store)
        main.addToolBar(main.quick_access.toolbar); main.addToolBar(self.workspaces.toolbar)
        self.workspaces.reorder(list(DEFAULT_ORDER))
        self.workspaces.restore_on_start()
        self.feedback.scan()
        from .gpu_select import describe
        self.adapter = describe(); main.message('INFO', self.adapter)
        self.heartbeat.label.setToolTip(self.heartbeat.label.toolTip() + '\n' + self.adapter)

    def _invalidate(self):
        self.main._viewport_metadata_key = None; self.loop.last_t = None

    def after_install(self):
        self._invalidate(); self.loop.reset(); self.conditions.sync_from_project()


def configure(main):
    main.motion = MotionUX(main)
    return main.motion

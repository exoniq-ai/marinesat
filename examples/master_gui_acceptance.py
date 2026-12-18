"""MASTER GUI acceptance / red-team pass over the real MainWindow (measurement only, no source changes).

Phases (default = all, in this order):
  basic        §46  toolbar sea / wind / heading, Run-Pause-Resume-Stop-Reset with button enabled/tooltip states
  search       §27/§56 Ctrl+K palette: top-3 per query, execute non-mutating top-1 (camera/tab/panel) and verify
  viewport     regression guard: 3D widget size with DRIVE DESIGN dock and across workspace switches
  pacing       §29/§30 A6-01: ROUGH live run, Plots tab for 8 s, return: fps / frame intervals / visual lag
  audio        §32  run/pause/resume/stop/reset/run: playing loops, duplicates per bank key, nothing after close
  component    §49  CHANGE COMPONENT -> CHECK -> INSTALL (dialog) -> animation -> save/reopen -> undo (az_motor, gearbox, imu)
  experiment   §51  wizard baseline carries overrides, tiny batch twice, export, row / hash reproducibility
  chaos        §43  rapid Run/Stop, Reset, camera, resize, Ctrl+K, invalid End [s]
  five_minute  §56  screenshots of the five-minute tour
Usage: python -X utf8 examples/master_gui_acceptance.py OUT [phase ...]
Writes OUT/master_gui.json (rewritten after every phase) and screenshots under OUT. Each phase uses a fresh
window; every step is wrapped; modal dialogs are recorded and dismissed by a guard timer (no step can block);
native file dialogs are disabled; all waits have timeouts; faulthandler aborts a hung process after 45 min.
"""
import faulthandler, json, math, os, re, sys, threading, time, traceback, multiprocessing
from pathlib import Path

import numpy as np
from PySide6.QtCore import QObject, Qt, QTimer
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QDialog, QDialogButtonBox, QMessageBox, QPushButton

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pro_acceptance as pa  # noqa: E402  (make_window, shot, close, frame_sampler)
from motion_acceptance import pump, stats  # noqa: E402
from motion_scenarios import project_for  # noqa: E402
from drive_design_acceptance import click  # noqa: E402
from mechanical_wind_acceptance import _state, _apply  # noqa: E402
from recovery_acceptance import set_view  # noqa: E402

PHASES = ('basic', 'search', 'viewport', 'pacing', 'audio', 'component', 'experiment', 'chaos', 'five_minute')
SIM = ('Run', 'Pause', 'Resume', 'Stop', 'Reset')
QUERIES = ('rough', 'highest', 'course', 'tracking', 'wind', 'motor', 'gearbox', 'change component', 'drive design',
           'experiment', 'plot', 'telemetry', 'ocean life', 'workspace', 'reset layout')
SAFE_COMMANDS = ('camera.', 'tab.', 'drive.design', 'components.change', 'components.install', 'components.library', 'components.bench')
TERMINAL = ('COMPLETED', 'FAILED', 'CANCELLED', 'INTERRUPTED')
CUR = {'phase': 'startup'}
EXCEPTIONS = []
LEFT = Qt.MouseButton.LeftButton


# ---------------------------------------------------------------- infrastructure
def _hook(kind, error, tb):
    EXCEPTIONS.append(dict(phase=CUR['phase'], type=getattr(kind, '__name__', str(kind)), message=str(error)[:400],
                           traceback=''.join(traceback.format_tb(tb))[-1500:]))


def _thread_hook(args):
    _hook(args.exc_type, args.exc_value, args.exc_traceback)


class ModalGuard(QObject):
    """Every 150 ms: record and dismiss the active modal widget and any visible QMessageBox. Actions are
    deferred with singleShot(0) so the guard never holds its own tick across a nested event loop. An optional
    handler (callable(widget, entry) -> bool) can drive a specific dialog instead (e.g. ReplacementDialog)."""

    def __init__(self):
        super().__init__(); self.log = []; self.handler = None; self.pending = {}
        self.timer = QTimer(self); self.timer.setInterval(150); self.timer.timeout.connect(self.tick); self.timer.start()

    def tick(self):
        try:
            targets = []
            modal = QApplication.activeModalWidget()
            if modal is not None:
                targets.append(modal)
            targets += [t for t in QApplication.topLevelWidgets() if isinstance(t, QMessageBox) and t.isVisible() and t is not modal]
            now = time.monotonic()
            for t in targets:
                if now - self.pending.get(id(t), -9.) < 1.:
                    continue
                self.pending[id(t)] = now
                entry = dict(phase=CUR['phase'], t=round(now, 3), cls=type(t).__name__, title=t.windowTitle()[:160])
                if isinstance(t, QMessageBox):
                    entry.update(text=t.text()[:500], info=t.informativeText()[:500])
                self.log.append(entry)
                if self.handler is not None and self.handler(t, entry):
                    entry['handled_by'] = 'phase handler'; continue
                QTimer.singleShot(0, lambda t=t: self._close(t)); entry['handled_by'] = 'guard dismiss'
        except Exception:
            self.log.append(dict(phase=CUR['phase'], guard_error=traceback.format_exc()[-800:]))

    @staticmethod
    def _close(t):
        try:
            if isinstance(t, QMessageBox):
                b = t.button(QMessageBox.StandardButton.Discard) or t.escapeButton() or t.defaultButton()
                b.click() if b is not None else t.reject()
            elif isinstance(t, QDialog):
                t.reject()
            else:
                t.close()
        except RuntimeError:
            pass  # already deleted


class Ctx:
    def __init__(self, out, app):
        self.out, self.app = out, app; self.ui_log = []; self.guard = ModalGuard()
        self.report = dict(started=time.strftime('%Y-%m-%d %H:%M:%S'), out=str(out), python=sys.version.split()[0], phases={})

    def write(self):
        (self.out/'master_gui.json').write_text(json.dumps(self.report, indent=2, default=str), encoding='utf-8')


def check(R, name, cond, advisory=False, **detail):
    R['checks'][name] = dict(passed=bool(cond), advisory=advisory, **detail)


def wait_for(app, cond, timeout, step=.05):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        try:
            if cond():
                return True, round(time.monotonic() - t0, 3)
        except Exception:
            pass
        pump(app, step)
    return False, round(timeout, 3)


def attempt(R, name, fn, *a, **k):
    """Run one step; record its traceback tail in R['step_errors'] instead of aborting the phase."""
    try:
        return fn(*a, **k)
    except Exception:
        R.setdefault('step_errors', {})[name] = traceback.format_exc()[-1500:]
        return None


def spy(w, sink):
    """Record report_error / ERROR+WARNING messages (wraps the Feedback wrappers, behaviour unchanged)."""
    report, message = w.report_error, w.message

    def report_error(context, error, action=None):
        sink.append(dict(phase=CUR['phase'], kind='report_error', context=str(context)[:200], error=repr(error)[:400]))
        return report(context, error, action)

    def logged(level, text):
        if level in ('ERROR', 'WARNING'):
            sink.append(dict(phase=CUR['phase'], kind=level, text=str(text)[:300]))
        return message(level, text)
    w.report_error = report_error; w.message = logged


def new_window(ctx):
    w = pa.make_window(ctx.out); pump(ctx.app, 2.5); spy(w, ctx.ui_log)
    w.raise_(); w.activateWindow(); pump(ctx.app, .3)
    return w


def close_window(ctx, w):
    for fn in (lambda: w.installation.cancel() if w.installation.active else None,
               lambda: w.experiments.cancel(True) if w.experiments.active else None,
               lambda: w._command_palette.hide()):
        try:
            fn()
        except Exception:
            pass
    if w.controller.state in w.controller.ACTIVE:
        w.controller.stop()
    wait_idle(ctx.app, w, 20.)
    pa.close(ctx.app, w)
    return wait_for(ctx.app, lambda: not w.isVisible(), 20.)[0]


def ctl(w):
    c = w.controller; loop = w.motion.loop
    return dict(state=c.state, thread_alive=bool(c.thread and c.thread.is_alive()), rows=len(c.bus.rows),
                starting=bool(getattr(w, '_starting_science', False)), loop_state=loop.state, shown_t=loop.last_t,
                busy_reason=w.busy_reason(), feedback=w.motion.feedback.label.text())


def wait_idle(app, w, timeout=30.):
    c = w.controller
    return wait_for(app, lambda: c.state not in c.ACTIVE and not (c.thread and c.thread.is_alive())
                    and not getattr(w, '_starting_science', False), timeout)


def wait_running(app, w, timeout=40.):
    return wait_for(app, lambda: w.controller.state == 'RUNNING' and len(w.controller.bus.rows) > 0, timeout)


def tb_button(w, name):
    try:
        return w.run_toolbar.widgetForAction(w.actions[name])
    except Exception:
        return None


def press(app, w, name, settle=.3):
    """Real click on the toolbar QToolButton of the action; trigger() only when no widget exists."""
    b = tb_button(w, name)
    if b is None:
        w.actions[name].trigger(); method = 'trigger'
    elif not b.isEnabled():
        method = 'button disabled (not clicked)'
    else:
        QTest.mouseClick(b, LEFT); method = 'click'
    pump(app, settle)
    return method


def buttons(w):
    rows = {}
    for n in SIM:
        a = w.actions[n]; b = tb_button(w, n)
        rows[n] = dict(enabled=a.isEnabled(), widget_enabled=b.isEnabled() if b else None, action_tip=a.toolTip(),
                       widget_tip=b.toolTip() if b else None)
    return rows


def tips_ok(rows):
    return all(r['enabled'] or (str(r['action_tip']).startswith('Disabled:') and
                                (r['widget_tip'] is None or str(r['widget_tip']).startswith('Disabled:'))) for r in rows.values())


def snap(w, step, method=None):
    try:
        s = _state(w); s = {k: s.get(k) for k in ('time_s', 'az', 'el', 'pointing_error_deg', 'wind_speed', 'vessel_yaw', 'camera', 'workspace', 'nan')}
    except Exception as exc:
        s = dict(error=repr(exc))
    return dict(step=step, method=method, controller=ctl(w), buttons=buttons(w), state=s)


def shotw(w, path):
    try:
        w.grab().save(str(path)); return str(path)
    except Exception as exc:
        return 'ERROR ' + repr(exc)


def frame_stats(ts):
    dt = np.diff(np.asarray(ts, float))*1e3 if len(ts) > 1 else np.array([])
    s = stats(dt)
    if dt.size:
        s['p99'] = float(np.percentile(dt, 99))
    return s


def open_palette(app, w):
    w.raise_(); w.activateWindow(); pump(app, .1)
    QTest.keyClick(w, Qt.Key.Key_K, Qt.KeyboardModifier.ControlModifier); pump(app, .3)
    pal = w._command_palette
    if pal.isVisible():
        return 'Ctrl+K'
    f = w.command_search; f.setFocus(); f.selectAll(); f.update_results(f.text()); pump(app, .3)
    return 'fallback: shortcut slot body (window not active?)' if pal.isVisible() else 'FAILED'


def close_palette(app, w):
    if not w._command_palette.isVisible():
        return 'already hidden'
    QTest.keyClick(w.command_search, Qt.Key.Key_Escape); pump(app, .15)
    if w._command_palette.isVisible():
        w._command_palette.hide(); w.command_search.clear(); pump(app, .1); return 'forced hide'
    return 'Escape'


# ---------------------------------------------------------------- 1 basic
def phase_basic(ctx, w, R):
    app, V, c = ctx.app, R['values'], w.motion.conditions
    from marine_sat_sim.application.maneuvers import split
    from marine_sat_sim.visualization.wind_instrument import wind_from_deg
    w.tabs.setCurrentIndex(2); pump(app, .8); V['initial'] = snap(w, 'clean window')
    c.sea.setCurrentIndex(c.sea.findData('MODERATE')); pump(app, .2)
    attempt(R, 'apply_sea_click', click, app, w.findChild(QPushButton, 'applySea'), .6)
    ocean = next(x for x in w.project.graph.components if x.type == 'ocean').parameters
    V['sea'] = dict(combo=c.sea.currentData(), hs_m=ocean['hs_m'], tp_s=ocean['tp_s'], summary=c.summary.text())
    check(R, 'sea_moderate_applied', c.sea.currentData() == 'MODERATE')
    rec = {}; attempt(R, 'apply_wind', _apply, app, w, 10., 90., rec, 'wind'); V['wind'] = rec.get('wind')
    wind = next(x for x in w.project.graph.components if x.type == 'wind').parameters
    frm = wind_from_deg(w.project.experiment_overrides.get('scenario.wind_heading_rad', wind['direction']))
    check(R, 'wind_10_from_90', abs(float(wind['speed']) - 10.) < 1e-9 and abs(((frm - 90. + 180.) % 360.) - 180.) < .5, from_deg=frm)
    c.spec['initial_heading_deg'] = 30.; attempt(R, 'select_maneuver', c.select_maneuver, 'STRAIGHT'); pump(app, .4)
    man, _ = split(w.project.experiment_overrides)
    V['maneuver'] = dict(values=man, combo=c.maneuver.currentText(), summary=c.summary.text())
    check(R, 'straight_heading_30', abs(math.degrees(float(man.get('initial_heading_rad', 0.))) - 30.) < .01)
    seq = [snap(w, 'configured')]
    m = press(app, w, 'Run'); ok, t = wait_running(app, w); pump(app, 2.); seq.append(snap(w, 'Run', m)); check(R, 'running', ok, wait_s=t)
    m = press(app, w, 'Pause'); ok, t = wait_for(app, lambda: w.controller.state == 'PAUSED', 10.); pump(app, .5)
    seq.append(snap(w, 'Pause', m)); check(R, 'paused', ok, wait_s=t)
    m = press(app, w, 'Resume'); ok, t = wait_for(app, lambda: w.controller.state == 'RUNNING', 10.); pump(app, 1.5)
    seq.append(snap(w, 'Resume', m)); check(R, 'resumed', ok, wait_s=t)
    m = press(app, w, 'Stop'); ok, t = wait_idle(app, w, 30.); pump(app, .5); seq.append(snap(w, 'Stop', m))
    check(R, 'stopped', ok and w.controller.state in ('STOPPED', 'COMPLETED'), wait_s=t)
    m = press(app, w, 'Reset'); ok, t = wait_for(app, lambda: w.controller.state == 'READY', 10.); pump(app, .5)
    seq.append(snap(w, 'Reset', m)); check(R, 'reset_ready', ok, wait_s=t)
    V['sequence'] = seq
    b = {s['step']: s['buttons'] for s in seq}
    check(R, 'disabled_buttons_have_Disabled_tooltip', all(tips_ok(x) for x in b.values()))
    en = lambda step, name: b[step][name]['enabled']
    check(R, 'matrix_running', en('Run', 'Pause') and en('Run', 'Stop') and not en('Run', 'Run') and not en('Run', 'Resume'))
    check(R, 'matrix_paused', en('Pause', 'Resume') and not en('Pause', 'Pause') and en('Pause', 'Stop'))
    check(R, 'matrix_stopped', en('Stop', 'Run') and not en('Stop', 'Stop') and en('Stop', 'Reset'))
    shotw(w, ctx.out/'basic_after_reset.png')


# ---------------------------------------------------------------- 2 search
def _effect(w):
    return dict(tab=w.tabs.tabText(w.tabs.currentIndex()), camera=w.camera.currentText(), drive_dock=w.drive_dock.isVisible(),
                catalog_dock=w.catalog_dock.isVisible(), feedback=w.motion.feedback.label.text())


def _verify(w, cid):
    if cid.startswith('camera.'):
        return w.tabs.currentIndex() == 2 and w.camera.currentText().lower().replace(' ', '_') == cid[7:]
    if cid.startswith('tab.'):
        return re.sub(r'\W+', '_', w.tabs.tabText(w.tabs.currentIndex()).lower()) == cid[4:]
    if cid == 'drive.design':
        return w.drive_dock.isVisible()
    if cid in ('components.change', 'components.install', 'components.bench'):
        return w.catalog_dock.isVisible()
    if cid == 'components.library':
        return w.tabs.currentWidget() is w.components_workspace
    return None


def phase_search(ctx, w, R):
    app, V = ctx.app, R['values']; rows = {}
    w.tabs.setCurrentIndex(2); pump(app, .5)
    for q in QUERIES:
        e = rows[q] = {}
        try:
            e['open'] = open_palette(app, w)
            f = w.command_search; f.clear(); QTest.keyClicks(f, q); pump(app, .35)
            pal = w._command_palette; results = list(pal.results)
            e['top3'] = [dict(id=c.id, title=c.title, kind=c.kind, enabled=bool(c.enabled())) for c in results[:3]]
            e['registry_top3'] = [c.id for c in w.commands.search(q, 3)]
            top = results[0] if results else None
            e['top1_enabled'] = bool(top.enabled()) if top else None
            if top is not None and top.kind in ('TAB', 'PANEL', 'SELECT') and top.id.startswith(SAFE_COMMANDS):
                if pal.isVisible():
                    QTest.keyClick(f, Qt.Key.Key_Return); e['executed'] = 'Enter'
                else:
                    pal.execute(top.id); e['executed'] = 'palette.execute'
                pump(app, .8); e['effect'] = _effect(w); e['verified'] = _verify(w, top.id)
            else:
                e['executed'] = False; e['skip_reason'] = 'mutating / dialog command kind' if top else 'no result'
            e['close'] = close_palette(app, w)
        except Exception:
            e['error'] = traceback.format_exc()[-1200:]; close_palette(app, w)
    V['queries'] = rows
    top = lambda q: (rows[q].get('top3') or [{}])[0].get('id')
    check(R, 'palette_opened_by_ctrl_k', all(r.get('open') == 'Ctrl+K' for r in rows.values()), advisory=True,
          opens={q: r.get('open') for q, r in rows.items()})
    check(R, 'every_query_has_results', all(r.get('top3') for r in rows.values()))
    check(R, 'tracking_top1_antenna_tracking_camera', top('tracking') == 'camera.antenna_tracking', top1=top('tracking'))
    check(R, 'drive_design_shows_dock', top('drive design') == 'drive.design' and rows['drive design'].get('verified') is True)
    check(R, 'executed_commands_verified', all(r.get('verified') is not False for r in rows.values() if r.get('executed')))
    check(R, 'palette_closed_at_end', not w._command_palette.isVisible())


# ---------------------------------------------------------------- 3 viewport
def _geometry(w, label):
    docks = {n: dict(visible=d.isVisible(), height=d.height()) for n, d in
             (('engineering', w.engineering_dock), ('catalog', w.catalog_dock), ('drive', w.drive_dock))}
    return dict(label=label, window=[w.width(), w.height()], viewport=[w.viewport.width(), w.viewport.height()],
                viewport_visible=w.viewport.isVisible(), tabs_height=w.tabs.height(), tab=w.tabs.tabText(w.tabs.currentIndex()),
                workspace=w.workspaces.current, docks=docks)


def phase_viewport(ctx, w, R):
    app = ctx.app; rows = []
    w.resize(1540, 960); pump(app, 1.); rows.append(_geometry(w, 'initial'))
    w.workspaces.apply('SIMULATION'); w.show_bottom_panel(w.drive_dock); pump(app, 1.2); rows.append(_geometry(w, 'drive_dock_shown'))
    for i, name in enumerate(('SIMULATION', 'COMPONENT LAB', 'ANALYSIS', 'SIMULATION')):
        attempt(R, f'workspace_{i}_{name}', w.workspaces.apply, name); pump(app, 1.2); rows.append(_geometry(w, f'workspace {i + 1} {name}'))
    w.show_bottom_panel(w.drive_dock); pump(app, 1.2); rows.append(_geometry(w, 'final drive_dock'))
    shotw(w, ctx.out/'viewport_final.png')
    R['values']['rows'] = rows
    for r in rows:
        if r['viewport_visible']:
            check(R, 'viewport_ge_300px · ' + r['label'], r['viewport'][1] >= 300, height=r['viewport'][1], window=r['window'])
    check(R, 'window_is_1540x960', rows[0]['window'] == [1540, 960], advisory=True, window=rows[0]['window'])


# ---------------------------------------------------------------- 4 pacing
def _lag_sample(w, t_rel):
    loop = w.motion.loop; bus = w.controller.bus
    with bus.lock:
        newest = float(bus.rows[-1]['time_s']) if bus.rows else None
    shown = loop.last_t
    return dict(t=round(t_rel, 3), tab=w.tabs.currentIndex(), shown_t=shown, clock_visual_t=loop.clock.visual_time, newest_bus_t=newest,
                lag_s=(newest - shown) if newest is not None and shown is not None else None,
                lag_batches=loop.clock.lag_batches(), batch_dt=loop.clock.batch_dt, loop_state=loop.state, underruns=loop.clock.underruns)


def phase_pacing(ctx, w, R):
    app, V = ctx.app, R['values']
    p = project_for('ROUGH_STRAIGHT')
    try:
        p.duration_s = 40.; p.validate_project()
    except Exception:
        p = project_for('ROUGH_STRAIGHT')
    w.install_project(p); w.tabs.setCurrentIndex(2); w.camera.setCurrentText('FOLLOW'); w.speed.setCurrentText('1x'); pump(app, 1.5)
    renders, stop = pa.frame_sampler(w, lambda: ())
    try:
        V['run_method'] = press(app, w, 'Run', .05); ok, t = wait_running(app, w); check(R, 'running', ok, wait_s=t)
        t0 = time.perf_counter(); samples, marks = [], {}; t_switch = t_back = None; last = 0.
        V['fps_before'] = None
        while time.perf_counter() - t0 < 25.:
            app.processEvents(); time.sleep(.0005); now = time.perf_counter() - t0
            if now - last >= .05:
                samples.append(_lag_sample(w, now)); last = now
            if t_switch is None and now >= 6.:
                V['fps_before'] = w.motion.loop.fps_stats(5.); w.tabs.setCurrentIndex(3); t_switch = now
            elif t_switch is not None and t_back is None and now >= 14.:
                w.tabs.setCurrentIndex(2); t_back = now
            elif t_back is not None:
                for mark in (.5, 1., 3.):
                    if mark not in marks and now >= t_back + mark:
                        marks[mark] = _lag_sample(w, now)
                if 'fps_3s' not in V and now >= t_back + 3.:
                    V['fps_3s'] = w.motion.loop.fps_stats(3.)
            if w.controller.state not in w.controller.ACTIVE:
                V['ended_early_at_s'] = now; break
        V['fps_after'] = w.motion.loop.fps_stats(5.)
    finally:
        stop()
    ts = [r[0] - t0 for r in renders]
    seg = lambda a, b: [x for x in ts if a <= x < b]
    t_switch = t_switch or 25.; t_back = t_back or 25.
    V['frames'] = dict(before=frame_stats(seg(1., t_switch)), during_plots=frame_stats(seg(t_switch, t_back)),
                       after=frame_stats(seg(t_back, 26.)), after_steady=frame_stats(seg(t_back + 1., 26.)))
    V['switch_s'], V['return_s'] = t_switch, t_back
    V['lag_after_return'] = {f'{k:g}s': v for k, v in marks.items()}
    V['lag_trace'] = samples[::4]
    V['resyncs'] = w.motion.loop.resyncs; V['state_end'] = ctl(w)
    pa.shot(w, ctx.out/'pacing_end.png')
    if w.controller.state in w.controller.ACTIVE:
        w.controller.stop(); wait_idle(app, w)
    one = marks.get(1.) or {}
    check(R, 'lag_samples_recorded', len(marks) == 3)
    check(R, 'lag_1s_after_return_lt_1s', one.get('lag_s') is not None and one['lag_s'] < 1., advisory=True, lag_s=one.get('lag_s'))
    check(R, 'after_steady_p95_le_33ms', V['frames']['after_steady'].get('p95', 1e9) <= 33.4, advisory=True)


# ---------------------------------------------------------------- 5 audio
def _audio(w, label):
    a = w.audio; st = a.status()
    try:
        from PySide6.QtMultimedia import QSoundEffect
        effects = a.findChildren(QSoundEffect)
    except Exception:
        effects = list(a.effects.values())
    per = {}
    for e in effects:
        try:
            if e.isPlaying():
                k = e.source().toString().rsplit('/', 1)[-1]; per[k] = per.get(k, 0) + 1
        except RuntimeError:
            pass
    journal = list(a.journal)
    return dict(label=label, controller=w.controller.state, audio_state=st['state'], available=st['available'], error=st['error'],
                playing=st['playing'], levels={k: v for k, v in st['levels'].items() if v > 0}, effects_total=len(effects),
                bank_size=len(a.effects), playing_per_file=per, duplicates={k: v for k, v in per.items() if v > 1},
                loop_starts=sum(1 for j in journal if j.get('event') == 'LOOP_START'),
                journal_tail=[{k: j[k] for k in ('event', 'sound', 'state') if k in j} for j in journal[-8:]])


def phase_audio(ctx, w, R):
    app = ctx.app; rows = []
    w.tabs.setCurrentIndex(2); pump(app, .8); rows.append(_audio(w, 'idle'))
    press(app, w, 'Run'); check(R, 'run1_running', wait_running(app, w)[0]); pump(app, 5.); rows.append(_audio(w, 'run 5 s'))
    press(app, w, 'Pause'); pump(app, 2.); rows.append(_audio(w, 'pause 2 s'))
    press(app, w, 'Resume'); pump(app, 3.); rows.append(_audio(w, 'resume 3 s'))
    press(app, w, 'Stop'); wait_idle(app, w); pump(app, .8); rows.append(_audio(w, 'stop'))
    press(app, w, 'Reset'); pump(app, .8); rows.append(_audio(w, 'reset'))
    press(app, w, 'Run'); check(R, 'run2_running', wait_running(app, w)[0]); pump(app, 4.); rows.append(_audio(w, 'run2 4 s'))
    press(app, w, 'Stop'); wait_idle(app, w); pump(app, .8); rows.append(_audio(w, 'stop2'))
    closed = close_window(ctx, w); R['window_closed'] = True; pump(app, .5)
    after = _audio(w, 'after window close'); rows.append(after)
    R['values']['steps'] = rows
    check(R, 'no_duplicate_loops', not any(r['duplicates'] for r in rows))
    check(R, 'one_effect_per_bank_key', all(r['effects_total'] == r['bank_size'] for r in rows))
    check(R, 'window_closed', closed)
    check(R, 'nothing_playing_after_close', not after['playing'] and not after['playing_per_file'])
    check(R, 'loops_released_after_pause', not rows[2]['playing'], advisory=True, playing=rows[2]['playing'])
    check(R, 'loops_released_after_stop', not rows[4]['playing'] and not rows[7]['playing'], advisory=True)


# ---------------------------------------------------------------- 6 component
def _pick(w, kind, prefer):
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.components.bench import compatibility
    from marine_sat_sim.gui.replacement_capability import executable
    from marine_sat_sim.gui.product_assets import is_real
    ws, cat = w.components_workspace, w.integrated_catalog
    a = assembly_for(w.project); inst = a.instances[kind]; slot = a.slots[inst.slot_id]; listed = []
    for n in range(cat.cards.count()):
        key = str(cat.cards.item(n).data(Qt.ItemDataRole.UserRole)); d = ws.catalog.definitions.get(key)
        if d is not None and key != inst.definition_id:
            listed.append(dict(row=n, id=key, state=compatibility(d, slot).state, executable=executable(d), real=is_real(d)))
    usable = [x for x in listed if x['executable'] and x['state'] in ('COMPATIBLE', 'CONDITIONALLY COMPATIBLE')]
    for rule in [lambda x, p=p: x['id'] == p for p in prefer] + ([lambda x: x['real']] if prefer else []) + [lambda x: x['state'] == 'COMPATIBLE']:
        pick = next((x for x in usable if rule(x)), None)
        if pick:
            return pick, listed
    return None, listed


def _component_cycle(ctx, w, R, kind, prefer=()):
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.components.service import undo
    from marine_sat_sim.application.project import save_project, load_project
    from marine_sat_sim.visualization.attachments import attachment_report
    app, ws, cat = ctx.app, w.components_workspace, w.integrated_catalog; r = {}
    definition = lambda: assembly_for(w.project).instances[kind].definition_id
    r['original'] = original = definition()
    w.tabs.setCurrentIndex(2); w.tree_dock.show(); w.left_tabs.setCurrentWidget(w.assembly_tree); pump(app, .4)
    item = w.assembly_items.get(kind)
    if item is not None:
        w.assembly_tree.scrollToItem(item); pump(app, .2)
        QTest.mouseClick(w.assembly_tree.viewport(), LEFT, Qt.KeyboardModifier.NoModifier, w.assembly_tree.visualItemRect(item).center())
        pump(app, .6)
    r['tree_selected'] = ws.selected_id
    frame = w.inspector.widget(); change = frame.findChild(QPushButton, 'change_component') if frame else None
    if change is not None and ws.selected_id == kind:
        click(app, change, .8); r['open_method'] = 'inspector CHANGE COMPONENT'
    else:
        cat.open_for(kind); r['open_method'] = 'integrated_catalog.open_for'
    w.show_bottom_panel(w.catalog_dock); w.resizeDocks([w.catalog_dock], [330], Qt.Orientation.Vertical); pump(app, .8)
    pick, listed = _pick(w, kind, prefer); r['candidates'] = listed[:12]; r['picked'] = pick
    if pick is None:
        R['values'][kind] = r; check(R, kind + '_candidate_found', False); return
    card = cat.cards.item(pick['row']); cat.cards.scrollToItem(card); pump(app, .3)
    QTest.mouseClick(cat.cards.viewport(), LEFT, Qt.KeyboardModifier.NoModifier, cat.cards.visualItemRect(card).center()); pump(app, .8)
    if ws.candidate_id != pick['id']:
        cat.cards.setCurrentItem(card); pump(app, .8); r['card_method'] = 'setCurrentItem (click missed)'
    r['candidate_selected'] = ws.candidate_id; r['state_before_install'] = cat.state_name()
    n = len(ctx.guard.log); click(app, cat.comparison.check, 1.)
    r['check_dialog'] = [e for e in ctx.guard.log[n:] if e.get('cls') == 'QMessageBox'][:1]
    dialog = {}

    def handler(t, entry):
        if type(t).__name__ != 'ReplacementDialog':
            return False
        res = getattr(t, 'result', None); dialog['state'] = getattr(res, 'state', None)
        dialog['explanation'] = t.explanation.toPlainText()[:600]
        if dialog['state'] != 'COMPATIBLE':
            t.ack.setChecked(True); dialog['acknowledged'] = True
        box = t.findChild(QDialogButtonBox); ok = box.button(QDialogButtonBox.StandardButton.Ok) if box else None
        dialog['ok_enabled'] = bool(ok is not None and ok.isEnabled())
        QTimer.singleShot(0, ok.click if dialog['ok_enabled'] else t.reject); return True
    r['install_enabled'] = cat.comparison.install.isEnabled(); r['install_tip'] = cat.comparison.install.toolTip()[:300]
    ctx.guard.handler = handler
    try:
        click(app, cat.comparison.install, .6)
    finally:
        ctx.guard.handler = None
    r['dialog'] = dialog; r['animation_started'] = bool(w.installation.active)
    ok, t = wait_for(app, lambda: not w.installation.active, 60., .2); r['animation_wait_s'] = t
    if not ok:
        attempt(r, 'finish', w.installation.finish); r['animation_forced_finish'] = True
    pump(app, 1.); r['installed'] = installed = definition(); r['workflow_state'] = cat.state_name()
    nodes = w.viewport.bridge.value.get('component_nodes') or []
    audit = attachment_report(nodes, getattr(w.viewport, 'attachment_cables', None))
    r['attachment'] = dict(checks=len(audit), passed=sum(1 for x in audit if x['passed']), failed=[x for x in audit if not x['passed']][:5])
    pa.shot(w, ctx.out/f'component_{kind}_installed.png')
    path = ctx.out/f'component_{kind}.msatproj'; save_project(w.project, path)
    w.install_project(load_project(path), path); pump(app, 1.5); r['reopened'] = reopened = definition()
    w.show_bottom_panel(w.catalog_dock); w.select_component(kind); ws.select(kind); cat.sync_controls(); pump(app, .5)
    if cat.comparison.undo_button.isEnabled():
        click(app, cat.comparison.undo_button, 1.5); r['undo_method'] = 'Undo last button'
    else:
        r['undo_tip'] = cat.comparison.undo_button.toolTip()[:300]
        ws.apply_project(undo(w.project), kind); pump(app, 1.5); r['undo_method'] = 'components.service.undo (button disabled)'
    wait_for(app, lambda: not w.installation.active, 30., .2)
    r['after_undo'] = restored = definition()
    R['values'][kind] = r
    check(R, kind + '_installed_candidate', installed == pick['id'], installed=installed)
    check(R, kind + '_attachment_all_passed', r['attachment']['checks'] > 0 and not r['attachment']['failed'])
    check(R, kind + '_reopen_keeps_definition', reopened == pick['id'])
    check(R, kind + '_undo_restores_original', restored == original)


def phase_component(ctx, w, R):
    for kind, prefer in (('az_motor', ()), ('gearbox', ('real.reference.neugart.ple080-i-5', 'real.reference.neugart.ple080-i-10')), ('imu', ())):
        CUR['phase'] = 'component:' + kind
        attempt(R, kind, _component_cycle, ctx, w, R, kind, prefer)
        CUR['phase'] = 'component'
    for kind in ('az_motor', 'gearbox', 'imu'):
        if 'step_errors' in R and kind in R['step_errors']:
            check(R, kind + '_cycle_completed', False)


# ---------------------------------------------------------------- 7 experiment
def _batch(ctx, w, definition, label):
    from marine_sat_sim.experiments.store import Store
    from marine_sat_sim.experiments.export import export_experiment
    app = ctx.app; r = {}
    store = Store.create(ctx.out/'experiments', definition, confirmed=True); r['folder'] = str(store.folder)
    w.experiments.install(store); w.experiments.start_batch(); t0 = time.monotonic()
    ok, _ = wait_for(app, lambda: not w.experiments.active and all(x.status in TERMINAL for x in store.records()), 120., .5)
    r['batch_s'] = round(time.monotonic() - t0, 2); r['finished_in_time'] = ok
    if not ok:
        w.experiments.cancel(True); wait_for(app, lambda: not w.experiments.active, 30., .5)
    records = store.records()
    r['records'] = [dict(run_id=x.run_id, status=x.status, error=x.error, configuration_hash=x.configuration_hash,
                         scenario_hash=x.scenario_hash, input_hash=x.input_hash, seed=x.seed) for x in records]
    box = {}

    def job():
        try:
            export_experiment(store, ctx.out/f'experiment_export_{label}')
        except Exception:
            box['error'] = traceback.format_exc()[-1000:]
    th = threading.Thread(target=job, daemon=True); th.start()
    r['export_done'] = wait_for(app, lambda: not th.is_alive(), 90., .2)[0]; r['export_error'] = box.get('error')
    folder = ctx.out/f'experiment_export_{label}'
    r['export_files'] = sorted(str(p.relative_to(folder)) for p in folder.rglob('*') if p.is_file())[:40] if folder.is_dir() else []
    rows = store.rows(records[0]) if records and records[0].status == 'COMPLETED' else []
    return r, rows


def phase_experiment(ctx, w, R):
    from marine_sat_sim.gui.experiments import ExperimentWizard
    from marine_sat_sim.experiments.models import preview
    app, V, c = ctx.app, R['values'], w.motion.conditions
    rec = {}; attempt(R, 'apply_wind', _apply, app, w, 15., 270., rec, 'wind'); V['wind'] = rec.get('wind')
    attempt(R, 'course_change', c.select_maneuver, 'COURSE CHANGE'); pump(app, .5)
    V['maneuver_combo'] = c.maneuver.currentText(); V['summary'] = c.summary.text()
    wiz = ExperimentWizard(w.project, w.experiments)
    try:
        V['baseline_overrides'] = dict(wiz.base.baseline.overrides); V['project_overrides'] = dict(w.project.experiment_overrides)
        check(R, 'baseline_carries_project_overrides (A1-01)', V['baseline_overrides'] == V['project_overrides'] and bool(V['project_overrides']))
        row = [wiz.scenarios.item(0, j).text() for j in range(8)]; V['scenario1_row'] = row
        params = {x.type: x.parameters for x in w.project.graph.components}
        check(R, 'scenario1_has_toolbar_hs_tp_wind', abs(float(row[1]) - float(params['ocean']['hs_m'])) < 1e-9 and
              abs(float(row[2]) - float(params['ocean']['tp_s'])) < 1e-9 and abs(float(row[5]) - 15.) < 1e-9)
        s1 = wiz.base.scenarios[0]; ov = w.project.experiment_overrides.get('scenario.wind_heading_rad')
        check(R, 'scenario1_wind_heading_from_project', ov is not None and abs(s1.wind_heading_rad - float(ov)) < 1e-9,
              scenario_rad=s1.wind_heading_rad, override_rad=ov)
        wiz.scenarios.item(0, 7).setText('2'); wiz.seed_mode.setCurrentText('FIXED'); wiz.seed_count.setValue(1)
        wiz.submit(); pump(app, .3); definition = wiz.definition
    finally:
        wiz.close(); wiz.deleteLater()
    check(R, 'wizard_accept_path', definition is not None)
    if definition is None:
        return
    plan = preview(definition); V['plan'] = dict(total_runs=plan.total_runs, simulated_s=plan.simulated_seconds)
    check(R, 'tiny_batch_plan', plan.total_runs == 1, total_runs=plan.total_runs)
    if plan.total_runs > 3:
        return
    a, rows_a = _batch(ctx, w, definition, 'A'); V['run_A'] = a
    b, rows_b = _batch(ctx, w, definition.clone(), 'B'); V['run_B'] = b
    keys = [k for k in (rows_a[0] if rows_a else {}) if rows_b and k in rows_b[0]]
    diff = 0.
    for x, y in zip(rows_a, rows_b):
        for k in keys:
            if isinstance(x[k], (int, float)) and isinstance(y[k], (int, float)) and not isinstance(x[k], bool):
                diff = max(diff, abs(float(x[k]) - float(y[k])))
            elif x[k] != y[k]:
                diff = float('inf')
    V['reproducibility'] = dict(rows_a=len(rows_a), rows_b=len(rows_b), columns=len(keys), max_abs_difference=diff)
    ha = a['records'][0] if a['records'] else {}; hb = b['records'][0] if b['records'] else {}
    check(R, 'both_runs_completed', ha.get('status') == 'COMPLETED' and hb.get('status') == 'COMPLETED')
    check(R, 'rows_identical', len(rows_a) == len(rows_b) > 0 and diff == 0.)
    check(R, 'hashes_identical', all(ha.get(k) == hb.get(k) and ha.get(k) for k in ('configuration_hash', 'scenario_hash', 'input_hash')))
    check(R, 'exports_written', a['export_done'] and b['export_done'] and not a['export_error'] and not b['export_error'])


# ---------------------------------------------------------------- 8 chaos
def phase_chaos(ctx, w, R):
    app, V, fb = ctx.app, R['values'], w.motion.feedback
    exc0, err0, log0 = len(EXCEPTIONS), fb.errors, len(ctx.ui_log); V['threads_before'] = threading.active_count()
    w.tabs.setCurrentIndex(2); pump(app, .5)
    for _ in range(5):
        w.actions['Run'].trigger(); pump(app, .1); w.actions['Stop'].trigger(); pump(app, .1)
    V['after_run_stop'] = ctl(w); wait_for(app, lambda: not getattr(w, '_starting_science', False), 30.)
    if w.controller.state in w.controller.ACTIVE:
        w.controller.stop()
    V['settled_run_stop'] = wait_idle(app, w, 40.)
    for _ in range(5):
        w.actions['Reset'].trigger(); pump(app, .05)
    pump(app, .5); V['after_reset'] = ctl(w)
    names = [w.camera.itemText(i) for i in range(w.camera.count())]
    for _ in range(3):
        for n in names:
            w.camera.setCurrentText(n); pump(app, .06)
    pump(app, 1.); V['cameras'] = dict(names=names, final=w.camera.currentText())
    sizes = []
    for wh in ((1100, 650), (1366, 768), (1920, 1080), (1540, 960)):
        w.resize(*wh); pump(app, .8); sizes.append(dict(requested=wh, window=[w.width(), w.height()], viewport=[w.viewport.width(), w.viewport.height()]))
    V['resize'] = sizes
    opened = 0
    for _ in range(10):
        QTest.keyClick(w, Qt.Key.Key_K, Qt.KeyboardModifier.ControlModifier); pump(app, .05)
        opened += int(w._command_palette.isVisible())
        QTest.keyClick(w.command_search, Qt.Key.Key_Escape); pump(app, .05)
    pump(app, .3); V['ctrl_k'] = dict(opened=opened, visible_at_end=w._command_palette.isVisible())
    if w._command_palette.isVisible():
        close_palette(app, w)
    inputs = []
    for text in ('abc', '-5'):
        d = w.duration; before = w.project.duration_s; e = fb.errors
        d.setFocus(); d.selectAll(); QTest.keyClicks(d, text); QTest.keyClick(d, Qt.Key.Key_Return); pump(app, .8)
        inputs.append(dict(text=text, field_after=d.text(), duration_before=before, duration_after=w.project.duration_s,
                           errors_reported=fb.errors - e, enabled=d.isEnabled()))
    V['invalid_end'] = inputs
    pump(app, 5.)
    V['threads_after'] = threading.active_count(); V['threads'] = sorted(t.name for t in threading.enumerate())
    V['final'] = ctl(w); V['ui_errors_delta'] = fb.errors - err0; V['exceptions'] = EXCEPTIONS[exc0:]; V['ui_log'] = ctx.ui_log[log0:][:40]
    check(R, 'no_python_exceptions', not V['exceptions'], count=len(V['exceptions']))
    check(R, 'controller_idle_at_end', w.controller.state in ('READY', 'STOPPED', 'COMPLETED') and not V['final']['thread_alive'], state=w.controller.state)
    check(R, 'invalid_end_rejected', all(x['duration_after'] == x['duration_before'] and x['field_after'] == str(x['duration_before']) for x in inputs))
    check(R, 'palette_closed', not w._command_palette.isVisible())
    check(R, 'no_thread_leak', V['threads_after'] <= V['threads_before'] + 1, advisory=True)
    check(R, 'min_size_respected', sizes[0]['window'][0] >= 1100 and sizes[0]['window'][1] >= 650)


# ---------------------------------------------------------------- 9 five-minute tour
def phase_five_minute(ctx, w, R):
    app, V, c = ctx.app, R['values'], w.motion.conditions; out = ctx.out; shots = V['screenshots'] = {}
    w.workspaces.apply('SIMULATION'); w.tabs.setCurrentIndex(2); pump(app, 1.2)
    shots['1_simulation_window'] = shotw(w, out/'five_min_1_simulation_window.png')
    attempt(R, 'sea', c.select_sea, 'ROUGH'); attempt(R, 'maneuver', c.select_maneuver, 'COURSE CHANGE')
    set_view(app, w, 'ANTENNA TRACKING')
    press(app, w, 'Run'); ok, _ = wait_for(app, lambda: (w.motion.loop.last_t or 0.) >= 6., 90.)
    V['shown_t_at_shot'] = w.motion.loop.last_t; V['camera'] = w.camera.currentText()
    pa.shot(w, out/'five_min_2_rough_course_tracking_t6.png'); shots['2_tracking_t6'] = str(out/'five_min_2_rough_course_tracking_t6.png')
    check(R, 'reached_t6', ok, shown_t=V['shown_t_at_shot'])
    if w.controller.state in w.controller.ACTIVE:
        w.controller.stop()
    wait_idle(app, w); pump(app, 1.)
    w.workspaces.apply('COMPONENT LAB'); w.catalog_dock.show(); pump(app, 1.5)
    shots['3_component_lab'] = shotw(w, out/'five_min_3_component_lab.png')
    w.workspaces.apply('SIMULATION'); w.show_bottom_panel(w.drive_dock); pump(app, 1.)
    e = w.motion.feedback.errors; click(app, w.drive_design.analyse, 1.5)
    V['analyse_errors'] = w.motion.feedback.errors - e; V['budget'] = w.drive_design.budget.toPlainText()[:1200]
    shots['4_drive_design'] = shotw(w, out/'five_min_4_drive_design_analyse.png')
    check(R, 'analyse_produced_budget', V['analyse_errors'] == 0 and bool(V['budget'].strip()))
    V['palette_open'] = open_palette(app, w); QTest.keyClicks(w.command_search, 'motor'); pump(app, .6)
    pal = w._command_palette; V['palette_top'] = [c.id for c in pal.results[:5]]
    shots['5_palette_window'] = shotw(w, out/'five_min_5_palette_window.png')
    shots['5_palette_popup'] = shotw(pal, out/'five_min_5_palette_popup.png')
    try:
        screen = w.screen(); g = w.frameGeometry().united(pal.frameGeometry()); o = screen.geometry().topLeft()
        screen.grabWindow(0, g.x() - o.x(), g.y() - o.y(), g.width(), g.height()).save(str(out/'five_min_5_palette_screen.png'))
        shots['5_palette_screen'] = str(out/'five_min_5_palette_screen.png')
    except Exception as exc:
        shots['5_palette_screen'] = 'ERROR ' + repr(exc)
    close_palette(app, w)
    check(R, 'all_screenshots_saved', all(not str(v).startswith('ERROR') for v in shots.values()))


# ---------------------------------------------------------------- runner
def run_phase(ctx, name, fn):
    CUR['phase'] = name; R = dict(ok=False, checks={}, values={}); t0 = time.perf_counter()
    exc0, log0, guard0 = len(EXCEPTIONS), len(ctx.ui_log), len(ctx.guard.log); w = None
    try:
        w = new_window(ctx); R['ui_errors_start'] = w.motion.feedback.errors
        fn(ctx, w, R)
        R['ok'] = 'step_errors' not in R and all(c['passed'] for c in R['checks'].values() if not c['advisory'])
    except Exception:
        R['error'] = traceback.format_exc()[-2500:]
    finally:
        try:
            if w is not None:
                R['ui_errors_end'] = w.motion.feedback.errors
                if not R.get('window_closed'):
                    R['window_closed'] = close_window(ctx, w)
        except Exception:
            R['close_error'] = traceback.format_exc()[-1200:]
    CUR['phase'] = name
    R['seconds'] = round(time.perf_counter() - t0, 2); R['exceptions'] = EXCEPTIONS[exc0:]
    R['ui_log'] = ctx.ui_log[log0:][:80]; R['modal_log'] = ctx.guard.log[guard0:][:60]
    # Red-team rule: an unexpected error dialog fails the phase even when every scripted check passed.
    # Only the deliberate invalid-input rejections of the chaos phase ('Duration was not changed') are expected.
    unexpected = [e for e in R['ui_log'] if e.get('kind') == 'report_error' and e.get('context') != 'Duration was not changed']
    R['unexpected_error_dialogs'] = len(unexpected)
    if unexpected:
        R['checks']['no_unexpected_error_dialogs'] = dict(passed=False, advisory=False, detail=[str(e.get('error'))[:160] for e in unexpected[:5]])
        R['ok'] = False
    R['failed_checks'] = [k for k, c in R['checks'].items() if not c['passed'] and not c['advisory']]
    ctx.report['phases'][name] = R; ctx.write()
    print(f'{name}: {"OK" if R["ok"] else "FAILED"} ({R["seconds"]} s) {R["failed_checks"] or ""}', flush=True)


def main(out, phases):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=False)
    os.environ['MARINESAT_SETTINGS_PATH'] = str(out/'settings.ini')
    hang = open(out/'hang_traceback.txt', 'w'); faulthandler.dump_traceback_later(45*60, exit=True, file=hang)
    QApplication.setAttribute(Qt.ApplicationAttribute.AA_DontUseNativeDialogs, True)   # file dialogs become dismissable widgets
    app = QApplication.instance() or QApplication([])
    sys.excepthook = _hook; threading.excepthook = _thread_hook
    ctx = Ctx(out, app); ctx.report['phases_requested'] = phases
    table = {name: globals()['phase_' + name] for name in PHASES}
    try:
        for name in phases:
            if name not in table:
                ctx.report['phases'][name] = dict(ok=False, error=f'unknown phase (known: {", ".join(PHASES)})'); continue
            run_phase(ctx, name, table[name])
    finally:
        CUR['phase'] = 'end'
        done = ctx.report['phases']
        ctx.report['summary'] = dict(phases_ok=sum(1 for r in done.values() if r.get('ok')), phases_failed=sum(1 for r in done.values() if not r.get('ok')),
                                     failed=[k for k, r in done.items() if not r.get('ok')],
                                     ui_errors=sum((r.get('ui_errors_end') or 0) - (r.get('ui_errors_start') or 0) for r in done.values()),
                                     python_exceptions=len(EXCEPTIONS), modal_dialogs_dismissed=len(ctx.guard.log))
        ctx.report['ui_errors'] = ctx.ui_log[:300]; ctx.report['exceptions_late'] = [e for e in EXCEPTIONS if e['phase'] == 'end']
        ctx.report['finished'] = time.strftime('%Y-%m-%d %H:%M:%S')
        ctx.report['threads_at_end'] = sorted(f'{t.name}{" (daemon)" if t.daemon else ""}' for t in threading.enumerate())
        ctx.write(); faulthandler.cancel_dump_traceback_later(); hang.close()
    print(json.dumps(ctx.report['summary']), flush=True)
    if any(t is not threading.main_thread() and not t.daemon and t.is_alive() for t in threading.enumerate()):
        os._exit(0)   # a stuck non-daemon worker must not hang the runner after the JSON is written


if __name__ == '__main__':
    multiprocessing.freeze_support()
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    main(sys.argv[1], sys.argv[2:] or list(PHASES))

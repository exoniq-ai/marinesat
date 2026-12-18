"""Frame-pacing attribution probe (MEASUREMENT ONLY; no project source is edited, no scientific data is touched).

Runs one live run of a representative active scenario (default ROUGH_COURSE_CHANGE = ROUGH sea + COURSE CHANGE,
camera ANTENNA TRACKING) through several UI phases (SIMULATION workspace, camera switches, ANALYSIS workspace with
and without the 3D tab, toolbar show/hide) and attributes every frame interval > 25 ms / > 50 ms to the work that ran
inside it, using time.perf_counter timestamps from thin Python wrappers:

  * RenderLoop.render and its sub-steps (clock observe / advance / resync, visual_row, Viewport.present and the
    present sub-steps, the bridge.changed emit = QVariantMap conversion + QML binding re-evaluation, from
    Viewport.emit_ms which present() already measures);
  * MainWindow.tick and the methods it calls (bus copy, plots, table, audio, status/heartbeat labels ...);
  * IPC batch arrival (TelemetryBus.publish on the supervisor thread: holds the GIL while it runs);
  * QQuickWindow beforeFrameBegin / beforeSynchronizing / afterSynchronizing / beforeRendering / afterRendering /
    afterFrameEnd / frameSwapped / afterAnimating;
  * Python gc (gc.callbacks), QML/JS garbage collection (qt.qml.gc.statistics log category, if Qt emits it);
  * every Qt event dispatch on the GUI thread >= 0.4 ms (QApplication.notify override: LayoutRequest, Resize,
    Timer events of the QQuickWidget = scene-graph sync+render, UpdateRequest = window composition / vsync, ...);
  * tab switches, camera switches, workspace changes, toolbar hide/show; a 5 ms event-loop sentinel timer.

Every wrapper calls the original with the same arguments and returns its result (exceptions propagate unchanged).
Each recorded span keeps its SELF time (time minus traced children), so a late frame decomposes into exclusive
causes plus 'unattributed' (GPU / vsync / driver / untraced C++ / idle).

Usage:  python -X utf8 examples/pacing_probe.py OUT [seconds=84] [scenario=ROUGH_COURSE_CHANGE]
        scenario LAYOUT_ONLY skips the run and only records the low-resolution layout budget.
        env PACING_NOTIFY=0 disables the QApplication.notify tracer (lower overhead, less attribution).
Writes OUT/pacing.json (rewritten after every phase) and OUT/settings.ini (isolated workspace settings).
"""
import bisect, gc, json, math, os, re, statistics, sys, threading, time, traceback, multiprocessing
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
perf = time.perf_counter
SPAN_CAP = 1_500_000            # preallocation guard; recording stops (not the app) when reached
EVENT_MIN_S = 0.0004            # Qt event dispatches shorter than this are counted, not stored
EVENT_ALWAYS = {'LayoutRequest', 'Resize', 'Show', 'Hide', 'Polish', 'StyleChange', 'FontChange', 'ShowToParent', 'HideToParent'}
LATE_MS = (16.7, 33.4, 50.)
ATTRIBUTE_MS = (25., 50.)


# ====================================================================== recorder
class Recorder:
    """Main-thread span stack with self-time accounting; other threads go to thread_spans."""

    def __init__(self):
        self.main = threading.get_ident(); self.enabled = True
        self.stack = []                 # frames: [label, t0, child_seconds]
        self.spans = []                 # (t0, t1, label, self_s, depth)   main thread
        self.thread_spans = []          # (t0, t1, label)                  any other thread
        self.points = []                # (t, label, detail)
        self.frames = []                # afterRendering timestamps
        self.loop_ticks = []            # 5 ms sentinel timestamps
        self.qml_gc = []                # (t, category, message)
        self.event_counts = defaultdict(lambda: [0, 0.])   # Qt event type name -> [count, total seconds] (main thread)
        self.emit_samples = []          # (t, emit_ms) from Viewport.emit_ms
        self.mark = {}
        self.dropped = 0

    # -- stack spans
    def enter(self, label):
        fr = [label, perf(), 0.]
        self.stack.append(fr)
        return fr

    def exit(self, fr, label=None, min_s=0.):
        t1 = perf(); dur = t1 - fr[1]; st = self.stack
        if fr in st:                                   # identity search over a shallow stack
            while st[-1] is not fr:
                st.pop()                               # unbalanced inner frame (e.g. a missing afterRendering)
            st.pop()
            if st:
                st[-1][2] += dur
        if dur >= min_s and self.enabled:
            if len(self.spans) < SPAN_CAP:
                self.spans.append((fr[1], t1, label or fr[0], dur - fr[2], len(st)))
            else:
                self.dropped += 1
        return dur

    def pop_label(self, label):
        st = self.stack
        for i in range(len(st) - 1, max(-1, len(st) - 5), -1):
            if st[i][0] == label:
                self.exit(st[i]); return

    def child(self, t0, t1, label):
        """Synthetic child span of the current top frame (used for the emit measured by present itself)."""
        dur = t1 - t0
        if self.stack:
            self.stack[-1][2] += dur
        if self.enabled and len(self.spans) < SPAN_CAP:
            self.spans.append((t0, t1, label, dur, len(self.stack)))

    def point(self, label, detail=None):
        if self.enabled:
            self.points.append((perf(), label, detail))


REC = Recorder()
PATCHES = []


def wrap(fn, label, any_thread=False):
    rec = REC

    if any_thread:
        def wrapped(*a, **k):
            if threading.get_ident() != rec.main:
                t0 = perf()
                try:
                    return fn(*a, **k)
                finally:
                    if rec.enabled and len(rec.thread_spans) < SPAN_CAP:
                        rec.thread_spans.append((t0, perf(), label))
            fr = rec.enter(label)
            try:
                return fn(*a, **k)
            finally:
                rec.exit(fr)
    else:
        def wrapped(*a, **k):
            fr = rec.enter(label)
            try:
                return fn(*a, **k)
            finally:
                rec.exit(fr)
    wrapped.__wrapped__ = fn
    wrapped.__name__ = getattr(fn, '__name__', label)
    return wrapped


def patch(owner, name, label, any_thread=False, notes=None):
    """Replace owner.name (instance, class or module attribute) by a timing wrapper. Recorded for restore."""
    try:
        original = getattr(owner, name)
        had_own = name in getattr(owner, '__dict__', {})
        setattr(owner, name, wrap(original, label, any_thread))
        PATCHES.append((owner, name, original, had_own))
        if notes is not None:
            notes.append(f'{label} <- {type(owner).__name__}.{name}')
        return True
    except Exception as exc:
        if notes is not None:
            notes.append(f'FAILED {label}: {exc!r}')
        return False


def restore_patches():
    for owner, name, original, had_own in reversed(PATCHES):
        try:
            if had_own or isinstance(owner, type) or type(owner).__name__ == 'module':
                setattr(owner, name, original)
            else:
                delattr(owner, name)
        except Exception:
            pass
    PATCHES.clear()


def reconnect_timer(timer, slot, label, notes):
    """A QTimer whose timeout holds a bound method: reconnect it to a wrapper of the same slot (same behaviour)."""
    try:
        timer.timeout.disconnect()
        timer.timeout.connect(wrap(slot, label))
        notes.append(f'{label} <- timer reconnected')
    except Exception as exc:
        notes.append(f'FAILED {label}: {exc!r}')


# ====================================================================== Qt application with event tracer
def make_app():
    from PySide6.QtWidgets import QApplication
    # OPT-IN (PACING_NOTIFY=1): a Python QApplication.notify override is entered for events of EVERY thread; while the
    # main thread holds the GIL inside the synchronous QML load (QQuickWidget.setSource) a render/loader-thread event
    # then waits for the GIL -> deadlock (observed on the user's machine: hang in viewport.__init__ setSource).
    tracer = os.environ.get('PACING_NOTIFY', '0') == '1'
    if not tracer:
        return QApplication.instance() or QApplication(sys.argv[:1]), False

    class ProbeApp(QApplication):
        def notify(self, receiver, event):
            rec = REC
            if not tracer or threading.get_ident() != rec.main:
                return super().notify(receiver, event)
            et = event.type()
            fr = rec.enter(None)
            try:
                return super().notify(receiver, event)
            finally:
                t1 = perf(); dur = t1 - fr[1]; st = rec.stack
                if fr in st:
                    while st[-1] is not fr:
                        st.pop()
                    st.pop()
                    if st:
                        st[-1][2] += dur
                try:
                    name = et.name
                except Exception:
                    name = str(et)
                c = rec.event_counts[name]; c[0] += 1; c[1] += dur
                if rec.enabled and (dur >= EVENT_MIN_S or name in EVENT_ALWAYS):
                    try:
                        cls = type(receiver).__name__
                    except Exception:
                        cls = '?'
                    if len(rec.spans) < SPAN_CAP:
                        rec.spans.append((fr[1], t1, f'event:{name}:{cls}', dur - fr[2], len(st)))
    app = QApplication.instance() or ProbeApp(sys.argv[:1])
    return app, tracer and isinstance(app, ProbeApp)


def install_qml_gc_log(notes):
    """Ask Qt's JS memory manager to log each GC (category qt.qml.gc.statistics) and capture it with timestamps."""
    from PySide6.QtCore import QLoggingCategory, qInstallMessageHandler
    try:
        QLoggingCategory.setFilterRules('qt.qml.gc.statistics.debug=true\nqt.qml.gc.allocatorStats.debug=false')
    except Exception as exc:
        notes.append(f'qml gc filter FAILED {exc!r}')

    def handler(mode, context, message):
        try:
            category = context.category or ''
            if isinstance(category, bytes):
                category = category.decode('utf-8', 'replace')
            if 'qt.qml.gc' in category:
                if len(REC.qml_gc) < 20000:
                    REC.qml_gc.append((perf(), category, str(message)[:240]))
                return
            sys.stderr.write(f'[qt] {message}\n')
        except Exception:
            pass
    qInstallMessageHandler(handler)
    notes.append('qml gc statistics log handler installed')


def install_gc_callback():
    rec = REC
    open_frames = {}

    def callback(phase, info):
        try:
            ident = threading.get_ident()
            if ident != rec.main:
                if phase == 'start':
                    open_frames[ident] = perf()
                else:
                    t0 = open_frames.pop(ident, None)
                    if t0 is not None and rec.enabled:
                        rec.thread_spans.append((t0, perf(), f'gc.gen{info.get("generation")} (thread)'))
                return
            if phase == 'start':
                rec.mark['gc'] = rec.enter(f'gc.gen{info.get("generation")}')
            else:
                fr = rec.mark.pop('gc', None)
                if fr is not None:
                    rec.exit(fr)
        except Exception:
            pass
    gc.callbacks.append(callback)
    return callback


# ====================================================================== instrumentation of the window
def instrument(w, notes):
    from PySide6.QtCore import Qt, QTimer
    import marine_sat_sim.gui.motion_ux as mux
    import marine_sat_sim.gui.viewport as vpm
    import marine_sat_sim.application.service as svc
    import marine_sat_sim.visualization.visual_asset as va
    import marine_sat_sim.visualization.antenna_reference as aref
    import marine_sat_sim.visualization.service_sequence as sseq
    import marine_sat_sim.visualization.propeller_visual as prop
    import marine_sat_sim.visualization.ocean_life as olife
    import marine_sat_sim.visualization.watch as watch
    import marine_sat_sim.visualization.gpu_ocean as gocean
    vp = w.viewport; loop = w.motion.loop; rec = REC

    # ---- render loop
    patch(loop, 'render', 'render', notes=notes)
    for name in ('observe', 'advance_live', 'resync'):
        patch(loop.clock, name, 'render.clock.' + name, notes=notes)
    patch(mux, 'visual_row', 'render.visual_row', notes=notes)

    # ---- viewport.present and its sub-steps (module globals are read at call time)
    for name, label in (('scene_snapshot', 'present.scene_snapshot'), ('visual_fallback_active', 'present.visual_fallback_active(stat)'),
                        ('wake_layers_ned', 'present.wake.layers'), ('wake_layer_colors', 'present.wake.colors'),
                        ('drape_visual_wake', 'present.wake.drape'), ('contact_system_vessel', 'present.wake.contact'),
                        ('stern_source_foam', 'present.wake.stern')):
        patch(vpm, name, label, notes=notes)
    patch(vpm.Geometry, 'assign', 'present.geometry_assign(upload)', notes=notes)
    for owner, name, label in ((va, 'qt_pose', 'present.qt_pose'), (va, 'view_decision', 'present.view_decision'),
                               (aref, 'antenna_references', 'present.antenna_references'),
                               (sseq, 'tracking_readout', 'present.tracking_readout'), (sseq, 'tracking_reason', 'present.tracking_reason'),
                               (watch, 'hud_readout', 'present.hud_readout'), (watch, 'visual_sea_state', 'present.visual_sea_state'),
                               (prop, 'sync_presentation', 'present.propeller_sync'),
                               (gocean, 'reference_surface_v2', 'present.life.surface'),
                               (olife.OceanLife, 'step', 'present.life.step'), (olife.OceanLife, 'frame', 'present.life.frame_rows')):
        patch(owner, name, label, notes=notes)
    for name, label in (('_gpu_ocean', 'present.gpu_ocean_uniforms'), ('_apply_watch', 'present.apply_watch(HUD)'),
                        ('_component_frame_cached', 'present.component_frame'), ('_heading_fields', 'present.heading_fields'),
                        ('tracking_text', 'present.tracking_text'), ('metadata', 'viewport.metadata'),
                        ('lifecycle_state', 'viewport.lifecycle_state'), ('set_camera', 'viewport.set_camera'),
                        ('refresh_service', 'viewport.refresh_service')):
        patch(vp, name, label, notes=notes)

    life_original = vp._life_fields

    def life_fields(*a, **k):
        fr = rec.enter('present.life_fields')
        try:
            return life_original(*a, **k)
        finally:
            rec.exit(fr); rec.mark['life_exit'] = perf()
    vp._life_fields = life_fields; PATCHES.append((vp, '_life_fields', life_original, False))

    present_original = vp.present

    def present(row, components=None):
        vp.emit_ms = None; rec.mark.pop('life_exit', None)
        fr = rec.enter('present')
        try:
            return present_original(row, components)
        finally:
            emit = getattr(vp, 'emit_ms', None); t_life = rec.mark.get('life_exit')
            if emit is not None:
                rec.emit_samples.append((perf(), float(emit)))
                if t_life is not None and t_life >= fr[1]:
                    # present() times the emit itself (bridge.value=frame; changed.emit()), right after _life_fields
                    rec.child(t_life, t_life + emit/1e3, 'present.emit(QVariantMap+QML bindings)')
            rec.exit(fr)
    vp.present = present; PATCHES.append((vp, 'present', present_original, False))

    # ---- scientific tick and what it calls
    patch(w, 'tick', 'tick', notes=notes)
    for name, label in (('message', 'tick.message(events)'), ('update_controls', 'tick.update_controls'),
                        ('refresh_signals', 'tick.refresh_signals'), ('send_unreal_state', 'tick.send_unreal_state'),
                        ('_apply_audio', 'tick.apply_audio')):
        patch(w, name, label, notes=notes)
    patch(svc.TelemetryBus, 'view', 'bus.view(copy)', any_thread=True, notes=notes)
    patch(svc.TelemetryBus, 'all_rows', 'bus.all_rows(copy)', any_thread=True, notes=notes)
    patch(svc.TelemetryBus, 'publish', 'ipc.publish', any_thread=True, notes=notes)
    if getattr(w, 'audio', None) is not None:
        patch(w.audio, 'lifecycle', 'tick.audio.lifecycle', notes=notes)
        reconnect_timer(w.audio.timer, w.audio._tick, 'audio._tick', notes)
    patch(w.engineering_panel, 'present', 'tick.engineering_panel', notes=notes)
    patch(w.analysis, 'present', 'tick.analysis_plots', notes=notes)
    patch(w.data_model, 'set_rows', 'tick.table_refresh', notes=notes)
    status = w.statusBar(); w._pacing_status_ref = status          # keep the wrapper (and its patch) alive
    patch(status, 'showMessage', 'tick.status_bar', notes=notes)
    patch(w.clock, 'setText', 'tick.clock_label', notes=notes)
    patch(w.slider, 'setValue', 'tick.replay_slider', notes=notes)

    # ---- other periodic GUI-thread work
    hb = w.motion.heartbeat; fb = w.motion.feedback
    reconnect_timer(hb.timer, hb.update, 'heartbeat.update', notes)
    reconnect_timer(fb.rescan, getattr(fb, '_idle_scan', fb.scan), 'feedback.rescan(findChildren)', notes)
    ws = getattr(w, 'workspaces', None)
    if ws is not None:
        reconnect_timer(ws._layout_timer, ws.remember_layout, 'workspace.remember_layout(QSettings)', notes)
        if hasattr(ws, '_idle_timer'):            # phase 2: captures during a run are written when idle
            reconnect_timer(ws._idle_timer, ws._flush_when_idle, 'workspace.flush_deferred_layout', notes)
        patch(ws, 'apply', 'workspace.apply', notes=notes)
    rs = getattr(w, 'responsive', None)
    if rs is not None:                            # phase 2 low-resolution layout policy
        reconnect_timer(rs.timer, rs._tick, 'responsive.evaluate', notes)
        reconnect_timer(rs.line_timer, rs.refresh_line, 'responsive.info_line', notes)

    # ---- markers
    w.tabs.currentChanged.connect(lambda i: rec.point('tab', int(i)))
    w.camera.currentTextChanged.connect(lambda s: rec.point('camera', str(s)))

    # ---- scene graph signals (QQuickWidget renders on the GUI thread)
    win = vp.quickWindow(); direct = Qt.ConnectionType.DirectConnection

    def on(sig, fn, name):
        def guarded():                                 # the span stack belongs to the GUI thread only
            if threading.get_ident() == rec.main:
                fn()
            elif rec.enabled:
                rec.thread_spans.append((perf(), perf(), 'qsg.' + name + ' (render thread)'))
        try:
            getattr(win, sig).connect(guarded, direct); notes.append('qsg ' + name)
        except Exception as exc:
            notes.append(f'qsg {name} FAILED {exc!r}')

    def after_rendering():
        rec.pop_label('qsg.render')
        if rec.enabled:
            rec.frames.append(perf())
    on('beforeFrameBegin', lambda: rec.enter('qsg.frame'), 'beforeFrameBegin')
    on('afterFrameEnd', lambda: rec.pop_label('qsg.frame'), 'afterFrameEnd')
    on('beforeSynchronizing', lambda: rec.enter('qsg.sync(QML->scene graph)'), 'beforeSynchronizing')
    on('afterSynchronizing', lambda: rec.pop_label('qsg.sync(QML->scene graph)'), 'afterSynchronizing')
    on('beforeRendering', lambda: rec.enter('qsg.render'), 'beforeRendering')
    on('afterRendering', after_rendering, 'afterRendering')
    on('frameSwapped', lambda: rec.point('qsg.frameSwapped'), 'frameSwapped')
    on('afterAnimating', lambda: rec.point('qsg.afterAnimating'), 'afterAnimating')
    on('sceneGraphInitialized', lambda: rec.point('qsg.sceneGraphInitialized'), 'sceneGraphInitialized')
    on('sceneGraphInvalidated', lambda: rec.point('qsg.sceneGraphInvalidated'), 'sceneGraphInvalidated')

    # ---- event-loop sentinel (detects GUI-thread stalls also when the 3D view is not rendering)
    sentinel = QTimer(w); sentinel.setTimerType(Qt.TimerType.PreciseTimer); sentinel.setInterval(5)
    sentinel.timeout.connect(lambda: rec.loop_ticks.append(perf()) if rec.enabled else None); sentinel.start()
    w._pacing_sentinel = sentinel


def overhead_calibration():
    """Cost of one traced call (enter/exit pair + closure) measured on a no-op, in microseconds."""
    f = wrap(lambda: None, 'calibration'); REC.enabled = False
    n = 20000; t = perf()
    for _ in range(n):
        f()
    us = (perf() - t)/n*1e6
    t = perf()
    for _ in range(n):
        (lambda: None)()
    base = (perf() - t)/n*1e6
    REC.enabled = True
    return dict(traced_call_us=us, plain_call_us=base, overhead_per_span_us=us - base)


# ====================================================================== event-loop helpers (real event loop, no sleep polling)
def run_loop(seconds):
    from PySide6.QtCore import QEventLoop, QTimer
    loop = QEventLoop(); QTimer.singleShot(max(0, int(seconds*1000)), loop.quit); loop.exec()


def wait_until(cond, timeout, step=.05):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        try:
            if cond():
                return True, round(time.monotonic() - t0, 3)
        except Exception:
            pass
        run_loop(step)
    return False, timeout


def make_guard():
    try:
        from master_gui_acceptance import ModalGuard        # records and dismisses unexpected modal dialogs
        return ModalGuard()
    except Exception:
        from PySide6.QtCore import QObject, QTimer
        from PySide6.QtWidgets import QApplication, QDialog, QMessageBox

        class Guard(QObject):
            def __init__(self):
                super().__init__(); self.log = []
                self.timer = QTimer(self); self.timer.setInterval(150); self.timer.timeout.connect(self.tick); self.timer.start()

            def tick(self):
                m = QApplication.activeModalWidget()
                if m is not None:
                    self.log.append(dict(t=time.monotonic(), cls=type(m).__name__, title=m.windowTitle()[:160]))
                    QTimer.singleShot(0, (m.reject if isinstance(m, (QDialog, QMessageBox)) else m.close))
        return Guard()


# ====================================================================== analysis
def stats(values):
    v = sorted(float(x) for x in values)
    if not v:
        return dict(count=0)
    pick = lambda q: v[min(len(v)-1, int(round(q*(len(v)-1))))]
    out = dict(count=len(v), mean=round(statistics.fmean(v), 3), median=round(pick(.5), 3), p95=round(pick(.95), 3),
               p99=round(pick(.99), 3), max=round(v[-1], 3), fps=round(1000./statistics.fmean(v), 2))
    for limit in LATE_MS:
        n = sum(x > limit for x in v); out[f'late_over_{limit:g}'] = n; out[f'late_pct_over_{limit:g}'] = round(100.*n/len(v), 3)
    return out


def qml_gc_events():
    """Group qt.qml.gc log lines (within 3 ms) into GC events; duration = largest 'N ms' figure in the group."""
    events = []
    for t, cat, msg in REC.qml_gc:
        ms = [float(x) for x in re.findall(r'(\d+(?:\.\d+)?)\s*ms', msg)]
        if events and t - events[-1]['t_end'] < .003:
            e = events[-1]; e['t_end'] = t; e['lines'].append(msg[:160]); e['ms'] = max([e['ms']] + ms)
        else:
            events.append(dict(t_end=t, lines=[msg[:160]], ms=max(ms) if ms else 0.))
    return events


def ipc_batches():
    batches = []
    for t0, t1, label in sorted(x for x in REC.thread_spans if x[2] == 'ipc.publish'):
        if batches and t0 - batches[-1][1] < .003:
            batches[-1][1] = t1; batches[-1][2] += 1
        else:
            batches.append([t0, t1, 1])
    return batches


class Index:
    """Overlap queries over recorded spans (sorted by start)."""

    def __init__(self, spans):
        self.spans = sorted(spans); self.starts = [s[0] for s in self.spans]
        self.maxdur = max((s[1] - s[0] for s in self.spans), default=0.)

    def overlapping(self, a, b, horizon=2.5):
        lo = bisect.bisect_left(self.starts, a - min(self.maxdur, horizon)); hi = bisect.bisect_left(self.starts, b)
        for s in self.spans[lo:hi]:
            if s[1] > a:
                yield s


def decompose(idx, a, b):
    """Exclusive self-time per label inside [a, b] (uniform allocation of each span's self time over its duration)."""
    acc = defaultdict(float)
    for t0, t1, label, self_s, depth in idx.overlapping(a, b):
        dur = t1 - t0
        if dur <= 0:
            continue
        overlap = min(b, t1) - max(a, t0)
        if overlap > 0 and self_s > 0:
            acc[label] += self_s*overlap/dur
    return acc


def markers(a, b, gc_events, batches, points_sorted, point_times, thread_idx):
    out = []
    lo = bisect.bisect_left(point_times, a); hi = bisect.bisect_right(point_times, b)
    for t, label, detail in points_sorted[lo:hi]:
        if label in ('qsg.afterAnimating', 'qsg.frameSwapped'):
            continue
        out.append(dict(t_ms=round((t - a)*1e3, 2), kind=label, detail=detail))
    for e in gc_events:
        if a - .05 <= e['t_end'] <= b + .002:
            out.append(dict(kind='qml_gc', end_ms=round((e['t_end'] - a)*1e3, 2), ms=e['ms'], first=e['lines'][0][:100]))
    for t0, t1, n in batches:
        if t1 > a and t0 < b:
            out.append(dict(kind='ipc_batch(supervisor thread holds GIL)', start_ms=round((t0 - a)*1e3, 2), ms=round((t1 - t0)*1e3, 3), rows=n))
    for t0, t1, label in thread_idx.overlapping(a, b):
        if label != 'ipc.publish':
            out.append(dict(kind=label, start_ms=round((t0 - a)*1e3, 2), ms=round((t1 - t0)*1e3, 3)))
    return out


def analyse(phases, t_origin):
    idx = Index(REC.spans)
    thread_idx = Index([(t0, t1, label, 0., 0) for t0, t1, label in REC.thread_spans if label != 'ipc.publish'])
    gc_events = qml_gc_events(); batches = ipc_batches()
    points_sorted = sorted(REC.points, key=lambda p: p[0]); point_times = [p[0] for p in points_sorted]
    frames = REC.frames; ticks = REC.loop_ticks
    result = dict(phases={}, late_frames=[], loop_stalls=[])
    ranking = {thr: defaultdict(lambda: dict(total_ms=0., frames=0, primary=0)) for thr in ATTRIBUTE_MS}
    stall_ranking = defaultdict(lambda: dict(total_ms=0., stalls=0, primary=0))
    detail_budget = 600
    for ph in phases:
        a, b, actions = ph['t0'], ph['t1'], ph.get('action_times', [])
        f = [t for t in frames if a <= t <= b]
        dts = [(f[i-1], f[i]) for i in range(1, len(f))]
        quiet = [(x, y) for x, y in dts if not any(x - .75 <= t <= y for t in actions)]
        tk = [t for t in ticks if a <= t <= b]
        gaps = [(tk[i-1], tk[i]) for i in range(1, len(tk))]
        budget = decompose(idx, a, b); span_s = max(b - a, 1e-9)
        top_budget = sorted(budget.items(), key=lambda kv: -kv[1])[:25]
        n_present = sum(1 for s in REC.spans if s[2] == 'present' and a <= s[0] <= b)
        emit = [e for t, e in REC.emit_samples if a <= t <= b]
        ph_out = dict(name=ph['name'], seconds=round(b - a, 3), description=ph.get('description'),
                      frame_intervals_ms=stats([(y - x)*1e3 for x, y in dts]),
                      frame_intervals_ms_excluding_0_75s_after_actions=stats([(y - x)*1e3 for x, y in quiet]),
                      loop_sentinel_gap_ms=stats([(y - x)*1e3 for x, y in gaps]),
                      presents=n_present, emit_ms=stats(emit),
                      gui_thread_ms_per_second_by_cause={k: round(v*1e3/span_s, 3) for k, v in top_budget},
                      gui_thread_busy_traced_pct=round(100.*sum(budget.values())/span_s, 2),
                      viewport=ph.get('viewport'), state=ph.get('state'), extra=ph.get('extra'))
        # late frames
        for x, y in dts:
            ms = (y - x)*1e3
            if ms <= ATTRIBUTE_MS[0]:
                continue
            acc = decompose(idx, x, y); traced = sum(acc.values())
            acc['unattributed (GPU/vsync/driver/untraced/idle)'] = max(0., (y - x) - traced)
            ranked = sorted(acc.items(), key=lambda kv: -kv[1])
            primary = ranked[0][0]
            for thr in ATTRIBUTE_MS:
                if ms > thr:
                    for label, s in ranked:
                        r = ranking[thr][label]; r['total_ms'] += s*1e3
                        r['frames'] += int(s*1e3 >= 2.)
                    ranking[thr][primary]['primary'] += 1
            if detail_budget > 0 or ms > 50.:
                detail_budget -= 1
                result['late_frames'].append(dict(phase=ph['name'], t_s=round(x - t_origin, 4), interval_ms=round(ms, 2),
                                                  causes_ms=[(k, round(v*1e3, 2)) for k, v in ranked[:10] if v*1e3 >= .05],
                                                  markers=markers(x, y, gc_events, batches, points_sorted, point_times, thread_idx)[:25]))
        # event-loop stalls (meaningful also without 3D frames, e.g. ANALYSIS on the Plots tab)
        for x, y in gaps:
            ms = (y - x)*1e3
            if ms <= ATTRIBUTE_MS[0]:
                continue
            acc = decompose(idx, x, y); traced = sum(acc.values())
            acc['unattributed (untraced C++ / OS / GIL wait)'] = max(0., (y - x) - traced)
            ranked = sorted(acc.items(), key=lambda kv: -kv[1])
            for label, s in ranked:
                r = stall_ranking[label]; r['total_ms'] += s*1e3; r['stalls'] += int(s*1e3 >= 2.)
            stall_ranking[ranked[0][0]]['primary'] += 1
            if len(result['loop_stalls']) < 300 or ms > 50.:
                result['loop_stalls'].append(dict(phase=ph['name'], t_s=round(x - t_origin, 4), gap_ms=round(ms, 2),
                                                  causes_ms=[(k, round(v*1e3, 2)) for k, v in ranked[:8] if v*1e3 >= .05],
                                                  markers=markers(x, y, gc_events, batches, points_sorted, point_times, thread_idx)[:15]))
        result['phases'][ph['name']] = ph_out
    for thr in ATTRIBUTE_MS:
        rows = sorted(ranking[thr].items(), key=lambda kv: -kv[1]['total_ms'])
        result[f'attribution_frames_over_{thr:g}ms'] = [dict(cause=k, total_late_ms=round(v['total_ms'], 2), frames_ge_2ms=v['frames'],
                                                             primary_in=v['primary']) for k, v in rows[:40]]
    rows = sorted(stall_ranking.items(), key=lambda kv: -kv[1]['total_ms'])
    result['attribution_loop_stalls_over_25ms'] = [dict(cause=k, total_ms=round(v['total_ms'], 2), stalls_ge_2ms=v['stalls'],
                                                        primary_in=v['primary']) for k, v in rows[:40]]
    result['qml_gc_events'] = [dict(t_s=round(e['t_end'] - t_origin, 4), ms=e['ms'], lines=e['lines'][:4]) for e in gc_events[:200]]
    result['python_gc'] = {lbl: stats([(t1 - t0)*1e3 for t0, t1, l, s, d in REC.spans if l == lbl])
                           for lbl in sorted({s[2] for s in REC.spans if s[2].startswith('gc.')})}
    result['ipc_batches'] = dict(count=len(batches), rows=sum(b[2] for b in batches),
                                 publish_ms=stats([(b[1] - b[0])*1e3 for b in batches]))
    result['qt_events_main_thread'] = sorted(([k, v[0], round(v[1]*1e3, 2)] for k, v in REC.event_counts.items()), key=lambda r: -r[2])[:40]
    return result


# ====================================================================== layout budget (Task C evidence)
def layout_budget(app, w):
    from PySide6.QtWidgets import QDockWidget, QToolBar
    out = {}
    # targets of the low-resolution policy (gui/responsive.py): 3D view >= 300 px at 1366x768, >= 220 px at 1100x650;
    # at large windows the policy must stay at level 0 (nothing changes)
    targets = {'1366x768_client': 300, '1100x650_client(minimum)': 220}
    for label, (cw, ch) in (('1366x768_client', (1366, 768)), ('1366x690_client(768 screen, taskbar+title)', (1366, 690)),
                            ('1100x650_client(minimum)', (1100, 650)), ('1540x960_client(default)', (1540, 960)),
                            ('1920x1080_client', (1920, 1080))):
        try:
            if w.isMaximized() or w.isFullScreen():
                w.showNormal()
            w.resize(cw, ch); run_loop(1.2)
            page = w.tabs.widget(2); lay = page.layout(); m = lay.contentsMargins()
            items = []
            for i in range(lay.count()):
                it = lay.itemAt(i); wid = it.widget(); g = it.geometry()
                items.append(dict(index=i, kind=type(wid).__name__ if wid is not None else type(it.layout()).__name__ if it.layout() else 'spacer',
                                  name=(wid.objectName() if wid is not None else ''), visible=(wid.isVisible() if wid is not None else True),
                                  y=g.y(), h=g.height(), w=g.width()))
            bars = [dict(name=b.objectName(), y=b.geometry().y(), h=b.height(), w=b.width(), visible=b.isVisible())
                    for b in w.findChildren(QToolBar) if b.isVisible()]
            docks = [dict(name=d.objectName() or d.windowTitle(), area=str(w.dockWidgetArea(d)).split('.')[-1], h=d.height(), w=d.width(),
                          min_h=d.minimumSizeHint().height(), visible=d.isVisible())
                     for d in w.findChildren(QDockWidget) if d.isVisible()]
            out[label] = dict(requested=[cw, ch], window=[w.width(), w.height()], min_size_hint=[w.minimumSizeHint().width(), w.minimumSizeHint().height()],
                              menu_h=w.menuBar().height(), toolbars=sorted(bars, key=lambda b: b['y']),
                              tab_bar_h=w.tabs.tabBar().height(), central=[w.centralWidget().width(), w.centralWidget().height()],
                              page_margins=[m.left(), m.top(), m.right(), m.bottom()], page_spacing=lay.spacing(), page_items=items,
                              viewport=[w.viewport.width(), w.viewport.height()], docks=docks, status_h=w.statusBar().height(),
                              screen=w.screen().name(), dpr=w.devicePixelRatioF())
            responsive = getattr(w, 'responsive', None)
            if responsive is not None:
                out[label]['responsive'] = dict(level=responsive.level, gains=dict(responsive.gains), history=list(responsive.history)[-12:],
                                                conditions_folded=responsive._folded_conditions, panels_collapsed=bool(responsive._collapsed))
            if label in targets:
                out[label]['viewport_target_px'] = targets[label]
                out[label]['viewport_target_met'] = w.viewport.height() >= targets[label]
            out[label]['window_clamped'] = [w.width(), w.height()] != [cw, ch]
        except Exception:
            out[label] = dict(error=traceback.format_exc()[-1200:])
    return out


def frame_shape(vp):
    """Size of the bridge frame dict (keys, nested containers, leaves); measured outside the timed windows."""
    def walk(x, c):
        if isinstance(x, dict):
            c['dict'] += 1
            for v in x.values():
                walk(v, c)
        elif isinstance(x, (list, tuple)):
            c['list'] += 1
            for v in x:
                walk(v, c)
        else:
            c['leaf'] += 1
    frame = dict(vp.bridge.value); total = defaultdict(int); walk(frame, total); heavy = {}
    for k, v in frame.items():
        c = defaultdict(int); walk(v, c)
        if c['list'] + c['dict'] > 1:
            heavy[k] = dict(c)
    return dict(keys=len(frame), nodes=dict(total), nested_keys=dict(sorted(heavy.items(), key=lambda kv: -sum(kv[1].values()))[:12]),
                fish=len(frame.get('fish') or []), component_nodes=len(frame.get('component_nodes') or []))


# ====================================================================== main
def main(out, seconds=84., scenario='ROUGH_COURSE_CHANGE'):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=False)
    os.environ['MARINESAT_SETTINGS_PATH'] = str(out/'settings.ini')        # never touch the user's workspace settings
    notes = []
    app, tracing = make_app(); notes.append(f'notify tracer {"ON" if tracing else "OFF"}')
    REC.enabled = False                                 # nothing is recorded during start-up
    if os.environ.get('PACING_QML_GC', '0') == '1':      # OPT-IN: a Python Qt message handler is called from Qt threads (same GIL risk)
        install_qml_gc_log(notes)
    else:
        notes.append('qml gc log handler NOT installed (opt-in PACING_QML_GC=1; Python message handlers can deadlock Qt threads)')
    import pro_acceptance as pa
    from motion_scenarios import project_for
    guard = make_guard()
    report = dict(started=time.strftime('%Y-%m-%d %H:%M:%S'), python=sys.version.split()[0], scenario=scenario, seconds=seconds,
                  argv=sys.argv, notes=notes, gc_threshold=gc.get_threshold())
    try:
        import PySide6
        report['pyside6'] = PySide6.__version__
    except Exception:
        pass
    path = out/'pacing.json'

    def write():
        path.write_text(json.dumps(report, indent=1, default=str), encoding='utf-8')
    w = pa.make_window(out); run_loop(2.5)
    report['environment'] = dict(adapter=getattr(getattr(w, 'motion', None), 'adapter', None), rhi=os.environ.get('QSG_RHI_BACKEND'),
                                 screen=w.screen().name(), screen_size=[w.screen().size().width(), w.screen().size().height()],
                                 dpr=w.devicePixelRatioF())
    if scenario == 'LAYOUT_ONLY':
        report['layout_budget'] = layout_budget(app, w); write(); pa.close(app, w); return
    phases = []; t_origin = perf()
    try:
        n_phases = 7; phase_s = max(6., float(seconds)/n_phases)
        project = project_for(scenario)
        try:
            project.duration_s = float(min(120., math.ceil(phase_s*n_phases + 45.))); project.validate_project()   # schema maximum 120 s
        except Exception as exc:
            notes.append(f'duration override refused ({exc!r}); scenario default duration used'); project = project_for(scenario)
        w.install_project(project)                       # replaces w.analysis: instrument only afterwards
        instrument(w, notes); install_gc_callback()
        report['overhead_calibration'] = overhead_calibration(); REC.event_counts.clear(); REC.enabled = True
        report['gc_tracked_objects_start'] = len(gc.get_objects())
        if getattr(w, 'workspaces', None) is not None:
            w.workspaces.apply('SIMULATION', quiet=True)
        w.tabs.setCurrentIndex(2); w.camera.setCurrentText('ANTENNA TRACKING'); w.speed.setCurrentText('1x'); run_loop(1.5)
        REC.point('action', 'Run'); w.actions['Run'].trigger()
        ok, waited = wait_until(lambda: w.controller.state == 'RUNNING' and len(w.controller.bus.rows) > 0, 90.)
        report['run_started'] = dict(ok=ok, wait_s=waited, duration_s=project.duration_s); write()
        run_loop(2.0)                                   # let the visual clock settle on the live buffer
        cams = [c for c in ('FOLLOW', 'ANTENNA TRACKING', 'SEA LEVEL', 'ANTENNA', 'ENGINEERING', 'TRACKING', 'WIND INSTRUMENT', 'BOW')
                if w.camera.findText(c) >= 0]
        bar = None
        try:
            from PySide6.QtWidgets import QToolBar
            bar = w.findChild(QToolBar, 'conditionsToolbar')
        except Exception:
            pass

        def ws(name):
            return lambda: w.workspaces.apply(name, quiet=True)

        def toggle_bar():
            if bar is not None:
                bar.setVisible(not bar.isVisible())
        steps = max(1, int(phase_s/1.5))
        plan = [
            ('sim_antenna_tracking', 'SIMULATION workspace, 3D tab, ANTENNA TRACKING camera, live run', []),
            ('sim_follow', 'SIMULATION workspace, FOLLOW camera', [(0., lambda: w.camera.setCurrentText('FOLLOW'), 'camera FOLLOW')]),
            ('camera_switches', 'camera preset change every 1.5 s', [(1.5*i, (lambda c=cams[i % len(cams)]: w.camera.setCurrentText(c)), f'camera {cams[i % len(cams)]}')
                                                                    for i in range(steps)] if cams else []),
            ('analysis_workspace', 'ANALYSIS workspace as applied (Plots tab; 3D not rendered -> see loop_sentinel_gap_ms)',
             [(0., lambda: w.camera.setCurrentText('ANTENNA TRACKING'), 'camera ANTENNA TRACKING'), (.05, ws('ANALYSIS'), 'workspace ANALYSIS')]),
            ('analysis_3d', 'ANALYSIS workspace with the 3D tab shown (bottom dock Live plots active)', [(0., lambda: w.tabs.setCurrentIndex(2), 'tab 3D')]),
            ('sim_toolbar_toggle', 'SIMULATION workspace; conditions toolbar hidden/shown every 2 s (3D view resize)',
             [(0., ws('SIMULATION'), 'workspace SIMULATION')] + [(1. + 2.*i, toggle_bar, 'toggle conditionsToolbar') for i in range(max(1, int((phase_s - 1.)/2.)))]),
            ('sim_return', 'SIMULATION workspace, steady, ANTENNA TRACKING', [(0., lambda: (bar.setVisible(True) if bar is not None else None), 'show conditionsToolbar'),
                                                                               (.05, lambda: w.camera.setCurrentText('ANTENNA TRACKING'), 'camera ANTENNA TRACKING')]),
        ]
        from PySide6.QtCore import QTimer
        for name, description, actions in plan:
            if w.controller.state not in w.controller.ACTIVE:
                notes.append(f'run ended before phase {name}'); break
            ph = dict(name=name, description=description, t0=perf(), action_times=[], errors=[])
            REC.point('phase', name)

            def do(fn, label, ph=ph):
                ph['action_times'].append(perf()); REC.point('action', label)
                try:
                    fn()
                except Exception:
                    ph['errors'].append(traceback.format_exc()[-600:])
            for dt, fn, label in actions:
                QTimer.singleShot(int(dt*1000), (lambda fn=fn, label=label: do(fn, label)))
            run_loop(phase_s)
            ph['t1'] = perf()
            ph['viewport'] = [w.viewport.width(), w.viewport.height()]
            ph['state'] = dict(controller=w.controller.state, loop=w.motion.loop.state, tab=w.tabs.currentIndex(),
                               workspace=getattr(getattr(w, 'workspaces', None), 'current', None), camera=w.camera.currentText(),
                               rows=len(w.controller.bus.rows), resyncs=w.motion.loop.resyncs, underruns=w.motion.loop.clock.underruns)
            REC.enabled = False                          # measurement-free bookkeeping between phases
            try:
                ph['extra'] = dict(frame_shape=frame_shape(w.viewport), gc_count=gc.get_count())
            except Exception:
                ph['extra'] = dict(error=traceback.format_exc()[-400:])
            REC.enabled = True
            phases.append(ph)
            report['phases_raw'] = [{k: v for k, v in p.items() if k not in ('t0', 't1', 'action_times')} | dict(t0_s=p['t0'] - t_origin, t1_s=p['t1'] - t_origin)
                                    for p in phases]
            write()
    except Exception:
        report['error'] = traceback.format_exc()
    finally:
        REC.enabled = False
        try:
            report['gc_tracked_objects_end'] = len(gc.get_objects())
            report['recorded'] = dict(spans=len(REC.spans), thread_spans=len(REC.thread_spans), frames=len(REC.frames),
                                      loop_ticks=len(REC.loop_ticks), qml_gc_lines=len(REC.qml_gc), dropped=REC.dropped)
            seconds_traced = max(1e-9, (phases[-1]['t1'] - phases[0]['t0'])) if phases else 1.
            report['overhead_estimate'] = dict(spans_per_second=round(len(REC.spans)/seconds_traced, 1),
                                               qt_events_per_second=round(sum(v[0] for v in REC.event_counts.values())/seconds_traced, 1),
                                               note='traced spans x overhead_per_span_us (+ every Qt event when the notify tracer is ON)')
            report['analysis'] = analyse(phases, t_origin)
        except Exception:
            report['analysis_error'] = traceback.format_exc()
        write()
        try:
            if w.controller.state in w.controller.ACTIVE:
                w.controller.stop(); wait_until(lambda: w.controller.state not in w.controller.ACTIVE, 20.)
            restore_patches()
            report['layout_budget'] = layout_budget(app, w)
        except Exception:
            report['layout_error'] = traceback.format_exc()
        report['modal_dialogs'] = getattr(guard, 'log', [])[:50]
        write()
        try:
            pa.close(app, w)
        except Exception:
            pass
        write()
        print(json.dumps(dict(out=str(path), phases={k: v.get('frame_intervals_ms') for k, v in report.get('analysis', {}).get('phases', {}).items()},
                              top_over_25=report.get('analysis', {}).get('attribution_frames_over_25ms', [])[:8]), indent=1, default=str), flush=True)


if __name__ == '__main__':
    multiprocessing.freeze_support()
    main(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 84., sys.argv[3] if len(sys.argv) > 3 else 'ROUGH_COURSE_CHANGE')

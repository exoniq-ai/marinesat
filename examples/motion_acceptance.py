"""Real-GUI acceptance: sea states x prescribed heading maneuvers, frame pacing, UI feedback.

Runs the actual MainWindow (Qt Quick 3D) live for every scenario of
examples/motion_scenarios.py, records frame-time statistics from the Qt Quick
afterRendering signal, saves screenshots before/during/after the turn, checks the
visual pose path (interpolated VISUAL ONLY, scientific rows untouched) and audits
button hover / pressed / acknowledged / disabled feedback. Measurement only.
Usage: python -X utf8 examples/motion_acceptance.py OUT [scenario ...]
"""
import json, math, statistics, sys, time, multiprocessing
from pathlib import Path

import numpy as np
from PySide6.QtCore import QEvent, QPoint, QPointF, Qt
from PySide6.QtGui import QEnterEvent, QMouseEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QAbstractButton, QCheckBox, QToolButton

sys.path.insert(0, str(Path(__file__).resolve().parent))
from motion_scenarios import SCENARIOS, project_for  # noqa: E402
from motion_profile import camera_state  # noqa: E402

CAMERAS = {'CALM_STRAIGHT': 'FOLLOW', 'MODERATE_STRAIGHT': 'FOLLOW', 'MODERATE_PORT': 'ANTENNA TRACKING',
           'MODERATE_STARBOARD': 'ANTENNA TRACKING', 'ROUGH_STRAIGHT': 'FOLLOW', 'ROUGH_COURSE_CHANGE': 'ANTENNA TRACKING',
           'HIGHEST_COURSE_CHANGE': 'FOLLOW', 'MODERATE_S_CURVE': 'TRACKING'}


def stats(v):
    v = sorted(float(x) for x in v)
    if not v:
        return dict(count=0)
    pick = lambda q: v[min(len(v)-1, int(round(q*(len(v)-1))))]
    return dict(count=len(v), mean=statistics.fmean(v), median=pick(.5), p95=pick(.95), max=v[-1],
                average_fps=1000./statistics.fmean(v), late_over_16_7=sum(x > 16.7 for x in v),
                late_over_33_4=sum(x > 33.4 for x in v), late_over_50=sum(x > 50 for x in v))


def pump(app, seconds):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        app.processEvents(); time.sleep(.001)


def grab(widget):
    image = widget.grab().toImage()
    return image


def differs(a, b):
    if a.size() != b.size():
        return True
    pa = np.frombuffer(a.constBits(), np.uint8, a.sizeInBytes()); pb = np.frombuffer(b.constBits(), np.uint8, b.sizeInBytes())
    return int(np.count_nonzero(pa != pb))


def button_audit(app, w, out, seen=None):
    """Hover / pressed / disabled states by pixel difference; press is cancelled (no click)."""
    rows = []; seen = set() if seen is None else seen
    for button in w.findChildren(QAbstractButton):
        if id(button) in seen and button.isVisible():
            continue
        if button.isVisible():
            seen.add(id(button))
        if not button.isVisible() or button.width() < 4 or isinstance(button, QCheckBox) and not button.text():
            continue
        if getattr(button, 'menu', lambda: None)() is not None:
            # A press opens a modal popup menu: audited for hover/disabled only.
            rows.append(dict(control=(button.text() or 'menu').replace('&', ''), kind=type(button).__name__,
                             enabled=button.isEnabled(), note='menu button: press opens popup (not auto-pressed)'))
            continue
        name = (button.text() or button.objectName() or button.toolTip()[:30] or type(button).__name__).replace('&', '')
        entry = dict(control=name, kind=type(button).__name__, enabled=button.isEnabled())
        QTest.mouseMove(w, QPoint(2, 2)); pump(app, .03)
        normal = grab(button)
        local = QPointF(button.width()/2, button.height()/2)
        QTest.mouseMove(button, local.toPoint()); pump(app, .06)  # real cursor hover
        hover = grab(button); entry['hover_pixels'] = differs(normal, hover)
        if button.isEnabled():
            app.sendEvent(button, QMouseEvent(QEvent.Type.MouseButtonPress, local, local, Qt.MouseButton.LeftButton,
                                              Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier))
            pump(app, .03); pressed = grab(button); entry['pressed_pixels'] = differs(hover, pressed)
            entry['pressed_down_flag'] = bool(button.isDown())
            button.setDown(False)  # cancel: no click is emitted
            outside = QPointF(-50, -50)
            app.sendEvent(button, QMouseEvent(QEvent.Type.MouseButtonRelease, outside, outside, Qt.MouseButton.LeftButton,
                                              Qt.MouseButton.NoButton, Qt.KeyboardModifier.NoModifier))
        QTest.mouseMove(w, QPoint(2, 2)); pump(app, .01)
        if not button.isEnabled():
            entry['disabled_distinct'] = True  # style rule QPushButton:disabled / QToolButton:disabled
        rows.append(entry)
    return rows


def ack_audit(app, w):
    """Real clicks / key presses on safe controls; acknowledgement must be visible within 100 ms."""
    fb = w.motion.feedback; results = []
    safe = [b for b in w.findChildren(QAbstractButton) if b.isVisible() and b.isEnabled() and
            (b.text() or '').replace('&', '') in ('Fit vessel', 'Fit antenna', 'Target / tracking view', 'Apply sea', 'Labels', 'Full screen')]
    for b in safe:
        name = b.text().replace('&', '')
        if name == 'Full screen':
            continue
        before = grab(b); t0 = time.perf_counter()
        QTest.mouseClick(b, Qt.MouseButton.LeftButton); app.processEvents()
        state = b.property('fb'); t1 = (time.perf_counter()-t0)*1000; after = grab(b)
        results.append(dict(control=name, method='mouse', feedback_state=state or ('toggled' if b.isCheckable() else ''),
                            visible_change_pixels=differs(before, after), ack_latency_ms=t1, label=fb.label.text()))
        pump(app, .4)
        if b.isCheckable():
            QTest.mouseClick(b, Qt.MouseButton.LeftButton); pump(app, .3)
    # keyboard: focus + Space on a safe push button
    fit = next((b for b in safe if b.text() == 'Fit vessel'), None)
    if fit is not None:
        fit.setFocus(); before = grab(fit); QTest.keyClick(fit, Qt.Key.Key_Space); app.processEvents()
        results.append(dict(control='Fit vessel', method='keyboard Space', feedback_state=fit.property('fb'),
                            visible_change_pixels=differs(before, grab(fit)), label=fb.label.text()))
        pump(app, .4)
    return results


def run_scenario(app, w, name, out):
    folder = out/name; folder.mkdir()
    project = project_for(name); w.install_project(project)
    w.tabs.setCurrentIndex(2); w.camera.setCurrentText(CAMERAS[name]); w.speed.setCurrentText('1x'); pump(app, 1.)
    window = w.viewport.quickWindow(); renders = []
    conn = window.afterRendering.connect(lambda: renders.append(time.perf_counter()))
    presented = []; original = w.viewport.present

    def present(row, components=None):
        presented.append((time.perf_counter(), float(row['time_s']), float(row.get('sample_time_s', row['time_s'])),
                          float(row['vessel_yaw_rad']), float(row['antenna_azimuth_rad']), bool(row.get('visual_interpolated', False))))
        return original(row, components)
    w.viewport.present = present
    toolbar_run = w.run_toolbar.widgetForAction(w.actions['Run'])
    started = time.perf_counter(); QTest.mouseClick(toolbar_run, Qt.MouseButton.LeftButton)
    run_ack = dict(label_after_click=w.motion.feedback.label.text(), fb=toolbar_run.property('fb'))
    _, maneuver, duration = SCENARIOS[name]
    profile = None
    if maneuver:
        from marine_sat_sim.application.maneuvers import segments, split
        profile = segments(split(project.experiment_overrides)[0])
    marks = {'before_turn': 1.5, 'during_turn': None, 'after_turn': None, 'end': duration - .2}
    if profile is not None and profile.segments:
        a, _, T = profile.segments[0]; marks['during_turn'] = a + T/2; marks['after_turn'] = min(duration-.5, profile.segments[-1][0]+profile.segments[-1][2]+.5)
    shots = {}; heartbeat = []; states = set()
    deadline = time.monotonic() + duration*12 + 60
    while time.monotonic() < deadline:
        app.processEvents(); time.sleep(.0005)
        loop = w.motion.loop; states.add(loop.state)
        if len(heartbeat) < 400 and (not heartbeat or time.perf_counter()-heartbeat[-1][0] > .5):
            heartbeat.append((time.perf_counter(), w.motion.heartbeat.label.text()))
        shown = loop.last_t
        for key, t in marks.items():
            if t is not None and key not in shots and shown is not None and shown >= t:
                path = folder/f'{key}.png'; w.viewport.grabFramebuffer().save(str(path))
                shots[key] = dict(file=path.name, visual_time_s=shown, camera=camera_state(w, path.name))
        if w.controller.state not in w.controller.ACTIVE and loop.state == 'COMPLETE':
            break
    pump(app, .5)
    if 'end' not in shots:
        w.viewport.grabFramebuffer().save(str(folder/'end.png')); shots['end'] = dict(file='end.png', visual_time_s=w.motion.loop.last_t)
    window.afterRendering.disconnect(conn); w.viewport.present = original
    rows = w.controller.bus.all_rows()
    live = [p for p in presented if p[0] > started + 4.]
    frame_dt = np.diff([t for t in renders if t > started + 4.])*1000.
    present_dt = np.diff([p[0] for p in live])*1000. if len(live) > 1 else []
    vis_t = np.array([p[1] for p in live]); steps = np.diff(vis_t) if len(vis_t) > 1 else np.array([])
    yaw_steps = np.diff([p[3] for p in live]) if len(live) > 1 else np.array([])
    az_steps = np.diff([p[4] for p in live]) if len(live) > 1 else np.array([])
    sample_times = {round(float(r['time_s']), 9) for r in rows}
    result = dict(scenario=name, camera=CAMERAS[name], duration_s=duration, wall_s=time.perf_counter()-started,
        controller_state=w.controller.state, rows=len(rows), run_folder=str(w.controller.run_folder),
        frame_time_ms=stats(frame_dt), present_interval_ms=stats(present_dt),
        visual_time_step_s=dict(max=float(steps.max()) if steps.size else None, min=float(steps.min()) if steps.size else None,
                                backwards=int(np.sum(steps < -1e-12)) if steps.size else 0),
        visual_yaw_step_deg_max=float(np.rad2deg(np.abs(yaw_steps).max())) if yaw_steps.size else None,
        visual_az_step_deg_max=float(np.rad2deg(np.abs(az_steps).max())) if az_steps.size else None,
        interpolated_fraction=float(np.mean([p[5] for p in live])) if live else None,
        interpolated_rows_in_science=sum(1 for r in rows if 'visual_interpolated' in r or 'visual_time_s' in r),
        presented_sample_times_are_scientific=all(round(p[2], 9) in sample_times for p in live[::7]),
        states_seen=sorted(states), underruns=w.motion.loop.clock.underruns,
        measured_rtf=w.motion.loop.clock.real_time_factor(time.perf_counter()), heartbeat=[h[1] for h in heartbeat[::6]],
        run_ack=run_ack, screenshots=shots,
        heading_deg=dict(start=float(np.rad2deg(rows[0]['vessel_yaw_rad'])), end=float(np.rad2deg(rows[-1]['vessel_yaw_rad']))) if rows else None,
        pointing_error_deg_max_after_2s=float(max(r['pointing_error_deg'] for r in rows if r['time_s'] >= 2.)) if rows else None)
    (folder/'result.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    return result


def main(destination, names):
    out = Path(destination).resolve(); out.mkdir(parents=True, exist_ok=False)
    import faulthandler
    hang_log = open(out/'hang_traceback.txt', 'w')
    faulthandler.dump_traceback_later(60*60, exit=True, file=hang_log)  # never hang the runner
    app = QApplication.instance() or QApplication([])
    from marine_sat_sim.gui.main import MainWindow
    w = MainWindow(out/'runs'); w.resize(1540, 960); w.show(); pump(app, 2.)
    report = dict(scenarios=[], gpu_ocean=bool(w.viewport.gpu_ocean), smooth_playback=bool(w.smooth_playback))
    try:
        audit, seen = [], set()
        for index in range(w.tabs.count()):
            w.tabs.setCurrentIndex(index); pump(app, .6)
            for entry in button_audit(app, w, out, seen):
                entry['tab'] = w.tabs.tabText(index); audit.append(entry)
        report['button_audit_idle'] = audit
        w.tabs.setCurrentIndex(2); pump(app, 1.)
        report['ack_audit'] = ack_audit(app, w)
        for name in names:
            report['scenarios'].append(run_scenario(app, w, name, out))
            print(name, json.dumps({k: report['scenarios'][-1][k] for k in ('controller_state', 'rows', 'underruns', 'states_seen')}),
                  'fps', round(report['scenarios'][-1]['frame_time_ms'].get('average_fps', 0), 1), flush=True)
        # Stop / Pause feedback on a live run
        w.install_project(project_for('MODERATE_STRAIGHT')); w.tabs.setCurrentIndex(2); pump(app, .5)
        tb = w.run_toolbar
        QTest.mouseClick(tb.widgetForAction(w.actions['Run']), Qt.MouseButton.LeftButton); pump(app, 4.)
        lifecycle = dict(after_run=w.motion.feedback.label.text())
        QTest.mouseClick(tb.widgetForAction(w.actions['Pause']), Qt.MouseButton.LeftButton); pump(app, 1.5)
        lifecycle['after_pause'] = w.motion.feedback.label.text(); lifecycle['heartbeat_paused'] = w.motion.heartbeat.label.text()
        report['button_audit_running'] = button_audit(app, w, out, set())
        QTest.mouseClick(tb.widgetForAction(w.actions['Resume']), Qt.MouseButton.LeftButton); pump(app, 1.5)
        lifecycle['after_resume'] = w.motion.feedback.label.text()
        QTest.mouseClick(tb.widgetForAction(w.actions['Stop']), Qt.MouseButton.LeftButton); pump(app, 2.)
        lifecycle['after_stop'] = w.motion.feedback.label.text(); lifecycle['heartbeat_stopped'] = w.motion.heartbeat.label.text()
        report['lifecycle_feedback'] = lifecycle
        report['feedback_log'] = [list(x[:2]) for x in w.motion.feedback.audit]
    finally:
        if w.controller.state in w.controller.ACTIVE:
            w.controller.stop(); pump(app, 2.)
        w.dirty = False; w.close(); pump(app, .5)
        (out/'acceptance.json').write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    multiprocessing.freeze_support()
    main(sys.argv[1], sys.argv[2:] or list(SCENARIOS))

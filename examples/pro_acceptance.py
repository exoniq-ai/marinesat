"""Real-GUI acceptance for the professionalization package (measurement only).

Sections: live sea-state scenarios with frame statistics and screenshots, wind matrix
(rotor/vane sampled every rendered frame), command search, Quick Access, workspaces
and toolbar persistence across a window restart, camera stress test with an artificial
UI stall, run-start freeze, showcase discoverability, button/hover audit of the new
controls and the component library extension.
Usage: python -X utf8 examples/pro_acceptance.py OUT [section ...]
"""
import json, math, os, sys, time, multiprocessing
from pathlib import Path

import numpy as np
from PySide6.QtCore import QObject, QPoint, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QAbstractButton, QApplication, QScrollArea

sys.path.insert(0, str(Path(__file__).resolve().parent))
from motion_acceptance import button_audit, pump, stats  # noqa: E402
from motion_scenarios import SCENARIOS, project_for  # noqa: E402

LIVE = {'CALM_STRAIGHT': 'FOLLOW', 'MODERATE_STRAIGHT': 'FOLLOW', 'ROUGH_STRAIGHT': 'FOLLOW',
        'ROUGH_COURSE_CHANGE': 'ANTENNA TRACKING', 'HIGHEST_COURSE_CHANGE': 'FOLLOW'}
QUERIES = ('run', 'stop', 'reset', 'calm', 'moderate', 'rough', 'highest', 'sea state', 'course change', 'port turn',
           'starboard', 's-curve', 'antenna tracking', 'boresight', 'los', 'fit antenna', 'follow camera', 'wind',
           'anemometer', 'wind direction', 'export csv', 'matlab', 'report', 'motor', 'encoder', 'imu', 'gearbox',
           'dish', 'component', 'install component', 'test bench', 'workspace', 'toolbar', 'quick access', 'commands',
           'showcase', 'demo', 'rough course tracking', 'trackng', 'antena', 'Thies', 'Harmonic Drive', 'Intellian',
           'inclinometer', 'plots', 'audio', 'full screen', 'screenshot')


def root_of(w):
    return w.viewport.rootObject()


def prop(obj, name):
    v = obj.property(name)
    return float(v) if isinstance(v, (int, float)) else v


def shot(w, path, viewport=True):
    (w.viewport.grabFramebuffer() if viewport else w.grab()).save(str(path))


def frame_sampler(w, fn):
    rows = []; window = w.viewport.quickWindow()
    conn = window.afterRendering.connect(lambda: rows.append((time.perf_counter(),) + tuple(fn())))
    return rows, (lambda: window.afterRendering.disconnect(conn))


# ---------------------------------------------------------------- live scenarios
def live(app, w, out, report, seconds=14.):
    result = {}
    for name, camera in LIVE.items():
        folder = out/'scenario'/name; folder.mkdir(parents=True)
        w.install_project(project_for(name)); w.tabs.setCurrentIndex(2); w.camera.setCurrentText(camera); w.speed.setCurrentText('1x')
        pump(app, 1.2)
        renders, stop = frame_sampler(w, lambda: ())
        gap, last = 0., time.perf_counter()
        t0 = time.perf_counter(); w.actions['Run'].trigger(); click_ms = 1e3*(time.perf_counter()-t0)
        # No screenshots inside the measured window (a framebuffer grab blocks ~0.3 s).
        duration = 40. if 'COURSE' in name else seconds
        end = time.monotonic()+duration
        while time.monotonic() < end:
            app.processEvents(); now = time.perf_counter(); gap = max(gap, now-last); last = now; time.sleep(.0005)
            if w.controller.state not in ('READY',) + tuple(w.controller.ACTIVE) and now-t0 > 2:
                break
        stop()
        shot(w, folder/'late.png'); pump(app, 1.); shot(w, folder/'late_b.png')
        sim_t = w.motion.loop.last_t
        dt = np.diff([r[0] for r in renders])*1e3
        steady = dt[int(len(dt)*.15):] if len(dt) > 20 else dt
        frame = w.motion.loop.last_frame if hasattr(w.motion.loop, 'last_frame') else None
        result[name] = dict(camera=camera, run_click_ms=click_ms, max_event_gap_s=gap, frames_all=stats(dt), frames_steady=stats(steady),
                            state=w.controller.state, simulated_s_shown=sim_t, wall_s=duration, heartbeat=w.motion.heartbeat.label.text(),
                            sea=w.project.display.get('sea_state_label') if hasattr(w.project, 'display') else None)
        if w.controller.state in w.controller.ACTIVE:
            w.controller.stop(); pump(app, 2.5)
        pump(app, .5)
    report['scenarios'] = result


# ---------------------------------------------------------------- wind
def wind(app, w, out, report):
    folder = out/'wind'; folder.mkdir()
    w.install_project(project_for('MODERATE_STRAIGHT')); w.tabs.setCurrentIndex(2); pump(app, 1.)
    w.camera.setCurrentText('WIND INSTRUMENT'); pump(app, 1.5)
    inst = root_of(w).findChild(QObject, 'windInstrument'); cond = w.motion.conditions
    sample = lambda: (prop(inst, 'rotorRate'), prop(inst, 'vaneAngle'), prop(inst, 'relFrom'), prop(inst, 'windSpeed'))
    cases = [('speed', s, 225.) for s in (0., 4., 10., 20.)] + [('direction', 10., d) for d in (0., 90., 180., 270., 359., 0.)]
    rows = []
    for kind, speed, frm in cases:
        frames, stop = frame_sampler(w, sample)
        cond.apply_wind(speed, frm); pump(app, 4.)
        stop()
        rate = np.array([f[1] for f in frames]); vane = np.array([f[2] for f in frames]); rel = frames[-1][3] if frames else None
        step = np.abs(((np.diff(vane) + 180.) % 360.) - 180.) if len(vane) > 1 else np.array([0.])
        expected = speed/(3*.085*1.5)
        rows.append(dict(case=f'{kind} {speed:g} m/s from {frm:g}', frames=len(frames), rate_final=float(rate[-1]) if len(rate) else None,
                         rate_expected=expected, rate_max_step=float(np.max(np.abs(np.diff(rate)))) if len(rate) > 1 else 0.,
                         vane_final=float(vane[-1]) % 360 if len(vane) else None, rel_target=rel,
                         vane_max_step_deg=float(step.max()), vane_total_travel_deg=float(step.sum()),
                         readout=root_of(w).findChild(QObject, 'windReadout').property('visible') if root_of(w).findChild(QObject, 'windReadout') else None))
        shot(w, folder/f"{kind}_{int(speed)}_{int(frm)}.png")
    report['wind'] = rows


# ---------------------------------------------------------------- search / quick access / workspace
def search(app, w, out, report):
    reg = w.commands
    report['search'] = {q: [dict(title=c.title, path=c.path, kind=c.kind) for c in reg.search(q, 4)] for q in QUERIES}
    w.command_search.setFocus(); QTest.keyClicks(w.command_search, 'rough course tracking'); pump(app, .5)
    w.grab().save(str(out/'search_rough_course_tracking.png'))
    palette = w.command_search.palette; first = palette.list.item(0).text() if hasattr(palette, 'list') and palette.list.count() else None
    QTest.keyClick(w.command_search, Qt.Key.Key_Return); pump(app, 1.)
    report['search_execute'] = dict(first=first, after_enter_sea=w.motion.conditions.sea.currentText(),
                                    camera=w.camera.currentText(), feedback=w.motion.feedback.label.text())
    checks = {}
    for cid, probe in (('sea.calm', lambda: w.motion.conditions.sea.currentText()), ('camera.antenna_tracking', lambda: w.camera.currentText()),
                       ('tab.plots', lambda: w.tabs.tabText(w.tabs.currentIndex())), ('tab.3d_workspace', lambda: w.tabs.tabText(w.tabs.currentIndex())),
                       ('wind.preset.10', lambda: w.motion.conditions.wind_speed.value()), ('maneuver.port', lambda: w.motion.conditions.maneuver.currentText())):
        try:
            reg.run(cid); pump(app, .4); checks[cid] = str(probe())
        except Exception as exc:
            checks[cid] = 'ERROR '+repr(exc)
    report['search_commands_executed'] = checks
    w.command_search.clear(); palette.hide()


def quick_and_workspace(app, w, out, report, settings):
    qa = w.quick_access; ws = w.workspaces; r = {}
    r['quick_default'] = list(qa.ids)
    qa.add('export.csv'); qa.remove('sea.rough'); qa.move('export.csv', -2); r['quick_after_edit'] = list(qa.ids)
    for name in ('COMPONENT LAB', 'ANALYSIS', 'SIMULATION'):
        ws.apply(name); pump(app, .5); w.grab().save(str(out/f'workspace_{name.replace(" ", "_").lower()}.png'))
        r['tab_'+name] = w.tabs.tabText(w.tabs.currentIndex())
    ws.create('Acceptance WS')
    bars = {b.objectName(): b for b in w.findChildren(type(w.run_toolbar))}
    if 'conditionsToolbar' in bars:
        bars['conditionsToolbar'].setVisible(False)
    ws.reorder(['quickAccessToolbar', 'runToolbar', 'workspaceToolbar', 'conditionsToolbar']); ws.save_current('Acceptance WS'); pump(app, .3)
    w.grab().save(str(out/'workspace_custom.png'))
    r['custom_saved'] = ws.names()
    report['quick_workspace_before_restart'] = r


def after_restart(app, w, out, report):
    ws = w.workspaces; r = dict(workspaces=ws.names(), current=ws.combo.currentText() if hasattr(ws, 'combo') else None,
                                quick=list(w.quick_access.ids))
    bars = {b.objectName(): b.isVisible() for b in w.findChildren(type(w.run_toolbar))}
    r['toolbars_visible'] = bars
    w.grab().save(str(out/'after_restart.png'))
    ws.reset(); w.quick_access.reset(); pump(app, .4)
    r['after_reset'] = dict(workspaces=ws.names(), quick=list(w.quick_access.ids),
                            toolbars_visible={b.objectName(): b.isVisible() for b in w.findChildren(type(w.run_toolbar))})
    w.grab().save(str(out/'after_reset.png'))
    report['quick_workspace_after_restart'] = r


# ---------------------------------------------------------------- camera stress
def camera_stress(app, w, out, report):
    w.install_project(project_for('MODERATE_STRAIGHT')); w.tabs.setCurrentIndex(2); pump(app, 1.)
    root = root_of(w); presets = [w.camera.itemText(i) for i in range(w.camera.count())]
    events = []
    for i in range(24):
        w.camera.setCurrentText(presets[i % len(presets)]); app.processEvents(); time.sleep(.06 if i % 6 else .45)  # periodic 450 ms stall
        events.append((presets[i % len(presets)], prop(root, 'transitionCount')))
    pump(app, 1.6)
    final = {k: prop(root, k) for k in ('orbitYaw', 'viewYaw', 'orbitPitch', 'viewPitch', 'distance', 'viewDistance', 'transitioning', 'transitionCount')}
    settled = (not final['transitioning'] and abs(final['viewYaw']-final['orbitYaw']) < 1e-6 and
               abs(final['viewPitch']-final['orbitPitch']) < 1e-6 and abs(final['viewDistance']-final['distance']) < 1e-6)
    shot(w, out/'camera_after_stress.png')
    # Per-frame path continuity during one normal transition.
    w.camera.setCurrentText('FOLLOW'); pump(app, 1.2)
    frames, stop = frame_sampler(w, lambda: (prop(root, 'viewYaw'), prop(root, 'viewPitch'), prop(root, 'viewDistance')))
    w.camera.setCurrentText('BOW'); pump(app, 1.4); stop()
    v = np.array([f[1:] for f in frames])
    report['camera'] = dict(presets=presets, switches=len(events), final=final, settled_on_target=bool(settled),
                            transition_frames=len(frames), max_step=dict(yaw=float(np.max(np.abs(np.diff(v[:, 0])))) if len(v) > 1 else 0.,
                            pitch=float(np.max(np.abs(np.diff(v[:, 1])))) if len(v) > 1 else 0.,
                            distance=float(np.max(np.abs(np.diff(v[:, 2])))) if len(v) > 1 else 0.))


# ---------------------------------------------------------------- showcase / buttons / library
def menu_actions(widget, word, path=''):
    found = []
    for a in widget.actions():
        label = (path + ' > ' if path else '') + a.text().replace('&', '')
        if word in a.text().lower():
            found.append(label)
        if a.menu() is not None:
            found += menu_actions(a.menu(), word, label)
    return found


def showcase(app, w, out, report):
    reg = w.commands
    r = dict(search_first=reg.search('rough course tracking')[0].id, quick_access='showcase' in w.quick_access.ids,
             menu=menu_actions(w.menuBar(), 'showcase'),
             toolbar=[b.text() for b in w.findChildren(QAbstractButton) if 'showcase' in (b.text() or '').lower() and b.isVisible()])
    reg.run('showcase'); pump(app, 1.5)
    r['after'] = dict(sea=w.motion.conditions.sea.currentText(), camera=w.camera.currentText(),
                      maneuver=w.motion.conditions.maneuver.currentText(), state=w.controller.state)
    if w.controller.state in w.controller.ACTIVE:
        pump(app, 4.); shot(w, out/'showcase_running.png'); w.controller.stop(); pump(app, 2.5)
    report['showcase'] = r


def buttons(app, w, out, report):
    """Pressed states from motion_acceptance.button_audit; hover re-checked per control: real cursor
    first, then (when the OS does not deliver hover, e.g. window not foreground) the style's
    under-mouse state set directly, which renders the same :hover rule."""
    from PySide6.QtGui import QEnterEvent
    from PySide6.QtCore import QPointF, QEvent
    from motion_acceptance import differs
    w.tabs.setCurrentIndex(2); w.raise_(); w.activateWindow(); pump(app, .6)
    pressed = button_audit(app, w, out)
    rows = []
    for b in w.findChildren(QAbstractButton):
        if not b.isVisible() or b.width() < 4:
            continue
        name = (b.text() or b.objectName() or b.toolTip()[:30] or type(b).__name__).replace('&', '')
        row = dict(control=name, kind=type(b).__name__, enabled=b.isEnabled(), toolbar=b.parent().objectName() if b.parent() else '')
        if b.objectName().startswith('qt_'):
            row['classification'] = 'INTERNAL QT CONTROL'; rows.append(row); continue
        if not b.isEnabled():
            row['classification'] = 'DISABLED (no hover by design; disabled style distinct)'; rows.append(row); continue
        if getattr(b, 'menu', lambda: None)() is not None:
            row['classification'] = 'MENU BUTTON (hover only, not pressed)'
        p = b.parent()
        while p is not None and not isinstance(p, QScrollArea):
            p = p.parent()
        if p is not None:
            p.ensureWidgetVisible(b); pump(app, .05)
        QTest.mouseMove(w, QPoint(2, 2)); pump(app, .03); normal = b.grab().toImage()
        QTest.mouseMove(b, QPoint(b.width()//2, b.height()//2)); pump(app, .06); real = differs(normal, b.grab().toImage())
        QTest.mouseMove(w, QPoint(2, 2)); pump(app, .03)
        synthetic = 0
        if not real:
            local = QPointF(b.width()/2, b.height()/2)
            b.setAttribute(Qt.WidgetAttribute.WA_UnderMouse, True)
            app.sendEvent(b, QEnterEvent(local, local, b.mapToGlobal(local)))
            b.style().unpolish(b); b.style().polish(b); b.update(); pump(app, .03)
            synthetic = differs(normal, b.grab().toImage())
            b.setAttribute(Qt.WidgetAttribute.WA_UnderMouse, False); app.sendEvent(b, QEvent(QEvent.Type.Leave))
            b.style().unpolish(b); b.style().polish(b); b.update(); pump(app, .02)
        row.update(hover_real_pixels=real, hover_style_pixels=synthetic)
        row.setdefault('classification', 'OK (real hover)' if real else ('OK (hover style; OS hover not delivered)' if synthetic else 'DEFECT'))
        rows.append(row)
    report['buttons'] = dict(window_active=w.isActiveWindow(), count=len(rows),
                             summary={c: sum(r['classification'] == c for r in rows) for c in {r['classification'] for r in rows}},
                             defects=[r for r in rows if r['classification'] == 'DEFECT'], rows=rows,
                             pressed_visible=sum(1 for r in pressed if r.get('pressed_pixels')), pressed_checked=sum(1 for r in pressed if 'pressed_pixels' in r))


def library(app, w, out, report):
    from marine_sat_sim.gui.parametric import open_parametric
    open_parametric(w); dialog = w._parametric_dialog; lib = dialog.library; dialog.tabs.setCurrentWidget(lib); pump(app, .5)
    r = dict(records=len(lib.records), extension_error=lib.extension_error, categories={})
    for category in ('WIND SENSOR', 'ANTENNA', 'GEARBOX', 'INCLINOMETER', 'MOTOR'):
        item = lib.categories.findItems(category, Qt.MatchFlag.MatchExactly)[0]; lib.categories.setCurrentItem(item); pump(app, .3)
        r['categories'][category] = [lib.table.item(i, 0).text() + ' | ' + lib.table.item(i, 3).text() for i in range(lib.table.rowCount())]
        dialog.grab().save(str(out/f'library_{category.replace(" ", "_").lower()}.png'))
    lib.search.setText('Thies'); item = lib.categories.findItems('WIND SENSOR', Qt.MatchFlag.MatchExactly)[0]; lib.categories.setCurrentItem(item); pump(app, .3)
    r['search_thies'] = lib.table.rowCount(); r['inspector'] = {k: p.toPlainText()[:600] for k, p in lib.pages.items()}
    r['install_enabled_for_reference'] = lib.install_button.isEnabled()
    dialog.grab().save(str(out/'library_thies.png')); dialog.close(); pump(app, .3)
    report['library'] = r


def make_window(out):
    from marine_sat_sim.gui.main import MainWindow
    w = MainWindow(out/'runs'); w.resize(1540, 960); w.show(); return w


def close(app, w):
    if w.controller.state in w.controller.ACTIVE:
        w.controller.stop(); pump(app, 2.)
    w.dirty = False; w.close(); pump(app, .6)


def main(out, sections):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=False)
    settings = out/'settings.ini'; os.environ['MARINESAT_SETTINGS_PATH'] = str(settings)
    app = QApplication.instance() or QApplication([])
    report = dict(sections=sections); path = out/'pro_acceptance.json'
    w = make_window(out); pump(app, 2.)
    try:
        report['commands'] = len(w.commands.commands)
        for name, fn in (('search', search), ('showcase', showcase), ('wind', wind), ('camera', camera_stress),
                         ('library', library), ('live', live), ('buttons', buttons)):
            if name in sections:
                t = time.perf_counter()
                try:
                    fn(app, w, out, report)
                except Exception as exc:
                    import traceback; report[name+'_error'] = traceback.format_exc()
                report.setdefault('section_s', {})[name] = time.perf_counter()-t
                report.setdefault('ui_errors_after', {})[name] = w.motion.feedback.errors
                path.write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')
        if 'workspace' in sections:
            quick_and_workspace(app, w, out, report, settings)
            close(app, w); w = make_window(out); pump(app, 2.)
            after_restart(app, w, out, report)
    finally:
        close(app, w)
        path.write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    multiprocessing.freeze_support()
    main(sys.argv[1], sys.argv[2:] or ['search', 'showcase', 'wind', 'camera', 'library', 'workspace', 'live', 'buttons'])

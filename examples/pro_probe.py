"""Quick real-GUI probe for the professionalization package (measurement only).
Usage: python -X utf8 examples/pro_probe.py OUT [scenario] [camera] [seconds]"""
import json, sys, time, multiprocessing
from pathlib import Path
from PySide6.QtCore import qInstallMessageHandler, QObject
from PySide6.QtWidgets import QApplication

sys.path.insert(0, str(Path(__file__).resolve().parent))


def main(out, scenario='ROUGH_STRAIGHT', camera='FOLLOW', seconds=10.):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=False)
    import os
    os.environ.setdefault('MARINESAT_SETTINGS_PATH', str(out/'settings.ini'))
    messages = []
    qInstallMessageHandler(lambda kind, ctx, msg: messages.append(str(msg)))
    app = QApplication.instance() or QApplication([])
    from marine_sat_sim.gui.main import MainWindow
    from motion_scenarios import project_for
    w = MainWindow(out/'runs'); w.resize(1540, 960); w.show()

    def pump(s):
        end = time.monotonic()+s
        while time.monotonic() < end:
            app.processEvents(); time.sleep(.001)
    report = {}
    try:
        pump(2.)
        w.grab().save(str(out/'window_ready.png'))
        report['commands'] = len(w.commands.commands)
        report['search'] = {q: [c.title for c in w.commands.search(q, 6)] for q in
                            ('rough', 'course', 'tracking', 'motor', 'encoder', 'IMU', 'dish', 'export', 'component', 'showcase',
                             'wind', 'workspace', 'commands', 'rough course tracking', 'turn', 'antenna', 'anemometer', 'Thies', 'harmonic drive',
                             'Intellian', 'inclinometer', 'quick access', 'toolbar')}
        w.command_search.setFocus(); w.command_search.setText('rough course'); w.command_search.update_results('rough course'); pump(.4)
        w.grab().save(str(out/'search_popup.png')); w.command_search.palette.hide(); w.command_search.clear()
        project = project_for(scenario)
        import cProfile, pstats, io
        prof = cProfile.Profile(); t = time.perf_counter(); prof.enable(); w.install_project(project); prof.disable()
        report['install_ms'] = 1e3*(time.perf_counter()-t)
        buf = io.StringIO(); pstats.Stats(prof, stream=buf).sort_stats('cumulative').print_stats(35); report['install_profile'] = buf.getvalue()[-6000:]
        t = time.perf_counter(); w.tabs.setCurrentIndex(2); app.processEvents(); report['tab_switch_ms'] = 1e3*(time.perf_counter()-t)
        gaps = []; last = time.perf_counter(); end = time.monotonic()+.8
        while time.monotonic() < end:
            app.processEvents(); now = time.perf_counter(); gaps.append(now-last); last = now; time.sleep(.001)
        report['max_gap_after_install_s'] = max(gaps)
        w.camera.setCurrentText(camera); pump(1.)
        t0 = time.perf_counter(); w.actions['Run'].trigger()
        stall = 0.; last = time.perf_counter(); hb = []
        end = time.monotonic()+seconds
        while time.monotonic() < end and w.controller.state in ('READY',) + tuple(w.controller.ACTIVE):
            app.processEvents(); now = time.perf_counter(); stall = max(stall, now-last); last = now; time.sleep(.001)
            if not hb or now-hb[-1][0] > .25:
                hb.append((now, w.motion.heartbeat.label.text(), w.motion.feedback.label.text()))
        report['run_start_ms'] = getattr(w, 'run_start_ms', None); report['max_event_gap_s_after_run'] = stall
        report['heartbeat'] = [h[1] for h in hb[:8]]; report['feedback'] = [h[2] for h in hb[:8]]
        w.viewport.grabFramebuffer().save(str(out/'view_a.png'))
        w.camera.setCurrentText('WIND INSTRUMENT'); pump(1.5); w.viewport.grabFramebuffer().save(str(out/'view_wind.png'))
        root = w.viewport.rootObject()
        inst = root.findChild(QObject, 'windInstrument')
        report['wind'] = dict(visible=inst.property('visible'), rate=inst.property('rotorRate'), angle=inst.property('rotorAngle'),
                              vane=inst.property('vaneAngle'), rel=inst.property('relFrom'), frames=inst.property('frames'))
        w.camera.setCurrentText('BOW'); pump(1.5); w.viewport.grabFramebuffer().save(str(out/'view_bow.png'))
        w.camera.setCurrentText(camera); pump(1.)
        w.grab().save(str(out/'window_running.png'))
        if w.controller.state in w.controller.ACTIVE:
            w.controller.stop(); pump(2.)
        try:
            w.commands.run('component.reference.r-m-young-company.05106'); pump(1.)
            dialog = w._parametric_dialog; lib = dialog.library
            report['library'] = dict(rows=lib.table.rowCount(), category=lib.category, search=lib.search.text(),
                                     records=len(lib.records), extension_error=lib.extension_error,
                                     feedback=lib.feedback.text(), datasheet=lib.pages['Datasheet / source'].toPlainText()[:400])
            dialog.grab().save(str(out/'library_wind_sensor.png')); dialog.close()
        except Exception as exc:
            report['library'] = 'ERROR '+repr(exc)
        report['qml_messages'] = [m for m in messages if 'qml' in m.lower() or 'shader' in m.lower() or 'error' in m.lower()][:40]
    finally:
        if w.controller.state in w.controller.ACTIVE:
            w.controller.stop(); pump(2.)
        w.dirty = False; w.close(); pump(.5)
        (out/'probe.json').write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    multiprocessing.freeze_support()
    a = sys.argv
    main(a[1], a[2] if len(a) > 2 else 'ROUGH_STRAIGHT', a[3] if len(a) > 3 else 'FOLLOW', float(a[4]) if len(a) > 4 else 10.)

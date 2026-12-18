"""Frame-rate attribution probe (measurement only): one live run, several UI phases.
Usage: python -X utf8 examples/fps_probe.py OUT [scenario]"""
import json, os, sys, time, statistics, multiprocessing
from pathlib import Path

import numpy as np
from PySide6.QtWidgets import QApplication, QToolBar

sys.path.insert(0, str(Path(__file__).resolve().parent))

try:
    from motion_acceptance import stats as _acceptance_stats   # same metric definitions as the acceptance scripts
except Exception:  # pragma: no cover - standalone copy
    _acceptance_stats = None


def frame_stats(values):
    """count / mean / median / p95 / p99 / max / late>16.7, 33.4, 50 ms for a list of intervals or costs (ms).
    Reuses motion_acceptance.stats when importable so the probe and the acceptance report agree."""
    v = sorted(float(x) for x in values)
    if not v:
        return dict(count=0)
    result = dict(_acceptance_stats(v)) if _acceptance_stats else dict(
        count=len(v), mean=statistics.fmean(v), median=v[min(len(v)-1, int(round(.5*(len(v)-1))))],
        p95=v[min(len(v)-1, int(round(.95*(len(v)-1))))], max=v[-1], average_fps=1000./statistics.fmean(v),
        late_over_16_7=sum(x > 16.7 for x in v), late_over_33_4=sum(x > 33.4 for x in v), late_over_50=sum(x > 50 for x in v))
    result.setdefault('p99', v[min(len(v)-1, int(round(.99*(len(v)-1))))])
    result.setdefault('max', v[-1])
    for limit, key in ((16.7, 'late_over_16_7'), (33.4, 'late_over_33_4'), (50., 'late_over_50')):
        result.setdefault(key, sum(x > limit for x in v))
    return result


def main(out, scenario='ROUGH_STRAIGHT'):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=False)
    os.environ.setdefault('MARINESAT_SETTINGS_PATH', str(out/'settings.ini'))
    app = QApplication.instance() or QApplication([])
    from marine_sat_sim.gui.main import MainWindow
    from motion_scenarios import project_for
    w = MainWindow(out/'runs'); w.resize(1540, 960); w.show()

    def pump(s):
        end = time.monotonic()+s
        while time.monotonic() < end:
            app.processEvents(); time.sleep(.0005)
    pump(2.)
    from PySide6.QtGui import QGuiApplication
    env = dict(adapter=os.environ.get('QT_D3D_ADAPTER_INDEX'), rhi=os.environ.get('QSG_RHI_BACKEND'),
               screens=[dict(name=s.name(), size=[s.size().width(), s.size().height()], dpr=s.devicePixelRatio()) for s in QGuiApplication.screens()],
               window_screen=w.screen().name(), dpr=w.devicePixelRatioF())
    try:
        from marine_sat_sim.gui import gpu_select
        env['gpu_select'] = dict(selected=str(gpu_select.SELECTED), describe=gpu_select.describe(),
                                 adapters=[str(a) for a in gpu_select.enumerate_adapters()])
    except Exception as exc:
        env['gpu_select'] = repr(exc)
    w.install_project(project_for(scenario)); w.tabs.setCurrentIndex(2); w.camera.setCurrentText('FOLLOW'); pump(1.)
    loop = w.motion.loop; costs = dict(render=[], heartbeat=[], feedback=[])
    for name, obj, attr in (('heartbeat', w.motion.heartbeat, 'update'),):
        original = getattr(obj, attr)

        def timed(*a, _o=original, _n=name, **k):
            t = time.perf_counter(); r = _o(*a, **k); costs[_n].append(1e3*(time.perf_counter()-t)); return r
        setattr(obj, attr, timed)
        obj.timer.timeout.disconnect(); obj.timer.timeout.connect(timed)
    window = w.viewport.quickWindow(); renders = []
    window.afterRendering.connect(lambda: renders.append(time.perf_counter()))
    bars = {b.objectName(): b for b in w.findChildren(QToolBar)}
    phases = [('ready_idle', lambda: None), ('run_started', lambda: (w.actions['Run'].trigger(), pump(3.))),
              ('all_visible', lambda: None),
              ('heartbeat_stopped', lambda: w.motion.heartbeat.timer.stop()),
              ('quick_workspace_hidden', lambda: [bars[n].hide() for n in ('quickAccessToolbar', 'workspaceToolbar') if n in bars]),
              ('conditions_hidden', lambda: bars['conditionsToolbar'].hide()),
              ('run_toolbar_hidden', lambda: bars['runToolbar'].hide()),
              ('wind_instrument_off', lambda: w.viewport.set_option('wind_instrument', False) if hasattr(w.viewport, 'set_option') else None),
              ('docks_hidden', lambda: [d.hide() for d in (w.engineering_dock, w.catalog_dock) if d is not None]),
              ('telemetry_tab_shown', lambda: w.tabs.setCurrentIndex(4)),      # table refresh active (A6-14)
              ('telemetry_tab_hidden', lambda: w.tabs.setCurrentIndex(2))]    # table refresh suspended; expect no 0.5 s spikes
    report = {'environment': env}
    for name, fn in phases:
        try:
            fn()
        except Exception as exc:
            report[name+'_error'] = repr(exc)
        pump(.5); r0 = len(renders); c0 = {k: len(v) for k, v in costs.items()}; t0 = time.perf_counter(); loop.present_ms.clear()
        pump(5.)
        dt = np.diff(renders[r0:])*1e3
        frames = frame_stats(dt); present = frame_stats(list(loop.present_ms)); heartbeat = frame_stats(costs['heartbeat'][c0['heartbeat']:])
        report[name] = dict(fps=len(dt)/(time.perf_counter()-t0), median_ms=float(np.median(dt)) if len(dt) else None,
                            p95_ms=float(np.percentile(dt, 95)) if len(dt) else None,
                            p99_ms=frames.get('p99'), max_ms=frames.get('max'),
                            late_over_16_7=frames.get('late_over_16_7'), late_over_33_4=frames.get('late_over_33_4'), late_over_50=frames.get('late_over_50'),
                            frame_interval_stats=frames, present_ms_stats=present, heartbeat_ms_stats=heartbeat,
                            present_ms_mean=statistics.fmean(loop.present_ms) if loop.present_ms else None,
                            present_ms_p95=float(np.percentile(list(loop.present_ms), 95)) if loop.present_ms else None,
                            heartbeat_ms_mean=statistics.fmean(costs['heartbeat'][c0['heartbeat']:]) if len(costs['heartbeat']) > c0['heartbeat'] else None,
                            viewport=[w.viewport.width(), w.viewport.height()], state=w.controller.state,
                            tab=w.tabs.currentIndex(), loop_state=loop.state, newest=loop.newest, last_t=loop.last_t,
                            rows=len(w.controller.bus.rows), heartbeat=w.motion.heartbeat.label.text())
        (out/'fps_probe.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    if w.controller.state in w.controller.ACTIVE:
        w.controller.stop(); pump(2.)
    w.dirty = False; w.close(); pump(.5)
    (out/'fps_probe.json').write_text(json.dumps(report, indent=2), encoding='utf-8')


if __name__ == '__main__':
    multiprocessing.freeze_support()
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else 'ROUGH_STRAIGHT')

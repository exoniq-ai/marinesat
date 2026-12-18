"""Root-cause profiling of live 3D presentation in the real Qt GUI (measurement only).

Instruments GUI tick, viewport presentation stages, ocean/wake/component work, plots,
row arrival from the physics process, Qt Quick render callbacks, event-loop lateness
and pose/ocean update intervals. Nothing scientific is changed.
Usage: python -X utf8 examples/motion_profile.py OUT [seconds] [camera] [scenario]
scenario: a name from examples/motion_scenarios.py (default: outputs/geo_tracking/turksat5b.msatproj).
"""
import json, sys, time, functools, statistics, multiprocessing, threading, traceback
from pathlib import Path
import numpy as np
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication


def stats(values):
    v = sorted(values)
    if not v:
        return dict(count=0)
    pick = lambda q: v[min(len(v)-1, int(round(q*(len(v)-1))))]
    return dict(count=len(v), mean=statistics.fmean(v), median=pick(.5), p95=pick(.95), max=v[-1])


def camera_state(w, label):
    from PySide6.QtCore import QObject
    root = w.viewport.rootObject(); out = dict(shot=label)
    def find(name):
        return root.findChild(QObject, name) if root is not None else None
    for name in ('cameraOrbit', 'vesselNode', 'gpuOcean'):
        node = find(name)
        if node is not None:
            p = node.property('scenePosition'); out[name] = [p.x(), p.y(), p.z()] if p is not None else None
            out[name+'_visible'] = node.property('visible')
    if root is not None:
        for k in ('orbitYaw', 'orbitPitch', 'distance', 'transitioning', 'lastPreset'):
            out[k] = root.property(k)
    f = w.viewport.bridge.value
    out.update(camera=f.get('camera'), camera_focus=f.get('camera_focus'), position=f.get('position'),
               orbit_yaw=f.get('orbit_yaw'), orbit_distance=f.get('orbit_distance'), view_serial=f.get('view_serial'),
               use_real_vessel=f.get('use_real_vessel'), has_waves=f.get('has_waves'), ocean_time=f.get('ocean_time'))
    return out


def frame_stats(dt):
    dt = [float(x) for x in dt]
    if not dt:
        return dict(count=0)
    base = stats(dt)
    return dict(base, average_fps=1000./statistics.fmean(dt), late_over_16_7=sum(x > 16.7 for x in dt),
                late_over_33_4=sum(x > 33.4 for x in dt), late_over_50=sum(x > 50. for x in dt))


def run(destination, seconds=25., camera='FOLLOW', scenario=None):
    out = Path(destination).resolve(); out.mkdir(parents=True, exist_ok=False)
    app = QApplication.instance() or QApplication([])
    from marine_sat_sim.gui import viewport as vp
    from marine_sat_sim.gui.main import MainWindow
    from marine_sat_sim.application import service
    from marine_sat_sim.application.project import load_project
    timings = {}; events = {'rows': [], 'renders': [], 'presents': [], 'loop': [], 'changed': 0}
    def timed(owner, name, label=None):
        original = getattr(owner, name); label = label or name
        @functools.wraps(original)
        def wrapper(*a, **k):
            t = time.perf_counter()
            try: return original(*a, **k)
            finally: timings.setdefault(label, []).append((time.perf_counter()-t)*1000)
        setattr(owner, name, wrapper)
    for name in ('present', '_assign_ocean', 'component_frame', '_apply_watch', 'lifecycle_state', 'metadata'):
        timed(vp.Viewport, name, 'viewport.'+name)
    if hasattr(vp.Viewport, '_update_attachments'): timed(vp.Viewport, '_update_attachments', 'viewport._update_attachments')
    timed(vp, 'visual_sea_detail', 'ocean.visual_sea_detail')
    timed(vp.OceanSurface, 'sample', 'ocean.recorded_sample')
    for name in ('wake_layers_ned', 'wake_layer_colors', 'drape_visual_wake', 'contact_system_vessel', 'stern_source_foam'):
        if hasattr(vp, name): timed(vp, name, 'wake.'+name)
    timed(MainWindow, 'tick', 'main.tick')
    for name in ('refresh_signals', 'send_unreal_state', '_apply_audio'):
        if hasattr(MainWindow, name): timed(MainWindow, name, 'main.'+name)
    original_publish = service.TelemetryBus.publish
    def publish(self, row):
        events['rows'].append(time.perf_counter()); return original_publish(self, row)
    service.TelemetryBus.publish = publish
    w = MainWindow(out/'runs'); w.resize(1540, 960); w.show()
    for obj, name, label in [(w.analysis, 'present', 'analysis.present'), (w.data_model, 'set_rows', 'table.set_rows')]:
        timed(obj, name, label)
    if hasattr(w, 'engineering_panel'): timed(w.engineering_panel, 'present', 'engineering_panel.present')
    w.viewport.bridge.changed.connect(lambda: events.__setitem__('changed', events['changed']+1))
    window = w.viewport.quickWindow()
    window.afterRendering.connect(lambda: events['renders'].append(time.perf_counter()))
    last = [time.perf_counter()]
    def loop_probe():
        now = time.perf_counter(); events['loop'].append((now-last[0])*1000); last[0] = now
    probe = QTimer(); probe.setInterval(5); probe.timeout.connect(loop_probe)
    # Watchdog: when the GUI thread is silent > 0.6 s, record where it is (diagnosis only).
    main_id = threading.get_ident(); stalls = []; watching = [True]
    def watchdog():
        reported = None
        while watching[0]:
            time.sleep(.1); silent = time.perf_counter() - last[0]
            if silent > .6 and events['loop'] and reported != last[0]:
                frame = sys._current_frames().get(main_id)
                stalls.append(dict(at_s=time.perf_counter(), silent_s=silent,
                                   stack=traceback.format_stack(frame)[-22:] if frame else []))
                reported = last[0]
    threading.Thread(target=watchdog, daemon=True).start()
    phases = {'sync': [], 'render': []}; marks = {}
    window_ = w.viewport.quickWindow()
    window_.beforeSynchronizing.connect(lambda: marks.__setitem__('s', time.perf_counter()))
    window_.afterSynchronizing.connect(lambda: phases['sync'].append((time.perf_counter()-marks.get('s', time.perf_counter()))*1000))
    window_.beforeRendering.connect(lambda: marks.__setitem__('r', time.perf_counter()))
    window_.afterRendering.connect(lambda: phases['render'].append((time.perf_counter()-marks.get('r', time.perf_counter()))*1000))
    original_present = w.viewport.present; emits = []
    def present(row, components=None):
        events['presents'].append((time.perf_counter(), float(row['time_s']), float(row['vessel_roll_rad']), float(row['antenna_azimuth_rad'])))
        try: return original_present(row, components)
        finally: emits.append(getattr(w.viewport, 'emit_ms', 0.))
    w.viewport.present = present
    def pump(s):
        end = time.monotonic()+s
        while time.monotonic() < end: app.processEvents(); time.sleep(.001)
    try:
        pump(1.5)
        if scenario:
            sys.path.insert(0, str(Path(__file__).resolve().parent))
            from motion_scenarios import project_for
            project = project_for(scenario)
        else:
            project = load_project('outputs/geo_tracking/turksat5b.msatproj'); project.duration_s = 20.
        w.install_project(project); w.tabs.setCurrentIndex(2); w.camera.setCurrentText(camera); w.speed.setCurrentText('1x')
        import os
        if os.environ.get('MSAT_PROFILE_QUALITY'): w.quality.setCurrentText(os.environ['MSAT_PROFILE_QUALITY'])
        if os.environ.get('MSAT_PROFILE_SIZE'): w.resize(*[int(x) for x in os.environ['MSAT_PROFILE_SIZE'].split('x')])
        pump(.5)
        for k in list(timings): timings[k] = []
        for k in ('rows', 'renders', 'presents', 'loop'): events[k] = []
        phases['sync'].clear(); phases['render'].clear(); emits.clear(); stalls.clear(); last[0] = time.perf_counter()
        events['changed'] = 0
        started = time.perf_counter(); probe.start(); w.actions['Run'].trigger()
        end = time.monotonic()+seconds; shots = [.35, .65, .9]; taken = []; camera_log = []
        while time.monotonic() < end and w.controller.state in w.controller.ACTIVE:
            app.processEvents(); time.sleep(.0005)
            frac = (time.monotonic()-(end-seconds))/seconds
            if shots and frac >= shots[0]:
                image = w.viewport.grabFramebuffer(); name = f'shot_{int(shots.pop(0)*100):02d}.png'; image.save(str(out/name)); taken.append(name)
                camera_log.append(camera_state(w, name))
        # let the display drain the buffered samples once the producer is finished
        drain = time.monotonic()+3.
        while time.monotonic() < drain and getattr(w, 'motion', None) is not None and w.motion.loop.state not in ('COMPLETE',):
            app.processEvents(); time.sleep(.0005)
        w.viewport.grabFramebuffer().save(str(out/'shot_end.png')); taken.append('shot_end.png'); camera_log.append(camera_state(w, 'shot_end.png'))
        wall = time.perf_counter()-started; probe.stop(); watching[0] = False
        rows = events['rows']; presents = events['presents']
        live = [p for p in presents if p[0] > started+3]
        renders = [t for t in events['renders'] if t > started+3]
        present_dt = np.diff([p[0] for p in live])*1000 if len(live) > 1 else []
        render_dt = np.diff(renders)*1000 if len(renders) > 1 else []
        sim_dt = np.diff([p[1] for p in live]) if len(live) > 1 else []
        row_gaps = np.diff([t for t in rows if t > started+3])*1000 if len(rows) > 1 else []
        batch_gaps = [g for g in row_gaps if g > 2.]
        result = dict(
            camera=camera, wall_s=wall, rows_received=len(rows), simulation_s_received=len(rows)*project.dt_s,
            real_time_factor=len(rows)*project.dt_s/wall if wall else None,
            row_arrival_gap_ms=stats(list(row_gaps)), row_batch_gap_ms=stats(batch_gaps),
            presents_per_s=len(live)/max(1e-9, (live[-1][0]-live[0][0])) if len(live) > 1 else 0,
            present_interval_ms=stats(list(present_dt)), present_sim_step_s=stats(list(sim_dt)),
            renders_per_s=len(renders)/max(1e-9, renders[-1]-renders[0]) if len(renders) > 1 else 0,
            render_interval_ms=stats(list(render_dt)), event_loop_probe_ms=stats(events['loop']),
            bridge_changed_per_s=events['changed']/wall,
            frame_time_ms=frame_stats(render_dt), present_frame_ms=frame_stats(present_dt),
            render_loop=(w.motion.loop.fps_stats(30.) if getattr(w, 'motion', None) else None),
            render_loop_present_cost_ms=(stats(list(w.motion.loop.present_ms)) if getattr(w, 'motion', None) else None),
            playback_underruns=(w.motion.loop.clock.underruns if getattr(w, 'motion', None) else None),
            heartbeat=(w.motion.heartbeat.label.text() if getattr(w, 'motion', None) else None),
            scenario=scenario, screenshots=taken, camera_log=camera_log, qt_sync_ms=stats(phases['sync']), qml_emit_ms=stats(emits), qt_render_ms=stats(phases['render']),
            gui_stalls=[dict(s, at_s=s['at_s']-started) for s in stalls], smooth_playback=bool(getattr(w, 'smooth_playback', False)),
            gpu_ocean=bool(getattr(w.viewport, 'gpu_ocean', False)), controller_state=w.controller.state,
            quality=w.quality.currentText(), viewport_px=[w.viewport.width(), w.viewport.height()],
            graphics=getattr(w.viewport.quickWindow().rendererInterface(), 'graphicsApi', lambda: None)() and str(w.viewport.quickWindow().rendererInterface().graphicsApi()),
            timings_ms={k: stats(v) for k, v in timings.items()},
            ocean_vertices=int(len(w.viewport.surface.vertices)) if hasattr(w.viewport, 'surface') else None)
        (out/'profile.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
        print(json.dumps({k: v for k, v in result.items() if k != 'timings_ms'}, indent=1))
        for k, v in sorted(result['timings_ms'].items(), key=lambda kv: -kv[1].get('mean', 0)*kv[1].get('count', 0)):
            print(k, {x: round(y, 2) if isinstance(y, float) else y for x, y in v.items()})
    finally:
        if w.controller.state in w.controller.ACTIVE: w.controller.stop(); pump(1.5)
        w.dirty = False; w.close(); pump(.5)


if __name__ == '__main__':
    multiprocessing.freeze_support()
    run(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 25., sys.argv[3] if len(sys.argv) > 3 else 'FOLLOW',
        sys.argv[4] if len(sys.argv) > 4 else None)

"""WP3.5 final: radome-off live service/tracking acceptance in the real Qt GUI.

Live GEO run with the cover hidden. At every captured live frame the actual Qt
scene references (dish, aperture, feed, boresight normal) are compared with the
numerical adapter and the recorded row. Presentation only; nothing is written to
the scientific model. Usage: python -X utf8 examples/wp35_radome_off_acceptance.py OUT
"""
import json, sys, time, multiprocessing, math
from pathlib import Path
import numpy as np
from PySide6.QtCore import QObject
from PySide6.QtWidgets import QApplication
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.application.project import load_project
from marine_sat_sim.application.scene import scene_snapshot
from marine_sat_sim.visualization.service_sequence import tracking_readout


def run(destination):
    out = Path(destination).resolve(); out.mkdir(parents=True, exist_ok=False)
    app = QApplication.instance() or QApplication([])
    w = MainWindow(out/'runs'); w.resize(1540, 960); w.show()
    checks = {}; samples = []
    def pump(seconds=.3):
        end = time.monotonic()+seconds; cycles = 0
        while time.monotonic() < end or cycles < 6:
            app.processEvents(); time.sleep(.01); cycles += 1
    def check(name, value):
        checks[name] = bool(value); print(name, bool(value), flush=True)
        (out/'checks.json').write_text(json.dumps(checks, indent=2))
    def shot(name):
        pump(.25); assert w.grab().save(str(out/(name+'.png')))
    def vector(name):
        node = w.viewport.rootObject().findChild(QObject, name)
        p = node.property('scenePosition'); return np.array([p.x(), p.y(), p.z()])
    def orbit(yaw, pitch, distance=None):
        root = w.viewport.rootObject(); root.setProperty('orbitYaw', yaw); root.setProperty('orbitPitch', pitch)
        if distance: root.setProperty('distance', distance)
    def validate(label):
        f = w.viewport.bridge.value; row = w.last_row
        refs = {n: vector(n) for n in ('dishReference', 'apertureReference', 'feedReference', 'normalReference')}
        truth = scene_snapshot(row)
        r = dict(label=label, time_s=row['time_s'], state=f['tracking']['state'], error_deg=row['pointing_error_deg'],
                 tolerance_deg=f['tracking']['tolerance'], azimuth_deg=f['azimuth_deg'], elevation_deg=f['elevation_deg'])
        r['dish_qt_error_m'] = float(np.linalg.norm(refs['dishReference']-f['dish_center_world']))
        r['aperture_qt_error_m'] = float(np.linalg.norm(refs['apertureReference']-f['aperture_world']))
        r['feed_qt_error_m'] = float(np.linalg.norm(refs['feedReference']-f['feed_world']))
        normal = refs['normalReference']-refs['apertureReference']
        r['boresight_qt_vs_adapter'] = float(np.linalg.norm(normal-np.array(f['boresight_world_direction'])))
        r['boresight_vs_recorded_az_el'] = float(np.linalg.norm(np.array(f['boresight'])-np.array(truth['boresight'])))
        r['los_vs_recorded_target'] = float(np.linalg.norm(np.array(f['target'])-np.array(truth['target'])))
        r['los_origin_is_aperture'] = float(np.linalg.norm(np.array(f['los_marker'])-(np.array(f['aperture_world'])+12*np.array(f['target']))))
        cos = float(np.clip(np.dot(normal/np.linalg.norm(normal), f['target']), -1, 1))
        r['qt_separation_deg'] = math.degrees(math.acos(cos))
        r['separation_minus_recorded_deg'] = abs(r['qt_separation_deg']-row['pointing_error_deg'])
        feed_axis = refs['feedReference']-refs['dishReference']
        r['feed_on_boresight_axis'] = float(np.linalg.norm(np.cross(feed_axis/np.linalg.norm(feed_axis), normal/np.linalg.norm(normal))))
        r['radome_visible'] = bool(f['radome_visible'])
        r['frame_row_time_s'] = float(w.viewport.last_component_row['time_s'])
        r['frame_position'] = list(f['position']); r['frame_mount'] = list(f['mount'])
        r['draft_offset'] = float(f.get('visual_draft_offset_m', 0.) or 0.)
        r['locked'] = bool(f['tracking']['locked'])
        samples.append(r); return r
    try:
        pump(1)
        project = load_project('outputs/geo_tracking/turksat5b.msatproj'); project.duration_s = 20.
        w.install_project(project); w.tabs.setCurrentIndex(2)
        w.installation.mode.setCurrentText('SERVICE'); pump()
        w.change_display('radome_visible', False); w.speed.setCurrentText('1x')
        w.camera.setCurrentText('ANTENNA'); pump()
        started = time.monotonic(); w.actions['Run'].trigger(); deadline = started+400
        while not w.controller.bus.all_rows() and time.monotonic() < deadline: pump(.1)
        seen = {}; views = [('side', 75., -12., 4.2), ('front', 160., -8., 4.6), ('rear', -105., -35., 4.5)]
        while w.controller.state in w.controller.ACTIVE and time.monotonic() < deadline:
            pump(.2)
            f = w.viewport.bridge.value; state = f.get('tracking', {}).get('state')
            if state and state not in seen and w.last_row is not None:
                w.pause(); pump(.5)
                key = 'lock' if 'LOCK' in state else 'out_of_tolerance'
                b = np.array(w.viewport.bridge.value['boresight']); heading = math.degrees(math.atan2(b[0], b[2]))
                computed = [('side', heading+90., -10., 6.0), ('side_opposite', heading-90., -10., 6.0),
                            ('three_quarter_front', heading+40., -18., 5.5), ('rear', heading+180., -30., 5.0)]
                for name, yaw, pitch, dist in computed:
                    w.camera.setCurrentText('ANTENNA'); pump(.2); orbit(yaw, pitch, dist); pump(.4)
                    validate(f'{key}_{name}'); shot(f'{key}_antenna_{name}')
                    pump(1.0); validate(f'{key}_{name}_settled')
                w.camera.setCurrentText('TRACKING'); pump(.4); validate(f'{key}_tracking'); shot(f'{key}_tracking')
                w.camera.setCurrentText('ENGINEERING'); pump(.4); shot(f'{key}_ocean')
                seen[state] = w.last_row['time_s']
                w.camera.setCurrentText('ANTENNA'); w.resume()
        check('live_completed', w.controller.state == 'COMPLETED')
        wall = time.monotonic()-started
        rows = w.controller.bus.all_rows()
        states = {tracking_readout(r)['state'] for r in rows}
        check('recorded_lock', 'GEOMETRIC POINTING LOCK' in states)
        check('recorded_out_of_tolerance', 'OUT OF TOLERANCE' in states)   # master audit D-14: invented 'ACQUIRING' removed
        check('both_states_captured_live', len(seen) >= 2)
        check('radome_hidden_all_captures', all(not s['radome_visible'] for s in samples))
        for name, key, tol in [('dish_qt', 'dish_qt_error_m', 3e-5), ('aperture_qt', 'aperture_qt_error_m', 3e-5),
                               ('feed_qt', 'feed_qt_error_m', 3e-5), ('boresight_qt', 'boresight_qt_vs_adapter', 3e-5),
                               ('boresight_follows_az_el', 'boresight_vs_recorded_az_el', 1e-9),
                               ('los_preserves_target', 'los_vs_recorded_target', 1e-9),
                               ('los_origin_aperture', 'los_origin_is_aperture', 1e-9),
                               ('feed_on_axis', 'feed_on_boresight_axis', 1e-4),
                               ('separation_equals_recorded_error', 'separation_minus_recorded_deg', 2e-4)]:
            check(name, all(s[key] <= tol for s in samples))
        locked = [s for s in samples if s['locked']]; unlocked = [s for s in samples if not s['locked']]
        check('lock_lines_coincide_within_tolerance', bool(locked) and all(s['qt_separation_deg'] <= s['tolerance_deg'] for s in locked))
        check('out_of_tolerance_lines_separate', bool(unlocked) and all(s['qt_separation_deg'] > s['tolerance_deg'] for s in unlocked))
        az = {round(s['azimuth_deg'], 3) for s in samples}; check('boresight_moved_with_dish', len(az) >= 2)
        (out/'acceptance.json').write_text(json.dumps(dict(checks=checks, samples=samples, live_wall_seconds=wall,
            simulation_seconds=project.duration_s, states_seen_live=seen, run=str(w.controller.run_folder),
            note='Radome hidden; SERVICE presentation; actual Qt scene references; pauses during captures are presentation only.'), indent=2))
    finally:
        if w.controller.state in w.controller.ACTIVE: w.controller.stop(); pump(1)
        w.dirty = False; w.close(); pump()


if __name__ == '__main__': multiprocessing.freeze_support(); run(sys.argv[1])

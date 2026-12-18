"""MECHANICAL MOUNTING + WIND/TRACKING real-GUI acceptance.

Usage: python -X utf8 examples/mechanical_wind_acceptance.py OUT [mechanical|wind|before]
  mechanical : close-ups of the Rear RF electronics mount (side / rear / oblique), fasteners, cable + mount,
               AZ / EL motor, gearbox, encoder, IMU / current-sensor mounts, full assembly (ANTENNA camera)
  before     : the same close-ups with the OLD geometry (no mount, enclosure clipping the hub plate) for BEFORE/AFTER
  wind       : scenarios A-H of the work package (ANTENNA TRACKING camera, TRUE LOS + BORESIGHT shown),
               HUD / tracking-panel text, Apply-wind feedback, live-apply disable evidence, 359->0 continuity,
               COMPONENT LAB vs SIMULATION workspace result equivalence (results.csv compared)
"""
import csv, json, math, os, sys, time, multiprocessing
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))


def _old_geometry():
    """Reproduce the user's screenshot geometry: enclosure at its old place, no hanger mount."""
    from marine_sat_sim.visualization import antenna_geometry as ag
    spec = dict(ag.FIXTURE_MOUNTS['Rear RF electronics'], component_center=(-31., 0., -42.),
                ELECTRICAL_CONNECTOR=[(-23., 18., -40.), (-36., -18., -42.)])
    ag.FIXTURE_MOUNTS['Rear RF electronics'] = spec
    ag.fixture_mount = lambda a, group, name: None


def _views(app, w, out, prefix, report):
    import pro_acceptance as pa
    from motion_acceptance import pump
    from recovery_acceptance import set_view
    from marine_sat_sim.visualization.antenna_geometry import build_assembly
    from marine_sat_sim.visualization.mount_audit import audit, summary
    report[prefix + '_audit'] = summary(audit(build_assembly(component_parts=True, trunnion_radius=4.5).inventory))
    # The enclosure hangs behind the reflector (-X of the dish stage). The ANTENNA close-up camera orbits the
    # mount; azimuth ~160 deg turns the dish rear toward world +X/-Z, so these yaws look at it from the side,
    # the rear and obliquely. Distances in metres from the mount focus.
    shots = {
        'rf_side': ('ANTENNA', 250, -8, 2.6), 'rf_rear': ('ANTENNA', 340, -14, 2.4), 'rf_oblique': ('ANTENNA', 295, -26, 2.2),
        'rf_fasteners': ('ANTENNA', 300, -40, 1.6), 'rf_cable_and_mount': ('ANTENNA', 320, -5, 2.0),
        'az_motor_mount': ('ANTENNA', 200, -18, 2.2), 'el_motor_mount': ('ANTENNA', 60, -12, 2.4),
        'gearbox_mount': ('ANTENNA', 215, -34, 2.0), 'encoder_mount': ('ANTENNA', 15, -20, 2.2),
        'imu_current_sensor_mount': ('ANTENNA', 120, -30, 2.6), 'full_assembly': ('ANTENNA', 300, -18, 5.5),
    }
    for name, (camera, yaw, pitch, distance) in shots.items():
        set_view(app, w, camera, yaw, pitch, distance); pa.shot(w, out/f'{prefix}_{name}.png')


def mechanical(out, before=False):
    if before:
        _old_geometry()
    from PySide6.QtWidgets import QApplication
    import pro_acceptance as pa
    from motion_acceptance import pump
    from motion_scenarios import project_for
    os.environ['MARINESAT_SETTINGS_PATH'] = str(out/'settings.ini')
    app = QApplication.instance() or QApplication([])
    w = pa.make_window(out); pump(app, 2.); report = {}
    try:
        w.install_project(project_for('CALM_STRAIGHT')); w.tabs.setCurrentIndex(2); pump(app, 1.)
        w.viewport.bridge.value['radome_visible'] = False; w.viewport.bridge.changed.emit(); pump(app, .3)
        _views(app, w, out, 'before' if before else 'after', report)
        if not before:
            # mechanical parts follow the dish during tracking: shots at two instants of a run
            w.actions['Run'].trigger(); pump(app, 3.)
            from recovery_acceptance import set_view
            set_view(app, w, 'ANTENNA', 295, -26, 2.2); pa.shot(w, out/'after_rf_oblique_running_a.png')
            pump(app, 2.); pa.shot(w, out/'after_rf_oblique_running_b.png')
            if w.controller.state in w.controller.ACTIVE: w.controller.stop(); pump(app, 2.)
    except Exception:
        import traceback; report['error'] = traceback.format_exc()
    finally:
        report['ui_errors'] = w.motion.feedback.errors
        pa.close(app, w); (out/'mechanical.json').write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')


def _state(w):
    f = w.viewport.bridge.value; row = w.viewport.last_component_row or {}
    deg = lambda k: (math.degrees(float(row[k])) if k in row else None)
    return dict(time_s=row.get('time_s'), az=deg('antenna_azimuth_rad'), el=deg('antenna_elevation_rad'),
                target_az=deg('target_azimuth_rad'), target_el=deg('target_elevation_rad'),
                pointing_error_deg=row.get('pointing_error_deg'), wind_speed=row.get('wind_speed_mps'),
                az_wind_torque=row.get('az_wind_torque_Nm'), el_wind_torque=row.get('el_wind_torque_Nm'),
                az_limit=row.get('az_limit_hit'), el_limit=row.get('el_limit_hit'),
                az_current_limit=row.get('az_current_limit_active'), el_current_limit=row.get('el_current_limit_active'),
                vessel_roll=deg('vessel_roll_rad'), vessel_yaw=deg('vessel_yaw_rad'),
                target=f.get('target'), boresight=f.get('boresight'), aperture=f.get('aperture_world'),
                tracking=f.get('tracking'), tracking_text=f.get('tracking_text'), hud=f.get('hud_text'),
                camera=f.get('camera'), controller=w.controller.state, workspace=w.workspaces.current,
                nan=any(isinstance(v, float) and not math.isfinite(v) for v in row.values() if isinstance(v, float)))


def _apply(app, w, speed, from_deg, report, key):
    from PySide6.QtTest import QTest
    from PySide6.QtCore import Qt
    from motion_acceptance import pump
    c = w.motion.conditions
    c.wind_speed.setValue(speed); c.wind_from.setValue(from_deg)
    before = int(w.motion.feedback.errors)
    QTest.mouseClick(c.apply_wind_button, Qt.MouseButton.LeftButton); pump(app, .4)
    report[key] = dict(enabled=c.apply_wind_button.isEnabled(), status=c.wind_status.text(), errors=int(w.motion.feedback.errors) - before,
                       project_wind=next(x for x in w.project.graph.components if x.type == 'wind').parameters,
                       override=w.project.experiment_overrides.get('scenario.wind_heading_rad'))


def _run(app, w, seconds, shot_path=None, record=None):
    import pro_acceptance as pa
    from motion_acceptance import pump
    w.actions['Run'].trigger(); pump(app, seconds)
    state = _state(w)
    if shot_path is not None:
        pa.shot(w, shot_path)
    if w.controller.state in w.controller.ACTIVE:
        w.controller.stop(); pump(app, 2.5)
    state['run_folder'] = str(w.controller.run_folder) if w.controller.run_folder else None
    return state


def _rows(folder):
    with open(Path(folder)/'results.csv', newline='', encoding='utf-8') as fh:
        return list(csv.DictReader(fh))


def wind(out):
    from PySide6.QtWidgets import QApplication
    import pro_acceptance as pa
    from motion_acceptance import pump
    from motion_scenarios import project_for
    os.environ['MARINESAT_SETTINGS_PATH'] = str(out/'settings.ini')
    app = QApplication.instance() or QApplication([])
    w = pa.make_window(out); pump(app, 2.); report = {}
    try:
        def fresh(level='NORMAL'):
            p = project_for('MODERATE_STRAIGHT'); p.duration_s = 8.; w.install_project(p); w.tabs.setCurrentIndex(2); pump(app, .8)
            w.camera.setCurrentText('ANTENNA TRACKING'); pump(app, .8)
        fresh()
        report['A_baseline'] = _run(app, w, 5., out/'A_baseline_tracking.png')
        _apply(app, w, 20., 30., report, 'B_apply'); report['B_20_from_30'] = _run(app, w, 7., out/'B_20ms_from_30.png')
        _apply(app, w, 20., 180., report, 'C_apply'); report['C_20_from_180'] = _run(app, w, 7., out/'C_20ms_from_180.png')
        # D / E: live change during RUNNING is not supported -> control disabled with a reason; then stop, apply, run
        _apply(app, w, 5., 30., report, 'D_apply5'); w.actions['Run'].trigger(); pump(app, 2.5)
        c = w.motion.conditions
        report['D_live_controls'] = dict(enabled=c.apply_wind_button.isEnabled(), tooltip=c.apply_wind_button.toolTip(), text=c.apply_wind_button.text(),
                                         state_during=_state(w))
        w.controller.stop(); pump(app, 2.5)
        _apply(app, w, 20., 30., report, 'D_apply20'); report['D_5_to_20'] = _run(app, w, 6., out/'D_live_5_to_20.png')
        _apply(app, w, 5., 30., report, 'E_apply5'); report['E_20_to_5'] = _run(app, w, 6., out/'E_live_20_to_5.png')
        _apply(app, w, 20., 359., report, 'F_apply359'); f359 = report['F_apply359']['override']
        _apply(app, w, 20., 0., report, 'F_apply0'); f0 = report['F_apply0']['override']
        report['F_359_to_0'] = dict(stored_359=f359, stored_0=f0,
                                    wrap_delta_deg=math.degrees(abs(((float(f359 if f359 is not None else math.radians(45)) - float(f0 if f0 is not None else math.radians(45)) + math.pi) % (2*math.pi)) - math.pi)))
        report['F_run_0'] = _run(app, w, 4., out/'F_direction_0.png')
        # G / H: same scenario (20 m/s FROM 30) in COMPONENT LAB and SIMULATION -> results.csv identical
        # G / H run the SAME 3 s project to completion (no wall-clock stop) so results.csv can be compared whole
        def complete(key, shot):
            p = project_for('MODERATE_STRAIGHT'); p.duration_s = 3.; w.install_project(p); pump(app, .6)
            _apply(app, w, 20., 30., report, key + '_apply'); w.camera.setCurrentText('ANTENNA TRACKING'); pump(app, .6)
            w.actions['Run'].trigger(); pump(app, 2.); pa.shot(w, shot); t0 = time.monotonic()
            while (w.controller.state in w.controller.ACTIVE or (w.controller.thread and w.controller.thread.is_alive())) and time.monotonic() - t0 < 60.:
                pump(app, .5)
            state = _state(w); state['run_folder'] = str(w.controller.run_folder) if w.controller.run_folder else None
            return state
        w.workspaces.apply('COMPONENT LAB'); pump(app, 1.)
        report['G_component_lab'] = complete('G', out/'G_component_lab_tracking.png')
        w.workspaces.apply('SIMULATION'); pump(app, 1.)
        report['H_simulation'] = complete('H', out/'H_simulation_tracking.png')
        g, h = _rows(report['G_component_lab']['run_folder']), _rows(report['H_simulation']['run_folder'])
        n = min(len(g), len(h)); diff = 0.
        for a, b in zip(g[:n], h[:n]):
            for k in a:
                try:
                    diff = max(diff, abs(float(a[k]) - float(b[k])))
                except (TypeError, ValueError):
                    diff = diff if a[k] == b[k] else float('inf')
        report['workspace_invariance'] = dict(rows_g=len(g), rows_h=len(h), compared=n, max_abs_difference=diff, identical=(diff == 0. and len(g) == len(h)))
        # UI feedback checks (hover/pressed) on the controls used
        from PySide6.QtTest import QTest
        feedback = {}
        for name, widget in (('applyWind', c.apply_wind_button), ('Run', w.run_toolbar.widgetForAction(w.actions['Run']) if hasattr(w, 'run_toolbar') else None)):
            if widget is None: continue
            QTest.mouseMove(widget); pump(app, .3); feedback[name] = dict(hover=widget.underMouse(), enabled=widget.isEnabled())
        report['button_feedback'] = feedback
        # FPS with the tracking camera
        pa.LIVE.clear(); pa.LIVE.update({'MODERATE_STRAIGHT': 'ANTENNA TRACKING'}); sub = {}
        pa.live(app, w, out/'fps', sub, 10.); report['fps'] = sub.get('scenarios', {})
    except Exception:
        import traceback; report['error'] = traceback.format_exc()
    finally:
        report['ui_errors'] = w.motion.feedback.errors
        pa.close(app, w); (out/'wind.json').write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    multiprocessing.freeze_support()
    out = Path(sys.argv[1]).resolve(); out.mkdir(parents=True, exist_ok=False)
    mode = sys.argv[2] if len(sys.argv) > 2 else 'wind'
    if mode == 'wind':
        wind(out)
    else:
        mechanical(out, before=(mode == 'before'))

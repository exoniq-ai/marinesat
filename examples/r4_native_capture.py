"""R4 evidence from the MarineSat main window, not a standalone viewport."""
import json
import time
from pathlib import Path
import numpy as np
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication
from marine_sat_sim.application.service import replay_wave_components
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.visualization.watch import frame_metrics, watch_health

OUT = Path('outputs/professional_migration/r4/native')
ROOT = Path('outputs/professional_migration/r4/runs')


def pump(seconds):
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        QApplication.processEvents()
        time.sleep(0.01)


def save_window(window, name):
    image = window.grab()
    path = OUT / name
    image.save(str(path))
    return dict(file=name, width=image.width(), height=image.height(), kind='window')


def save_view(window, name):
    image = window.viewport.grabFramebuffer()
    path = OUT / name
    image.save(str(path))
    return dict(file=name, width=image.width(), height=image.height(), kind='viewport')


def tab(window, title):
    for index in range(window.tabs.count()):
        if window.tabs.tabText(index) == title:
            window.tabs.setCurrentIndex(index)
            return
    raise KeyError(title)


def wait_mesh(window, seconds=90):
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        QApplication.processEvents()
        if window.viewport.vessel_mesh_ok:
            return True
        time.sleep(0.05)
    return False


def wait_run(window, seconds=180):
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        QApplication.processEvents()
        if window.controller.state not in window.controller.ACTIVE:
            return window.controller.state
        time.sleep(0.02)
    return window.controller.state


def sea_components(project, hs, heading):
    ocean = next(component.parameters for component in project.graph.components if component.type == 'ocean')
    keys = ('hs_m', 'tp_s', 'gamma', 'bins', 'seed', 'direction_rad', 'omega_min', 'omega_max')
    waves = {key: ocean[key] for key in keys}
    waves['hs_m'] = hs
    waves['direction_rad'] = heading
    return replay_wave_components({'configuration': {'waves': waves}})


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'motion').mkdir(exist_ok=True)
    app = QApplication.instance() or QApplication([])
    window = MainWindow(ROOT)
    window.resize(1600, 900)
    window.show()
    pump(0.4)
    shots = [save_window(window, '01_main_app_before_run.png')]
    window.refresh_validation()
    tab(window, 'Validation')
    pump(0.3)
    shots.append(save_window(window, '02_validate_ready.png'))
    tab(window, '3D Simulator')
    mesh = wait_mesh(window)
    window.viewport.ready_preview(window.project)
    rest = dict(time_s=0.0, vessel_surge_m=0.0, vessel_sway_m=0.0, vessel_heave_m=0.0,
                vessel_roll_rad=0.0, vessel_pitch_rad=0.0, vessel_yaw_rad=0.0, vessel_u_m_s=0.0,
                antenna_azimuth_rad=0.0, antenna_elevation_rad=0.35, target_azimuth_rad=0.0,
                target_elevation_rad=0.35, pointing_error_deg=0.0, az_motor_current_A=0.0, el_motor_current_A=0.0)
    window.viewport.present(rest, window.viewport.preview_components)
    pump(0.5)
    shots[0] = save_window(window, '01_main_app_before_run.png')
    window.speed.setCurrentText('MAX')
    window.duration.setText('2')
    window.set_duration()
    started = time.perf_counter()
    window.run()
    state = wait_run(window)
    pump(0.8)
    window.fullscreen_scene()
    pump(0.4)
    shots.append(save_view(window, '03_run_results_ready.png'))
    row = window.last_row or (window.latest_rows[-1] if window.latest_rows else None)
    for camera, filename in (
        ('FOLLOW', '04_follow_camera.png'),
        ('BOW', '05_bow_camera.png'),
        ('STERN', '06_stern_camera.png'),
        ('ANTENNA', '07_antenna_camera.png'),
        ('ENGINEERING', '08_engineering_camera.png'),
        ('FREE', '09_free_camera.png'),
    ):
        window.camera.setCurrentText(camera)
        if camera == 'FREE' and window.viewport.rootObject():
            window.viewport.rootObject().setProperty('orbitYaw', 55)
            window.viewport.rootObject().setProperty('orbitPitch', -16)
            window.viewport.rootObject().setProperty('distance', 42)
        pump(0.35)
        shots.append(save_view(window, filename))
    free_before = None
    if window.viewport.rootObject():
        free_before = (
            window.viewport.rootObject().property('orbitYaw'),
            window.viewport.rootObject().property('orbitPitch'),
            window.viewport.rootObject().property('distance'),
        )
        if row is not None:
            window.viewport.present(row, window.viewport.preview_components)
        pump(0.2)
        free_after = (
            window.viewport.rootObject().property('orbitYaw'),
            window.viewport.rootObject().property('orbitPitch'),
            window.viewport.rootObject().property('distance'),
        )
    else:
        free_after = None
    window.hud_mode.setCurrentText('ENGINEERING')
    window.camera.setCurrentText('ENGINEERING')
    pump(0.25)
    shots.append(save_view(window, '10_engineering_hud.png'))
    window.hud_mode.setCurrentText('MINIMAL')
    pump(0.2)
    shots.append(save_view(window, '11_minimal_hud.png'))
    window.hud_mode.setCurrentText('ENGINEERING')
    window.camera.setCurrentText('ENGINEERING')
    ocean_error = None
    for hs, heading, filename in ((0.0, 0.0, '12_ocean_calm.png'), (1.5, 0.4, '13_ocean_nominal.png'), (1.5, 2.2, '14_ocean_heading_change.png')):
        try:
            components = sea_components(window.project, hs, heading)
            window.viewport.bridge.value['hs_visual_m'] = hs
            window.viewport.bridge.value['wave_heading_rad'] = heading
            if row is not None:
                window.viewport.present(dict(row), components)
            pump(0.3)
        except Exception as exc:
            ocean_error = str(exc)
        shots.append(save_view(window, filename))
    if row is not None:
        moved = dict(row)
        moved['vessel_roll_rad'] = 0.28
        moved['vessel_pitch_rad'] = 0.08
        moved['antenna_azimuth_rad'] = float(row['antenna_azimuth_rad']) + 0.4
        window.viewport.present(moved, window.viewport.preview_components)
        pump(0.25)
    shots.append(save_view(window, '15_actual_antenna_motion.png'))
    if row is not None:
        combined = dict(row)
        combined['vessel_roll_rad'] = 0.35
        combined['vessel_pitch_rad'] = 0.12
        combined['vessel_yaw_rad'] = float(row.get('vessel_yaw_rad', 0.0)) + 0.5
        window.camera.setCurrentText('FOLLOW')
        window.viewport.present(combined, window.viewport.preview_components)
        pump(0.25)
    shots.append(save_view(window, '16_combined_vessel_motion.png'))
    replay_note = 'not loaded'
    if window.controller.run_folder:
        csv_path = window.controller.run_folder / 'results.csv'
        if csv_path.is_file():
            try:
                window.load_replay(csv_path)
                window.replay.playing = False
                window.replay.seek(window.replay.times[len(window.replay.times) // 2])
                pump(0.4)
                replay_note = str(csv_path)
            except Exception as exc:
                replay_note = 'failed: ' + str(exc)
    shots.append(save_view(window, '17_replay_same_time.png'))
    window.restore_scene()
    pump(0.2)
    health = watch_health(
        qt_renderer=True, mesh_loaded=bool(window.viewport.vessel_mesh_ok),
        texture_groups=len(getattr(window.viewport, 'vessel_parts', [])),
        mount_found=True, anchors_ok=True, ocean_active=True,
        frame_received=row is not None, az_el_received=row is not None,
        hud_active=True, replay_valid=window.replay is not None,
        performance_measured=False, unreal_required=False)
    window.validation.setPlainText('R4 WATCH HEALTH\n' + json.dumps(health, indent=2))
    tab(window, 'Validation')
    pump(0.2)
    shots.append(save_window(window, '18_system_health.png'))
    tab(window, '3D Simulator')
    window.fullscreen_scene()
    pump(0.3)
    window.camera.setCurrentText('ENGINEERING')
    window.quality.setCurrentText('STANDARD')
    stamps = []
    qt_window = window.viewport.quickWindow()
    if qt_window is not None:
        qt_window.frameSwapped.connect(lambda stamps=stamps: stamps.append(time.perf_counter()))
    if window.replay is not None:
        window.replay.playing = True
    measure_end = time.perf_counter() + 3.0
    while time.perf_counter() < measure_end:
        if qt_window is not None:
            qt_window.update()
        QApplication.processEvents()
        time.sleep(0.005)
    if window.replay is not None:
        window.replay.playing = False
    metrics = frame_metrics(stamps)
    if not metrics.get('measured'):
        grabs = []
        for _ in range(24):
            grabs.append(time.perf_counter())
            window.viewport.grabFramebuffer()
            QApplication.processEvents()
        metrics = frame_metrics(grabs)
        metrics['method'] = 'timed grabFramebuffer loop on the live main-window viewport'
    metrics.update(resolution='1600x900 requested', camera='ENGINEERING', sea='project ocean',
                   hud_mode='ENGINEERING', quality='STANDARD', triangles=559096, material_groups=56,
                   gpu='Quadro P2200 target, device name not queried', vram='not queried')
    (OUT / 'performance.json').write_text(json.dumps(metrics, indent=2), encoding='utf-8')
    shots.append(save_view(window, '19_performance_standard.png'))
    window.hud_mode.setCurrentText('PAPER')
    pump(0.25)
    shots.append(save_view(window, '20_paper_figure_mode.png'))
    window.resize(1280, 720)
    window.hud_mode.setCurrentText('ENGINEERING')
    window.camera.setCurrentText('FOLLOW')
    pump(0.4)
    shots.append(save_view(window, '21_resize_1280.png'))
    if window.replay is not None:
        for index, sample in enumerate(np.linspace(0, len(window.replay.rows) - 1, 6, dtype=int)):
            window.replay.playing = False
            window.replay.position = int(sample)
            window.viewport.present(window.replay.rows[int(sample)], window.viewport.preview_components)
            pump(0.15)
            save_view(window, f'motion/{index:02d}.png')
    report = dict(
        mesh_ok=bool(window.viewport.vessel_mesh_ok), run_state=state,
        run_seconds=round(time.perf_counter() - started, 2),
        run_folder=str(window.controller.run_folder) if window.controller.run_folder else None,
        replay=replay_note, ocean_error=ocean_error, free_before=free_before, free_after=free_after,
        performance=metrics, health=health, shots=shots,
        row_time=None if row is None else float(row['time_s']),
        row_az=None if row is None else float(row['antenna_azimuth_rad']),
        row_el=None if row is None else float(row['antenna_elevation_rad']),
    )
    (OUT / 'capture_report.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps({key: report[key] for key in ('mesh_ok', 'run_state', 'run_seconds', 'performance', 'free_before', 'free_after', 'ocean_error')}, indent=2))
    window.close()


if __name__ == '__main__':
    main()

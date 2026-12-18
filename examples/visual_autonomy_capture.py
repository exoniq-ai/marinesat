"""Diagnostic native captures for the autonomous visual loop. Does not overwrite historical evidence."""
from __future__ import annotations
import json, shutil, time
from pathlib import Path
from PySide6.QtWidgets import QApplication
from marine_sat_sim.gui.main import MainWindow, ROOT
from marine_sat_sim.application.project import new_project, save_project
from marine_sat_sim.application.modular import tracking_composition
from marine_sat_sim.application.service import build_scenario, export_csv, replay_wave_components
from marine_sat_sim.core.simulation_engine import SimulationEngine

WAVE = ('hs_m', 'tp_s', 'gamma', 'bins', 'seed', 'direction_rad', 'omega_min', 'omega_max')
BASE = ROOT / 'outputs/visual_autonomy'


def wave_sidecar(project):
    ocean = next(c.parameters for c in project.graph.components if c.type == 'ocean')
    sat = next(c.parameters for c in project.graph.components if c.type == 'satellite')
    waves = {k: ocean[k] for k in WAVE}
    return dict(configuration={'waves': waves, 'satellite': sat},
                wave_components=replay_wave_components({'configuration': {'waves': waves}}))


def wait(app, ms):
    end = time.perf_counter() + ms / 1000
    while time.perf_counter() < end:
        app.processEvents()
        time.sleep(0.004)


def pose(window, yaw=None, pitch=None, distance=None, pan_x=None, pan_y=None):
    root = window.viewport.rootObject()
    if root is None:
        return
    if yaw is not None:
        root.setProperty('orbitYaw', float(yaw))
    if pitch is not None:
        root.setProperty('orbitPitch', float(pitch))
    if distance is not None:
        root.setProperty('distance', float(distance))
    if pan_x is not None:
        root.setProperty('panX', float(pan_x))
    if pan_y is not None:
        root.setProperty('panY', float(pan_y))


def capture_iteration(iteration: int, notes: str = ''):
    out = BASE / f'iteration_{iteration:03d}'
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    app = QApplication.instance() or QApplication([])
    project = new_project()
    project.name = f'visual_autonomy iteration {iteration:03d}'
    project.duration_s = 3.
    project.asset_composition = tracking_composition()
    project.display.update(quality='HIGH', camera='Engineering Overview', foam=True,
                           radome_visible=True, overlays=True, show_hud=True,
                           visual_illustrated_speed_m_s=2.6)
    save_project(project, out / 'scene.msatproj')
    rows = SimulationEngine(project.dt_s, project.duration_s).run(build_scenario(project))
    export_csv(out / 'scene.csv', rows, wave_sidecar(project))
    rough = new_project()
    rough.duration_s = 3.
    rough.asset_composition = tracking_composition()
    next(c for c in rough.graph.components if c.type == 'ocean').parameters.update(hs_m=2.0, tp_s=9.0)
    rough.display.update(quality='HIGH', foam=True, visual_illustrated_speed_m_s=2.6)
    rough_rows = SimulationEngine(rough.dt_s, rough.duration_s).run(build_scenario(rough))
    export_csv(out / 'rough.csv', rough_rows, wave_sidecar(rough))

    window = MainWindow(out / 'runs')
    window.resize(1680, 980)
    window.show()
    wait(app, 700)
    errors = [e.toString() for e in window.viewport.errors()]
    (out / 'qml_errors.txt').write_text('\n'.join(errors), encoding='utf-8')
    window.install_project(project, out / 'scene.msatproj')
    window.load_replay(out / 'scene.csv')
    window.pause()
    window.seek_replay(4500)
    wait(app, 700)
    window.change_display('visual_illustrated_speed_m_s', 2.6)
    window.last_count = -1
    wait(app, 400)

    captured = []
    failed = []

    def shot(name, camera, extra=None, radome=True, speed=None):
        window.tabs.setCurrentIndex(2)
        if speed is not None:
            window.change_display('visual_illustrated_speed_m_s', float(speed))
            window.last_count = -1
        window.camera.setCurrentText(camera)
        window.display_actions['radome_visible'].setChecked(radome)
        wait(app, 280)
        if extra:
            extra()
        wait(app, 520)
        path = out / name
        image = window.viewport.grabFramebuffer()
        if image.isNull():
            image = window.grab()
        try:
            assert not image.isNull()
            assert image.save(str(path))
            captured.append(name)
        except Exception as exc:
            failed.append(f'{name}: {exc}')

    shot('02_engineering_overview.png', 'Engineering Overview')
    shot('03_port_quarter.png', 'Port Quarter')
    shot('04_starboard_quarter.png', 'Starboard Quarter')
    shot('05_true_waterline.png', 'Waterline', speed=1.3,
         extra=lambda: pose(window, yaw=70, pitch=-8, distance=8.4, pan_x=0.8, pan_y=0.05))
    shot('06_bow_wake.png', 'Starboard Quarter', speed=3.8,
         extra=lambda: pose(window, yaw=36, pitch=-28, distance=20.5, pan_x=1.2, pan_y=0.25))
    shot('07_antenna_radome.png', 'Antenna Close-Up', speed=0., radome=True,
         extra=lambda: pose(window, yaw=-36, pitch=-22, distance=4.8))
    shot('08_antenna_engineering.png', 'Antenna Close-Up', speed=0., radome=False,
         extra=lambda: pose(window, yaw=-52, pitch=-16, distance=4.2))
    shot('09_tracking.png', 'Tracking View', speed=0., radome=False)
    window.install_project(rough, out / 'rough.msatproj')
    window.load_replay(out / 'rough.csv')
    window.pause()
    window.seek_replay(4500)
    wait(app, 600)
    window.change_display('visual_illustrated_speed_m_s', 2.6)
    window.last_count = -1
    shot('10_rough_sea.png', 'Starboard Quarter')
    window.install_project(project, out / 'scene.msatproj')
    window.load_replay(out / 'scene.csv')
    window.pause()
    window.seek_replay(4500)
    wait(app, 500)
    shot('11_top_deck.png', 'Top/Deck', speed=0., radome=True)
    window.tabs.setCurrentIndex(5)
    window.refresh_validation()
    wait(app, 400)
    path = out / '16_validation.png'
    grabbed = window.grab()
    if grabbed.save(str(path)):
        captured.append('16_validation.png')
    else:
        failed.append('16_validation.png')
    meta = dict(iteration=iteration, notes=notes, captured=captured, failed=failed, qml_errors=errors)
    (out / 'meta.json').write_text(json.dumps(meta, indent=2), encoding='utf-8')
    window.dirty = False
    window.close()
    app.processEvents()
    print(json.dumps(meta, indent=2))
    return meta


if __name__ == '__main__':
    import sys
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    note = sys.argv[2] if len(sys.argv) > 2 else ''
    capture_iteration(n, note)

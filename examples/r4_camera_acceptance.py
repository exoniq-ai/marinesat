"""Native mouse evidence for the Qt watch camera. Presentation only."""
import json
import os
import time
from pathlib import Path
from PySide6.QtCore import QPoint, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.visualization.watch import frame_metrics

OUT = Path('outputs/professional_migration/r4_camera_acceptance')


def pump(seconds):
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        QApplication.processEvents()
        time.sleep(0.01)


def orbit_of(window):
    root = window.viewport.rootObject()
    return None if root is None else {
        'yaw': root.property('orbitYaw'),
        'pitch': root.property('orbitPitch'),
        'distance': root.property('distance'),
        'pan_x': root.property('panX'),
        'pan_y': root.property('panY'),
    }


def drag(widget, start, end, button):
    QTest.mousePress(widget, button, Qt.KeyboardModifier.NoModifier, start)
    steps = 8
    for index in range(1, steps + 1):
        point = QPoint(
            int(start.x() + (end.x() - start.x()) * index / steps),
            int(start.y() + (end.y() - start.y()) * index / steps))
        QTest.mouseMove(widget, point)
        QApplication.processEvents()
    QTest.mouseRelease(widget, button, Qt.KeyboardModifier.NoModifier, end)
    QApplication.processEvents()


def grab(window, name):
    image = window.viewport.grabFramebuffer()
    path = OUT / name
    image.save(str(path))
    return {'file': name, 'width': image.width(), 'height': image.height()}


def rest(**extra):
    row = dict(time_s=0.0, vessel_surge_m=0.0, vessel_sway_m=0.0, vessel_heave_m=0.0,
               vessel_roll_rad=0.0, vessel_pitch_rad=0.0, vessel_yaw_rad=0.0, vessel_u_m_s=0.0,
               antenna_azimuth_rad=0.2, antenna_elevation_rad=0.4, target_azimuth_rad=1.0,
               target_elevation_rad=0.1, pointing_error_deg=0.2, az_motor_current_A=0.0, el_motor_current_A=0.0)
    row.update(extra)
    return row


def main():
    print('start', flush=True)
    OUT.mkdir(parents=True, exist_ok=True)
    app = QApplication.instance() or QApplication([])
    print('app', flush=True)
    window = MainWindow(OUT / 'runs')
    window.resize(1600, 900)
    print('constructed', flush=True)
    window.show()
    print('shown', flush=True)
    for index in range(window.tabs.count()):
        if window.tabs.tabText(index) == '3D Simulator':
            window.tabs.setCurrentIndex(index)
    end = time.perf_counter() + 90
    while time.perf_counter() < end and not window.viewport.vessel_mesh_ok:
        QApplication.processEvents()
        time.sleep(0.05)
    window.viewport.ready_preview(window.project)
    window.viewport.present(rest(), window.viewport.preview_components)
    window.camera.setCurrentText('FOLLOW')
    pump(0.6)
    before = orbit_of(window)
    focus_before = list(window.viewport.bridge.value.get('camera_focus') or [])
    view = window.viewport
    center = QPoint(view.width() // 2, view.height() // 2)
    shots = [grab(window, '01_before_drag.png')]
    drag(view, center, QPoint(center.x() + 180, center.y() + 40), Qt.MouseButton.LeftButton)
    pump(0.2)
    after_orbit = orbit_of(window)
    shots.append(grab(window, '02_after_left_orbit.png'))
    QTest.mouseClick(view, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, center)
    for _ in range(4):
        QTest.wheelEvent(view, center) if False else None
    from PySide6.QtGui import QWheelEvent
    wheel = QWheelEvent(center, view.mapToGlobal(center), QPoint(0, 0), QPoint(0, 240),
                         Qt.MouseButton.NoButton, Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.NoScrollPhase, False)
    QApplication.sendEvent(view, wheel)
    QApplication.processEvents()
    after_zoom = orbit_of(window)
    shots.append(grab(window, '03_after_zoom.png'))
    drag(view, center, QPoint(center.x() + 80, center.y() - 30), Qt.MouseButton.MiddleButton)
    after_pan = orbit_of(window)
    shots.append(grab(window, '04_after_pan.png'))
    yaw_held = after_pan['yaw']
    window.viewport.present(rest(vessel_surge_m=4.0, vessel_roll_rad=0.2, vessel_yaw_rad=0.35), window.viewport.preview_components)
    pump(0.3)
    after_frame = orbit_of(window)
    focus_after = list(window.viewport.bridge.value.get('camera_focus') or [])
    shots.append(grab(window, '05_follow_after_vessel_move.png'))
    window.camera.setCurrentText('ANTENNA')
    pump(0.3)
    antenna_seed = orbit_of(window)
    drag(view, center, QPoint(center.x() - 100, center.y() + 20), Qt.MouseButton.LeftButton)
    antenna_orbit = orbit_of(window)
    shots.append(grab(window, '06_antenna_orbit.png'))
    window.camera.setCurrentText('FREE')
    pump(0.2)
    free_before = orbit_of(window)
    window.viewport.present(rest(vessel_surge_m=9.0, vessel_yaw_rad=1.0), window.viewport.preview_components)
    pump(0.2)
    free_after = orbit_of(window)
    focus_free = list(window.viewport.bridge.value.get('camera_focus') or [])
    shots.append(grab(window, '07_free_after_motion.png'))
    window.viewport.fit_vessel()
    pump(0.3)
    fitted = orbit_of(window)
    shots.append(grab(window, '08_fit_vessel.png'))
    window.resize(1280, 720)
    pump(0.3)
    shots.append(grab(window, '09_resize_1280.png'))
    stamps = []
    for _ in range(20):
        stamps.append(time.perf_counter())
        window.viewport.grabFramebuffer()
        QApplication.processEvents()
    metrics = frame_metrics(stamps)
    metrics['method'] = 'timed grabFramebuffer on the shown main-window viewport'
    metrics['resolution_widget'] = [window.viewport.width(), window.viewport.height()]
    metrics['camera'] = window.viewport.bridge.value.get('camera')
    report = {
        'mesh_ok': bool(window.viewport.vessel_mesh_ok),
        'before': before,
        'after_orbit': after_orbit,
        'after_zoom': after_zoom,
        'after_pan': after_pan,
        'after_frame': after_frame,
        'yaw_held': yaw_held,
        'yaw_held_after_present': None if after_frame is None else after_frame['yaw'],
        'focus_before': focus_before,
        'focus_after_translation': focus_after,
        'antenna_seed': antenna_seed,
        'antenna_orbit': antenna_orbit,
        'free_before': free_before,
        'free_after': free_after,
        'free_focus': focus_free,
        'fitted': fitted,
        'performance': metrics,
        'shots': shots,
        'mouse_mapping': 'left drag orbit, wheel zoom, middle or right drag pan, double-click or Fit resets to ENGINEERING',
    }
    (OUT / 'acceptance.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps({
        'mesh_ok': report['mesh_ok'],
        'orbit_yaw_changed': None if not before or not after_orbit else before['yaw'] != after_orbit['yaw'],
        'zoom_changed': None if not after_orbit or not after_zoom else after_orbit['distance'] != after_zoom['distance'],
        'pan_changed': None if not after_zoom or not after_pan else (after_zoom['pan_x'] != after_pan['pan_x'] or after_zoom['pan_y'] != after_pan['pan_y']),
        'yaw_survived_present': None if after_frame is None else after_frame['yaw'] == yaw_held,
        'antenna_orbit_changed': None if not antenna_seed or not antenna_orbit else antenna_seed['yaw'] != antenna_orbit['yaw'],
        'free_yaw_survived': None if not free_before or not free_after else free_before['yaw'] == free_after['yaw'],
        'performance': metrics,
    }, indent=2), flush=True)
    os._exit(0)


if __name__ == '__main__':
    main()

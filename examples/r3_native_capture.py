"""Capture the real Qt viewport used by MarineSat. Not a substitute scene."""
import json
from pathlib import Path
import numpy as np
from PySide6.QtWidgets import QApplication
from PySide6.QtCore import QTimer
from marine_sat_sim.gui.viewport import Viewport
from marine_sat_sim.visualization.visual_asset import save_descriptor

OUT = Path('outputs/professional_migration/r3/native')
ROW = dict(
    time_s=0.0, vessel_surge_m=0.0, vessel_sway_m=0.0, vessel_heave_m=0.0,
    vessel_roll_rad=0.0, vessel_pitch_rad=0.0, vessel_yaw_rad=0.0,
    vessel_u_m_s=0.0, vessel_v_m_s=0.0, vessel_w_m_s=0.0,
    antenna_azimuth_rad=0.2, antenna_elevation_rad=0.35,
    target_azimuth_rad=0.2, target_elevation_rad=0.35, pointing_error_deg=0.1,
    az_motor_current_A=0.1, el_motor_current_A=0.1,
)


def shot(view, name, camera='Engineering Overview', **pose):
    row = dict(ROW)
    row.update(pose)
    view.bridge.value['radome_visible'] = name not in ('D_positive_az', 'E_positive_el', 'F_combined')
    view.bridge.value['camera'] = camera
    view.present(row, components=None)
    view.bridge.value['has_waves'] = True
    view.bridge.changed.emit()
    for _ in range(8):
        QApplication.processEvents()
    image = view.grabFramebuffer()
    path = OUT / f'{name}.png'
    image.save(str(path))
    pixels = image.width() * image.height()
    return dict(file=str(path), width=image.width(), height=image.height(), saved=path.is_file(), pixels=pixels)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    save_descriptor()
    app = QApplication.instance() or QApplication([])
    view = Viewport()
    view.resize(1280, 720)
    view.show()
    for _ in range(30):
        QApplication.processEvents()
    shots = [
        shot(view, 'A_overview'),
        shot(view, 'B_roll', vessel_roll_rad=0.35),
        shot(view, 'C_antenna_close', camera='Antenna Close-Up'),
        shot(view, 'D_positive_az', camera='Antenna Close-Up', antenna_azimuth_rad=1.2, antenna_elevation_rad=0.15),
        shot(view, 'E_positive_el', camera='Antenna Close-Up', antenna_azimuth_rad=0.2, antenna_elevation_rad=1.0),
        shot(view, 'F_combined', camera='Engineering Overview', vessel_roll_rad=0.35, vessel_pitch_rad=0.12, vessel_yaw_rad=0.6,
             antenna_azimuth_rad=0.8, antenna_elevation_rad=0.6),
    ]
    report = dict(mesh_ok=view.vessel_mesh_ok, watch=view.bridge.value.get('watch_status'),
                  banner=view.bridge.value.get('identity_banner'), shots=shots,
                  resolution=[1280, 720])
    (OUT / 'capture_report.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report, indent=2))
    QTimer.singleShot(0, app.quit)
    app.exec()


if __name__ == '__main__':
    main()

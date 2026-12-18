"""R3 recovery captures from the MarineSat Qt viewport."""
import json
from pathlib import Path
import numpy as np
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.service import build_scenario, telemetry
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.gui.viewport import Viewport
from marine_sat_sim.visualization.visual_asset import save_descriptor

OUT = Path('outputs/professional_migration/r3_recovery/native')
BASE = dict(
    time_s=1.0, vessel_surge_m=0.0, vessel_sway_m=0.0, vessel_heave_m=0.0,
    vessel_roll_rad=0.0, vessel_pitch_rad=0.0, vessel_yaw_rad=0.0,
    vessel_u_m_s=0.0, vessel_v_m_s=0.0, vessel_w_m_s=0.0,
    antenna_azimuth_rad=0.0, antenna_elevation_rad=np.deg2rad(20),
    target_azimuth_rad=0.0, target_elevation_rad=np.deg2rad(20), pointing_error_deg=0.0,
    az_motor_current_A=0.0, el_motor_current_A=0.0,
)


def shot(view, name, camera='Engineering Overview', note='VISUAL INSPECTION MODE', inspection='proof', **pose):
    row = dict(BASE)
    row.update(pose)
    view.inspection_note = note
    view.bridge.value['camera'] = camera
    view.bridge.value['inspection_view'] = inspection
    view.bridge.value['radome_visible'] = False
    view.present(row, None)
    view.bridge.value['has_waves'] = True
    view.bridge.changed.emit()
    for _ in range(12):
        QApplication.processEvents()
    image = view.grabFramebuffer()
    path = OUT / name
    image.save(str(path))
    return dict(file=str(path), width=image.width(), height=image.height(), saved=path.is_file())


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    save_descriptor()
    app = QApplication.instance() or QApplication([])
    view = Viewport()
    view.resize(1280, 720)
    view.show()
    for _ in range(40):
        QApplication.processEvents()
    project = new_project()
    project.duration_s = 0.2
    rows = [telemetry(item) for item in SimulationEngine(project.dt_s, project.duration_s).run(build_scenario(project))]
    actual = rows[len(rows) // 2]
    shots = [
        shot(view, '01_textured_overview.png'),
        shot(view, '02_mount_contact.png', camera='Antenna Inspection', inspection='contact'),
        shot(view, '03_antenna_open_mode.png', camera='Antenna Inspection', inspection='elevated'),
        shot(view, '04_az_0.png', camera='Antenna Inspection', inspection='proof', antenna_azimuth_rad=0.0, antenna_elevation_rad=np.deg2rad(20), target_azimuth_rad=0.0, target_elevation_rad=np.deg2rad(20)),
        shot(view, '05_az_90.png', camera='Antenna Inspection', inspection='proof', antenna_azimuth_rad=np.deg2rad(90), antenna_elevation_rad=np.deg2rad(20), target_azimuth_rad=np.deg2rad(90), target_elevation_rad=np.deg2rad(20)),
        shot(view, '06_el_low.png', camera='Antenna Inspection', inspection='proof', antenna_azimuth_rad=np.deg2rad(40), antenna_elevation_rad=np.deg2rad(10), target_azimuth_rad=np.deg2rad(40), target_elevation_rad=np.deg2rad(10)),
        shot(view, '07_el_high.png', camera='Antenna Inspection', inspection='proof', antenna_azimuth_rad=np.deg2rad(40), antenna_elevation_rad=np.deg2rad(60), target_azimuth_rad=np.deg2rad(40), target_elevation_rad=np.deg2rad(60)),
        shot(view, '08_actual_simulation_frame.png', camera='Antenna Inspection', inspection='proof', note='ACTUAL SIMULATION FRAME',
             **{key: actual[key] for key in BASE}),
        shot(view, '09_combined_motion.png', camera='Engineering Overview',
             vessel_roll_rad=0.3, vessel_pitch_rad=0.1, vessel_yaw_rad=0.45,
             antenna_azimuth_rad=np.deg2rad(50), antenna_elevation_rad=np.deg2rad(35),
             target_azimuth_rad=np.deg2rad(50), target_elevation_rad=np.deg2rad(35)),
        shot(view, '10_identity_banner.png'),
    ]
    report = dict(mesh_ok=view.vessel_mesh_ok, groups=len(view.vessel_parts), shots=shots,
                  banner=view.bridge.value.get('identity_banner'))
    (OUT / 'capture_report.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps({
        'mesh_ok': report['mesh_ok'], 'groups': report['groups'],
        'actual_az_deg': float(np.rad2deg(actual['antenna_azimuth_rad'])),
        'actual_el_deg': float(np.rad2deg(actual['antenna_elevation_rad'])),
        'actual_t': float(actual['time_s']),
    }, indent=2))
    QTimer.singleShot(0, app.quit)
    app.exec()


if __name__ == '__main__':
    main()

"""OCEAN LIFE close-view evidence: abeam looks from the FOLLOW orbit (yaw 0 / 180 = beam directions in the
scene's orbit convention, steep pitch) plus the fish-on / fish-off difference mask for each view.
Usage: python -X utf8 examples/ocean_life_views.py OUT
"""
import json, os, sys, multiprocessing
from pathlib import Path
import numpy as np
from PySide6.QtWidgets import QApplication
sys.path.insert(0, str(Path(__file__).resolve().parent))
import pro_acceptance as pa  # noqa: E402
from motion_acceptance import pump  # noqa: E402
from motion_scenarios import project_for  # noqa: E402
from recovery_acceptance import set_view  # noqa: E402
from ocean_life_acceptance import fish_pixels  # noqa: E402


def main(out):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=False)
    os.environ['MARINESAT_SETTINGS_PATH'] = str(out/'settings.ini')
    app = QApplication.instance() or QApplication([])
    w = pa.make_window(out); pump(app, 2.); report = {}
    try:
        project = project_for('MODERATE_STRAIGHT'); project.display['ocean_life'] = 'NORMAL'
        w.install_project(project); w.tabs.setCurrentIndex(2); pump(app, .8)
        w.actions['Run'].trigger(); pump(app, 5.)
        life = w.viewport.life
        # nearest fish to the vessel and its bearing (orbit yaw convention: camera at x = d sin(yaw), z = d cos(yaw))
        r = np.linalg.norm(life.pos, axis=1); i = int(np.argmin(r)); p = life.pos[i]
        yaw = float(np.degrees(np.arctan2(p[0], p[1]))); report['nearest_fish'] = dict(distance_m=float(r[i]), yaw_deg=yaw, cls=str(life.cls[i]))
        for name, (pitch, d) in dict(a=(-50., 26.), b=(-35., 30.), c=(-60., 22.)).items():
            set_view(app, w, 'FOLLOW', yaw, pitch, d); pa.shot(w, out/f'view_{name}.png')
            report[f'fish_pixels_{name}'] = fish_pixels(w, out/f'view_{name}_mask.png')
        # beam views (both sides) at a steep pitch
        for name, y in dict(beam_0=0., beam_180=180.).items():
            set_view(app, w, 'FOLLOW', y, -45., 26.); pa.shot(w, out/f'{name}.png')
            report[f'fish_pixels_{name}'] = fish_pixels(w, out/f'{name}_mask.png')
    except Exception:
        import traceback; report['error'] = traceback.format_exc()
    finally:
        pa.close(app, w); (out/'views.json').write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    multiprocessing.freeze_support(); main(sys.argv[1])

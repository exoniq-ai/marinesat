"""OCEAN LIFE real-GUI acceptance: screenshots (wide / closer water / school / hull avoidance / rough sea /
OFF / NORMAL), numerical QA (submergence, hull clearance, zones) and FPS with ocean life OFF vs NORMAL.
Usage: python -X utf8 examples/ocean_life_acceptance.py OUT
"""
import json, os, sys, time, multiprocessing
from pathlib import Path

import numpy as np
from PySide6.QtWidgets import QApplication

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pro_acceptance as pa  # noqa: E402
from motion_acceptance import pump  # noqa: E402
from motion_scenarios import project_for  # noqa: E402
from recovery_acceptance import set_view, root  # noqa: E402


def run_with(app, w, scenario, level, seconds=6.):
    project = project_for(scenario); project.display['ocean_life'] = level
    w.install_project(project); w.tabs.setCurrentIndex(2); pump(app, .8)
    w.motion.conditions.life.setCurrentText(level); pump(app, .3)
    w.actions['Run'].trigger(); pump(app, seconds)


def qa(w):
    life = w.viewport.life
    if life is None:
        return dict(count=0)
    sea = getattr(w.viewport, 'ocean_sea', None)
    from marine_sat_sim.visualization.gpu_ocean import reference_surface_v2
    t = float(w.viewport.bridge.value.get('ocean_time', 0.) or 0.)
    surface = (lambda x, z: reference_surface_v2(x, z, t, sea)[0][:, 1]) if sea is not None else None
    row = w.viewport.last_component_row or {}
    return life.report((float(row.get('vessel_surge_m', 0.)), float(row.get('vessel_sway_m', 0.))), float(row.get('vessel_yaw_rad', 0.)), surface)


def fish_pixels(w, path):
    """Visibility evidence: the same view with the fish node shown and hidden (bridge flag only, ~one frame apart);
    the difference mask counts the pixels the fish actually change. Saves the mask next to the shot."""
    from PySide6.QtGui import QImage
    app = QApplication.instance(); v = w.viewport
    def grab(flag):
        v.bridge.value['ocean_life_suppressed'] = flag; v.bridge.changed.emit(); pump(app, .25)
        img = v.grabFramebuffer().convertToFormat(QImage.Format.Format_RGB888)
        ptr = img.constBits(); arr = np.frombuffer(ptr, np.uint8, img.sizeInBytes()).reshape(img.height(), img.bytesPerLine())[:, :img.width()*3].reshape(img.height(), img.width(), 3)
        return arr.astype(int)
    a = grab(False); b = grab(True); c = grab(False)
    # pixels that change when the fish node is hidden but NOT between two fish-visible frames the same time apart
    # (vessel / wave / HUD motion is removed from the evidence)
    mask = (np.abs(a - b).sum(2) > 36) & (np.abs(a - c).sum(2) <= 24)
    out = np.zeros_like(a, dtype=np.uint8); out[...] = (a//3).astype(np.uint8); out[mask] = [255, 200, 40]
    QImage(np.ascontiguousarray(out).data, out.shape[1], out.shape[0], out.shape[1]*3, QImage.Format.Format_RGB888).save(str(path))
    return int(mask.sum())


def main(out):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=False)
    os.environ['MARINESAT_SETTINGS_PATH'] = str(out/'settings.ini')
    app = QApplication.instance() or QApplication([])
    report = {}; path = out/'ocean_life.json'
    w = pa.make_window(out); pump(app, 2.)
    shots = out/'shots'; shots.mkdir()
    try:
        # MODERATE, NORMAL: wide, closer water, school, avoidance
        run_with(app, w, 'MODERATE_STRAIGHT', 'NORMAL')
        report['fish_count_frame'] = w.viewport.bridge.value.get('fish_count'); report['qa_moderate'] = qa(w)
        set_view(app, w, 'FOLLOW', 30, -28, 40); pa.shot(w, shots/'01_vessel_wide_fish.png')
        report['fish_pixels_wide'] = fish_pixels(w, shots/'01m_vessel_wide_fish_mask.png')
        set_view(app, w, 'FOLLOW', 90, -40, 22); pa.shot(w, shots/'01b_follow_abeam.png')   # near-zone fish abeam between camera and hull
        report['fish_pixels_abeam'] = fish_pixels(w, shots/'01bm_follow_abeam_mask.png')
        set_view(app, w, 'FOLLOW', -90, -40, 22); pa.shot(w, shots/'01c_follow_abeam_port.png')
        report['fish_pixels_abeam_port'] = fish_pixels(w, shots/'01cm_follow_abeam_port_mask.png')
        set_view(app, w, 'SEA LEVEL', -40, -34, 16); pa.shot(w, shots/'02_closer_water.png')
        # point at the nearest school: orbit toward its bearing
        life = w.viewport.life
        if life is not None and life.n:
            # nearest school to the vessel; camera orbits the vessel at bearing yaw (Qt: x = d sin yaw, z = d cos yaw)
            best = None
            for sid in np.unique(life.school[life.school >= 0]):
                idx = np.where(life.school == sid)[0]; c = life.pos[idx].mean(0); dist = float(np.linalg.norm(c))
                if best is None or dist < best[0]: best = (dist, c)
            dist, c = best
            yaw = float(np.degrees(np.arctan2(c[0], c[1])))
            # Put the school on the camera line of sight: camera at bearing yaw, pitch p, distance d from the vessel;
            # the LOS passes through the sea surface at horizontal offset d*(cos p - sin p) from the vessel.
            p = np.radians(15.); d = min(120., dist/(np.cos(p) - np.sin(p)))
            set_view(app, w, 'SEA LEVEL', yaw, -15, d); pa.shot(w, shots/'03_fish_school.png')
            report['fish_pixels_school'] = fish_pixels(w, shots/'03m_fish_school_mask.png')
            p = np.radians(25.); d = min(120., (dist + 2.)/(np.cos(p) - np.sin(p)))
            set_view(app, w, 'SEA LEVEL', yaw, -25, d); pa.shot(w, shots/'03b_fish_school_ahead.png')
            report['fish_pixels_school_ahead'] = fish_pixels(w, shots/'03bm_fish_school_ahead_mask.png')
            # Close inspection view: lower the orbit focus (panY) so the camera sits ~8 m above the sea, ~8 m
            # beside the school, looking 45 deg down (camera height h, focus depth F -> surface crossing at s).
            r = root(w); h, F = 8., 30.; R = dist*(h + F)/F; d = float(np.hypot(R, h + F)); pitch = -float(np.degrees(np.arctan2(h + F, R)))
            set_view(app, w, 'SEA LEVEL', yaw, pitch, d); r.setProperty('panY', -F); pump(app, .9); pa.shot(w, shots/'03c_fish_school_close.png')
            report['fish_pixels_school_close'] = fish_pixels(w, shots/'03cm_fish_school_close_mask.png')
            r.setProperty('orbitPitch', pitch + 10.); pump(app, .9); pa.shot(w, shots/'03d_fish_school_close_b.png')
            report['fish_pixels_school_close_b'] = fish_pixels(w, shots/'03dm_fish_school_close_b_mask.png')
            r.setProperty('panY', 0.); pump(app, .3)
            report['school_centre'] = [float(v) for v in c]; report['school_distance_m'] = dist
        set_view(app, w, 'SEA LEVEL', 110, -30, 14); pa.shot(w, shots/'04_hull_avoidance.png')
        w.viewport.grabFramebuffer().save(str(shots/'04b_hull_avoidance_b.png'))
        if w.controller.state in w.controller.ACTIVE: w.controller.stop(); pump(app, 2.)
        # ROUGH, NORMAL: fish + unchanged foam / waves
        run_with(app, w, 'ROUGH_STRAIGHT', 'NORMAL')
        report['qa_rough'] = qa(w)
        set_view(app, w, 'SEA LEVEL', -34, -14, 30); pa.shot(w, shots/'05_rough_sea_fish.png')
        set_view(app, w, 'SEA LEVEL', -20, -10, 13); pa.shot(w, shots/'05b_rough_close.png')
        set_view(app, w, 'SEA LEVEL'); pa.shot(w, shots/'05c_rough_sea_level.png')
        if w.controller.state in w.controller.ACTIVE: w.controller.stop(); pump(app, 2.)
        # OFF vs NORMAL, same view
        run_with(app, w, 'MODERATE_STRAIGHT', 'OFF'); report['fish_off'] = w.viewport.bridge.value.get('fish_count')
        set_view(app, w, 'FOLLOW', 30, -28, 40); pa.shot(w, shots/'06_ocean_life_off.png')
        if w.controller.state in w.controller.ACTIVE: w.controller.stop(); pump(app, 2.)
        run_with(app, w, 'MODERATE_STRAIGHT', 'NORMAL'); report['fish_normal'] = w.viewport.bridge.value.get('fish_count')
        set_view(app, w, 'FOLLOW', 30, -28, 40); pa.shot(w, shots/'07_ocean_life_normal.png')
        report['ready_static_fish'] = None
        if w.controller.state in w.controller.ACTIVE: w.controller.stop(); pump(app, 2.)
        # HIGHEST quick check
        run_with(app, w, 'HIGHEST_COURSE_CHANGE', 'NORMAL', 5.)
        set_view(app, w, 'SEA LEVEL'); pa.shot(w, shots/'08_highest_sea_level.png'); report['qa_highest'] = qa(w)
        if w.controller.state in w.controller.ACTIVE: w.controller.stop(); pump(app, 2.)
        # FPS: ocean life OFF vs NORMAL vs HIGH (ROUGH, FOLLOW, 12 s each)
        fps = {}
        for level in ('OFF', 'NORMAL', 'HIGH'):
            pa.LIVE.clear(); pa.LIVE.update({'ROUGH_STRAIGHT': 'FOLLOW'})
            sub = {}
            def patched(name, level=level):
                project = project_for(name); project.display['ocean_life'] = level; return project
            pa.project_for = patched                               # pa.live installs its own project copy
            pa.live(app, w, out/('fps_'+level), sub, 12.)
            fps[level] = dict(sub.get('scenarios', {}).get('ROUGH_STRAIGHT', {})); fps[level]['fish_count'] = w.viewport.bridge.value.get('fish_count')
        report['fps'] = fps
        # READY static preview also shows fish
        w.install_project(project_for('MODERATE_STRAIGHT')); pump(app, 1.5)
        report['ready_static_fish'] = w.viewport.bridge.value.get('fish_count')
    except Exception:
        import traceback; report['error'] = traceback.format_exc()
    finally:
        report['ui_errors'] = w.motion.feedback.errors
        pa.close(app, w)
        path.write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    multiprocessing.freeze_support()
    main(sys.argv[1])

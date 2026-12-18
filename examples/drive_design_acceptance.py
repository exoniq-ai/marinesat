"""DRIVE DESIGN real-GUI closed loop (actual mouse clicks on the panel buttons).

Usage: python -X utf8 examples/drive_design_acceptance.py OUT
A/B baseline 20 m/s FROM 225 / 315 (ANTENNA TRACKING, TRUE LOS + BORESIGHT) -> ANALYSE LAST RUN -> FIND SUITABLE
DRIVE -> design margin / pointing requirement -> APPLY DESIGN (explicit) -> installation close-up (G) -> C/D
candidate 225 / 315 -> E/F ROUGH + 15 / 20 m/s + COURSE CHANGE -> H torque-budget panel -> I BASELINE vs CANDIDATE
comparison + EXPORT -> save / reopen -> REVERT (rollback) -> FPS with the candidate.
"""
import json, math, os, sys, time, multiprocessing
from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pro_acceptance as pa  # noqa: E402
from motion_acceptance import pump  # noqa: E402
from motion_scenarios import project_for  # noqa: E402
from recovery_acceptance import set_view  # noqa: E402
from mechanical_wind_acceptance import _state, _apply  # noqa: E402


def click(app, widget, settle=.5):
    QTest.mouseClick(widget, Qt.MouseButton.LeftButton); pump(app, settle)


def run_to_end(app, w, seconds_max=40.):
    w.actions['Run'].trigger(); pump(app, 1.5); t0 = time.monotonic()
    while (w.controller.state in w.controller.ACTIVE or (w.controller.thread and w.controller.thread.is_alive())) and time.monotonic()-t0 < seconds_max:
        pump(app, .5)
    return _state(w)


def scenario(app, w, name, wind, from_deg, duration):
    p = project_for(name); p.duration_s = duration
    from marine_sat_sim.drive_design import apply as da
    record = da.active_record(w.project)
    if record:
        from copy import deepcopy
        p = w.drive_design._with_gearbox(p, record['gearbox']); da.apply_to_project(p, deepcopy(record))
    if w.project.display.get('pointing_requirement_deg'):
        p.display = dict(p.display, pointing_requirement_deg=w.project.display['pointing_requirement_deg'])
    w.install_project(p); w.tabs.setCurrentIndex(2); pump(app, .8)
    _apply(app, w, wind, from_deg, {}, 'x'); w.camera.setCurrentText('ANTENNA TRACKING'); pump(app, .6)


def main(out):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=False)
    os.environ['MARINESAT_SETTINGS_PATH'] = str(out/'settings.ini')
    app = QApplication.instance() or QApplication([])
    w = pa.make_window(out); pump(app, 2.); report = {}; panel = w.drive_design
    from marine_sat_sim.drive_design import apply as da
    from marine_sat_sim.components.catalog import assembly_for
    try:
        w.drive_dock.show(); w.drive_dock.raise_(); pump(app, .5)
        # A / B baseline
        scenario(app, w, 'MODERATE_STRAIGHT', 20., 225., 4.); report['A_baseline_225'] = run_to_end(app, w); pa.shot(w, out/'A_baseline_225.png')
        click(app, panel.analyse); report['A_budget'] = panel.budget.toPlainText()[:3000]
        scenario(app, w, 'MODERATE_STRAIGHT', 20., 315., 4.); report['B_baseline_315'] = run_to_end(app, w); pa.shot(w, out/'B_baseline_315.png')
        click(app, panel.analyse); report['B_budget'] = panel.budget.toPlainText()[:3000]
        pa.shot(w, out/'H_torque_budget_baseline.png', viewport=False)
        # FIND SUITABLE DRIVE (recommendation only)
        panel.margin.setCurrentIndex(1); click(app, panel.find, 1.)
        rows = [[panel.table.item(r, c).text() for c in range(panel.table.columnCount())] for r in range(panel.table.rowCount())]
        report['ranking_rows'] = len(rows); report['ranking_top'] = rows[:4] + [r for r in rows if r[0] == 'EL'][:4]
        report['after_find_record'] = da.active_record(w.project)          # must still be None: nothing auto-installed
        report['selection'] = dict(az=panel.az_motor.currentData(), el=panel.el_motor.currentData(), gearbox=panel.gearbox.currentData())
        pa.shot(w, out/'H_find_drive_panel.png', viewport=False)
        # pointing requirement (user-defined) and APPLY DESIGN (explicit)
        panel.requirement.setValue(2.0); pump(app, .3)
        click(app, panel.apply_button, 1.5)
        rec = da.active_record(w.project); report['applied'] = {k: rec.get(k) for k in ('az_motor', 'el_motor', 'gearbox', 'design_margin', 'label', 'status')} if rec else None
        report['gearbox_instance'] = assembly_for(w.project).instances['gearbox'].definition_id
        report['gearbox_ratio_override'] = w.project.experiment_overrides.get('gearbox.ratio')
        nodes = w.viewport.bridge.value.get('component_nodes', [])
        report['visual_nodes'] = {n['kind']: n.get('label') for n in nodes if n.get('kind') in ('az_motor', 'el_motor', 'gearbox')}
        from marine_sat_sim.visualization import attachments as at
        audit = at.attachment_report(nodes, getattr(w.viewport, 'attachment_cables', None))
        report['attachment_failed'] = [x for x in audit if not x['passed']]; report['attachment_checks'] = len(audit)
        w.viewport.bridge.value['radome_visible'] = False; w.viewport.bridge.changed.emit(); pump(app, .3)
        set_view(app, w, 'ANTENNA', 200, -18, 2.2); pa.shot(w, out/'G_az_motor_gearbox_installation.png')
        set_view(app, w, 'ANTENNA', 60, -12, 2.4); pa.shot(w, out/'G_el_motor_installation.png')
        # C / D candidate
        scenario(app, w, 'MODERATE_STRAIGHT', 20., 225., 4.); report['C_candidate_225'] = run_to_end(app, w); pa.shot(w, out/'C_candidate_225.png')
        click(app, panel.analyse); report['C_budget'] = panel.budget.toPlainText()[:3000]; pa.shot(w, out/'H_torque_budget_candidate.png', viewport=False)
        scenario(app, w, 'MODERATE_STRAIGHT', 20., 315., 4.); report['D_candidate_315'] = run_to_end(app, w); pa.shot(w, out/'D_candidate_315.png')
        # E / F ROUGH + course change
        scenario(app, w, 'ROUGH_COURSE_CHANGE', 15., 225., 8.); report['E_rough_15_course'] = run_to_end(app, w, 80.); pa.shot(w, out/'E_rough_15_course_change.png')
        scenario(app, w, 'ROUGH_COURSE_CHANGE', 20., 225., 8.); report['F_rough_20_course'] = run_to_end(app, w, 80.); pa.shot(w, out/'F_rough_20_course_change.png')
        click(app, panel.analyse); report['F_budget'] = panel.budget.toPlainText()[:3000]
        # I comparison (headless, same scenario) + export
        scenario(app, w, 'MODERATE_STRAIGHT', 20., 315., 4.)
        click(app, panel.compare_button, .5); t0 = time.monotonic()
        while panel.comparison is None and time.monotonic()-t0 < 180.:
            pump(app, .5)
        report['comparison_table'] = panel.comparison['table'] if panel.comparison else None
        pa.shot(w, out/'I_baseline_vs_candidate.png', viewport=False)
        folder = panel.export(); report['export_files'] = sorted(str(p.relative_to(folder)) for p in Path(folder).rglob('*') if p.is_file())
        # save / reopen
        from marine_sat_sim.application.project import save_project, load_project
        path = out/'design_project.json'; save_project(w.project, path)
        w.install_project(load_project(path), path); pump(app, 1.)
        rec2 = da.active_record(w.project)
        report['reopen'] = dict(record=rec2 and rec2['label'], gearbox=assembly_for(w.project).instances['gearbox'].definition_id, ratio=w.project.experiment_overrides.get('gearbox.ratio'),
                                requirement=w.project.display.get('pointing_requirement_deg'), panel_active=panel.active.text()[:120])
        # rollback
        click(app, panel.revert, 1.)
        report['reverted'] = dict(record=da.active_record(w.project), gearbox=assembly_for(w.project).instances['gearbox'].definition_id, ratio=w.project.experiment_overrides.get('gearbox.ratio'))
        # FPS with the candidate applied (ANTENNA TRACKING)
        panel.az_motor.setCurrentIndex(panel.az_motor.findData(report['selection']['az'])); panel.el_motor.setCurrentIndex(panel.el_motor.findData(report['selection']['el']))
        panel.gearbox.setCurrentIndex(panel.gearbox.findData(report['selection']['gearbox'])); click(app, panel.apply_button, 1.)
        pa.LIVE.clear(); pa.LIVE.update({'ROUGH_STRAIGHT': 'ANTENNA TRACKING'}); sub = {}
        original = pa.project_for
        def patched(name):
            p = original(name); p = w.drive_design._with_gearbox(p, da.active_record(w.project)['gearbox']); da.apply_to_project(p, dict(da.active_record(w.project))); return p
        pa.project_for = patched
        pa.live(app, w, out/'fps', sub, 10.); pa.project_for = original
        report['fps'] = {k: dict(all=round(v['frames_all']['average_fps'], 1), p95=round(v['frames_all']['p95'], 1), gaps=v.get('max_event_gap_s')) for k, v in sub.get('scenarios', {}).items()}
    except Exception:
        import traceback; report['error'] = traceback.format_exc()
    finally:
        report['ui_errors'] = w.motion.feedback.errors
        pa.close(app, w); (out/'drive_design.json').write_text(json.dumps(report, indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    multiprocessing.freeze_support(); main(sys.argv[1])

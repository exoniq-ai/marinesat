"""Real-GUI acceptance: semantic attachments + engineering audio for every installable variant.

Visible native Qt window; real picking, CHANGE, catalog card, CHECK COMPATIBILITY and
INSTALL dialogs; real installation animation; actual Qt scene transforms for anchor QA;
save / close / reopen per variant; live GEO run for servo/ambience/lock audio lifecycle.
File-dialog destinations are supplied by the harness. Presentation only.
Usage: python -X utf8 examples/modular_audio_acceptance.py OUT [--quick]
"""
import json, math, sys, time, multiprocessing
from pathlib import Path
import numpy as np
from PySide6.QtCore import Qt, QPoint, QTimer
from PySide6.QtQml import QQmlExpression
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QDialogButtonBox, QFileDialog, QMessageBox, QPushButton
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.gui.components import ReplacementDialog
from marine_sat_sim.components.catalog import assembly_for
from marine_sat_sim.application.project import load_project
from marine_sat_sim.engineering.importer import import_project
from marine_sat_sim.visualization import attachments as at
from marine_sat_sim.visualization.engineering_bench import hardware_rotation, QT, SCALE
from marine_sat_sim.visualization.service_sequence import ServiceSequence, STEP_ORDER
from marine_sat_sim.application.engineering_audio import LOOPS, ONE_SHOT

CATEGORY = {'az_motor': 'MOTOR', 'el_motor': 'MOTOR', 'gearbox': 'GEARBOX', 'encoder': 'ENCODER',
            'imu': 'IMU', 'current_sensor': 'CURRENT SENSOR'}
KEY_STEPS = ('CONNECTOR_DISCONNECT', 'FASTENERS_EXTRACT', 'OLD_COMPONENT_EXTRACT', 'NEW_COMPONENT_APPROACH',
             'COMPONENT_SEATING', 'FASTENERS_LOCK', 'CONNECTOR_RECONNECT', 'INSTALL_COMPLETE')
SERVICE_LOOPS = ('fastener_tool_run', 'fastener_tool_torque', 'component_slide')


def run(out, quick=False):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=False)
    app = QApplication.instance() or QApplication([]); app.setQuitOnLastWindowClosed(False)
    checks = {}; matrix = {}; journal = []; qt_pairs = []
    state = dict(window=MainWindow(out/'runs'))
    W = lambda: state['window']
    W().resize(1540, 960)

    def pump(seconds=.3):
        end = time.monotonic()+seconds; cycles = 0
        while time.monotonic() < end or cycles < 3:
            app.processEvents(); time.sleep(.01); cycles += 1
    def shot(name, widget=None):
        pump(.15); assert (widget or W()).grab().save(str(out/(name+'.png')))
    def check(name, value, detail=None):
        checks[name] = bool(value); print(name, bool(value), detail if detail is not None else '', flush=True)
        (out/'checks.json').write_text(json.dumps(checks, indent=2), encoding='utf-8')
        return bool(value)
    def expression(code):
        e = QQmlExpression(W().viewport.rootContext(), W().viewport.rootObject(), code)
        value = e.evaluate(); assert not e.hasError(), e.error().toString()
        value = value[0] if isinstance(value, tuple) else value
        return value.toVariant() if hasattr(value, 'toVariant') else value
    def vec(d): return np.array([d['x'], d['y'], d['z']], float)
    def flush_journal(label):
        entries = list(W().audio.journal); W().audio.journal.clear()
        for e in entries: e['label'] = label
        journal.extend(entries); return entries

    def qt_attachment_pairs(role, label):
        """Actual Qt: component's connector/fastener anchors vs lead plug and service bolts."""
        v = W().viewport; nodes = v.bridge.value['component_nodes']; result = []
        node = next(n for n in nodes if n['kind'] == role)
        R = hardware_rotation(role)
        if role in at.ROUTES:
            point, _ = at.anchors(role)['ELECTRICAL_CONNECTOR']
            mesh_local = R @ np.asarray(point, float)*SCALE/at.BASE_SIZE
            a = vec(expression(f'benchScene("{role}",{mesh_local[0]},{mesh_local[1]},{mesh_local[2]})'))
            tip = QT @ np.asarray(v.attachment_cables[role]['plug_tip'])*SCALE
            b = vec(expression(f'leadScene("{role}",{tip[0]},{tip[1]},{tip[2]})'))
            result.append(dict(label=label, pair=f'{role}.ELECTRICAL_CONNECTOR(Qt) <-> lead plug(Qt)', distance_m=float(np.linalg.norm(a-b))))
        for k, p in enumerate(at.anchors(role)['FASTENER_POINTS']):
            mesh_local = R @ np.asarray(p, float)*SCALE/at.BASE_SIZE
            a = vec(expression(f'benchScene("{role}",{mesh_local[0]},{mesh_local[1]},{mesh_local[2]})'))
            local = np.asarray(node['position']) + _rot(node['rotation']) @ np.asarray(node['fastener_offsets'][k])
            expected = vec(expression(f'vesselScene({local[0]},{local[1]},{local[2]})'))
            result.append(dict(label=label, pair=f'{role}.FASTENER_POINTS[{k}](Qt) <-> service fastener', distance_m=float(np.linalg.norm(a-expected))))
        qt_pairs.extend(result); return result

    def _rot(q):
        w, x, y, z = q
        return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                         [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

    def numerical(role, label):
        v = W().viewport
        report = at.attachment_report(v.bridge.value['component_nodes'], v.attachment_cables)
        failed = [c for c in report if not c['passed']]
        return report, failed

    def choose(role, candidate):
        w = W(); w.select_component(role); w.components_workspace.locate(); pump(.6)
        point = expression(f'componentPoint("{role}")')
        hit = expression(f'hitAt({round(point["x"])},{round(point["y"])})') == role
        QTest.mouseClick(w.viewport, Qt.MouseButton.LeftButton, pos=QPoint(round(point['x']), round(point['y']))); pump()
        QTest.mouseClick(w.inspector.findChild(QPushButton, 'change_component'), Qt.MouseButton.LeftButton); pump()
        w.integrated_catalog.search.clear(); cards = w.integrated_catalog.cards
        item = next(cards.item(n) for n in range(cards.count()) if cards.item(n).data(Qt.ItemDataRole.UserRole) == candidate)
        cards.scrollToItem(item); pump()
        QTest.mouseClick(cards.viewport(), Qt.MouseButton.LeftButton, pos=cards.visualItemRect(item).center()); pump()
        pane = w.integrated_catalog.comparison
        def dismiss():
            d = app.activeModalWidget()
            if isinstance(d, QMessageBox): d.accept()
        QTimer.singleShot(300, dismiss); pane.check.click(); pump(.5)
        return hit and w.components_workspace.candidate_id == candidate and pane.install.isEnabled()

    def install(role, candidate, index):
        w = W(); label = f'{role}:{candidate}'; row = matrix.setdefault(label, {})
        flush_journal('pre_'+label)
        row['picked_and_compatible'] = choose(role, candidate)
        def accept():
            d = app.activeModalWidget()
            if isinstance(d, ReplacementDialog):
                QTest.mouseClick(d.findChild(QDialogButtonBox).button(QDialogButtonBox.StandardButton.Ok), Qt.MouseButton.LeftButton)
        QTimer.singleShot(300, accept)
        old = import_project(w.project).physics_identity
        QTest.mouseClick(w.integrated_catalog.comparison.install, Qt.MouseButton.LeftButton); pump(.1)
        row['transaction_pending'] = w.installation.active and import_project(w.project).physics_identity == old
        steps = []; plug_errors = []; deadline = time.monotonic()+45
        while w.installation.active and time.monotonic() < deadline:
            frame = w.installation.sequence.frame(); step = frame['step']
            if step not in steps:
                steps.append(step)
                if index == 0 and step in KEY_STEPS:
                    shot(f'{role}_{candidate.split(".")[-1]}_{STEP_ORDER.index(step):02d}_{step.lower()}')
            cable = w.viewport.attachment_cables.get(role)
            if cable is not None and cable['state'] == 'CONNECTED':
                tip, _ = at.node_anchor(next(n for n in w.viewport.bridge.value['component_nodes'] if n['kind'] == role), 'ELECTRICAL_CONNECTOR')
                plug_errors.append(float(np.linalg.norm(np.asarray(cable['plug_tip'])-at.to_design(tip))))
            pump(.03)
        pump(.6)
        entries = flush_journal(label)
        row['all_installation_steps'] = [s for s in STEP_ORDER if s in steps] == list(STEP_ORDER) or len(steps) >= len(STEP_ORDER)-2
        row['steps_seen'] = steps
        a = assembly_for(w.project)
        row['installed'] = a.instances[role].definition_id == candidate
        node = next(n for n in w.viewport.bridge.value['component_nodes'] if n['instanceId'] == role)
        row['visual_identity'] = node['definitionId'] == candidate
        report, failed = numerical(role, label)
        row['numerical_pairs'] = len(report); row['numerical_failures'] = [f['pair'] for f in failed]
        groups = {'mount': 'MOUNT_INTERFACE', 'shaft': ('OUTPUT_SHAFT', 'SHAFT_INTERFACE', 'INPUT_SHAFT'), 'coupling': 'coupling',
                  'connector': 'ELECTRICAL_CONNECTOR', 'cable': 'cable', 'fasteners': 'FASTENER'}
        for key, token in groups.items():
            tokens = token if isinstance(token, tuple) else (token,)
            relevant = [c for c in report if c['pair'].startswith(role) and any(t in c['pair'] for t in tokens)]
            if key == 'coupling':
                relevant = [c for c in report if c['pair'].startswith(role) and any(t in c['pair'] for t in ('coupling', 'driven axis', 'reducer', 'bore'))]
            row[key] = 'PASS' if relevant and all(c['passed'] for c in relevant) else ('N/A' if not relevant else 'FAIL')
        row['support_bracket'] = 'PASS' if not [c for c in report if 'MOUNT_INTERFACE' in c['pair'] and not c['passed']] else 'FAIL'
        qt = qt_attachment_pairs(role, label)
        row['qt_max_anchor_distance_m'] = max([p['distance_m'] for p in qt] or [0.])
        row['qt_anchors'] = row['qt_max_anchor_distance_m'] <= 2e-5
        row['plug_tracked_while_connected_max'] = max(plug_errors or [0.])
        # Audio synchronization: recompute the sequence frame from the journal's own elapsed.
        names = [e['event'] for e in entries if e.get('role') == role]
        bolts = len(ServiceSequence(role).frame()['bolts'])
        row['audio_counts'] = {n: names.count(n) for n in ('CONNECTOR_UNLOCK', 'CONNECTOR_DISCONNECT', 'FASTENER_RELEASE',
            'FASTENER_INSERT', 'FASTENER_FINAL_CLICK', 'COMPONENT_SEATED', 'CONNECTOR_RECONNECT', 'FASTENER_ROTATING', 'FASTENER_STOP')}
        wired = int(role in at.ROUTES)
        expected = dict(CONNECTOR_UNLOCK=wired, CONNECTOR_DISCONNECT=wired, FASTENER_RELEASE=bolts, FASTENER_INSERT=bolts,
                        FASTENER_FINAL_CLICK=bolts, COMPONENT_SEATED=1, CONNECTOR_RECONNECT=wired)
        sync = []
        for e in entries:
            if e['event'] == 'FASTENER_FINAL_CLICK' and e.get('role') == role:
                f = ServiceSequence(role, e['elapsed']).frame(); sync.append(f['bolts'][e['index']]['turns'] == 0 and f['step'] == 'FASTENERS_LOCK')
            if e['event'] in ('CONNECTOR_UNLOCK', 'CONNECTOR_DISCONNECT') and e.get('role') == role:
                sync.append(e['step'] == e['event'])
            if e['event'] == 'COMPONENT_SEATED' and e.get('role') == role:
                sync.append(e['step'] == 'FASTENERS_INSERT')
            if e['event'] == 'CONNECTOR_RECONNECT' and e.get('role') == role:
                sync.append(e['step'] in ('CONNECTOR_RECONNECT', 'CABLE_ROUTE_UPDATE', 'INSTALL_COMPLETE'))
        played = [e['sound'] for e in entries if e['event'] == 'PLAY']
        row['audio_events'] = all(row['audio_counts'][k] == v for k, v in expected.items())
        row['audio_tool_loop_balanced'] = row['audio_counts']['FASTENER_ROTATING'] == row['audio_counts']['FASTENER_STOP']
        row['audio_sync'] = len(sync) >= bolts+1 and all(sync)
        row['audio_played'] = played.count('fastener_click') == bolts and played.count('connector_reconnect') == wired
        status = w.audio.status()
        row['audio_no_stale_service_loop'] = not any(l in status['playing'] for l in SERVICE_LOOPS) and all(status['levels'][l] == 0 for l in SERVICE_LOOPS)
        shot(f'{role}_{candidate.split(".")[-1]}_installed')
        # save / close / reopen
        save = out/f'{role}_{candidate.split(".")[-1]}.msatproj'; identity = import_project(w.project).physics_identity
        QFileDialog.getSaveFileName = lambda *a, **k: (str(save), '')
        w.save_dialog(save_as=True); saved = save.is_file() and not w.dirty
        w.close(); pump(.5); closed = not w.isVisible() and w.audio.closed
        state['window'] = MainWindow(out/'runs'); W().resize(1540, 960); W().show(); pump(.8)
        QFileDialog.getOpenFileName = lambda *a, **k: (str(save), '')
        W().actions['Open'].trigger(); pump(.8); W().tabs.setCurrentIndex(2); pump(.4)
        reloaded = import_project(W().project).physics_identity == identity and assembly_for(W().project).instances[role].definition_id == candidate
        W().viewport.set_option('radome_visible', False); W().viewport.refresh_service(); pump(.3)
        _, failed = numerical(role, label+'_reloaded')
        row['save_reload'] = saved and closed and reloaded and not failed
        row['PASS'] = all(row[k] for k in ('picked_and_compatible', 'transaction_pending', 'installed', 'visual_identity',
            'qt_anchors', 'audio_events', 'audio_sync', 'audio_played', 'audio_tool_loop_balanced', 'audio_no_stale_service_loop',
            'save_reload')) and not row['numerical_failures'] and row['plug_tracked_while_connected_max'] <= 1e-9
        check('variant_'+label, row['PASS'], {k: row[k] for k in ('mount', 'shaft', 'coupling', 'connector', 'cable', 'fasteners')})
        (out/'variant_matrix.json').write_text(json.dumps(matrix, indent=2), encoding='utf-8')

    try:
        w = W(); w.show(); w.raise_(); w.activateWindow(); pump(1.2); w.tabs.setCurrentIndex(2); pump(.4)
        status = w.audio.status()
        check('audio_backend_available', status['available'], status['error'])
        check('audio_bank_decoded', bool(status['ready']) and all(status['ready'].values()), [k for k, v in status['ready'].items() if not v])
        # Service / exploded presentation: leads parked in EXPLODED, mated in SERVICE.
        w.installation.mode.setCurrentText('SERVICE'); pump(.5); shot('00_service_all_connected')
        check('service_leads_mated', all(c['mated'] for c in w.viewport.attachment_cables.values()))
        w.installation.mode.setCurrentText('EXPLODED'); pump(.8); shot('00_exploded_leads_parked')
        check('exploded_leads_parked', all(c['state'] == 'PARKED' for c in w.viewport.attachment_cables.values()))
        w.installation.mode.setCurrentText('SERVICE'); pump(.4)
        # Transaction safety with audio: cancel mid-fastening leaves the old configuration and no loop.
        assembly = assembly_for(w.project)
        installed = {role: assembly.instances[role].definition_id for role in CATEGORY}
        before = import_project(w.project).physics_identity
        candidate = next(d for d in assembly.definitions.values() if d.category == 'MOTOR' and d.id != installed['az_motor'])
        w.select_component('az_motor'); w.components_workspace.commit_replacement(candidate, 'Cancel acceptance', False)
        deadline = time.monotonic()+5
        while w.installation.sequence.frame()['step'] != 'FASTENERS_UNLOCK' and time.monotonic() < deadline: pump(.03)
        pump(.1); tool = any(l in w.audio.status()['playing'] for l in SERVICE_LOOPS)
        w.installation.buttons['Cancel / Rollback'].click(); pump(.4)
        cables = w.viewport.attachment_cables
        check('cancel_old_configuration_authoritative', import_project(w.project).physics_identity == before)
        check('cancel_cable_remated_to_old', cables['az_motor']['mated'] and cables['az_motor']['state'] == 'CONNECTED')
        check('cancel_tool_loop_was_live_then_stopped', tool and not any(l in w.audio.status()['playing'] for l in SERVICE_LOOPS))
        flush_journal('cancel')
        plan = []
        for role, category in CATEGORY.items():
            ids = [d.id for d in assembly.definitions.values() if d.category == category]
            others = [i for i in ids if i != installed[role]]
            plan += [(role, c, k) for k, c in enumerate(others + [installed[role]])]
        if quick:
            plan = [p for p in plan if p[2] == 0]
        for role, candidate, index in plan:
            install(role, candidate, index)
        check('all_variants_pass', all(r['PASS'] for r in matrix.values()))
        # Live GEO run: servo + ambience + geometric lock cues + lifecycle.
        w = W(); project = load_project('outputs/geo_tracking/turksat5b.msatproj'); project.duration_s = 20.
        w.install_project(project); w.tabs.setCurrentIndex(2); w.camera.setCurrentText('TRACKING'); w.change_display('radome_visible', False)
        w.speed.setCurrentText('1x'); flush_journal('pre_live')
        lifecycle = {}
        def playing(): return set(w.audio.status()['playing'])
        for run_index in (1, 2):
            started = time.monotonic(); w.actions['Run'].trigger(); deadline = started+300
            while not w.controller.bus.all_rows() and time.monotonic() < deadline: pump(.1)
            pump(2.5); p = playing(); lifecycle[f'run{run_index}_running'] = sorted(p)
            check(f'run{run_index}_ambience_on_run', {'ambience_water', 'ambience_machinery'} <= p)
            check(f'run{run_index}_no_duplicate_effects', len(w.audio.effects) == len(set(w.audio.effects)) == 19)
            w.pause(); pump(1.2); p = playing(); lifecycle[f'run{run_index}_paused'] = sorted(p)
            check(f'run{run_index}_pause_loops_fade_out', not (p & set(LOOPS)))
            w.resume(); pump(2.0); p = playing(); lifecycle[f'run{run_index}_resumed'] = sorted(p)
            check(f'run{run_index}_resume_restores_state', 'ambience_water' in p)
            if run_index == 1:
                while w.controller.state in w.controller.ACTIVE and time.monotonic() < deadline: pump(.2)
                lifecycle['live_wall_seconds_incl_pause'] = time.monotonic()-started
                check('run1_completed', w.controller.state == 'COMPLETED')
                pump(2.0); p = playing(); lifecycle['run1_completed'] = sorted(p)
                check('run1_completed_loops_stopped', not (p & set(LOOPS)))
            else:
                w.stop(); pump(2.0); p = playing(); lifecycle['run2_stopped'] = sorted(p)
                check('run2_stop_loops_stopped', not (p & set(LOOPS)))
            w.reset(); pump(.5); p = playing(); lifecycle[f'run{run_index}_reset'] = sorted(p)
            check(f'run{run_index}_reset_no_stale_audio', not p)
        entries = flush_journal('live')
        servo = [e for e in entries if e['event'] in ('AZ_MOVING', 'AZ_STOPPED', 'EL_MOVING', 'EL_STOPPED')]
        starts = [e for e in entries if e['event'] == 'LOOP_START']
        lock = [e for e in entries if e['event'] in ('GEOMETRIC_LOCK_ENTER', 'GEOMETRIC_LOCK_LOST')]
        check('servo_audio_from_recorded_motion', any(e['event'] == 'AZ_MOVING' for e in servo) and any(s['sound'].startswith('servo_az') for s in starts))
        check('el_servo_audio_from_recorded_motion', any(e['event'] == 'EL_MOVING' for e in servo) and any(s['sound'].startswith('servo_el') for s in starts))
        check('geometric_lock_cues_edges_only', bool(lock) and all(a['event'] != b['event'] for a, b in zip(lock, lock[1:])))
        lifecycle['lock_cues'] = lock; lifecycle['servo_edges'] = len(servo)
        (out/'audio_lifecycle.json').write_text(json.dumps(lifecycle, indent=2, default=str), encoding='utf-8')
    finally:
        w = W()
        if w.controller.thread and w.controller.thread.is_alive(): w.controller.stop(); pump(1)
        w.dirty = False; w.close(); pump(.5)
        check('app_close_audio_shutdown', w.audio.closed and not any(e.isPlaying() for e in w.audio.effects.values()))
        flush_journal('close')
        (out/'audio_journal.json').write_text(json.dumps(journal, indent=1, default=str), encoding='utf-8')
        (out/'qt_anchor_pairs.json').write_text(json.dumps(qt_pairs, indent=1), encoding='utf-8')
        (out/'acceptance.json').write_text(json.dumps(dict(checks=checks, variants=matrix,
            passed=sum(checks.values()), total=len(checks)), indent=2, default=str), encoding='utf-8')


if __name__ == '__main__':
    multiprocessing.freeze_support(); run(sys.argv[1], '--quick' in sys.argv)

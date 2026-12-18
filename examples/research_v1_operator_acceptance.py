"""One real MainWindow session for the Research V1 release gate.

Menu actions and MainWindow methods are the operator path. File dialogs are
answered with the paths a user would select. The solver is not called from here.
"""
import json
import os
import time
from pathlib import Path
from multiprocessing.context import SpawnProcess
from PySide6.QtCore import QPoint, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QDialog, QFileDialog, QMessageBox
from marine_sat_sim.engineering.importer import import_project
from marine_sat_sim.gui.components import ReplacementDialog
from marine_sat_sim.gui.main import MainWindow

OUT = Path('outputs/research_v1_final/operator_acceptance')
SAVE = OUT / 'accepted.msatproj'
BASELINE = Path('outputs/professional_migration/r4/runs/RUN-20261001-083533-134023c5')
COUNTS = {'process_start': 0}
_ORIGINAL_START = SpawnProcess.start


def _counted_start(self, *args, **kwargs):
    COUNTS['process_start'] += 1
    return _ORIGINAL_START(self, *args, **kwargs)


def pump(seconds=0.3):
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        QApplication.processEvents()
        time.sleep(0.01)


def shot(window, name):
    image = window.grab()
    path = OUT / name
    image.save(str(path))
    return str(path)


def orbit(window):
    root = window.viewport.rootObject()
    if root is None:
        return None
    return {
        'yaw': root.property('orbitYaw'),
        'pitch': root.property('orbitPitch'),
        'distance': root.property('distance'),
    }


def drag(widget):
    start = QPoint(max(80, widget.width() // 3), max(80, widget.height() // 2))
    end = QPoint(start.x() + 140, start.y() + 30)
    QTest.mousePress(widget, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, start)
    QTest.mouseMove(widget, end)
    QTest.mouseRelease(widget, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, end)
    QApplication.processEvents()


def wait_mesh(window, seconds=90):
    end = time.perf_counter() + seconds
    while time.perf_counter() < end and not window.viewport.vessel_mesh_ok:
        QApplication.processEvents()
        time.sleep(0.05)
    return bool(window.viewport.vessel_mesh_ok)


def wait_run(window, seconds=180):
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        QApplication.processEvents()
        if window.controller.state not in window.controller.ACTIVE:
            return window.controller.state
        time.sleep(0.02)
    return window.controller.state


def menu_action(window, text_part):
    for action in window.export_menu.actions():
        if text_part in action.text():
            return action
    for action in window.file_menu.actions():
        if text_part in action.text():
            return action
    raise KeyError(text_part)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    SpawnProcess.start = _counted_start
    app = QApplication.instance() or QApplication([])
    QMessageBox.information = staticmethod(lambda *_a, **_k: QMessageBox.StandardButton.Ok)
    QMessageBox.warning = staticmethod(lambda *_a, **_k: QMessageBox.StandardButton.Ok)
    QMessageBox.question = staticmethod(lambda *_a, **_k: QMessageBox.StandardButton.Discard)
    print('start', flush=True)
    window = MainWindow(OUT / 'runs')
    window.resize(1600, 900)
    window.show()
    pump(0.5)
    status = window.visual_status.text()
    evidence = {
        'launch_command': r'.\.venv\Scripts\python.exe -m marine_sat_sim.gui.main',
        'status_text': status,
        'unreal_in_status': 'UNREAL ENGINEERING' in status,
        'startup_shot': shot(window, '01_startup.png'),
    }
    before = import_project(window.project)
    from marine_sat_sim.components.service import assembly_for
    workspace = window.components_workspace
    workspace.select('az_motor')
    old_id = assembly_for(window.project).instances['az_motor'].definition_id
    workspace.choose_candidate('generic.motor.higher_k')
    pump(0.2)

    def accept_dialog(self):
        self.accept()
        return QDialog.DialogCode.Accepted

    ReplacementDialog.exec = accept_dialog
    workspace.replace_selected()
    pump(0.4)
    after = import_project(window.project)
    new_id = assembly_for(window.project).instances['az_motor'].definition_id
    window.refresh_validation()
    evidence.update({
        'old_component_id': old_id,
        'new_component_id': new_id,
        'old_scientific_fingerprint': before.scientific_fingerprint,
        'new_scientific_fingerprint': after.scientific_fingerprint,
        'configuration_hash': after.configuration_hash,
        'fingerprint_changed': before.scientific_fingerprint != after.scientific_fingerprint,
        'validation_shot': shot(window, '02_validation.png'),
    })
    window.tabs.setCurrentIndex(1)
    evidence['model_builder_shot'] = shot(window, '03_model_builder.png')
    window.speed.setCurrentText('MAX')
    window.duration.setText('0.4')
    window.set_duration()
    compiled = import_project(window.project)
    evidence['fingerprint_compiled_for_run'] = compiled.scientific_fingerprint
    starts_before_run = COUNTS['process_start']
    window.actions['Run'].trigger()
    state = wait_run(window)
    pump(0.6)
    print('run', state, COUNTS['process_start'], flush=True)
    evidence['run_state'] = state
    evidence['physics_process_starts_for_run'] = COUNTS['process_start'] - starts_before_run
    folder = window.controller.run_folder
    evidence['run_id'] = None if folder is None else folder.name
    evidence['results_csv'] = bool(folder and (folder / 'results.csv').is_file())
    evidence['metadata'] = bool(folder and (folder / 'metadata.json').is_file())
    wait_mesh(window)
    window.tabs.setCurrentIndex(2)
    pump(0.4)
    before_orbit = orbit(window)
    drag(window.viewport)
    after_orbit = orbit(window)
    window.camera.setCurrentText('FOLLOW')
    pump(0.15)
    window.camera.setCurrentText('ANTENNA')
    pump(0.15)
    window.camera.setCurrentText('FREE')
    pump(0.15)
    window.camera.setCurrentText('ENGINEERING')
    pump(0.2)
    evidence['watch_shot'] = shot(window, '04_watch.png')
    evidence['orbit_before'] = before_orbit
    evidence['orbit_after'] = after_orbit
    evidence['not_matched_in_hud'] = 'NOT MATCHED' in str(window.viewport.bridge.value.get('hud_text', ''))
    window.tabs.setCurrentIndex(3)
    pump(0.4)
    evidence['results_shot'] = shot(window, '05_results.png')
    evidence['metrics_text'] = window.analysis.metrics.text()
    starts = COUNTS['process_start']
    menu_action(window, 'Engineering report').trigger()
    pump(0.2)
    evidence['report_solver_invocations'] = COUNTS['process_start'] - starts
    report_path = None if folder is None else folder / 'report.md'
    evidence['report_path'] = None if report_path is None else str(report_path)
    evidence['report_exists'] = bool(report_path and report_path.is_file())
    evidence['report_text_has_limits'] = bool(report_path and report_path.is_file() and 'NOT MATCHED' in report_path.read_text(encoding='utf-8'))
    picks = {'n': 0}

    def pick_directory(*_args, **_kwargs):
        picks['n'] += 1
        return str(BASELINE if picks['n'] == 1 else folder)

    QFileDialog.getExistingDirectory = pick_directory
    starts = COUNTS['process_start']
    menu_action(window, 'Compare two stored runs').trigger()
    pump(0.3)
    evidence['compare_solver_invocations'] = COUNTS['process_start'] - starts
    evidence['compare_dialog_selections'] = picks['n']
    evidence['compare_shot'] = shot(window, '06_compare.png')
    QFileDialog.getSaveFileName = lambda *_a, **_k: (str(SAVE), 'MarineSat (*.msatproj)')
    window.actions['Save'].trigger()
    pump(0.3)
    evidence['saved'] = SAVE.is_file()
    saved = import_project(window.project)
    saved_hash = saved.configuration_hash
    evidence['fingerprint_before_save'] = saved.scientific_fingerprint
    evidence['configuration_hash_before_save'] = saved_hash
    evidence['saved_configuration_hash'] = saved_hash
    evidence['close_shot'] = shot(window, '07_before_close.png')
    (OUT / 'session_before_close.json').write_text(json.dumps(evidence, indent=2), encoding='utf-8')
    window.timer.stop()
    window.close()
    pump(0.5)
    window2 = MainWindow(OUT / 'runs')
    window2.resize(1400, 800)
    window2.show()
    pump(0.4)
    QFileDialog.getOpenFileName = lambda *_a, **_k: (str(SAVE), '')
    window2.actions['Open'].trigger()
    pump(0.5)
    reloaded = import_project(window2.project)
    evidence['fingerprint_after_reload'] = reloaded.scientific_fingerprint
    evidence['configuration_hash_after_reload'] = reloaded.configuration_hash
    evidence['reloaded_configuration_hash'] = reloaded.configuration_hash
    evidence['reloaded_fingerprint'] = reloaded.scientific_fingerprint
    evidence['save_reload_fingerprint_match'] = reloaded.scientific_fingerprint == saved.scientific_fingerprint
    evidence['save_reload_configuration_hash_match'] = reloaded.configuration_hash == saved_hash
    evidence['hash_matches_saved'] = evidence['save_reload_configuration_hash_match']
    evidence['fingerprint_matches'] = evidence['save_reload_fingerprint_match']
    evidence['relaunch_shot'] = shot(window2, '08_relaunch.png')
    csv_path = folder / 'results.csv'
    QFileDialog.getOpenFileName = lambda *_a, **_k: (str(csv_path), '')
    starts = COUNTS['process_start']
    for action in window2.file_menu.actions():
        if 'Replay' in action.text():
            action.trigger()
            break
    pump(0.5)
    evidence['replay_solver_invocations'] = COUNTS['process_start'] - starts
    evidence['replay_loaded'] = window2.replay is not None
    if window2.replay is not None:
        evidence['replay_samples'] = len(window2.replay.rows)
        evidence['replay_run_note'] = window2.replay.metadata.get('run_id')
        evidence['replay_fingerprint'] = window2.replay.metadata.get('scientific_fingerprint')
        evidence['run_fingerprint'] = None if folder is None else json.loads((folder / 'metadata.json').read_text(encoding='utf-8')).get('scientific_fingerprint')
        evidence['run_replay_fingerprint_match'] = evidence['replay_fingerprint'] == evidence['run_fingerprint']
        window2.actions['Pause'].trigger()
        pump(0.1)
        window2.slider.setValue(4000)
        window2.seek_replay(4000)
        window2.actions['Resume'].trigger()
        pump(0.2)
        drag(window2.viewport)
        window2.camera.setCurrentText('FOLLOW')
        window2.camera.setCurrentText('ANTENNA')
        window2.camera.setCurrentText('FREE')
        pump(0.2)
    evidence['replay_shot'] = shot(window2, '09_replay.png')
    window2.tabs.setCurrentIndex(3)
    pump(0.2)
    evidence['results_after_replay_shot'] = shot(window2, '10_results_after_replay.png')
    evidence['final_process_starts'] = COUNTS['process_start']
    evidence['report_excerpt'] = report_path.read_text(encoding='utf-8')[:900] if report_path and report_path.is_file() else ''
    (OUT / 'acceptance.json').write_text(json.dumps(evidence, indent=2), encoding='utf-8')
    print(json.dumps({k: evidence[k] for k in (
        'run_state', 'run_id', 'new_component_id', 'fingerprint_changed',
        'report_exists', 'report_solver_invocations', 'compare_solver_invocations',
        'replay_solver_invocations', 'save_reload_fingerprint_match',
        'save_reload_configuration_hash_match', 'run_replay_fingerprint_match',
        'fingerprint_before_save', 'fingerprint_after_reload', 'run_fingerprint', 'replay_fingerprint',
        'replay_loaded', 'unreal_in_status', 'physics_process_starts_for_run',
    )}, indent=2), flush=True)
    os._exit(0)


if __name__ == '__main__':
    main()

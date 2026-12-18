"""Visible Qt lifecycle acceptance using real workers and deterministic file paths."""
import json
import sys
import time
import multiprocessing
from pathlib import Path
from unittest.mock import patch
from PySide6.QtCore import Qt, QTimer, QUrl
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QFileDialog, QMessageBox, QDialogButtonBox
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.gui.components import ReplacementDialog
from marine_sat_sim.application.project import new_project, save_project
from marine_sat_sim.components.catalog import generic_catalog, assembly_for
from marine_sat_sim.gui.errors import log_path
from marine_sat_sim.experiments.models import ExperimentDefinition, ScenarioDefinition
from marine_sat_sim.experiments.store import Store


def run(destination):
    out=Path(destination).resolve();out.mkdir(parents=True,exist_ok=False)
    app=QApplication.instance() or QApplication([]);app.setQuitOnLastWindowClosed(False)
    window=MainWindow(out/'runs');window.resize(1500,950);window.show()
    checks={};starts=[]
    original_start=multiprocessing.process.BaseProcess.start
    def process_start(process):
        starts.append(process.name);return original_start(process)
    def pump(seconds=.15):
        end=time.monotonic()+seconds
        while time.monotonic()<end:app.processEvents();time.sleep(.01)
    def wait(predicate,timeout=90):
        end=time.monotonic()+timeout
        while not predicate() and time.monotonic()<end:pump(.1)
        assert predicate(),'Timed out'
        pump()
    def check(name,value):
        checks[name]=bool(value);print(name,value,flush=True)
        (out/'checks.json').write_text(json.dumps(checks,indent=2),encoding='utf-8')
        assert value,name
    def dismiss():
        for widget in app.topLevelWidgets():
            if isinstance(widget,QMessageBox):widget.accept()
        pump()
    def answer(button):
        def click():
            dialog=app.activeModalWidget()
            assert isinstance(dialog,QMessageBox),str(dialog)
            QTest.mouseClick(dialog.button(button),Qt.MouseButton.LeftButton)
        QTimer.singleShot(150,click)
    def action(name):
        window.actions[name].trigger();pump()
    def finish():
        wait(lambda:not(window.controller.thread and window.controller.thread.is_alive()))
    def save(path):
        with patch.object(QFileDialog,'getSaveFileName',return_value=(str(path),'')):
            window.save_dialog(True)
    try:
        with patch.object(multiprocessing.process.BaseProcess,'start',process_start):
            pump(1)
            check('startup',window.isVisible() and window.viewport.rootObject() is not None)
            action('New');check('new_dirty',window.dirty)
            project=out/'saved.msatproj';save(project)
            check('save_as',project.is_file() and not window.dirty)
            with patch.object(QFileDialog,'getOpenFileName',return_value=(str(project),'')):action('Open')
            check('open',window.project_path==project and not window.dirty)
            window.mark_dirty();answer(QMessageBox.StandardButton.Cancel);window.close();pump()
            check('unsaved_close_cancel',window.isVisible() and window.dirty and window.timer.isActive())
            answer(QMessageBox.StandardButton.Cancel);action('New')
            check('unsaved_new_cancel',window.project_path==project and window.dirty)
            answer(QMessageBox.StandardButton.Discard);action('New')
            check('unsaved_new_discard',window.project_path is None and window.dirty)
            save(project)
            blocker=out/'blocker';blocker.write_text('file')
            window.mark_dirty();save(blocker/'no.msatproj')
            check('save_failure_retains_dirty',window.dirty and window.project_path==project)
            dismiss();save(project)
            malformed=out/'corrupt.msatproj';malformed.write_text('{broken')
            old=window.project
            with patch.object(QFileDialog,'getOpenFileName',return_value=(str(malformed),'')):action('Open')
            check('corrupt_open_preserves_project',window.project is old)
            dismiss()
            window.duration.setText('not a number');window.set_duration()
            check('invalid_duration_rejected',window.project.duration_s==old.duration_s)
            dismiss()
            window.duration.setText('2');window.set_duration();window.speed.setCurrentText('0.25x')
            action('Run');check('run',window.controller.state=='RUNNING')
            wait(lambda:window.controller.bus.view()[1]>0)
            count=len(starts);window.safe(window.run)
            check('repeated_run_blocked',len(starts)==count and window.controller.state=='RUNNING')
            dismiss();window.safe(lambda:window.components_workspace.writable())
            check('running_component_guard',window.locked and not window.duration.isEnabled()
                and not window.integrated_catalog.comparison.install.isEnabled())
            dismiss();action('Pause')
            check('pause',window.controller.state=='PAUSED' and not window.actions['Run'].isEnabled())
            pump(.3);paused_count=window.controller.bus.view()[1];pump(.3)
            check('pause_freezes_samples',window.controller.bus.view()[1]==paused_count)
            check('pause_hud',window.viewport.bridge.value['mode']=='PAUSED' and 'PAUSED' in window.viewport.bridge.value['hud_text'])
            window.grab().save(str(out/'paused.png'))
            window.safe(window.new);dismiss()
            check('paused_project_guard',window.project is old)
            action('Resume');check('resume',window.controller.state=='RUNNING')
            action('Stop');finish();check('stop',window.controller.state=='STOPPED')
            action('Reset');check('reset',window.controller.state=='READY' and not window.locked)
            assembly=assembly_for(window.project);instance=assembly.instances['az_motor']
            dialog=ReplacementDialog(assembly.definitions[instance.definition_id],
                generic_catalog().definitions['generic.gearbox.12'],assembly.slots[instance.slot_id],window)
            dialog.show();pump()
            check('incompatible_component',dialog.result.state=='INCOMPATIBLE' and
                not dialog.findChild(QDialogButtonBox).button(QDialogButtonBox.StandardButton.Ok).isEnabled())
            dialog.close()
            bad=window.project.model_copy(deep=True);bad.graph.connections.pop()
            window.project=bad;before=len(starts);QTimer.singleShot(300,dismiss)
            action('Run');check('invalid_configuration_no_solver',len(starts)==before and window.controller.state=='READY')
            dismiss();window.project=old
            bad=window.project.model_copy(deep=True);assembly=assembly_for(bad)
            bad.engineering=assembly
            definition=assembly.definitions[assembly.instances['az_motor'].definition_id]
            definition.parameter_set.parameters=[p for p in definition.parameter_set.parameters if p.key!='Kt']
            window.project=bad;before=len(starts);QTimer.singleShot(300,dismiss)
            action('Run');check('missing_component_data_no_solver',len(starts)==before and window.controller.state=='READY')
            dismiss();window.project=old
            window.controller.output_root=blocker
            window.duration.setText('.04');window.set_duration();window.speed.setCurrentText('MAX')
            action('Run');finish();check('simulation_failure',window.controller.state=='ERROR')
            dismiss();action('Reset');window.controller.output_root=out/'runs'
            action('Run');finish();check('simulation_recovery',window.controller.state=='COMPLETED')
            folder=window.controller.run_folder;action('Reset')
            before=len(starts);window.load_replay(folder/'results.csv');pump()
            check('replay_no_solver',len(starts)==before and window.replay is not None)
            action('Pause');action('Resume');action('Stop')
            with patch.object(QFileDialog,'getSaveFileName',return_value=(str(out/'export.csv'),'')):window.export('csv')
            check('export_no_solver',(out/'export.csv').is_file() and len(starts)==before)
            action('Reset')
            QTimer.singleShot(250,dismiss)
            with patch.object(QFileDialog,'getExistingDirectory',return_value=str(folder)):
                window.compare_stored_runs()
            pump();check('compare_no_solver',len(starts)==before)
            for widget in app.topLevelWidgets():
                if widget is not window and widget.isVisible():widget.close()
            store=Store.create(out/'experiments',ExperimentDefinition(scenarios=[ScenarioDefinition(duration_s=.04)]))
            record=store.records()[0];payload=store.record_path(record.run_id).parent/'payload'
            payload.write_text('deliberate I/O failure')
            window.experiments.install(store);window.experiments.start_batch()
            wait(lambda:not window.experiments.active);window.experiments.poll()
            check('experiment_failure',store.get(record.run_id).status=='FAILED')
            dismiss();payload.unlink()
            retried=store.retry(record.run_id);window.experiments.start_batch()
            wait(lambda:not window.experiments.active);window.experiments.poll()
            check('experiment_recovery',store.get(retried.run_id).status=='COMPLETED' and store.get(record.run_id).status=='FAILED')
            # A paused queue can be cancelled without changing completed records.
            original_bytes=store.record_path(retried.run_id).read_bytes()
            cancelled=store.retry(record.run_id);window.experiments.runner.pause()
            window.experiments.start_batch();window.experiments.cancel(True)
            wait(lambda:not window.experiments.active);window.experiments.poll()
            check('experiment_cancel_preserves_completed',store.record_path(retried.run_id).read_bytes()==original_bytes
                and store.get(cancelled.run_id).status=='CANCELLED')
            dismiss()
            with patch.object(QFileDialog,'getExistingDirectory',return_value=str(out)):
                window.experiments.export()
            wait(lambda:not window.experiments.export_thread.is_alive());window.experiments.poll()
            check('experiment_export',any(out.glob('export-*')))
            def unexpected():raise RuntimeError('WP2 deliberate unexpected exception')
            window.safe(unexpected);pump()
            check('unexpected_exception_visible','WHAT HAPPENED' in window.last_error_dialog.text() and window.isVisible())
            window.last_error_dialog.grab().save(str(out/'error.png'));dismiss()
            with patch('marine_sat_sim.gui.main.QDesktopServices.openUrl',return_value=True) as opened:
                window.open_log();check('open_log',opened.called and log_path().is_file())
            window.viewport.setSource(QUrl.fromLocalFile(str(out/'missing.qml')));window.check_renderer();pump()
            check('qml_failure_visible','3D view' in window.last_error_dialog.text())
            dismiss();window.retry_renderer();pump()
            check('qml_recovery',window.viewport.rootObject() is not None)
            missing=new_project();missing.experiment_references=['missing/experiment.json']
            missing_path=out/'missing-ref.msatproj';save_project(missing,missing_path)
            window.install_project(missing,missing_path);pump()
            check('missing_resource_visible',window.project is missing and 'missing experiment' in window.last_error_dialog.text())
            dismiss();window.mark_dirty()
            closing_store=Store.create(out/'closing-experiments',ExperimentDefinition(scenarios=[ScenarioDefinition(duration_s=2.)]))
            window.experiments.install(closing_store);window.experiments.start_batch()
            answer(QMessageBox.StandardButton.Save);window.close();pump()
            wait(lambda:not window.isVisible())
            check('unsaved_close_save',not window.isVisible() and not window.dirty)
            check('batch_close_cleanup',not window.experiments.active and window.experiments.runner.controller is None)
            window=MainWindow(out/'reopened-runs');window.show();pump(1)
            window.install_project(new_project());pump()
            check('normal_reopen',window.isVisible() and window.controller.state=='READY')
            window.grab().save(str(out/'reopened.png'))
            window.duration.setText('2');window.set_duration();window.speed.setCurrentText('0.25x')
            action('Run');window.mark_dirty();answer(QMessageBox.StandardButton.Cancel)
            window.close();pump()
            check('active_close_cancel_preserves_run',window.isVisible() and window.controller.state=='RUNNING')
            window.dirty=False;window.close();wait(lambda:not window.isVisible())
            check('active_close_cleanup',not window.controller.thread.is_alive())
            check('normal_close',not window.isVisible())
            window=MainWindow(out/'export-close-runs');window.show();pump()
            window.experiments.install(store)
            import threading
            import marine_sat_sim.gui.experiments as experiment_gui
            release=threading.Event();original_export=experiment_gui.export_experiment
            def slow_export(*args):
                assert release.wait(10)
                return original_export(*args)
            with patch.object(experiment_gui,'export_experiment',slow_export),patch.object(QFileDialog,'getExistingDirectory',return_value=str(out)):
                window.experiments.export();window.dirty=False;window.close();pump()
                check('close_waits_for_export',window.isVisible() and not window.isEnabled())
                release.set();wait(lambda:not window.isVisible())
                check('export_close_cleanup',not window.experiments.export_thread.is_alive() and not getattr(window.experiments,'export_error',None))
            check('no_child_processes',not multiprocessing.active_children())
        (out/'acceptance.json').write_text(json.dumps(dict(checks=checks,process_starts=starts,
            scope='Visible Qt; actual dialogs and real worker processes; file destinations supplied; I/O fault injection only'),indent=2),encoding='utf-8')
    finally:
        dismiss()
        if window.controller.thread and window.controller.thread.is_alive():
            window.controller.stop();window.controller.thread.join(30)
        if window.experiments.active:
            window.experiments.cancel(True);window.experiments.runner.thread.join(30)
        window.dirty=False;window.close();pump()


if __name__=='__main__':
    multiprocessing.freeze_support();run(sys.argv[1])

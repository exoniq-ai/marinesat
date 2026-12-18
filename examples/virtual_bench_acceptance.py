"""Visible native Qt acceptance. File-dialog destinations are supplied by the harness.

All installation dialogs, picking, save/open and Run use the real application.
No offscreen rendering, replacement of solver, or historical output overwrite.
"""
import json
import sys
import time
from pathlib import Path
from PySide6.QtCore import Qt, QPoint, QTimer
from PySide6.QtQml import QQmlExpression
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QDialogButtonBox, QFileDialog, QMessageBox
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.gui.components import ReplacementDialog, CustomDialog
from marine_sat_sim.components.catalog import assembly_for
from marine_sat_sim.engineering.importer import import_project
from marine_sat_sim.engineering.report import compare_stored_runs


def run(out):
    out=Path(out).resolve();out.mkdir(parents=True,exist_ok=False)
    app=QApplication.instance() or QApplication([]);app.setQuitOnLastWindowClosed(False)
    checks={};runs={};window=MainWindow(out/'runs');window.resize(1540,960)
    def pump(seconds=.3):
        end=time.monotonic()+seconds
        while time.monotonic()<end:app.processEvents();time.sleep(.01)
        window.viewport.update()
    def shot(name,widget=None):
        pump();assert (widget or window).grab().save(str(out/(name+'.png')))
    def check(name,value):
        checks[name]=bool(value);print(name,value,flush=True)
        (out/'checks.json').write_text(json.dumps(checks,indent=2),encoding='utf-8')
        assert value,name
    def expression(code):
        e=QQmlExpression(window.viewport.rootContext(),window.viewport.rootObject(),code)
        value=e.evaluate()
        assert not e.hasError(),e.error().toString()
        value=value[0] if isinstance(value,tuple) else value
        return value.toVariant() if hasattr(value,'toVariant') else value
    def run_current(label):
        window.speed.setCurrentText('MAX');window.duration.setText('.1');window.set_duration()
        window.actions['Run'].trigger();deadline=time.monotonic()+90
        while window.controller.state in window.controller.ACTIVE and time.monotonic()<deadline:pump(.1)
        pump(.4);check(label+'_run',window.controller.state=='COMPLETED')
        folder=window.controller.run_folder;runs[label]=str(folder)
        meta=json.loads((folder/'metadata.json').read_text(encoding='utf-8'))
        check(label+'_identity',meta['identities']['physics_identity']==import_project(window.project).physics_identity)
        window.reset();pump();return meta
    def save_reload(label):
        save=out/(label+'.msatproj');snapshot=import_project(window.project)
        QFileDialog.getSaveFileName=lambda *a,**k:(str(save),'')
        window.save_dialog(save_as=True);check(label+'_saved',save.is_file() and not window.dirty)
        QFileDialog.getOpenFileName=lambda *a,**k:(str(save),'')
        window.actions['Open'].trigger();pump()
        check(label+'_reload',import_project(window.project).physics_identity==snapshot.physics_identity)
        return save
    def choose(role,candidate):
        window.select_component(role);window.components_workspace.locate();pump()
        window.integrated_catalog.search.clear();cards=window.integrated_catalog.cards
        item=next(cards.item(n) for n in range(cards.count()) if cards.item(n).data(Qt.ItemDataRole.UserRole)==candidate)
        cards.scrollToItem(item);pump();QTest.mouseClick(cards.viewport(),Qt.MouseButton.LeftButton,pos=cards.visualItemRect(item).center());pump()
        check(role+'_candidate',window.components_workspace.candidate_id==candidate)
    def install(role,candidate):
        choose(role,candidate);shot(role+'_comparison')
        old=import_project(window.project).physics_identity
        def accept():
            dialog=app.activeModalWidget()
            if not isinstance(dialog,ReplacementDialog):return
            shot(role+'_compatibility',dialog)
            check(role+'_compatible',dialog.result.state=='COMPATIBLE')
            QTest.mouseClick(dialog.findChild(QDialogButtonBox).button(QDialogButtonBox.StandardButton.Ok),Qt.MouseButton.LeftButton)
        QTimer.singleShot(250,accept)
        QTest.mouseClick(window.integrated_catalog.comparison.install,Qt.MouseButton.LeftButton);pump()
        a=assembly_for(window.project);check(role+'_installed',a.instances[role].definition_id==candidate and window.dirty)
        check(role+'_physics_changed',import_project(window.project).physics_identity!=old)
        node=next(n for n in window.viewport.bridge.value['component_nodes'] if n['instanceId']==role)
        check(role+'_visual_identity',node['definitionId']==candidate)
        window.components_workspace.locate();pump()
        point=expression(f'componentPoint("{role}")')
        check(role+'_replacement_visible',not window.viewport.bridge.value['radome_visible'] and
              expression(f'hitAt({round(point["x"])},{round(point["y"])})')==role)
        shot(role+'_installed')
        save_reload(role);run_current(role)
    try:
        window.show();window.raise_();window.activateWindow();pump(1)
        check('qml_loaded',window.viewport.rootObject() is not None)
        check('production_mesh',window.viewport.vessel_mesh_ok)
        for role in ('az_motor','el_motor','gearbox','encoder','imu'):
            window.select_component(role);window.components_workspace.locate();pump(1)
            point=expression(f'componentPoint("{role}")')
            x,y=round(point['x']),round(point['y'])
            check(role+'_3d_hit',expression(f'hitAt({x},{y})')==role)
            window.builder.nodes[role].setSelected(False)
            QTest.mouseClick(window.viewport,Qt.MouseButton.LeftButton,pos=QPoint(x,y));pump()
            check(role+'_3d_to_2d_identity',window.components_workspace.selected_id==role and window.builder.nodes[role].isSelected())
            check(role+'_highlight',expression(f'componentColor("{role}")')=='#079cfa')
            shot(role+'_selected')
        shot('01_selected');run_current('baseline')
        for role,candidate in [('az_motor','generic.motor.higher_k'),('gearbox','generic.gearbox.12'),('encoder','generic.encoder.16384')]:
            install(role,candidate)
            baseline='baseline' if role=='az_motor' else 'az_motor' if role=='gearbox' else 'gearbox'
            diff=compare_stored_runs(runs[baseline],runs[role])
            check(role+'_stored_compare',any(d['role']==role for d in diff['configuration_differences']))
            check(role+'_numerical_difference',diff['rms_pointing_error_difference_deg']!=0)
            (out/(role+'_compare.json')).write_text(json.dumps(diff,indent=2),encoding='utf-8')
        # A real replacement dialog shows and blocks an incompatible role.
        window.select_component('az_motor');a=assembly_for(window.project)
        bad=ReplacementDialog(a.definitions[a.instances['az_motor'].definition_id],a.definitions['generic.gearbox.8'],a.slots['az_motor.slot'],window)
        bad.show();pump();shot('incompatible',bad)
        check('incompatible_blocked',bad.result.state=='INCOMPATIBLE' and not bad.findChild(QDialogButtonBox).button(QDialogButtonBox.StandardButton.Ok).isEnabled())
        bad.reject()
        def custom_inputs():
            dialog=app.activeModalWidget()
            if not isinstance(dialog,CustomDialog):return
            dialog.name.setText('Bench custom motor');dialog.manufacturer.setText('User laboratory')
            dialog.model.setText('Bench C');dialog.values['R'].setText('3.0')
            dialog.ack.setChecked(True)
            shot('custom_inputs',dialog)
            QTest.mouseClick(dialog.findChild(QDialogButtonBox).button(QDialogButtonBox.StandardButton.Save),Qt.MouseButton.LeftButton)
        QTimer.singleShot(250,custom_inputs);window.components_workspace.custom();pump()
        a=assembly_for(window.project);custom=a.definitions[a.instances['az_motor'].definition_id]
        check('custom_installed',custom.provenance.origin=='USER PROVIDED' and custom.parameter_set.values()['R']==3.)
        save=save_reload('custom');run_current('custom')
        window.select_component('az_motor');window.components_workspace.locate();shot('custom_installed')
        # Exercise the stored compare UI, displaying captured deltas and numeric results.
        paths=iter([runs['encoder'],runs['custom']]);QFileDialog.getExistingDirectory=lambda *a,**k:next(paths)
        def close_message():
            dialog=app.activeModalWidget()
            if isinstance(dialog,QMessageBox):shot('stored_compare',dialog);dialog.accept()
        QTimer.singleShot(400,close_message);window.compare_stored_runs()
        window.save_dialog();check('saved_before_close',not window.dirty)
        window.close();pump();check('closed',not window.isVisible())
        window=MainWindow(out/'runs');window.resize(1540,960);window.show();pump()
        QFileDialog.getOpenFileName=lambda *a,**k:(str(save),'');window.actions['Open'].trigger();pump()
        check('close_reopen_custom',assembly_for(window.project).instances['az_motor'].definition_id==custom.id)
        window.select_component('az_motor');window.components_workspace.locate();shot('reopened')
        (out/'acceptance.json').write_text(json.dumps(dict(checks=checks,runs=runs,
            scope='Visible native Qt; deterministic file dialog paths; real install dialogs and worker processes'),indent=2),encoding='utf-8')
        window.close();pump()
    finally:
        if window.controller.thread and window.controller.thread.is_alive():window.controller.stop()
        window.dirty=False;window.close();pump()


if __name__=='__main__':
    import multiprocessing
    multiprocessing.freeze_support()
    run(sys.argv[1])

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
from marine_sat_sim.gui.components import ReplacementDialog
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
        nonlocal window
        save=out/(label+'.msatproj');snapshot=import_project(window.project)
        QFileDialog.getSaveFileName=lambda *a,**k:(str(save),'')
        window.save_dialog(save_as=True);check(label+'_saved',save.is_file() and not window.dirty)
        window.close();pump();check(label+'_closed',not window.isVisible())
        window=MainWindow(out/'runs');window.resize(1540,960);window.show();pump()
        QFileDialog.getOpenFileName=lambda *a,**k:(str(save),'')
        window.actions['Open'].trigger();pump()
        check(label+'_reload',import_project(window.project).physics_identity==snapshot.physics_identity)
        return save
    def choose(role,candidate):
        window.select_component(role);window.components_workspace.locate();pump()
        point=expression(f'componentPoint("{role}")')
        check(role+'_pick',expression(f'hitAt({round(point["x"])},{round(point["y"])})')==role)
        QTest.mouseClick(window.viewport,Qt.MouseButton.LeftButton,pos=QPoint(round(point['x']),round(point['y'])));pump()
        from PySide6.QtWidgets import QPushButton
        QTest.mouseClick(window.inspector.findChild(QPushButton,'change_component'),Qt.MouseButton.LeftButton);pump()
        window.integrated_catalog.search.clear();cards=window.integrated_catalog.cards
        item=next(cards.item(n) for n in range(cards.count()) if cards.item(n).data(Qt.ItemDataRole.UserRole)==candidate)
        cards.scrollToItem(item);pump();QTest.mouseClick(cards.viewport(),Qt.MouseButton.LeftButton,pos=cards.visualItemRect(item).center());pump()
        check(role+'_candidate',window.components_workspace.candidate_id==candidate)
        pane=window.integrated_catalog.comparison
        check(role+'_enabled',pane.install.isEnabled())
        keys={pane.table.item(n,0).text() for n in range(pane.table.rowCount())}
        check(role+'_type_parameters',keys=={p.key for p in window.components_workspace.catalog.definitions[candidate].parameter_set.parameters})
        def dismiss_check():
            d=app.activeModalWidget()
            if isinstance(d,QMessageBox):shot(role+'_checks',d);d.accept()
        QTimer.singleShot(250,dismiss_check);pane.check.click()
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
        check(role+'_transaction_pending',window.installation.active and import_project(window.project).physics_identity==old)
        phases=set();deadline=time.monotonic()+35
        while window.installation.active and time.monotonic()<deadline:
            phase=window.installation.sequence.frame()['phase']
            if phase not in phases:
                phases.add(phase);shot(role+'_'+phase.lower())
            pump(.1)
        check(role+'_all_animation_phases',{'UNLOCK','REMOVE','APPROACH','INSTALL','LOCK'}<=phases)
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
        baseline='baseline'
        for role,candidate in [('az_motor','generic.motor.higher_k'),('el_motor','generic.motor.lower_inertia'),('gearbox','generic.gearbox.12'),('encoder','generic.encoder.16384'),('imu','generic.imu.lower_noise')]:
            install(role,candidate)
            diff=compare_stored_runs(runs[baseline],runs[role])
            check(role+'_stored_compare',any(d['role']==role for d in diff['configuration_differences']))
            check(role+'_numerical_difference',diff['rms_pointing_error_difference_deg']!=0)
            (out/(role+'_compare.json')).write_text(json.dumps(diff,indent=2),encoding='utf-8')
            baseline=role
        (out/'five_component_acceptance.json').write_text(json.dumps(dict(checks=checks,runs=runs),indent=2),encoding='utf-8')
    finally:
        if window.controller.thread and window.controller.thread.is_alive():window.controller.stop()
        window.dirty=False;window.close();pump()


if __name__=='__main__':
    import multiprocessing
    multiprocessing.freeze_support()
    run(sys.argv[1])

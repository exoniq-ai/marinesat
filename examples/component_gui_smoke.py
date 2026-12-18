"""Actual picking, identity synchronization and native component-workflow evidence."""
import json
import time
from pathlib import Path
from PySide6.QtCore import Qt,QPoint
from PySide6.QtWidgets import QApplication
from PySide6.QtQml import QQmlExpression
from PySide6.QtTest import QTest
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.gui.components import ReplacementDialog,CustomDialog,InstallationDialog
from marine_sat_sim.components.catalog import assembly_for,generic_catalog
from marine_sat_sim.components.service import replace,export_configuration
from marine_sat_sim.application.project import save_project,load_project
from marine_sat_sim.experiments.store import atomic_json

ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'outputs/milestone_0_5_1'


def run():
    app=QApplication.instance() or QApplication([]);window=MainWindow(OUT/'ui_runs');checks={}
    def spin(seconds=.3):
        end=time.perf_counter()+seconds
        while time.perf_counter()<end:app.processEvents();time.sleep(.005)
    def shot(name,target=window):
        spin();path=OUT/'screenshots'/name;path.parent.mkdir(parents=True,exist_ok=True);assert target.grab().save(str(path))
    def expression(code):
        expr=QQmlExpression(window.viewport.rootContext(),window.viewport.rootObject(),code)
        result=expr.evaluate()
        if expr.hasError():raise RuntimeError(expr.error().toString())
        return result[0] if isinstance(result,tuple) else result
    try:
        window.show();window.show_component_layout();spin(.7)
        assert window.viewport.rootObject() is not None,[error.toString() for error in window.viewport.errors()]
        workspace=window.components_workspace;workspace.select('az_motor');window.tabs.setCurrentWidget(workspace);shot('01_component_catalog.png')
        # Visual extension adds three new candidates; the original three IDs
        # remain present and unchanged. This is a catalog-size change, not a
        # relaxed regression check.
        checks['catalog_opens']=workspace.list.count()==6 and all(any(workspace.list.item(n).data(Qt.ItemDataRole.UserRole)==key for n in range(workspace.list.count())) for key in ('generic.motor.baseline','generic.motor.higher_k','generic.motor.lower_inertia'))
        workspace.search.setText('electromagnetic');checks['catalog_search']=workspace.list.count()==1;workspace.search.clear()
        checks['compatible_filter']=all('COMPATIBLE' in workspace.list.item(i).text() for i in range(workspace.list.count()))
        workspace.list.setCurrentRow(1);shot('02_component_detail.png')
        window.show_component_layout();spin(.6)
        point=expression('componentPoint("az_motor")')
        if hasattr(point,'toVariant'):point=point.toVariant()
        print('Projection:',point,flush=True)
        x,y=round(point['x']),round(point['y']);hit=expression(f'hitAt({x},{y})');print('Pick:',hit,flush=True)
        checks['actual_3d_hit_test']=hit=='az_motor'
        QTest.mouseClick(window.viewport,Qt.MouseButton.LeftButton,pos=QPoint(x,y));spin()
        checks['3d_to_2d_selection']=window.builder.nodes['az_motor'].isSelected() and workspace.selected_id=='az_motor'
        shot('03_3d_component_selection.png')
        window.tabs.setCurrentIndex(1);window.builder.scene().clearSelection();window.builder.nodes['el_motor'].setSelected(True);spin()
        checks['2d_to_3d_selection']=window.viewport.bridge.value['selected_component']=='el_motor'
        shot('04_2d_3d_selection_sync.png')
        window.select_component('az_motor');a=assembly_for(window.project);candidate=generic_catalog().definitions['generic.motor.higher_k']
        dialog=ReplacementDialog(a.definitions[a.instances['az_motor'].definition_id],candidate,a.slots['az_motor.slot'],window);dialog.show()
        shot('05_replace_component.png',dialog);shot('06_component_comparison.png',dialog);shot('07_compatibility_explanation.png',dialog)
        checks['compatibility_explanation']=dialog.result.state=='COMPATIBLE' and len(dialog.result.reasons)>=4
        dialog.accept();workspace.apply_project(replace(window.project,'az_motor',candidate),'az_motor');spin()
        checks['replacement_actual_project']=window.project.engineering.instances['az_motor'].definition_id==candidate.id
        checks['replacement_visual_definition']=next(n for n in window.viewport.bridge.value['component_nodes'] if n['instanceId']=='az_motor')['color']==candidate.visual.color
        path=OUT/'configuration_exports'/'selected.msatproj';save_project(window.project,path);window.install_project(load_project(path),path)
        checks['save_open_identity']=window.project.engineering.instances['az_motor'].definition_id==candidate.id
        window.select_component('imu');workspace.installation();spin();placement=workspace.installation_dialog
        placement.slots.setCurrentIndex(placement.slots.findData('imu.deck'));placement.angles[2].setValue(20)
        shot('08_sensor_mounting_slots.png',placement)
        checks['installation_markers']=len(window.viewport.bridge.value['slot_markers'])>=3
        placement.apply();spin();checks['installation_persists']=window.project.engineering.instances['imu'].slot_id=='imu.deck'
        window.select_component('az_motor');custom=CustomDialog(candidate,window);custom.show();custom.values['R'].setText('3.0');shot('09_custom_component.png',custom)
        custom.submit();checks['custom_dialog']=custom.definition is not None and custom.definition.provenance.origin=='USER PROVIDED'
        workspace.apply_project(replace(window.project,'az_motor',custom.definition,acknowledge=True),'az_motor')
        window.tabs.setCurrentWidget(workspace);workspace.tabs.setCurrentIndex(1);shot('10_configuration_health.png')
        workspace.tabs.setCurrentIndex(2);shot('11_component_list.png');checks['component_list']=workspace.bom.rowCount()==15
        export_configuration(window.project,OUT/'configuration_exports'/('ui-'+str(time.time_ns())))
        checks['configuration_health']='CONDITIONALLY COMPATIBLE' in workspace.health_text.toPlainText() and 'user-provided' in workspace.health_text.toPlainText().lower()
        workspace.compare_experiment(duration=.04,seeds=2,candidate=candidate,output_root=OUT/'cmp')
        deadline=time.perf_counter()+90
        while workspace.comparison_job.active and time.perf_counter()<deadline:spin(.1)
        job=workspace.comparison_job
        assert not job.active and not job.error,job.error
        workspace.poll_comparison();shot('12_component_experiment.png')
        checks['component_experiment']=job.result['same_seed_wave_channels_exact'] and job.result['dependent_current_changed']
        atomic_json(OUT/'experiment_integration_report.json',job.result)
        result=dict(passed=all(checks.values()),checks=checks,visual_target='Reference-quality photorealistic vessel/ocean NOT ACHIEVED; visual fidelity OPEN')
        atomic_json(OUT/'selection_sync_report.json',result);print(json.dumps(result,indent=2));assert result['passed']
    finally:
        if workspace.comparison_job and workspace.comparison_job.active:
            workspace.comparison_job.cancel();workspace.comparison_job.thread.join(30)
        if workspace.installation_dialog:workspace.installation_dialog.close()
        window.dirty=False;window.close();app.processEvents()


if __name__=='__main__':run()

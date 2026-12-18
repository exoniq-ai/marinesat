"""Real native window captures, actual interactions and visual acceptance probes."""
import json,time
from pathlib import Path
from PySide6.QtWidgets import QApplication,QLabel,QDialogButtonBox
from PySide6.QtCore import Qt,QPoint,QTimer
from PySide6.QtTest import QTest
from PySide6.QtQml import QQmlExpression
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.gui.product_assets import image_path,load_preview
from marine_sat_sim.gui.components import ReplacementDialog
from marine_sat_sim.components.catalog import assembly_for
from marine_sat_sim.components.service import replace,undo,custom_definition
from marine_sat_sim.application.project import save_project,load_project
from marine_sat_sim.experiments.store import atomic_json

OUT=Path(__file__).resolve().parents[1]/'outputs/milestone_0_5_1/v2'

def run():
    app=QApplication.instance() or QApplication([]);w=MainWindow(OUT/'runs');checks={};events=[]
    def spin(seconds=.3):
        end=time.perf_counter()+seconds
        while time.perf_counter()<end:app.processEvents();time.sleep(.005)
    def shot(name):
        spin(.4);p=OUT/'screenshots'/name;p.parent.mkdir(parents=True,exist_ok=True);assert w.grab().save(str(p))
    def expression(code):
        expr=QQmlExpression(w.viewport.rootContext(),w.viewport.rootObject(),code);value=expr.evaluate()
        if expr.hasError():raise RuntimeError(expr.error().toString())
        value=value[0] if isinstance(value,tuple) else value
        return value.toVariant() if hasattr(value,'toVariant') else value
    try:
        w.show();ratio=w.devicePixelRatioF();w.resize(round(1920/ratio),round(1080/ratio));spin(1)
        assert w.viewport.rootObject() is not None,[e.toString() for e in w.viewport.errors()]
        workspace=w.components_workspace;dock=w.integrated_catalog
        checks['ready_ocean']=w.viewport.bridge.value['has_waves'] and w.viewport.bridge.value.get('preview') is True and w.controller.bus.view()[1]==0
        import numpy as np
        for quality in ('LOW','HIGH','MEDIUM'):
            w.viewport.set_option('quality',quality);spin(.1)
            checks['ready_ocean_quality_'+quality]=float(np.ptp(w.viewport.surface.vertices[:,1]))>0
        shot('01_full_application_1920x1080.png');shot('02_vessel_ocean.png')
        w.camera.setCurrentText('Antenna Close-Up');shot('03_antenna_connections.png')
        item=w.assembly_items['az_motor'];QTest.mouseClick(w.assembly_tree.viewport(),Qt.MouseButton.LeftButton,pos=w.assembly_tree.visualItemRect(item).center());spin()
        checks['tree_to_3d']=w.viewport.bridge.value['selected_component']=='az_motor';events.append('Clicked AZ motor tree row')
        shot('04_tree_selection.png')
        point=expression('componentPoint("az_motor")');x,y=round(point['x']),round(point['y'])
        checks['actual_pick_hit']=expression(f'hitAt({x},{y})')=='az_motor'
        w.select_component('el_motor');QTest.mouseClick(w.viewport,Qt.MouseButton.LeftButton,pos=QPoint(x,y));spin()
        checks['3d_to_tree']=w.assembly_tree.currentItem().data(0,Qt.ItemDataRole.UserRole)=='az_motor'
        checks['inspector_identity']='Instance: az_motor' in w.inspector.widget().findChild(QLabel,'componentIdentity').text()
        checks['inspector_compatibility']=w.inspector.widget().findChild(QLabel,'componentCompatibility').text()=='COMPATIBLE'
        checks['inspector_description']=bool(w.inspector.widget().findChild(QLabel,'componentDescription').text())
        events.append('Actual QtQuick3D hit + mouse click selected az_motor');shot('05_3d_selection.png')
        w.camera.setCurrentText('Selected Component');spin()
        for identity in ('az_motor','el_motor','encoder'):
            w.select_component(identity);spin(.1)
            focused=expression('componentPoint("'+identity+'")')
            checks['focus_'+identity]=abs(focused['x']-w.viewport.width()/2)<3 and abs(focused['y']-w.viewport.height()/2)<3
        saved=dict(w.viewport.bridge.value)
        w.viewport.bridge.value.update(position=[3.,2.,-4.],vessel_rotation=[.9238795,0.,.3826834,0.]);w.viewport.bridge.changed.emit();spin()
        focused=expression('componentPoint("encoder")')
        checks['focus_moving_base']=abs(focused['x']-w.viewport.width()/2)<3 and abs(focused['y']-w.viewport.height()/2)<3
        w.viewport.bridge.value=saved;w.viewport.bridge.changed.emit();w.select_component('az_motor');w.camera.setCurrentText('Antenna Close-Up');spin()
        w.dirty=True;w.initialize_engineering_layout();checks['deferred_layout_preserves_dirty']=w.dirty
        dock.categories.setCurrentRow(1);spin();checks['six_motor_cards']=dock.cards.count()==6
        checks['offline_motor_images']=all(image_path(d).is_file() for d in workspace.catalog.definitions.values() if d.category=='MOTOR')
        shot('06_illustrated_motor_catalog.png')
        baseline=assembly_for(w.project).instances['az_motor'].definition_id;workspace.choose_candidate('generic.motor.higher_k');spin()
        checks['candidate_does_not_install']=assembly_for(w.project).instances['az_motor'].definition_id==baseline
        checks['comparison_identity']=dock.comparison.instance_id=='az_motor' and dock.comparison.candidate.id=='generic.motor.higher_k'
        shot('07_motor_comparison.png');events.append('Candidate selected without installation')
        w.select_component('gearbox');checks['category_follows_selection']=dock.categories.currentItem().data(Qt.ItemDataRole.UserRole)=='GEARBOX'
        workspace.choose_candidate('generic.gearbox.12');shot('08_gearbox_comparison.png')
        w.select_component('imu');dock.categories.setCurrentRow(4);workspace.installation();spin()
        placement=workspace.installation_dialog
        placement.slots.setCurrentIndex(placement.slots.findData('imu.deck'))
        checks['installation_dialog_and_slots']=placement.isVisible() and len(w.viewport.bridge.value['slot_markers'])>=3
        assert placement.grab().save(str(OUT/'screenshots/09_sensor_installation.png'))
        placement.close();spin()
        w.select_component('az_motor');dock.categories.setCurrentRow(1);candidate=workspace.catalog.definitions['generic.motor.higher_k']
        workspace.choose_candidate(candidate.id)
        def confirm_replacement():
            dialog=next((x for x in app.topLevelWidgets() if isinstance(x,ReplacementDialog) and x.isVisible()),None)
            checks['install_opens_confirmation']=dialog is not None
            if dialog:
                checks['confirmation_candidate']=any(candidate.name in label.text() for label in dialog.findChildren(QLabel))
                button=dialog.findChild(QDialogButtonBox).button(QDialogButtonBox.StandardButton.Ok)
                QTest.mouseClick(button,Qt.MouseButton.LeftButton)
        QTimer.singleShot(100,confirm_replacement)
        QTest.mouseClick(dock.comparison.install,Qt.MouseButton.LeftButton);spin()
        checks['replacement']=w.project.engineering.instances['az_motor'].definition_id==candidate.id
        checks['replacement_highlight']=expression('componentColor("az_motor")')=='#079cfa'
        shot('10_replacement.png');events.append('Transactional replacement; history appended')
        checks['undo_button_enabled']=dock.comparison.undo_button.isEnabled() and not dock.comparison.redo_button.isEnabled()
        QTest.mouseClick(dock.comparison.undo_button,Qt.MouseButton.LeftButton);spin()
        checks['undo']=w.project.engineering.instances['az_motor'].definition_id==baseline
        checks['undo_highlight']=expression('componentColor("az_motor")')=='#079cfa'
        shot('11_undo_restored.png')
        checks['redo_button_enabled']=dock.comparison.redo_button.isEnabled() and not dock.comparison.undo_button.isEnabled()
        QTest.mouseClick(dock.comparison.redo_button,Qt.MouseButton.LeftButton);spin();checks['redo']=w.project.engineering.instances['az_motor'].definition_id==candidate.id
        path=OUT/'replacement.msatproj';save_project(w.project,path);w.install_project(load_project(path),path);w.show_component_layout();spin()
        checks['save_reload']=w.project.engineering.instances['az_motor'].definition_id==candidate.id and w.viewport.bridge.value['selected_component']=='az_motor'
        shot('12_reloaded.png');events.append('Reversal replayed; saved and reloaded with same instance/definition')
        checks['missing_asset_fallback']=not load_preview(str(OUT/'does-not-exist.png')).isNull()
        custom=custom_definition(candidate,'Custom housing fallback',{'R':3.},'Unverified test input')
        checks['custom_asset_fallback']=image_path(custom).is_file() and not load_preview(str(image_path(custom))).isNull()
        workspace.apply_project(replace(w.project,'az_motor',custom,acknowledge=True),'az_motor');spin()
        identity_text=w.inspector.widget().findChild(QLabel,'componentIdentity').text()
        checks['custom_inspector_provenance']='USER PROVIDED / manufacturer not provided' in identity_text and 'Generic / Synthetic' not in identity_text
        compatibility_badge=w.inspector.widget().findChild(QLabel,'componentCompatibility')
        checks['custom_inspector_warning']=compatibility_badge.text()=='CONDITIONALLY COMPATIBLE' and '#ffbb70' in compatibility_badge.styleSheet()
        workspace.apply_project(undo(w.project),'az_motor');spin()
        rejected=candidate.model_copy(deep=True);rejected.id='gui.rejected.current';rejected.interfaces[1].required_current_A=10
        before=w.project.model_dump_json();dock.comparison.show_pair('az_motor',rejected);spin()
        checks['incompatible_install_disabled']=not dock.comparison.install.isEnabled() and 'INCOMPATIBLE' in dock.comparison.reason.text()
        checks['incompatible_reason_visible']=len(dock.comparison.reason.text())>len('INCOMPATIBLE')
        try:replace(w.project,'az_motor',rejected,acknowledge=True)
        except ValueError:checks['incompatible_transaction_unchanged']=w.project.model_dump_json()==before
        else:checks['incompatible_transaction_unchanged']=False
        workspace.choose_candidate(candidate.id)
        dock.search.setText('no-such-component-987');spin();checks['catalog_empty_state']=dock.cards.count()==0 and 'No matching' in dock.empty.text();dock.search.clear()
        # The custom-definition test above deliberately leaves its definition
        # in history/catalog after undo. User-source filter must show exactly it.
        dock.manufacturer.setCurrentIndex(2);spin()
        checks['source_filter']=dock.cards.count()==1 and dock.cards.item(0).data(Qt.ItemDataRole.UserRole)==custom.id
        dock.manufacturer.setCurrentIndex(0)
        dock.images.setChecked(False);spin();checks['hide_images']=all(dock.cards.item(n).icon().isNull() for n in range(dock.cards.count()));dock.images.setChecked(True)
        dock.mode.setCurrentText('List');spin();checks['list_mode']=dock.cards.viewMode()==dock.cards.ViewMode.ListMode;dock.mode.setCurrentText('Grid')
        costs=[]
        for n in range(24):
            start=time.perf_counter();w.select_component('az_motor' if n%2 else 'el_motor');spin(.02);costs.append(1000*(time.perf_counter()-start))
        checks['repeated_selection_single_detail']=workspace.details_layout.count()==1
        for width,height in [(1100,720),(1280,800),(round(1920/ratio),round(1080/ratio))]:
            w.resize(width,height);spin();checks[f'layout_{width}x{height}']=w.viewport.width()>200 and w.viewport.height()>100 and dock.cards.height()>70
        w.showMaximized();spin();w.showNormal();spin();checks['maximize_restore']=w.viewport.width()>200
        parent=w.viewport.parentWidget();w.fullscreen_scene();spin();QTest.keyClick(w,Qt.Key.Key_Escape);spin()
        checks['fullscreen_escape']=w.fullscreen_snapshot is None and w.viewport.parentWidget() is parent
        checks['catalog_hide_show']=True
        for _ in range(3):w.catalog_dock.hide();spin(.03);w.catalog_dock.show();spin(.03);checks['catalog_hide_show'] &= w.catalog_dock.isVisible()
        result=dict(passed=all(checks.values()),checks=checks,selection_max_ms=max(costs),events=events,visual_review='PENDING human/model screenshot inspection',reference='codex-clipboard-b94b8e59-5fe9-4b09-9a03-cdeb8757b647.png')
        atomic_json(OUT/'interaction_report.json',result);print(json.dumps(result,indent=2));assert result['passed']
    finally:w.dirty=False;w.close();app.processEvents()

if __name__=='__main__':run()

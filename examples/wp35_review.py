"""Final native comparison dialogs and tracking layout inspection."""
import json,sys,time,multiprocessing
from pathlib import Path
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication,QFileDialog,QMessageBox
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.application.project import load_project

def run(destination):
    out=Path(destination).resolve();out.mkdir(parents=True,exist_ok=False)
    evidence=out.parent;app=QApplication([]);w=MainWindow(out/'runs');w.resize(1540,960);w.show();checks={}
    def pump(seconds=.4):
        end=time.monotonic()+seconds
        while time.monotonic()<end:app.processEvents();time.sleep(.01)
    def check(key,value):
        checks[key]=bool(value);print(key,value,flush=True);assert value,key
    try:
        pump(1);w.tabs.setCurrentIndex(2);w.catalog_dock.show();c=w.integrated_catalog
        w.select_component('az_motor');c.categories.setCurrentRow(3);pump()
        w.components_workspace.choose_candidate('generic.encoder.16384');pump()
        check('native_category_routes_encoder',w.components_workspace.selected_id=='encoder' and c.comparison.install.isEnabled())
        w.grab().save(str(out/'encoder_category.png'))
        c.categories.setCurrentRow(8);w.components_workspace.choose_candidate('generic.drive.baseline');pump()
        check('native_reference_no_install','REFERENCE ONLY' in c.comparison.reason.text() and not c.comparison.install.isEnabled())
        w.grab().save(str(out/'reference_only.png'));w.catalog_dock.hide()
        runs=json.loads((evidence/'native_a/five_component_acceptance.json').read_text())['runs'];baseline='baseline'
        for role in ('az_motor','el_motor','gearbox','encoder','imu'):
            paths=iter([runs[baseline],runs[role]]);QFileDialog.getExistingDirectory=lambda *a,**k:next(paths)
            def dismiss(role=role):
                d=app.activeModalWidget()
                if isinstance(d,QMessageBox):
                    check(role+'_compare_dialog',role.upper() in d.text());d.grab().save(str(out/(role+'_compare.png')));d.accept()
            QTimer.singleShot(400,dismiss);w.compare_stored_runs();baseline=role
        tracking=json.loads((evidence/'tracking_a/acceptance.json').read_text())
        w.install_project(load_project('outputs/geo_tracking/turksat5b.msatproj'))
        w.load_replay(Path(tracking['run'])/'results.csv');w.pause();w.camera.setCurrentText('TRACKING')
        for value in (0,2500,10000):
            w.seek_replay(value);pump();w.grab().save(str(out/('tracking_'+str(value)+'.png')))
            check('tracking_camera_'+str(value),w.viewport.bridge.value['camera']=='TRACKING' and 'TRACKING' in w.viewport.bridge.value['hud_text'])
        (out/'acceptance.json').write_text(json.dumps(checks,indent=2))
    finally:w.dirty=False;w.close();pump()

if __name__=='__main__':multiprocessing.freeze_support();run(sys.argv[1])

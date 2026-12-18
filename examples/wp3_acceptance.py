"""Visible workstation acceptance using production widgets and unchanged identities."""
import json,time,sys,multiprocessing
from pathlib import Path
from PySide6.QtWidgets import QApplication,QDialogButtonBox
from PySide6.QtCore import QTimer
from PySide6.QtQml import QQmlExpression
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.engineering.importer import import_project

def run(destination):
    out=Path(destination).resolve();out.mkdir(parents=True,exist_ok=False)
    app=QApplication.instance() or QApplication([]);app.setQuitOnLastWindowClosed(False)
    w=MainWindow(out/'runs');w.resize(1366,850);w.show();checks={}
    def pump(seconds=.4):
        end=time.monotonic()+seconds
        while time.monotonic()<end:app.processEvents();time.sleep(.01)
    def check(key,value):
        checks[key]=bool(value);print(key,value,flush=True)
        (out/'checks.json').write_text(json.dumps(checks,indent=2));assert value,key
    def shot(key):pump();w.grab().save(str(out/(key+'.png')))
    try:
        pump(1);before=import_project(w.project);check('qml_loaded',w.viewport.rootObject() is not None)
        check('workspace_results_visible',w.engineering_dock.isVisible() and not w.catalog_dock.isVisible())
        for camera in ('ENGINEERING','ANTENNA','BOW','STERN','FOLLOW','FREE','Selected Component'):
            w.camera.setCurrentText(camera);pump();check('camera_'+camera,w.viewport.bridge.value['camera']==camera);shot('camera_'+camera.replace(' ','_'))
        w.select_component('imu');w.components_workspace.locate();pump()
        check('focus_identity',w.viewport.bridge.value['selected_component']=='imu' and w.camera.currentText()=='Selected Component')
        w.change_display('radome_visible',True);pump();check('cover_on',w.viewport.bridge.value['radome_visible'])
        w.change_display('radome_visible',False);pump();check('service_view',not w.viewport.bridge.value['radome_visible'])
        w.select_component('az_motor');w.catalog_dock.show();pump();c=w.integrated_catalog
        check('browser_replaces_results',c.isVisible() and not w.engineering_dock.isVisible())
        c.availability.setCurrentIndex(1);check('installed_filter',c.cards.count()==1)
        c.availability.setCurrentIndex(2);check('available_filter',c.cards.count()>1)
        w.components_workspace.choose_candidate('generic.motor.higher_k');c.pin_candidate()
        w.components_workspace.choose_candidate('generic.motor.lower_inertia');check('two_candidates',c.compare_candidates.isEnabled())
        def close_compare():
            d=app.activeModalWidget();check('candidate_dialog',d is not None)
            if d:d.grab().save(str(out/'candidate_comparison.png'));d.accept()
        QTimer.singleShot(500,close_compare);c.compare_pair();shot('catalog')
        c.availability.setCurrentIndex(0);c.search.setText('no-such-component');check('empty_search',c.cards.count()==0);c.search.clear()
        w.tabs.setCurrentIndex(3);pump();check('plots_full_page',not w.catalog_dock.isVisible() and not w.inspector_dock.isVisible());shot('plots')
        w.tabs.setCurrentIndex(6);shot('experiments');w.tabs.setCurrentIndex(8);shot('configuration')
        w.tabs.setCurrentIndex(2)
        for width,height in ((1100,720),(1366,768),(1920,1080)):
            w.resize(width,height);pump();check('viewport_usable_'+str(width),w.viewport.width()>=400 and w.viewport.height()>=220);shot('size_'+str(width))
        from marine_sat_sim.gui.workstation import save_layout,restore_layout
        save_layout(w);restore_layout(w);pump();check('layout_saved',bool(w.project.display.get('workspace_layout')))
        after=import_project(w.project)
        check('physics_identity_unchanged',before.physics_identity==after.physics_identity)
        check('fingerprint_unchanged',before.scientific_fingerprint==after.scientific_fingerprint)
        runs=json.loads(Path('outputs/wp2_20261020/bench_regression/acceptance.json').read_text())['runs']
        w.load_replay(Path(runs['baseline'])/'results.csv');pump();w.pause()
        for role in ('az_motor','el_motor','gearbox','encoder','imu'):
            w.select_component(role);w.components_workspace.locate();pump()
            e=QQmlExpression(w.viewport.rootContext(),w.viewport.rootObject(),f'let p=componentPoint("{role}"); hitAt(p.x,p.y)')
            value=e.evaluate();value=value[0] if isinstance(value,tuple) else value
            check('replay_focus_'+role,not e.hasError() and value==role);shot('replay_focus_'+role)
        (out/'acceptance.json').write_text(json.dumps(dict(checks=checks,passed=all(checks.values()),dpr=w.devicePixelRatioF(),scope='Visible Qt workstation; production UI, presentation-only operations'),indent=2))
    finally:w.dirty=False;w.close();pump()

if __name__=='__main__':multiprocessing.freeze_support();run(sys.argv[1])

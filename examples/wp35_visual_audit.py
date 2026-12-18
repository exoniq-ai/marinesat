"""Native screenshots for visual review; no numerical or domain writes."""
import sys,time,json,multiprocessing
from pathlib import Path
from PySide6.QtWidgets import QApplication
from PySide6.QtQml import QQmlExpression, QQmlEngine
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.visualization.service_sequence import ServiceSequence
def run(destination):
    out=Path(destination).resolve();out.mkdir(parents=True,exist_ok=False)
    app=QApplication([]);w=MainWindow(out/'runs');w.resize(1540,960);w.show()
    def pump(seconds=.6):
        end=time.monotonic()+seconds
        cycles=0
        while time.monotonic()<end or cycles<6:
            app.processEvents();time.sleep(.01);cycles+=1
    def shot(name):pump();assert w.grab().save(str(out/(name+'.png')))
    try:
        pump(2);w.tabs.setCurrentIndex(2);w.camera.setCurrentText('ANTENNA');shot('antenna')
        for role in ('az_motor','el_motor','gearbox','encoder','imu','current_sensor'):
            w.select_component(role);w.components_workspace.locate();shot(role)
        diagnostics=[]
        for role in ('az_motor','el_motor','gearbox','encoder','imu'):
            w.select_component(role);w.components_workspace.locate()
            v=w.viewport
            v.service_candidate=dict(next(n for n in v.bridge.value['component_nodes'] if n['kind']==role))
            v.service_mode='SERVICE';v.service_sequence=ServiceSequence(role)
            for phase,elapsed in [('remove',4.),('approach',7.5)]:
                v.service_sequence.elapsed=elapsed;v.refresh_service();shot(role+'_'+phase)
                e=QQmlExpression(v.rootContext(),v.rootObject(),'JSON.stringify({distance:distance,yaw:orbitYaw,pitch:orbitPitch,focus:selectedLocalPosition(),radome:f.radome_visible})')
                diagnostics.append(dict(role=role,phase=phase,camera=str(e.evaluate())))
            v.service_sequence=None;v.service_candidate=None;v.refresh_service()
        (out/'camera.json').write_text(json.dumps(diagnostics,indent=2),encoding='utf-8')
        w.camera.setCurrentText('ANTENNA')
        for mode in ('SERVICE','EXPLODED','NORMAL'):
            w.installation.mode.setCurrentText(mode);shot(mode)
        w.change_display('radome_visible',True);shot('radome');w.camera.setCurrentText('ENGINEERING');shot('vessel')
        if len(sys.argv)>2:
            from marine_sat_sim.application.project import load_project
            from marine_sat_sim.data.moving_base_report import read_rows
            from marine_sat_sim.visualization.service_sequence import tracking_readout
            replay=Path(sys.argv[2]);rows=read_rows(replay)
            w.install_project(load_project('outputs/geo_tracking/turksat5b.msatproj'))
            w.load_replay(replay);w.pause();w.camera.setCurrentText('TRACKING')
            w.change_display('radome_visible',False)
            projections=[]
            for locked in (False,True):
                row=next(r for r in rows if tracking_readout(r)['locked']==locked)
                w.replay.seek(row['time_s']);w.replay_accumulator=row['time_s'];w.last_count=-1
                shot('tracking_lock' if locked else 'tracking_acquiring')
                e=QQmlExpression(QQmlEngine.contextForObject(w.viewport.rootObject()),w.viewport.rootObject(),
                    'JSON.stringify({visible:targetReticle.visible,point:targetReticle.point,expected:sceneView.mapFrom3DScene(root.vector(root.f.los_marker))})')
                value,error=e.evaluate()
                assert not error,e.error().toString()
                projection=json.loads(value)
                assert projection['visible'],projection
                projections.append(dict(locked=locked,projection=projection))
            (out/'tracking_projection.json').write_text(json.dumps(projections,indent=2),encoding='utf-8')
    finally:w.dirty=False;w.close();pump()
if __name__=='__main__':multiprocessing.freeze_support();run(sys.argv[1])

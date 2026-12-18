"""Visible tracking and installation control acceptance using real recorded samples."""
import json,time,sys,multiprocessing
from pathlib import Path
import numpy as np
from PySide6.QtWidgets import QApplication
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.application.project import load_project
from marine_sat_sim.engineering.importer import import_project
from marine_sat_sim.components.catalog import assembly_for
from marine_sat_sim.visualization.service_sequence import tracking_readout

def run(destination):
    out=Path(destination).resolve();out.mkdir(parents=True,exist_ok=False)
    app=QApplication.instance() or QApplication([]);w=MainWindow(out/'runs');w.resize(1540,960);w.show()
    checks={}
    def pump(seconds=.3):
        end=time.monotonic()+seconds
        while time.monotonic()<end:app.processEvents();time.sleep(.01)
    def check(name,value):
        checks[name]=bool(value);print(name,value,flush=True)
        (out/'checks.json').write_text(json.dumps(checks,indent=2));assert value,name
    def shot(name):pump();w.grab().save(str(out/(name+'.png')))
    try:
        pump(1);w.tabs.setCurrentIndex(2);w.select_component('encoder');w.components_workspace.locate()
        before=import_project(w.project).physics_identity
        for mode in ('SERVICE','EXPLODED','NORMAL'):
            w.installation.mode.setCurrentText(mode);shot(mode)
            check(mode+'_identity',import_project(w.project).physics_identity==before)
        candidate=w.components_workspace.catalog.definitions['generic.encoder.16384']
        w.components_workspace.commit_replacement(candidate,'Control acceptance',False);pump(4)
        w.installation.buttons['Pause'].click();elapsed=w.installation.sequence.elapsed;pump(.5)
        check('animation_pause',w.installation.sequence.elapsed==elapsed)
        check('pending_old_configuration',import_project(w.project).physics_identity==before)
        w.installation.buttons['Cancel / Rollback'].click();pump()
        check('cancel_no_history',w.project.engineering is None and import_project(w.project).physics_identity==before)
        w.components_workspace.commit_replacement(candidate,'Skip acceptance',False);pump(.2)
        w.installation.buttons['Skip / Finish'].click();pump()
        check('skip_single_commit',len(assembly_for(w.project).history)==1)
        w.installation.finish();check('repeat_finish_no_commit',len(assembly_for(w.project).history)==1)
        # Current sensor also uses the common animated path.
        w.select_component('current_sensor')
        w.components_workspace.commit_replacement(w.components_workspace.catalog.definitions['generic.current_sensor.lower_noise'],'Current sensor acceptance',False)
        check('current_sensor_animated',w.installation.active)
        w.installation.cancel()
        project=load_project('outputs/geo_tracking/turksat5b.msatproj');project.duration_s=20.
        w.install_project(project);w.tabs.setCurrentIndex(2);w.camera.setCurrentText('TRACKING');w.change_display('radome_visible',False);w.speed.setCurrentText('1x')
        started=time.monotonic();w.actions['Run'].trigger();deadline=started+300
        while not w.controller.bus.all_rows() and time.monotonic()<deadline:pump(.1)
        w.pause();pump(.5);check('live_paused',w.controller.state=='PAUSED');shot('live_paused')
        w.resume();seen=set()
        while w.controller.state in w.controller.ACTIVE and time.monotonic()<deadline:
            state=w.viewport.bridge.value.get('tracking',{}).get('state')
            if state and state not in seen:seen.add(state);shot('live_state_'+str(len(seen)))
            pump(.15)
        check('live_completed',w.controller.state=='COMPLETED')
        live_wall_seconds=time.monotonic()-started
        folder=w.controller.run_folder;rows=w.controller.bus.all_rows()
        states={tracking_readout(row)['state'] for row in rows}
        check('recorded_lock','GEOMETRIC POINTING LOCK' in states)
        check('recorded_out_of_tolerance','OUT OF TOLERANCE' in states)   # master audit D-14: invented 'ACQUIRING' removed
        check('actual_motion',max(r['vessel_roll_rad'] for r in rows)!=min(r['vessel_roll_rad'] for r in rows))
        shot('completed');w.reset();w.load_replay(folder/'results.csv');w.pause();w.camera.setCurrentText('TRACKING');pump()
        for index,state in enumerate(sorted(states)):
            row=next(r for r in rows if tracking_readout(r)['state']==state)
            w.replay.seek(row['time_s']);w.replay_accumulator=row['time_s'];w.last_count=-1;pump()
            frame=w.viewport.bridge.value
            check('replay_state_'+str(index),frame['tracking']['state']==state)
            check('marker_origin_'+str(index),np.allclose(frame['los_marker'],np.array(frame['aperture_world'])+12*np.array(frame['target'])))
            shot('replay_state_'+str(index))
        (out/'acceptance.json').write_text(json.dumps(dict(checks=checks,run=str(folder),states=sorted(states),live_seen=sorted(seen),live_wall_seconds=live_wall_seconds,simulation_seconds=project.duration_s,performance_note='Completion gate only; wall-clock realtime is not asserted.',lost_note='No fabricated target loss; LOST branch covered with explicit unit fixtures.'),indent=2))
    finally:
        if w.controller.state in w.controller.ACTIVE:w.controller.stop();pump(1)
        w.dirty=False;w.close();pump()

if __name__=='__main__':multiprocessing.freeze_support();run(sys.argv[1])

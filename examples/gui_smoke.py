"""Automated native Qt/3D acceptance and six screenshots; no manual clicking.

Requires a working Qt graphics backend, not merely a software mock screenshot.
"""
import json
import time
from pathlib import Path
import numpy as np
from PySide6.QtWidgets import QApplication,QLineEdit,QPushButton
from PySide6.QtCore import Qt
from PySide6.QtTest import QTest
from PySide6.QtQuickWidgets import QQuickWidget
from marine_sat_sim.gui.main import MainWindow,OUTPUT,ROOT
from marine_sat_sim.application.project import new_project,save_project,load_project
from marine_sat_sim.application.replay import Replay


def run():
    OUTPUT.mkdir(parents=True,exist_ok=True);screens=OUTPUT/'screenshots';screens.mkdir(exist_ok=True)
    (OUTPUT/'gui_test_report.json').write_text(json.dumps({'passed':False,'status':'IN_PROGRESS','checks':{}}),encoding='utf-8')
    app=QApplication.instance() or QApplication([]);window=MainWindow(OUTPUT/'example_run');window.show()
    def wait_ms(ms):
        # Explicitly release the Python GIL while waiting; repeated QTest.qWait
        # calls can starve a Python physics thread on this PySide Windows build.
        until=time.monotonic()+ms/1000
        while time.monotonic()<until:app.processEvents();time.sleep(.005)
    checks={};wait_ms(1200)
    checks['qml_ready']=window.viewport.status()==QQuickWidget.Status.Ready
    if not checks['qml_ready']:raise RuntimeError('\n'.join(e.toString() for e in window.viewport.errors()))
    window.tabs.setCurrentIndex(0);wait_ms(300);window.grab().save(str(screens/'01_welcome.png'))
    project=new_project();project.duration_s=1.
    save_project(project,OUTPUT/'example_project/hydrodynamic_geo.msatproj')
    window.install_project(load_project(OUTPUT/'example_project/hydrodynamic_geo.msatproj'))
    window.builder.fit();wait_ms(300)
    checks['graph_nodes']=len(window.builder.nodes)==21
    editor=window.inspector.findChild(QLineEdit,'hs_m');editor.setText('0.6')
    QTest.mouseClick(window.inspector.findChild(QPushButton,'apply_parameters'),Qt.MouseButton.LeftButton)
    checks['inspector_edit_binds_project']=window.project.graph.components[0].parameters['hs_m']==.6
    save_project(window.project,OUTPUT/'example_project/hydrodynamic_geo.msatproj')
    checks['node_labels_visible']=all(len(n.labels)==3 and n.labels[0].toPlainText() for n in window.builder.nodes.values())
    window.grab().save(str(screens/'02_model_builder.png'))
    window.speed.setCurrentText('1x');start=time.monotonic();before=len(window.tick_intervals);window.run()
    wait_ms(100);window.pause();wait_ms(150);checks['pause']=window.controller.state=='PAUSED'
    window.resume()
    while window.controller.thread.is_alive() and time.monotonic()-start<30:wait_ms(50)
    checks['worker_complete']=window.controller.state=='COMPLETED'
    checks['gui_heartbeat_during_worker']=len(window.tick_intervals)-before>10
    print('Live GUI timers:',len(window.tick_intervals)-before,'callback durations:',window.frame_costs[-20:],flush=True)
    checks['physics_telemetry']=window.last_row is not None and window.last_row['time_s']>0
    checks['edited_parameter_reaches_physics']=window.controller.metadata.get('configuration',{}).get('waves',{}).get('hs_m')==.6
    if not checks['worker_complete']:
        window.controller.stop();window.controller.thread.join(5)
        raise RuntimeError(window.controller.error or 'worker timeout')
    run_folder=window.controller.run_folder
    replay=Replay.load(run_folder/'results.csv');checks['replay_matches_run']=replay.rows==window.controller.bus.all_rows()
    # Replay a prior full 0.3 result, not fabricated data; live run already checked above.
    window.load_replay(ROOT/'outputs/hydrodynamic_seakeeping_demo/results.csv');window.pause();window.seek_replay(5000);wait_ms(600)
    checks['actual_joint_truth']=abs(window.last_row['antenna_azimuth_rad']-window.replay.rows[window.replay.position]['antenna_azimuth_rad'])<1e-14
    checks['replay_metadata_label']='Hs 1.0 m' in window.sea_label.text()
    # Active replay cadence measured separately from first-use shader/font setup.
    window.replay.playing=True;window.tick_intervals=[];window.frame_costs=[]
    wait_ms(2000);window.replay.playing=False
    active_intervals=list(window.tick_intervals);active_costs=list(window.frame_costs)
    for index,name in [(2,'03_3d_simulator.png'),(3,'04_analysis.png'),(4,'05_data.png'),(5,'06_validation.png')]:
        window.tabs.setCurrentIndex(index);wait_ms(400);window.grab().save(str(screens/name))
        if index==3:
            x,y=window.analysis.curves[0][0].getData()
            # 0.4.1 explicitly requires degree display; preserve the original
            # absolute tolerance and raw-row comparison, converting units only.
            checks['analysis_receives_telemetry']=len(x)>1 and abs(y[-1]-window.last_row['vessel_roll_rad']*180/np.pi)<1e-14
        if index==4:checks['data_full_resolution']=window.data_model.rowCount()==len(window.replay.rows)
    window.tabs.setCurrentIndex(2);window.camera.setCurrentText('Antenna Close-Up');wait_ms(300)
    window.grab().save(str(screens/'07_antenna_closeup.png'))
    frame=window.viewport.grabFramebuffer();checks['3d_framebuffer']=not frame.isNull()
    frame.save(str(screens/'viewport_framebuffer.png'))
    window.replay=None;window.reset();checks['reset']=window.controller.state=='READY'
    window.project.duration_s=1.;window.run();wait_ms(100);window.stop()
    stop_start=time.monotonic()
    while window.controller.thread.is_alive() and time.monotonic()-stop_start<10:wait_ms(50)
    checks['safe_stop']=window.controller.state=='STOPPED'
    costs=np.array(window.frame_costs);intervals=np.array(window.tick_intervals)
    performance=dict(target_refresh_ms=33,measured_event_interval_median_ms=float(np.median(intervals)*1000),
        measured_event_interval_p95_ms=float(np.percentile(intervals,95)*1000),
        gui_callback_p95_ms=float(np.percentile(costs,95)*1000),telemetry_updates=window.viewport.frame_updates,
        gui_callback_max_ms=float(np.max(costs)*1000),
        active_replay_interval_median_ms=float(np.median(active_intervals)*1000),
        active_replay_callback_p95_ms=float(np.percentile(active_costs,95)*1000),
        note='Measured Qt timer/callback cadence, NOT GPU presentation FPS. Includes preparation, screenshots, replay and tab switches.')
    checks={key:bool(value) for key,value in checks.items()}
    (OUTPUT/'gui_test_report.json').write_text(json.dumps(dict(passed=all(checks.values()),checks=checks),indent=2),encoding='utf-8')
    (OUTPUT/'performance_report.json').write_text(json.dumps(performance,indent=2),encoding='utf-8')
    (OUTPUT/'integration_test_report.json').write_text(json.dumps(dict(passed=checks['worker_complete'] and checks['replay_matches_run'],
        run_folder=str(run_folder),samples=len(replay.rows),checks=checks),indent=2),encoding='utf-8')
    window.dirty=False;window.close();app.processEvents()
    print(json.dumps(checks,indent=2));assert all(checks.values())


if __name__=='__main__':run()

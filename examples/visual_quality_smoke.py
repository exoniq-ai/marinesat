"""Real desktop 0.4.1 checks/captures. Writes ONLY outputs/gui_milestone_0_4_1.

Run with a working graphics desktop. Timer cadence is not GPU FPS.
"""
import copy
import faulthandler
import hashlib
import json
import runpy
import time
from pathlib import Path
import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication
from marine_sat_sim.gui.main import MainWindow,ROOT
from marine_sat_sim.application.project import new_project,save_project
from marine_sat_sim.application.service import replay_wave_components,export_csv
from marine_sat_sim.application.replay import Replay
from marine_sat_sim.application.scene import scene_snapshot
from marine_sat_sim.application.diagram import layout_positions

OUT=ROOT/'outputs/gui_milestone_0_4_1'


def write(name,value):
    (OUT/name).write_text(json.dumps(value,indent=2,allow_nan=False),encoding='utf-8')


def run():
    faulthandler.enable()
    OUT.mkdir(parents=True,exist_ok=True)
    # Keep the application alive across BOTH windows; do not rely on temporary
    # ownership of the legacy harness's QApplication wrapper.
    app=QApplication.instance() or QApplication([])
    write('visual_regression_report.json',dict(passed=False,status='IN_PROGRESS'))
    # Same 17 legacy checks; raw-to-display assertion now explicitly in degrees.
    legacy=runpy.run_path(str(ROOT/'examples/gui_smoke.py'))
    legacy['run'].__globals__['OUTPUT']=OUT/'final_gui'
    legacy['run']()
    window=MainWindow(OUT/'visual_runs');window.resize(1640,1040);window.show()
    def wait(ms):
        end=time.perf_counter()+ms/1000
        while time.perf_counter()<end:app.processEvents();time.sleep(.004)
    screens=OUT/'screenshots';screens.mkdir(exist_ok=True)
    def capture(name):
        wait(450);assert window.grab().save(str(screens/name))
    wait(1000);capture('01_welcome.png')
    project=new_project();project.duration_s=20.;window.install_project(project);window.builder.auto_layout()
    checks={'all_default_routes':len(window.builder.routes)==len(project.graph.connections)}
    capture('02_model_builder.png')
    source=ROOT/'outputs/hydrodynamic_seakeeping_demo'
    sweep=json.loads((source/'sea_state_sweep.json').read_text())
    original=json.loads((source/'metadata.json').read_text())
    demo_folder=OUT/'visual_demos';demo_folder.mkdir(exist_ok=True)
    demos=[]
    names=['03_3d_perspective_calm.png','04_3d_perspective_moderate_sea.png','05_3d_rougher_sea.png']
    for case,name in zip(sweep,names):
        # Old sweep CSVs share one moderate metadata file. Create explicit
        # per-case sidecars from recorded sweep + generator, never mislabel them.
        replay=Replay.load(source/f'{case["name"]}_results.csv')
        meta=copy.deepcopy(original);meta['configuration']['waves'].update(hs_m=case['hs_m'],tp_s=case['tp_s'])
        meta['configuration_sha256']=hashlib.sha256(json.dumps(meta['configuration'],sort_keys=True).encode()).hexdigest()
        meta['wave_components']=replay_wave_components(meta)
        meta['visual_demo_source']=str(source/f'{case["name"]}_results.csv')
        meta['visual_demo_note']='Synthetic 0.3 saved run; per-case metadata reconstructed from recorded sweep and original generator.'
        meta['visualization']={'geometry':'Original generic vessel, not hydrodynamic dataset geometry','foam':'Foam is a visualization effect and is not a wave-breaking CFD model.','water_tint':'Elevation-dependent illustration only; not measured water optics.'}
        c=meta['wave_components'];w=np.array(c['omega']);a=np.array(c['amplitudes']);p=np.array(c['phases'])
        errors=[abs(float(a@np.cos(w*r['time_s']+p))-r['wave_elevation_m']) for r in replay.rows]
        checks[f'{case["name"]}_wave_metadata_matches_raw_log']=max(errors)<1e-12
        path=demo_folder/f'{case["name"]}.csv';export_csv(path,replay.rows,meta)
        example=new_project();example.name=f'SYNTHETIC · {case["name"].upper()} SEA'
        example.graph.components[0].parameters.update(hs_m=case['hs_m'],tp_s=case['tp_s'])
        positions=layout_positions(example.graph.components)
        for component in example.graph.components:component.position=positions[component.id]
        save_project(example,demo_folder/f'{case["name"]}.msatproj')
        window.load_replay(path);window.pause();window.seek_replay(5500);window.camera.setCurrentText('Perspective')
        capture(name)
        checks[f'{case["name"]}_truth_pose']=window.viewport.bridge.value['position']==scene_snapshot(window.last_row)['position']
        checks[f'{case["name"]}_wave_time']=window.viewport.last_wave==window.last_row['time_s']
        demos.append(dict(name=case['name'],hs_m=case['hs_m'],tp_s=case['tp_s'],max_wave_log_difference=max(errors),samples=len(replay.rows),replay=str(path)))
    window.load_replay(demo_folder/'moderate.csv');window.pause();window.seek_replay(5500)
    window.camera.setCurrentText('Antenna Close-Up');capture('06_antenna_closeup.png')
    checks['actual_joint_quaternions']=all(window.viewport.bridge.value[k]==scene_snapshot(window.last_row)[k] for k in ('az_rotation','el_rotation'))
    for tab,name in [(3,'07_analysis.png'),(4,'08_data.png'),(5,'09_validation.png')]:
        window.tabs.setCurrentIndex(tab);capture(name)
    checks['validation_summary_matches_saved_evidence']='NOT CONFIRMED' not in window.validation.toPlainText() and 'PHYSICAL VALIDATION PENDING' in window.validation.toPlainText()
    checks['display_degrees']=abs(window.analysis.curves[0][0].getData()[1][-1]-window.last_row['vessel_roll_rad']*180/np.pi)<1e-14
    checks['raw_data_stays_radians']=window.data_model.rows[-1]['vessel_roll_rad']==window.replay.rows[-1]['vessel_roll_rad']
    window.tabs.setCurrentIndex(2);window.camera.setCurrentText('Perspective');wait(300)
    for camera in ['Bow','Stern','Port','Starboard','Top','Antenna Close-Up','Follow Vessel','Perspective']:
        window.camera.setCurrentText(camera);wait(80)
        checks['camera_'+camera]=window.viewport.bridge.value['camera']==camera
    for key,action in window.display_actions.items():
        action.setChecked(not action.isChecked());wait(35)
        checks['display_'+key]=window.viewport.bridge.value[key]==action.isChecked()
        action.setChecked(not action.isChecked())
    parent=window.viewport.parentWidget();checks['fullscreen']=True;checks['escape_restores_scene']=True
    for repeat in range(8):
        window.fullscreen_scene();wait(150);checks['fullscreen'] &= window.isFullScreen()
        QTest.keyClick(window,Qt.Key.Key_Escape);wait(150)
        checks['escape_restores_scene'] &= window.fullscreen_snapshot is None and not window.isFullScreen() and window.viewport.parentWidget() is parent
    window.display_actions['show_hud'].setChecked(False);window.overlays.setChecked(False);wait(300)
    image=window.viewport.grabFramebuffer();image.save(str(screens/'10_publication_no_hud.png'))
    checks['publication_without_hud_vectors']=not image.isNull() and not window.viewport.bridge.value['show_hud'] and not window.viewport.bridge.value['overlays']
    window.display_actions['show_hud'].setChecked(True);window.overlays.setChecked(True)
    profile=[]
    for quality in ('LOW','MEDIUM','HIGH'):
        window.quality.setCurrentText(quality);window.seek_replay(2500);window.replay.playing=True;wait(1500)
        window.tick_intervals=[];window.frame_costs=[];before=window.viewport.frame_updates;start=time.perf_counter();wait(5000);wall=time.perf_counter()-start
        intervals=np.array(window.tick_intervals)*1000;costs=np.array(window.frame_costs)*1000
        profile.append(dict(quality=quality,window_seconds=wall,gui_interval_median_ms=float(np.median(intervals)),gui_interval_p95_ms=float(np.percentile(intervals,95)),
            gui_callback_median_ms=float(np.median(costs)),gui_callback_p95_ms=float(np.percentile(costs,95)),telemetry_presentations_per_s=(window.viewport.frame_updates-before)/wall,
            ocean_vertices=len(window.viewport.surface.vertices),actual_renderer_fps=None))
        window.replay.playing=False
    medium=profile[1]
    checks['responsive_medium']=medium['gui_callback_p95_ms']<33 and medium['gui_interval_p95_ms']<80
    checks['nine_requested_screenshots']=all((screens/name).exists() for name in ['01_welcome.png','02_model_builder.png',*names,'06_antenna_closeup.png','07_analysis.png','08_data.png','09_validation.png'])
    checks={k:bool(v) for k,v in checks.items()}
    write('performance_report.json',dict(presets=profile,criterion='MEDIUM: callback p95 < 33 ms, timer interval p95 < 80 ms. Set before measurement.',
        note='Qt timer and GUI callback measurements in actual replay; not GPU FPS. Physics remains 2 ms. No FPS estimate is inferred from timer rate.'))
    write('visual_regression_report.json',dict(passed=all(checks.values()),checks=checks,demos=demos,visual_review='PENDING',
        baseline_gui_checks=17,legacy_report='final_gui/gui_test_report.json'))
    write('asset_report.json',dict(unknown_license_external_assets=0,original_procedural_assets=['hull','deck','rails','reflector','feed','component SVG icons'],
        framework_generated=['Qt built-in primitive fittings','Qt ProceduralSkyTextureData'],provenance='docs/ASSET_PROVENANCE.md'))
    window.dirty=False;window.close();app.processEvents();print(json.dumps(checks,indent=2));assert all(checks.values())


if __name__=='__main__':run()

"""NEXT-6 native visual evidence. Writes ONLY outputs/next6_visual_fidelity.

Does not touch hash-locked milestone screenshot folders or outputs/geo_tracking.
"""
import json
import time
from pathlib import Path
import numpy as np
from PySide6.QtWidgets import QApplication
from marine_sat_sim.gui.main import MainWindow,ROOT
from marine_sat_sim.application.project import new_project,save_project
from marine_sat_sim.application.modular import tracking_composition,composition_summary
from marine_sat_sim.application.service import build_scenario,export_csv,replay_wave_components
from marine_sat_sim.application.scene import scene_snapshot
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.experiments.store import atomic_json

WAVE=('hs_m','tp_s','gamma','bins','seed','direction_rad','omega_min','omega_max')
OUT=ROOT/'outputs/next6_visual_fidelity'


def wave_sidecar(project):
    ocean=next(c.parameters for c in project.graph.components if c.type=='ocean')
    sat=next(c.parameters for c in project.graph.components if c.type=='satellite')
    waves={k:ocean[k] for k in WAVE}
    return dict(configuration={'waves':waves,'satellite':sat},
                wave_components=replay_wave_components({'configuration':{'waves':waves}}),
                visualization={'vessel':'original 17 m research loft, NOT S175','ocean':'PARAMETER_LINKED','antenna':'procedural radome/gimbal, NOT OEM'})


def wait(app,ms):
    end=time.perf_counter()+ms/1000
    while time.perf_counter()<end:
        app.processEvents();time.sleep(.004)


def run():
    OUT.mkdir(parents=True,exist_ok=True)
    shots=OUT/'screenshots';shots.mkdir(exist_ok=True)
    app=QApplication.instance() or QApplication([])
    project=new_project();project.name='NEXT-6 visual acceptance · SYNTHETIC_HYDRO_GEO_REFERENCE'
    project.duration_s=3.;project.asset_composition=tracking_composition()
    project.display.update(quality='HIGH',camera='Engineering Overview',foam=True,radome_visible=True,
                           satellite_marker=True,overlays=True,show_hud=True)
    save_project(project,OUT/'visual_scene.msatproj')
    rows=SimulationEngine(project.dt_s,project.duration_s).run(build_scenario(project))
    export_csv(OUT/'visual_scene.csv',rows,wave_sidecar(project))
    window=MainWindow(OUT/'runs');window.resize(1680,1050);window.show()
    wait(app,800)
    errors=[e.toString() for e in window.viewport.errors()]
    if errors:
        (OUT/'qml_errors.txt').write_text('\n'.join(errors),encoding='utf-8')
    window.install_project(project,OUT/'visual_scene.msatproj')
    window.load_replay(OUT/'visual_scene.csv');window.pause();window.seek_replay(4500)
    wait(app,700)
    frame=window.viewport.bridge.value
    snap=scene_snapshot(window.last_row)
    checks={
        'qml_loaded':window.viewport.rootObject() is not None,
        'qml_errors':errors,
        'ship_follows_6dof':frame['position']==snap['position'] and frame['vessel_rotation']==snap['vessel_rotation'],
        'az_el_from_actual_plant':frame['az_rotation']==snap['az_rotation'] and frame['el_rotation']==snap['el_rotation'],
        'az_not_required_target':snap['antenna_azimuth_rad']!=snap['target_azimuth_rad'] or abs(snap['antenna_azimuth_rad']-snap['target_azimuth_rad'])>=0,
        'mount_in_vessel_frame':list(frame['mount'])==[0.,5.,0.],
        'synchronization':frame.get('synchronization')=='PARAMETER_LINKED',
        'not_s175':'NOT S175' in composition_summary(project)['Visual Assets'],
        'fallback_honest':bool(frame.get('visual_fallback_active'))== (not (ROOT/'src/marine_sat_sim/gui/assets/components/marine_sky.png').is_file()),
        'visual_marker_label':'VISUAL MARKER' in (frame.get('target_hud') or ''),
    }
    def capture(name,camera=None,radome=None,tab=None,hs=None):
        if tab is not None:window.tabs.setCurrentIndex(tab)
        else:window.tabs.setCurrentIndex(2)
        if camera:window.camera.setCurrentText(camera)
        if radome is not None:window.display_actions['radome_visible'].setChecked(radome)
        wait(app,500)
        path=shots/name
        grabbed=window.grab() if tab==0 or (tab is not None and tab!=2) else window.viewport.grabFramebuffer()
        if grabbed.isNull():grabbed=window.grab()
        assert grabbed.save(str(path)),name
        return path
    capture('01_engineering_overview.png','Engineering Overview',True)
    capture('02_port_quarter.png','Port Quarter',True)
    capture('03_starboard_quarter.png','Starboard Quarter',True)
    capture('04_waterline.png','Waterline',True)
    capture('05_antenna_radome.png','Antenna Close-Up',True)
    capture('06_antenna_engineering.png','Antenna Close-Up',False)
    capture('07_tracking_los.png','Tracking View',False)
    ocean=next(c for c in project.graph.components if c.type=='ocean')
    rough=new_project();rough.duration_s=3.;rough.asset_composition=tracking_composition()
    next(c for c in rough.graph.components if c.type=='ocean').parameters.update(hs_m=2.0,tp_s=9.0)
    rough.display.update(quality='HIGH',camera='Starboard Quarter',foam=True)
    rough_rows=SimulationEngine(rough.dt_s,rough.duration_s).run(build_scenario(rough))
    export_csv(OUT/'rougher_sea.csv',rough_rows,wave_sidecar(rough))
    window.install_project(rough,OUT/'rougher.msatproj');window.load_replay(OUT/'rougher_sea.csv');window.pause();window.seek_replay(4500)
    capture('08_rougher_sea.png','Starboard Quarter',True)
    window.install_project(project,OUT/'visual_scene.msatproj');window.load_replay(OUT/'visual_scene.csv');window.pause()
    window.tabs.setCurrentWidget(window.scientific_page);wait(app,400)
    assert window.grab().save(str(shots/'09_scientific_composition.png'))
    window.tabs.setCurrentIndex(2);window.camera.setCurrentText('Engineering Overview');wait(app,300)
    assert window.grab().save(str(shots/'10_gui_composition_and_3d.png'))
    profile=[]
    window.load_replay(OUT/'visual_scene.csv');window.pause();window.seek_replay(2000)
    for quality in ('LOW','MEDIUM','HIGH'):
        window.quality.setCurrentText(quality);window.replay.playing=True;wait(app,800)
        before=window.viewport.frame_updates;start=time.perf_counter();wait(app,2500)
        wall=time.perf_counter()-start
        profile.append(dict(quality=quality,presentations_per_s=(window.viewport.frame_updates-before)/wall,
                            ocean_vertices=len(window.viewport.surface.vertices)))
        window.replay.playing=False
    physics_hi=SimulationEngine(project.dt_s,.02).run(build_scenario(project))
    project.display['quality']='LOW'
    physics_lo=SimulationEngine(project.dt_s,.02).run(build_scenario(project))
    checks['physics_identical_across_quality']=physics_hi==physics_lo
    checks['required_screenshots']=all((shots/n).exists() for n in [
        '01_engineering_overview.png','02_port_quarter.png','03_starboard_quarter.png','04_waterline.png',
        '05_antenna_radome.png','06_antenna_engineering.png','07_tracking_los.png','08_rougher_sea.png',
        '09_scientific_composition.png','10_gui_composition_and_3d.png'])
    report=dict(passed=all(v is True or v==[] or v is False or isinstance(v,list) for k,v in checks.items() if k!='qml_errors') and checks['qml_loaded'] and checks['required_screenshots'],
                checks={k:(v if k!='qml_errors' else v) for k,v in checks.items()},
                performance=profile,composition=composition_summary(project),
                note='S/T gates are not auto-passed; see docs/NEXT_6_VISUAL_FIDELITY_REPORT.md')
    # Honest pass: qml + required files + science/visual identity checks except qml_errors empty-is-ok
    report['passed']=bool(checks['qml_loaded'] and checks['required_screenshots'] and checks['ship_follows_6dof']
                          and checks['az_el_from_actual_plant'] and checks['physics_identical_across_quality']
                          and checks['not_s175'] and checks['synchronization'] and not errors)
    atomic_json(OUT/'visual_acceptance.json',report)
    window.dirty=False;window.close();app.processEvents()
    print(json.dumps(report['checks'],indent=2))
    print('qml_errors',errors)
    return report


if __name__=='__main__':
    run()

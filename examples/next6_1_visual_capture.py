"""NEXT-6.1 native visual evidence. Writes ONLY outputs/next6_1_visual_fidelity.

Does not touch hash-locked milestone screenshot folders, outputs/geo_tracking,
or outputs/next6_visual_fidelity.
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
from marine_sat_sim.application.visual_geometry import production_hull,production_dish
from marine_sat_sim.core.simulation_engine import SimulationEngine

WAVE=('hs_m','tp_s','gamma','bins','seed','direction_rad','omega_min','omega_max')
OUT=ROOT/'outputs/next6_1_visual_fidelity'


def wave_sidecar(project):
    ocean=next(c.parameters for c in project.graph.components if c.type=='ocean')
    sat=next(c.parameters for c in project.graph.components if c.type=='satellite')
    waves={k:ocean[k] for k in WAVE}
    return dict(configuration={'waves':waves,'satellite':sat},
                wave_components=replay_wave_components({'configuration':{'waves':waves}}),
                visualization={'vessel':'CC0 SY Carola or procedural loft, NOT S175',
                               'ocean':'PARAMETER_LINKED','antenna':'GENERIC_MARITIME_VISUAL, NOT OEM'})


def wait(app,ms):
    end=time.perf_counter()+ms/1000
    while time.perf_counter()<end:
        app.processEvents();time.sleep(.004)


def run():
    OUT.mkdir(parents=True,exist_ok=True)
    shots=OUT/'screenshots';shots.mkdir(exist_ok=True)
    app=QApplication.instance() or QApplication([])
    project=new_project();project.name='NEXT-6.1 visual acceptance · SYNTHETIC_HYDRO_GEO_REFERENCE'
    project.duration_s=3.;project.asset_composition=tracking_composition()
    project.display.update(quality='HIGH',camera='Engineering Overview',foam=True,radome_visible=True,
                           satellite_marker=True,overlays=True,show_hud=True)
    save_project(project,OUT/'visual_scene.msatproj')
    rows=SimulationEngine(project.dt_s,project.duration_s).run(build_scenario(project))
    export_csv(OUT/'visual_scene.csv',rows,wave_sidecar(project))
    window=MainWindow(OUT/'runs');window.resize(1680,1050);window.show()
    wait(app,900)
    errors=[e.toString() for e in window.viewport.errors()]
    if errors:
        (OUT/'qml_errors.txt').write_text('\n'.join(errors),encoding='utf-8')
    window.install_project(project,OUT/'visual_scene.msatproj')
    window.load_replay(OUT/'visual_scene.csv');window.pause();window.seek_replay(4500)
    wait(app,900)
    frame=window.viewport.bridge.value
    snap=scene_snapshot(window.last_row)
    summary=composition_summary(project)
    checks={
        'qml_loaded':window.viewport.rootObject() is not None,
        'qml_errors':errors,
        'ship_follows_6dof':frame['position']==snap['position'] and frame['vessel_rotation']==snap['vessel_rotation'],
        'az_el_from_actual_plant':frame['az_rotation']==snap['az_rotation'] and frame['el_rotation']==snap['el_rotation'],
        'mount_in_vessel_frame':list(frame['mount'])==[0.,5.,0.],
        'synchronization':frame.get('synchronization')=='PARAMETER_LINKED',
        'not_s175':'NOT S175' in summary['Visual Assets'],
        'visual_physical_hydro':all(k in summary for k in ('Visual Vessel','Physical Vessel','Hydrodynamic Model')),
        'acquired_vessel':production_hull()['acquired'],
        'acquired_dish':production_dish()['acquired'],
        'archived_cc0_vessel':bool(production_hull().get('archived_cc0')),
        'visual_marker_label':'VISUAL MARKER' in (frame.get('target_hud') or ''),
    }
    def capture(name,camera=None,radome=None,tab=None):
        if tab is not None:window.tabs.setCurrentIndex(tab)
        else:window.tabs.setCurrentIndex(2)
        if camera:window.camera.setCurrentText(camera)
        if radome is not None:window.display_actions['radome_visible'].setChecked(radome)
        wait(app,600)
        path=shots/name
        grabbed=window.grab() if tab==0 or (tab is not None and tab!=2) else window.viewport.grabFramebuffer()
        if grabbed.isNull():grabbed=window.grab()
        assert grabbed.save(str(path)),name
        return path
    capture('01_engineering_overview.png','Engineering Overview',True)
    capture('02_port_quarter.png','Port Quarter',True)
    capture('03_starboard_quarter.png','Starboard Quarter',True)
    capture('04_waterline.png','Waterline',True)
    capture('05_bow.png','Bow',True)
    capture('06_stern.png','Stern',True)
    capture('07_antenna_radome.png','Antenna Close-Up',True)
    capture('08_antenna_engineering.png','Antenna Close-Up',False)
    capture('09_tracking_los.png','Tracking View',False)
    ocean=next(c for c in project.graph.components if c.type=='ocean')
    rough=new_project();rough.duration_s=3.;rough.asset_composition=tracking_composition()
    next(c for c in rough.graph.components if c.type=='ocean').parameters.update(hs_m=2.0,tp_s=9.0)
    rough.display.update(quality='HIGH',camera='Starboard Quarter',foam=True)
    rough_rows=SimulationEngine(rough.dt_s,rough.duration_s).run(build_scenario(rough))
    export_csv(OUT/'rougher_sea.csv',rough_rows,wave_sidecar(rough))
    window.install_project(rough,OUT/'rougher.msatproj');window.load_replay(OUT/'rougher_sea.csv');window.pause();window.seek_replay(4500)
    capture('10_rougher_sea.png','Starboard Quarter',True)
    window.install_project(project,OUT/'visual_scene.msatproj');window.load_replay(OUT/'visual_scene.csv');window.pause()
    window.tabs.setCurrentWidget(window.scientific_page);wait(app,400)
    assert window.grab().save(str(shots/'11_scientific_composition.png'))
    window.tabs.setCurrentIndex(2);window.camera.setCurrentText('Engineering Overview');wait(app,300)
    assert window.grab().save(str(shots/'12_gui_visual_physical_hydro.png'))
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
    names=['01_engineering_overview.png','02_port_quarter.png','03_starboard_quarter.png','04_waterline.png',
           '05_bow.png','06_stern.png','07_antenna_radome.png','08_antenna_engineering.png','09_tracking_los.png',
           '10_rougher_sea.png','11_scientific_composition.png','12_gui_visual_physical_hydro.png']
    checks['physics_identical_across_quality']=physics_hi==physics_lo
    checks['required_screenshots']=all((shots/n).exists() for n in names)
    report=dict(passed=checks['qml_loaded'] and checks['required_screenshots'] and checks['physics_identical_across_quality'],
                checks=checks,performance=profile,composition=summary,
                acquired=dict(vessel=production_hull()['acquired'],dish=production_dish()['acquired']))
    (OUT/'capture_report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))
    return report


if __name__=='__main__':
    run()

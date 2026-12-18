"""Connect to an explicitly selected owned review runtime; save fresh evidence."""
import argparse
import json
import math
import socket
import time
from pathlib import Path
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.live_visual_state import enrich
from marine_sat_sim.application.satellite_visual_selection import set_mode
from marine_sat_sim.application.vessel_visual_selection import set_visual,project_render_state
from marine_sat_sim.application.render_scene_state import to_bridge_message
from marine_sat_sim.components.catalog import generic_catalog
from marine_sat_sim.parametric.assembly import from_project,hot_swap
from marine_sat_sim.parametric.runs import run_configuration,compare_runs
from marine_sat_sim.parametric.presentation import visual_bindings
from marine_sat_sim.visualization.component_identity import selection_event
from marine_sat_sim.visualization.solar_time import earth_sun
from marine_sat_sim.visualization.runtime_transport import handshake
from marine_sat_sim.visualization.unreal_bridge import encode_message


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--port',type=int,required=True);parser.add_argument('--out',required=True)
    args=parser.parse_args();out=Path(args.out).resolve();out.mkdir(parents=True,exist_ok=False)
    project=new_project();project.duration_s=.2
    set_visual(project,'visual.vessel.generic-high-detail-offshore-unreal-v3')
    baseline=from_project(project,'2026-03-20T12:00:00Z')
    catalog=generic_catalog();motor=hot_swap(baseline,'az_motor',catalog.definitions['generic.motor.higher_k'])
    gear=hot_swap(baseline,'az_gearbox',catalog.definitions['generic.gearbox.12'])
    rows={name:run_configuration(config,out/name) for name,config in [('baseline',baseline),('motor',motor),('gear',gear)]}
    (out/'comparison.json').write_text(json.dumps(compare_runs(out/'baseline',out/'motor'),indent=2),encoding='utf-8')
    sock=socket.create_connection(('127.0.0.1',args.port),timeout=5)
    report=dict(handshake=handshake(sock),port=args.port,frames=[],physical_validation=False)
    def capture(name,config,row,component=None,epoch=None):
        mode='LOCAL_MARITIME_SKY' if component else 'EARTH_ORBIT_OVERVIEW'
        p=config.project.model_copy(deep=True);set_mode(p,mode)
        state=enrich(p,project_render_state(p,row),row)
        state.update(camera='ANTENNA_ENGINEERING' if component else 'EARTH_OVERVIEW',radome_visible=False,overlays=bool(component))
        state['earth_presentation']=earth_sun(epoch or config.epoch_utc,row['time_s'])
        state['component_visual_bindings']=visual_bindings(config)
        if component:state['component_selection']=selection_event(component)
        message=to_bridge_message(state,sequence=len(report['frames']),review_shot=name,capture_dir=str(out),probe=name)
        (out/(name+'.json')).write_text(json.dumps(message,indent=2),encoding='utf-8')
        sock.sendall(encode_message(message));deadline=time.monotonic()+90
        while time.monotonic()<deadline and not (out/(name+'.png')).is_file():time.sleep(.3)
        if not (out/(name+'.png')).is_file():raise TimeoutError('No rendered capture: '+name)
        probe=json.loads(Path(r'D:\MarineSat_Unreal\Cache\Temp\mount_probe.json').read_text(encoding='utf-8'))
        if probe['tag']!=name:raise ValueError('Readback does not match sent frame')
        (out/(name+'_readback.json')).write_text(json.dumps(probe,indent=2),encoding='utf-8')
        expected=message['vessel']
        assert abs(probe['vessel_root']['z']+expected['position_ned_m'][2]*100)<.01
        for axis in ('roll','pitch'):
            assert abs(probe['vessel_root'][axis]-expected[axis+'_deg'])<.001
        report['frames'].append(dict(name=name,actual_azimuth_rad=row['antenna_azimuth_rad'],
            actual_elevation_rad=row['antenna_elevation_rad'],sun=state['earth_presentation']))
        print('CAPTURED '+name,flush=True)
    try:
        capture('01_MOTOR_A',baseline,rows['baseline'][-1],'component.az_motor')
        capture('02_MOTOR_B',motor,rows['motor'][-1],'component.az_motor')
        capture('03_GEAR_A',baseline,rows['baseline'][-1],'component.az_gearbox')
        capture('04_GEAR_B',gear,rows['gear'][-1],'component.az_gearbox')
        capture('05_EARTH_NOON',baseline,rows['baseline'][-1])
        # Explicit alternative simulation UTC epoch; recorded plant sample is unchanged.
        capture('06_EARTH_MIDNIGHT',baseline,rows['baseline'][-1],epoch='2026-03-21T00:00:00Z')
        report['status']='RENDERED_EXTERNAL_REVIEW_REQUIRED'
    except Exception as exc:
        report['status']='PARTIAL';report['error']=str(exc);raise
    finally:
        sock.close();(out/'runtime_review.json').write_text(json.dumps(report,indent=2),encoding='utf-8')


if __name__=='__main__':main()

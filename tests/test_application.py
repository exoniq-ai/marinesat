"""Headless application gates, independent of optional Qt dependencies."""
import json
import time
from pathlib import Path
import numpy as np
import pytest
from scipy.io import loadmat
from scipy.spatial.transform import Rotation
from marine_sat_sim.application.project import new_project,save_project,load_project,Parameter,REGISTRY,Connection,parameter_snapshot
from marine_sat_sim.application.service import SimulationController,build_scenario,run_metadata,export_csv,export_mat,validation_evidence,telemetry
from marine_sat_sim.application.replay import Replay
from marine_sat_sim.application.scene import P,scene_snapshot
from marine_sat_sim.core.simulation_engine import SimulationEngine


def wait(controller,timeout=20):
    controller.thread.join(timeout)
    assert not controller.thread.is_alive()
    assert controller.state!='ERROR',controller.error


def test_graph_roundtrip(tmp_path):
    project=new_project();project.graph.components[0].position=(37.,19.)
    path=tmp_path/'portable.msatproj';save_project(project,path)
    restored=load_project(path)
    assert restored==project
    restored.validate_project(True)
    assert json.loads(path.read_text())['schema_version']==1


@pytest.mark.parametrize('value',[-1,float('nan'),float('inf'),'abc',True])
def test_parameter_rejection(value):
    with pytest.raises(ValueError):REGISTRY['ocean'].parameters[0].validate(value)


def test_units_and_readonly():
    assert REGISTRY['az_motor'].parameters[0].unit=='ohm'
    with pytest.raises(ValueError):REGISTRY['az_motor'].parameters[0].validate(3.)
    assert parameter_snapshot(new_project())['ocean']['hs_m']['provenance']=='synthetic'
    with pytest.raises(ValueError):REGISTRY['ocean'].parameters[3].validate(18.5)


def test_registry_and_connection():
    project=new_project();assert not REGISTRY['rf'].available
    with pytest.raises(ValueError):project.graph.connect(Connection(source='ocean',source_port='wave',target='pid',target_port='imu'))
    with pytest.raises(ValueError):project.graph.connect(project.graph.connections[0])
    project.graph.remove('ocean')
    with pytest.raises(ValueError):project.validate_project(True)


def test_project_corruption_rejected(tmp_path):
    path=tmp_path/'bad.msatproj';path.write_text('{invalid')
    with pytest.raises(ValueError):load_project(path)
    project=new_project();project.graph.components[0].parameters['invented']=1
    with pytest.raises(ValueError):save_project(project,path)


def test_scenario_parameter_binding():
    project=new_project();project.duration_s=.04
    project.graph.components[0].parameters['hs_m']=.4
    next(c for c in project.graph.components if c.type=='satellite').parameters['longitude_deg']=45.
    scenario=build_scenario(project)
    assert scenario.waves.parameters.hs_m==.4
    assert scenario.satellite.longitude_rad==pytest.approx(np.deg2rad(45))
    assert scenario.axes[0].motor.parameters.resistance_ohm==2.


@pytest.fixture(scope='module')
def run_case(tmp_path_factory):
    project=new_project();project.duration_s=.12
    controller=SimulationController(tmp_path_factory.mktemp('runs'));controller.start(project);wait(controller)
    return project,controller


def test_integration_and_replay(run_case,tmp_path):
    project,controller=run_case;rows=controller.bus.all_rows()
    assert len(rows)==61
    assert rows[-1]['vessel_heave_m']!=0
    for key in ['antenna_azimuth_rad','antenna_elevation_rad','az_motor_current_A','pointing_error_deg']:assert np.isfinite(rows[-1][key])
    assert rows[-1]['az_motor_current_A']!=0
    replay=Replay.load(controller.run_folder/'results.csv')
    assert replay.seek(.12)==rows[-1]
    exported=tmp_path/'export.csv';export_csv(exported,rows,controller.metadata)
    assert Replay.load(exported).rows==rows
    assert controller.metadata['physical_validation'] is False


def test_engine_equivalence(run_case):
    project,controller=run_case
    original=SimulationEngine(.002,.12).run(build_scenario(project))
    for expected,actual in zip(original,controller.bus.all_rows()):
        for key in expected:assert actual[key]==pytest.approx(expected[key],abs=1e-14)


def test_mat_roundtrip(run_case,tmp_path):
    _,controller=run_case;rows=controller.bus.all_rows();path=tmp_path/'data.mat'
    export_mat(path,rows,controller.metadata);mat=loadmat(path,simplify_cells=True)
    np.testing.assert_array_equal(mat['time'],[r['time_s'] for r in rows])
    np.testing.assert_array_equal(mat['motor_az']['az_motor_current_A'],[r['az_motor_current_A'] for r in rows])
    assert json.loads(mat['metadata']['json'])['run_id']==controller.metadata['run_id']


def test_lifecycle(tmp_path):
    project=new_project();project.duration_s=1.
    controller=SimulationController(tmp_path);controller.set_speed(.25);controller.start(project)
    controller.pause();assert controller.state=='PAUSED'
    with pytest.raises(ValueError):controller.start(project)
    with pytest.raises(ValueError):controller.reset()
    controller.resume();controller.stop();wait(controller)
    assert controller.state=='STOPPED'
    controller.reset();assert controller.state=='READY'
    with pytest.raises(ValueError):controller.pause()


def test_run_metadata_and_validation(tmp_path):
    a=run_metadata(new_project());b=run_metadata(new_project());assert a['run_id']!=b['run_id']
    assert not validation_evidence(tmp_path/'missing.json')['available']
    assert validation_evidence(Path('outputs/hydrodynamic_seakeeping_demo/acceptance.json'))['evidence']['passed']


def reference_row():
    return {**{f'vessel_{x}_m':0. for x in ['surge','sway','heave']},
        **{f'vessel_{x}_rad':0. for x in ['roll','pitch','yaw']},'antenna_azimuth_rad':0.,'antenna_elevation_rad':0.,
        'target_azimuth_rad':0.,'target_elevation_rad':0.}


@pytest.mark.parametrize('angle,axis,expected',[('roll',[0,1,0],[0,-1,0]),('pitch',[1,0,0],[0,1,0]),('yaw',[1,0,0],[0,0,1])])
def test_renderer_frame_signs(angle,axis,expected):
    row=reference_row();row['vessel_'+angle+'_rad']=np.pi/2
    w,x,y,z=scene_snapshot(row)['vessel_rotation'];matrix=Rotation.from_quat([x,y,z,w]).as_matrix()
    np.testing.assert_allclose(matrix@(P@axis),expected,atol=1e-14)


def test_actual_joint_and_target_vectors():
    row=reference_row();row.update(antenna_azimuth_rad=np.pi/2,target_azimuth_rad=0.)
    frame=scene_snapshot(row)
    np.testing.assert_allclose(frame['boresight'],[0,0,1],atol=1e-14)
    np.testing.assert_allclose(frame['target'],[1,0,0],atol=1e-14)
    row.update(antenna_azimuth_rad=0.,antenna_elevation_rad=np.pi/2)
    np.testing.assert_allclose(scene_snapshot(row)['boresight'],[0,1,0],atol=1e-14)


def test_replay_rejects_missing_and_invalid(run_case):
    with pytest.raises(ValueError):Replay([{'time_s':0.}])
    _,controller=run_case;rows=controller.bus.all_rows()
    with pytest.raises(ValueError):Replay([rows[1],rows[0]])


def test_project_boolean_and_bad_wave_metadata():
    from marine_sat_sim.application.project import Project
    from marine_sat_sim.application.service import validated_wave_components
    data=new_project().model_dump();data['graph']['components'][0]['parameters']['hs_m']=True
    with pytest.raises(ValueError):Project.model_validate(data)
    with pytest.raises(ValueError):validated_wave_components({'wave_components':{'omega':[1.],'amplitudes':[-1.],'phases':[0.],'direction_rad':0}})
    assert validated_wave_components({}) is None

"""0.5.1 component architecture and existing-physics binding gates."""
import json
import numpy as np
import pytest
from marine_sat_sim.application.project import new_project,save_project,load_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.components.models import *
from marine_sat_sim.components.catalog import *
from marine_sat_sim.components.compatibility import *
from marine_sat_sim.components.service import *
from marine_sat_sim.components.binding import InstalledIMU,validate_definition
from marine_sat_sim.experiments.models import ExperimentDefinition,ScenarioDefinition,RunConfiguration,SeedPolicy,compile_runs
from marine_sat_sim.experiments.store import Store


def short():
    p=new_project();p.duration_s=.04;return p


def rows(project):return SimulationEngine(project.dt_s,project.duration_s).run(build_scenario(project))


def test_component_definition_instance_roundtrip():
    a=assembly_for(new_project());assert AssemblyConfiguration.model_validate_json(a.model_dump_json())==a
    assert len(a.instances)==15 and len(a.definitions)>=21
    for d in a.definitions.values():
        assert ComponentDefinition.model_validate_json(d.model_dump_json())==d;validate_definition(d)
        assert d.manufacturer is None and d.provenance.physical_validation=='NOT PERFORMED'


@pytest.mark.parametrize('category',[Category.MOTOR,Category.IMU,Category.ENCODER,Category.GEARBOX,Category.CURRENT_SENSOR])
def test_catalog_search_filters(category):
    catalog=generic_catalog();results=catalog.search(category=category,physics_active=True)
    assert len(results)>=2 and all(d.category==category for d in results)
    assert catalog.search('not-a-component')==[]
    assert catalog.search(has_documentation=True)==[]


def test_stable_graph_and_hierarchy_ids():
    p=new_project();a=assembly_for(p)
    assert set(a.instances)<={c.id for c in p.graph.components}
    assert a.instances['dish'].parent_instance_id=='el_axis'
    assert a.instances['el_axis'].parent_instance_id=='az_axis'
    assert a.instances['az_motor'].id=='az_motor'
    data=a.model_dump();data['instances']['vessel']['parent_instance_id']='dish'
    with pytest.raises(ValueError,match='cycle'):AssemblyConfiguration.model_validate(data)


def test_default_migration_exact_physics():
    p=short();q=p.model_copy(deep=True);q.engineering=assembly_for(p)
    assert rows(p)==rows(q)


def test_motor_replacement_changes_physics_not_waves():
    p=short();q=replace(p,'az_motor',generic_catalog().definitions['generic.motor.higher_k'])
    a=rows(p);b=rows(q)
    wavekeys=[k for k in a[0] if k.startswith('wave_')]
    assert all(x[k]==y[k] for x,y in zip(a,b) for k in wavekeys)
    assert any(x['az_motor_current_A']!=y['az_motor_current_A'] for x,y in zip(a,b))
    assert build_scenario(q).axes[0].motor.parameters.kt_Nm_A==.3
    assert build_scenario(p).axes[0].motor.parameters.kt_Nm_A==.2


def test_lower_rotor_inertia_binds_actual_rigid_body():
    q=replace(short(),'az_motor',generic_catalog().definitions['generic.motor.lower_inertia'])
    s=build_scenario(q);assert s.mechanism.bodies[4].inertia_com_kg_m2[2][2]==.001
    q.experiment_overrides={'gearbox.ratio':12,'pid.Kp':70}
    s=build_scenario(q);assert s.mechanism.bodies[4].inertia_com_kg_m2[2][2]==.001
    assert s.plant.ratios[0]==12 and s.mechanism.bodies[4].coordinate_multiplier==12


@pytest.mark.parametrize('definition_id,kind',[('generic.encoder.16384','encoder'),('generic.imu.lower_noise','imu'),('generic.current_sensor.lower_noise','current_sensor'),('generic.gearbox.12','gearbox')])
def test_sensor_and_gear_binding(definition_id,kind):
    q=replace(short(),kind,generic_catalog().definitions[definition_id]);s=build_scenario(q)
    if kind=='encoder':assert s.encoders[0].parameters.counts_per_revolution==16384
    elif kind=='imu':assert s.imu.parameters.gyro_noise_std==.00005
    elif kind=='current_sensor':assert s.current_sensors[1].parameters.noise_std_A==.001
    else:assert list(s.plant.ratios)==[12,12]


def test_compatibility_states_explanations():
    a=assembly_for(new_project());d=a.definitions['generic.motor.baseline'];slot=a.slots['az_motor.slot']
    assert compatibility(d,slot).state=='COMPATIBLE'
    bad=d.model_copy(deep=True);bad.interfaces[0].semantics='different-shaft'
    assert compatibility(bad,slot).state=='INCOMPATIBLE'
    bad=d.model_copy(deep=True);bad.interfaces[1].minimum_voltage_V=48
    r=compatibility(bad,slot);assert r.state=='INCOMPATIBLE' and any('Bus 24' in reason for reason in r.reasons)
    unknown=d.model_copy(deep=True);unknown.envelope_m=None
    assert compatibility(unknown,slot).state=='UNKNOWN'
    custom=custom_definition(d,'Test',{},'User supplied')
    assert compatibility(custom,slot).state=='CONDITIONALLY COMPATIBLE'


def test_signal_interface_mismatch():
    a=assembly_for(new_project());d=a.definitions['generic.encoder.65536'].model_copy(deep=True);d.interfaces[1].protocol='CAN'
    assert compatibility(d,a.slots['encoder.slot']).state=='INCOMPATIBLE'


def test_replacement_atomic_reversible_history(tmp_path):
    p=short();q=replace(p,'az_motor',generic_catalog().definitions['generic.motor.higher_k'])
    assert p.engineering is None and len(q.engineering.history)==1
    original_id=q.engineering.instances['az_motor'].id
    save_project(q,tmp_path/'changed.msatproj');restored=load_project(tmp_path/'changed.msatproj')
    assert restored==q and restored.engineering.instances['az_motor'].id==original_id
    reversed_project=undo(q);assert reversed_project.engineering.instances['az_motor'].definition_id=='generic.motor.baseline'
    assert len(reversed_project.engineering.history)==2 and rows(p)==rows(reversed_project)


def test_incompatible_replacement_rolls_back_and_blocks_run():
    p=short();d=generic_catalog().definitions['generic.motor.baseline'].model_copy(deep=True);d.id='bad';d.interfaces[1].required_current_A=10
    with pytest.raises(ValueError):replace(p,'az_motor',d,acknowledge=True)
    assert p.engineering is None
    p.engineering=assembly_for(p);p.engineering.definitions[d.id]=d;p.engineering.instances['az_motor'].definition_id=d.id
    with pytest.raises(ValueError,match='incompatible'):p.validate_project(True)


def test_custom_motor_parameters_and_provenance(tmp_path):
    d=custom_definition(generic_catalog().definitions['generic.motor.baseline'],'Research motor',{'R':3.,'J_rotor':.0015},'Lab candidate, unverified')
    assert d.provenance.origin=='USER PROVIDED' and all(p.provenance.origin=='USER PROVIDED' for p in d.parameter_set.parameters)
    p=replace(short(),'az_motor',d,acknowledge=True);assert build_scenario(p).axes[0].motor.parameters.resistance_ohm==3
    save_project(p,tmp_path/'custom.msatproj');assert load_project(tmp_path/'custom.msatproj').engineering.definitions[d.id]==d
    with pytest.raises(ValueError):custom_definition(d,'Bad',{'Kt':.3,'Ke':.2},'invalid reciprocity')


def test_custom_sensor_only_supported_fields():
    d=custom_definition(generic_catalog().definitions['generic.imu.baseline'],'IMU',{'gyro_noise_std':.001},'user')
    assert d.provenance.origin=='USER PROVIDED'
    with pytest.raises(ValueError):custom_definition(d,'Unsupported',{'sample_rate_hz':50},'unsupported scheduler')
    with pytest.raises(ValueError):custom_definition(d,'Unsupported',{'delay':.1},'unsupported delay')


def test_sensor_position_orientation_and_unsupported_slot(tmp_path):
    p=relocate(short(),'imu','imu.deck',(0.,0.,.2));i=p.engineering.instances['imu']
    assert i.installation.position_m==(1.,0.,-2.) and i.installation.orientation_rpy_rad[2]==.2
    save_project(p,tmp_path/'sensor.msatproj');assert load_project(tmp_path/'sensor.msatproj')==p
    assert hasattr(build_scenario(p),'installed_imu')
    with pytest.raises(ValueError,match='NOT YET MODELED'):relocate(p,'imu','imu.az_future')


def test_imu_placement_truth_is_physical():
    from marine_sat_sim.sensors.imu import IMU,IMUParameters
    state=np.zeros(18);state[9:12]=[0,0,2];rhs=np.zeros(18);rhs[9:12]=[0,0,3]
    zero=InstalledIMU(IMU(IMUParameters()),InstallationTransform(parent_frame='vessel_body',effect='PHYSICS-ACTIVE'))
    offset=InstalledIMU(IMU(IMUParameters()),InstallationTransform(parent_frame='vessel_body',position_m=(1,0,0),effect='PHYSICS-ACTIVE'))
    zero.sample(0,state,rhs);offset.sample(0,state,rhs)
    delta=np.asarray(offset.latest.true_specific_force)-zero.latest.true_specific_force
    assert np.array_equal(delta,[-4,3,0])
    rotated=InstalledIMU(IMU(IMUParameters()),InstallationTransform(parent_frame='vessel_body',orientation_rpy_rad=(0,0,np.pi/2),effect='PHYSICS-ACTIVE'))
    state[9:12]=[1,0,0];rotated.sample(0,state,rhs)
    assert np.allclose(rotated.latest.true_gyro,[0,-1,0],atol=1e-14)


def test_experiment_frozen_component_ids(tmp_path):
    p=replace(short(),'az_motor',generic_catalog().definitions['generic.motor.higher_k'])
    e=ExperimentDefinition(baseline=RunConfiguration(project=p),scenarios=[ScenarioDefinition(duration_s=.04)])
    store=Store.create(tmp_path,e);r=store.records()[0]
    ref=next(ref for ref in r.component_references if ref.component_id=='az_motor')
    assert ref.component_definition_id=='generic.motor.higher_k' and ref.parameter_revision=='1'
    changed=replace(p,'az_motor',generic_catalog().definitions['generic.motor.lower_inertia'])
    assert changed.engineering.instances['az_motor'].definition_id!=r.project.engineering.instances['az_motor'].definition_id
    assert Store(store.folder).records()[0]==r


def test_snapshot_export_and_parameter_classification(tmp_path):
    p=short();export_configuration(p,tmp_path/'export')
    content=json.loads((tmp_path/'export/configuration.json').read_text())
    assert content['visual_fidelity']=='OPEN' and 'az_motor' in content['assembly']['instances']
    assert 'az_motor' in (tmp_path/'export/component_list.csv').read_text()
    assert all(p.effect=='PHYSICS-ACTIVE' and p.binding for p in generic_catalog().definitions['generic.motor.baseline'].parameter_set.parameters)


def test_old_experiment_hashes_open_unchanged():
    from pathlib import Path
    index=json.loads(Path('outputs/milestone_0_5/demo_index.json').read_text())
    for folder in index.values():assert Store(folder).records()


@pytest.mark.parametrize('instance_id',['az_motor','el_motor'])
def test_component_comparison_end_to_end(tmp_path,instance_id):
    from marine_sat_sim.components.experiments import ComponentComparisonJob
    job=ComponentComparisonJob(short(),instance_id,generic_catalog().definitions['generic.motor.higher_k'],tmp_path,duration_s=.04,seeds=2)
    job.start();job.thread.join(60)
    assert not job.active and not job.error,job.error
    assert job.result['same_seed_wave_channels_exact']
    assert job.result['dependent_current_changed']
    assert len(job.stores)==2 and all(len(s.records())==2 for s in job.stores)
    assert short().engineering is None


def test_component_comparison_rejects_same_or_unreviewed_candidate(tmp_path):
    from marine_sat_sim.components.experiments import ComponentComparisonJob
    baseline=generic_catalog().definitions['generic.motor.baseline']
    with pytest.raises(ValueError,match='different candidate'):ComponentComparisonJob(short(),'az_motor',baseline,tmp_path)
    custom=custom_definition(baseline,'Unverified',{'R':3.},'user')
    with pytest.raises(ValueError,match='requires a compatible'):ComponentComparisonJob(short(),'az_motor',custom,tmp_path)

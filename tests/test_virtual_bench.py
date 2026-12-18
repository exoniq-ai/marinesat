"""Whole component transactions reuse the accepted plant and identity contract."""
import pytest
from marine_sat_sim.application.project import new_project, save_project, load_project
from marine_sat_sim.components.catalog import assembly_for, generic_catalog
from marine_sat_sim.components.service import replace
from marine_sat_sim.components.bench import compatibility, configuration_differences
from marine_sat_sim.engineering.importer import import_project
from marine_sat_sim.application.service import build_scenario


@pytest.mark.parametrize('role,candidate', [('az_motor','generic.motor.higher_k'),
    ('el_motor','generic.motor.lower_inertia'), ('gearbox','generic.gearbox.12'),
    ('encoder','generic.encoder.16384'), ('imu','generic.imu.lower_noise')])
def test_install_save_bind_identity(role, candidate, tmp_path):
    p=new_project(); p.duration_s=.04
    d=generic_catalog().definitions[candidate]; a=assembly_for(p)
    result=compatibility(d,a.slots[a.instances[role].slot_id])
    assert result.state=='COMPATIBLE'
    assert {'ROLE','MECHANICAL','ELECTRICAL','PARAMETER COMPLETENESS','MODEL SUPPORT','LIMITS'} <= result.checks.keys()
    q=replace(p,role,d); save_project(q,tmp_path/'bench.msatproj'); q=load_project(tmp_path/'bench.msatproj')
    assert q.engineering.instances[role].definition_id==candidate
    assert import_project(p).physics_identity!=import_project(q).physics_identity
    scenario=build_scenario(q)
    values=d.parameter_set.values()
    if role=='az_motor': assert scenario.axes[0].motor.parameters.kt_Nm_A==values['Kt']
    elif role=='el_motor': assert scenario.axes[1].motor.parameters.inertia_kg_m2==values['J_rotor']
    elif role=='gearbox': assert all(x.gearbox.ratio==12 for x in scenario.axes)
    elif role=='encoder': assert all(x.parameters.counts_per_revolution==16384 for x in scenario.encoders)
    else: assert scenario.imu.parameters.gyro_noise_std==values['gyro_noise_std']
    differences=configuration_differences(p,q)
    assert len(differences)==1 and differences[0]['role']==role and differences[0]['parameters']


def test_missing_and_unsupported_inputs_are_not_installable():
    a=assembly_for(new_project()); slot=a.slots['az_motor.slot']
    d=a.definitions['generic.motor.baseline'].model_copy(deep=True)
    d.parameter_set.parameters=[p for p in d.parameter_set.parameters if p.key!='Kt']
    assert compatibility(d,slot).state=='UNKNOWN'
    d=a.definitions['generic.motor.baseline'].model_copy(deep=True); d.physics_model='unimplemented OEM model'
    assert compatibility(d,slot).state=='INCOMPATIBLE'
    d=a.definitions['generic.motor.baseline'].model_copy(deep=True); d.interfaces[1].required_current_A=50
    assert compatibility(d,slot).state=='INCOMPATIBLE'


@pytest.mark.parametrize('role,candidate',[('gearbox','generic.gearbox.12'),('encoder','generic.encoder.16384')])
def test_shared_experiment_manager_comparison(role,candidate,tmp_path):
    from marine_sat_sim.components.experiments import ComponentComparisonJob
    p=new_project(); p.duration_s=.04
    job=ComponentComparisonJob(p,role,generic_catalog().definitions[candidate],tmp_path,.04,1)
    job.start();job.thread.join(60)
    assert not job.active and not job.error,job.error
    assert job.result['same_seed_wave_channels_exact']
    assert job.result['configuration_differences'][0]['role']==role
    assert job.result['physics_identity_changed']


def test_production_visual_entities_have_installed_identity():
    # The renderer-neutral scene projection is testable without a GPU.
    from marine_sat_sim.visualization.bench_components import component_nodes
    p=new_project(); a=component_nodes(p,[0,8.55,0],0,0)
    assert {'az_motor','el_motor','gearbox','encoder','imu'} <= {n['instanceId'] for n in a}
    q=replace(p,'az_motor',generic_catalog().definitions['generic.motor.higher_k'])
    b=component_nodes(q,[0,8.55,0],0,0)
    left=next(n for n in a if n['kind']=='az_motor');right=next(n for n in b if n['kind']=='az_motor')
    assert left['definitionId']!=right['definitionId'] and left['size']!=right['size']
    assert left['position']==right['position'] and right['label']!=left['label']


def test_production_qml_parses():
    from pathlib import Path
    from PySide6.QtWidgets import QApplication
    from PySide6.QtQml import QQmlEngine, QQmlComponent
    from PySide6.QtCore import QUrl
    app=QApplication.instance() or QApplication([])
    engine=QQmlEngine()
    path=Path(__file__).resolve().parents[1]/'src/marine_sat_sim/gui/scene.qml'
    component=QQmlComponent(engine,QUrl.fromLocalFile(str(path)))
    assert not component.errors(), [e.toString() for e in component.errors()]


def test_component_scale_survives_python_to_qml_conversion():
    from pathlib import Path
    from PySide6.QtWidgets import QApplication
    from PySide6.QtQml import QQmlEngine, QQmlComponent
    from PySide6.QtCore import QUrl
    from marine_sat_sim.visualization.bench_components import component_nodes
    app=QApplication.instance() or QApplication([])
    engine=QQmlEngine()
    path=Path(__file__).resolve().parents[1]/'src/marine_sat_sim/gui/BenchComponent.qml'
    component=QQmlComponent(engine,QUrl.fromLocalFile(str(path)))
    data=component_nodes(new_project(),[0,8.55,0],0,0)[0]
    entity=component.createWithInitialProperties({'componentData':data})
    assert entity is not None, [e.toString() for e in component.errors()]
    scale=entity.property('scale')
    assert [scale.x(),scale.y(),scale.z()]==pytest.approx(data['size'])
    assert min(scale.x(),scale.y(),scale.z())>0
    entity.deleteLater()


def test_captured_configuration_comparison_uses_actual_components():
    from marine_sat_sim.parametric.assembly import from_project, hot_swap
    from marine_sat_sim.components.bench import stored_configuration_differences
    p=new_project();p.duration_s=.04
    a=from_project(p);b=hot_swap(a,'az_motor',generic_catalog().definitions['generic.motor.higher_k'])
    diff=stored_configuration_differences({'next8_configuration':a.model_dump()}, {'next8_configuration':b.model_dump()})
    assert any(d['role']=='az_motor' and any(p['parameter']=='Kt' and p['after']==.3 for p in d['parameters']) for d in diff)
    assert stored_configuration_differences({}, {'next8_configuration':b.model_dump()}) is None

import hashlib,json
from pathlib import Path
import pytest
from pydantic import ValidationError
from marine_sat_sim.assets.models import AssetDefinition,AssetReference,AssetComposition,DatasetProvenance,PayloadReference
from marine_sat_sim.assets.registry import AssetRegistry
from marine_sat_sim.application.project import new_project,save_project,load_project,Project
from marine_sat_sim.components.catalog import generic_catalog
from marine_sat_sim.experiments.models import ExperimentDefinition,RunConfiguration,scientific_project,compile_runs

def asset(name='test.vessel',kind='VesselDefinition',**kw):
    return AssetDefinition(asset_id=name,version='1.0.0',kind=kind,name=name,
        provenance=DatasetProvenance(classification='SYNTHETIC',source='Test fixture only'),**kw)
def ref(d):return AssetReference(asset_id=d.asset_id,version=d.version,kind=d.kind)
def composition(d):return AssetComposition(assets={d.kind:ref(d)})

@pytest.mark.parametrize('identity',['S175','../test.asset','test/asset','test.','test asset'])
def test_namespaced_ids_reject_unsafe_identity(identity):
    with pytest.raises(ValidationError):asset(identity)

@pytest.mark.parametrize('version',['1','1.0','01.0.0','latest','1.0.*'])
def test_versions_are_exact(version):
    with pytest.raises(ValidationError):AssetReference(asset_id='test.vessel',version=version,kind='VesselDefinition')

@pytest.mark.parametrize('path',['../payload','C:/payload','/payload','sub\\payload','file:stream'])
def test_payload_paths_reject_escape(path):
    with pytest.raises(ValidationError):PayloadReference(path=path,sha256='0'*64,format='bin')

def test_unknown_schema_and_fields_rejected():
    d=asset().model_dump()
    with pytest.raises(ValidationError):AssetDefinition.model_validate(d|{'schema_version':2})
    with pytest.raises(ValidationError):AssetDefinition.model_validate(d|{'python_plugin':'bad.py'})

def test_validation_classification_requires_evidence():
    with pytest.raises(ValidationError):DatasetProvenance(classification='VALIDATED_MODEL',source='claim')

def test_immutable_registry_and_exact_versions():
    d=asset();r=AssetRegistry();r.register(d);d.name='mutated'
    assert r.resolve(ref(d)).name=='test.vessel'
    returned=r.resolve(ref(d));returned.capabilities['bad']='mutation'
    assert r.resolve(ref(d)).capabilities=={}
    with pytest.raises(ValueError,match='collision'):r.register(d)
    d.version='2.0.0';r.register(d);assert len(r.definitions())==2

def test_dependencies_missing_cycles_types_and_capabilities():
    vessel=asset(capabilities={'frame':'NED'});hydro=asset('test.hydro','HydrodynamicModel',dependencies=[ref(vessel)],requires={'frame':'NED'})
    r=AssetRegistry();r.register(hydro);assert not r.validate(composition(hydro))['valid']
    r.register(vessel);assert r.validate(composition(hydro))['valid']
    wrong=composition(hydro);wrong.assets['HydrodynamicModel'].kind='OrbitModel'
    with pytest.raises(ValidationError):r.validate(wrong)
    r2=AssetRegistry();vessel.dependencies=[ref(hydro)];r2.register(vessel);r2.register(hydro)
    assert any('cycle' in e for e in r2.validate(composition(hydro))['errors'])
    r3=AssetRegistry();hydro.requires={'frame':'ENU'};r3.register(hydro);r3.register(asset())
    assert any('unmet capability' in e for e in r3.validate(composition(hydro))['errors'])

def test_discovery_payload_checks_and_transaction(tmp_path):
    data=b'known test payload';p=PayloadReference(path='raw.bin',sha256=hashlib.sha256(data).hexdigest(),format='test')
    d=asset(payloads=[p]);(tmp_path/'v.asset.json').write_text(d.model_dump_json());r=AssetRegistry().discover(tmp_path)
    assert r.payload_status(ref(d))[0]['status']=='MISSING'
    (tmp_path/'raw.bin').write_bytes(data);assert r.validate(composition(d))['valid']
    (tmp_path/'raw.bin').write_bytes(b'corrupt');assert not r.validate(composition(d))['valid']
    (tmp_path/'bad.asset.json').write_text('{broken')
    with pytest.raises(ValidationError):r.discover(tmp_path)
    assert len(r.definitions())==1

def test_existing_component_catalog_links():
    d=asset(component_definition_ids=['generic.motor.baseline']);r=AssetRegistry();r.register(d)
    assert not r.validate(composition(d))['valid']
    assert r.validate(composition(d),generic_catalog())['valid']

def test_draft_and_full_composition_distinct():
    d=asset();r=AssetRegistry();r.register(d)
    assert r.validate(composition(d))['valid']
    assert not r.validate(composition(d),require_complete=True)['valid']
    assert r.validate(composition(d))['execution_status']=='NOT_IMPLEMENTED_PHASE_1'

def test_project_and_experiment_save_load_no_silent_execution(tmp_path):
    p=new_project();p.asset_composition=composition(asset())
    p.asset_composition.component_bindings={'az_motor':'generic.motor.baseline'}
    path=tmp_path/'draft.msatproj';save_project(p,path);q=load_project(path)
    assert p==q
    e=ExperimentDefinition(baseline=RunConfiguration(project=q))
    assert ExperimentDefinition.model_validate_json(e.model_dump_json()).asset_composition==p.asset_composition
    assert e.clone().asset_composition==p.asset_composition
    with pytest.raises(ValueError,match='NOT_IMPLEMENTED_PHASE_1'):compile_runs(e)
    p.asset_composition.component_bindings={'az_motor':'unknown'}
    with pytest.raises(ValueError,match='identity'):save_project(p,path)
    assert load_project(path)==q

def test_old_project_and_scientific_hash_unchanged(tmp_path):
    p=new_project();raw=p.model_dump();raw.pop('asset_composition')
    path=tmp_path/'legacy.msatproj';path.write_text(json.dumps(raw));before=path.read_bytes()
    q=load_project(path);assert q.asset_composition is None and path.read_bytes()==before
    assert 'asset_composition' not in scientific_project(q)
    assert scientific_project(q)==scientific_project(p)
    q.validate_project(True)

def test_individual_and_constellation_are_distinct():
    a=asset('test.sat','SatelliteDefinition');b=asset('test.fleet','ConstellationDefinition')
    with pytest.raises(ValidationError):AssetComposition(assets={a.kind:ref(a),b.kind:ref(b)})

def test_historical_frozen_experiment_still_opens():
    from marine_sat_sim.experiments.store import Store
    root=Path(__file__).resolve().parents[1]/'outputs/milestone_0_5'
    files=list(root.glob('**/experiment.json'))
    assert files
    store=Store(files[0].parent)
    assert store.experiment.asset_composition is None
    assert store.records()

"""0.5 contracts, integrity, metrics and actual process-runner acceptance gates."""
import json
import time
from pathlib import Path
import numpy as np
import pytest
from scipy.io import loadmat
from marine_sat_sim.experiments.models import *
from marine_sat_sim.experiments.metrics import evaluate,statistics,aggregate,compare
from marine_sat_sim.experiments.store import Store,WriterLease,file_hash
from marine_sat_sim.experiments.runner import BatchRunner,compare_reproduction
from marine_sat_sim.experiments.export import export_experiment
from marine_sat_sim.application.service import SimulationController,build_scenario
from marine_sat_sim.application.project import save_project,load_project


def experiment(**kwargs):
    return ExperimentDefinition(scenarios=[ScenarioDefinition(duration_s=.04)],**kwargs)


def finish(runner):
    runner.thread.join(60)
    assert not runner.active
    assert not runner.error,runner.error


def test_models_roundtrip():
    e=experiment();assert ExperimentDefinition.model_validate_json(e.model_dump_json())==e
    assert ScenarioDefinition.model_validate_json(e.scenarios[0].model_dump_json())==e.scenarios[0]
    assert RunConfiguration.model_validate_json(e.baseline.model_dump_json())==e.baseline
    assert e.clone().id!=e.id


def test_hash_excludes_presentation():
    e=experiment();a=compile_runs(e)[0]
    e.baseline.project.display={'camera':'Top'};e.baseline.project.name='Other title';e.baseline.project.graph.components[0].position=(100,200)
    b=compile_runs(e)[0]
    assert a.input_hash==b.input_hash and a.run_id!=b.run_id
    e.scenarios[0].hs_m+=1e-10;assert compile_runs(e)[0].input_hash!=a.input_hash


@pytest.mark.parametrize('mode',['FIXED','SEQUENTIAL','EXPLICIT','REPLICATES'])
def test_seed_policy(mode):
    p=SeedPolicy(mode=mode);assert p.expanded(0)==p.expanded(3)
    e=experiment(seed_policy=p,sweeps=[ParameterSweep(path='scenario.hs_m',values=[.3,1])]);runs=compile_runs(e)
    assert len(runs)==2*len(p.expanded())
    assert [r.seed for r in runs[:len(runs)//2]]==[r.seed for r in runs[len(runs)//2:]]


def test_independent_seed_blocks():
    p=SeedPolicy(mode='REPLICATES',common_random_numbers=False,count=2)
    assert p.expanded(0)==[42,43] and p.expanded(1)==[44,45]


@pytest.mark.parametrize('values',[[42,42],[],[-1],[2**31]])
def test_seed_rejection(values):
    with pytest.raises(ValueError):SeedPolicy(mode='EXPLICIT',seeds=values).expanded()


@pytest.mark.parametrize('mode',['LIST','LINEAR','LOG'])
def test_sweep_modes(mode):
    s=ParameterSweep(path='scenario.hs_m',mode=mode,values=[.3,1,2],start=.3,stop=2,count=3)
    assert len(s.expanded())==3 and s.expanded()==s.expanded()


def test_factorial_guard():
    e=experiment(sweeps=[ParameterSweep(path='scenario.hs_m',values=[.3,1,2]),ParameterSweep(path='scenario.tp_s',values=[5,7])],seed_policy=SeedPolicy(mode='REPLICATES'),safety_threshold=10)
    p=preview(e);assert (p.configurations,p.total_runs)==(6,18)
    with pytest.raises(ValueError,match='confirmation'):compile_runs(e)
    assert len(compile_runs(e,True))==18


def test_duplicate_configuration_rejected():
    e=experiment();e.scenarios.append(ScenarioDefinition(duration_s=.04))
    with pytest.raises(ValueError,match='Duplicate scientific'):compile_runs(e)


def test_parameter_binding():
    e=experiment();e.baseline.overrides={'pid.Kp':70,'gearbox.ratio':12,'az_motor.R':3,'el_motor.K':.3}
    s=build_scenario(compile_runs(e)[0].project)
    assert s.controllers[0].parameters.kp==70 and s.controllers[1].parameters.kp==70
    assert s.axes[0].motor.parameters.resistance_ohm==3
    assert s.axes[1].motor.parameters.kt_Nm_A==s.axes[1].motor.parameters.ke_V_s_rad==.3
    assert np.array_equal(s.plant.ratios,[12,12])
    assert np.allclose(s.initial_state[[14,17]],np.asarray(s.target)*12)


def test_heading_existing_synthetic_fixture():
    e=experiment();e.scenarios[0].heading_rad=np.pi/2
    s=build_scenario(compile_runs(e)[0].project)
    assert s.waves.parameters.direction_rad==np.pi/2
    assert s.dataset.metadata.source=='synthetic'


def test_unsupported_installations_and_parameters():
    e=experiment();e.baseline.overrides={'az_motor.J':4}
    with pytest.raises(ValueError):compile_runs(e)
    e.baseline.overrides={};e.baseline.installations=[Installation(component_id='imu',parent_frame='body')]
    with pytest.raises(ValueError,match='metadata-only'):compile_runs(e)


@pytest.mark.parametrize('op,expected',[('mean',2),('std',np.sqrt(2/3)),('rms',np.sqrt(14/3)),('min',1),('max',3),('abs_peak',3),('peak_to_peak',2),('percentile',2.9),('integral',4),('above',1),('below',1)])
def test_metric_operations(op,expected):
    d=MetricDefinition(id='x',channel='x',operation=op,unit='m',threshold=1.5)
    result=evaluate([{'time_s':i,'x':i+1} for i in range(3)],[d])[0]
    assert result.value==pytest.approx(expected)


def test_windows_and_na():
    rows=[dict(time_s=i,x=i) for i in range(4)]
    d=MetricDefinition(id='x',channel='x',operation='mean',unit='m')
    r=evaluate(rows,[d],AnalysisWindow(start_s=1,end_s=2))[0]
    assert r.value==1.5 and r.samples==2 and r.actual_start_s==1 and r.actual_end_s==2
    d.channel='missing';r=evaluate(rows,[d])[0];assert r.status=='N/A' and r.value is None
    with pytest.raises(ValueError):evaluate(rows,[d],AnalysisWindow(start_s=1,end_s=4))


def test_signed_energy():
    d=MetricDefinition(id='energy',channel='V',second_channel='I',operation='energy',unit='J')
    r=evaluate([dict(time_s=0,V=2,I=-3),dict(time_s=1,V=2,I=-3)],[d])[0]
    assert r.value==-6


def test_voltage_saturation_negative_and_inclusive():
    d=next(m for m in default_metrics() if m.id=='az_voltage_limit_duration')
    rows=[dict(time_s=i,az_motor_voltage_V=v) for i,v in enumerate([-24,24,0])]
    assert evaluate(rows,[d])[0].value==2


def test_ensemble_ci_and_duplicates():
    s=statistics([1,2,3],['a','b','c']);assert s['mean']==2 and s['std']==1 and s['ci95_low']<2<s['ci95_high']
    assert statistics([1],['a'])['ci95_low'] is None
    runs=compile_runs(experiment(seed_policy=SeedPolicy(mode='REPLICATES')))
    metrics={}
    for i,r in enumerate(runs):
        r.status='COMPLETED';metrics[r.run_id]=[MetricResult(metric_id='m',value=float(i),unit='A',window=AnalysisWindow())]
    runs.append(runs[0].model_copy(update={'run_id':uid()}));metrics[runs[-1].run_id]=metrics[runs[0].run_id]
    a=aggregate(runs,metrics)[0];assert a['n']==3 and len(a['duplicate_seed_run_ids'])==1 and a['validation_status']==STATUS


def test_paired_comparison():
    runs=compile_runs(experiment(sweeps=[ParameterSweep(path='scenario.hs_m',values=[.3,1])],seed_policy=SeedPolicy(mode='REPLICATES',count=2)))
    metrics={}
    for i,r in enumerate(runs):
        r.status='COMPLETED';metrics[r.run_id]=[MetricResult(metric_id='m',value=float(i),unit='A',window=AnalysisWindow())]
    d=ComparisonDefinition(baseline_hash=runs[0].configuration_hash,candidate_hash=runs[-1].configuration_hash,metric_id='m')
    result=compare(runs,metrics,d);assert result['summary']['mean']==2 and result['summary']['n']==2
    assert result['pairs'][0]['percent_change'] is None
    assert len(result['summary']['contributing_run_ids'])==4


def test_project_references_and_roundtrip(tmp_path):
    p=new_project();p.experiment_references=['experiments/abc/experiment.json'];p.experiment_overrides={'pid.Kp':70.}
    save_project(p,tmp_path/'test.msatproj');assert load_project(tmp_path/'test.msatproj')==p
    p.experiment_references=['../escape.json']
    with pytest.raises(ValueError):p.validate_project()


def test_store_immutability_and_lock(tmp_path):
    store=Store.create(tmp_path,experiment());record=store.records()[0]
    with WriterLease(store.folder):
        with pytest.raises(ValueError):
            with WriterLease(store.folder):pass
    with pytest.raises(ValueError):store.resolve('../escape')
    with pytest.raises(ValueError):store.transition(record,'COMPLETED')
    record=store.transition(record,'CANCELLED');original=file_hash(store.record_path(record.run_id))
    with pytest.raises(ValueError):store.transition(record,'QUEUED')
    new=store.retry(record.run_id);assert new.run_id!=record.run_id and store.get(new.run_id).status=='QUEUED'
    assert file_hash(store.record_path(record.run_id))==original


def test_definition_tamper_detection(tmp_path):
    store=Store.create(tmp_path,experiment());path=store.folder/'experiment.json'
    data=json.loads(path.read_text());data['name']='tampered';path.write_text(json.dumps(data))
    with pytest.raises(ValueError,match='frozen'):Store(store.folder)


def test_batch_reproduce_export_and_interactive_equality(tmp_path):
    e=experiment();store=Store.create(tmp_path,e);runner=BatchRunner(store);runner.start();finish(runner)
    original=store.records()[0];assert original.status=='COMPLETED',original.error
    hashes=dict(original.file_hashes);rows=store.rows(original)
    interactive=SimulationController(tmp_path/'interactive');interactive.start(original.project);interactive.thread.join(60)
    assert interactive.state=='COMPLETED';assert rows==interactive.bus.all_rows()
    reopened=Store(store.folder);second=BatchRunner(reopened);second.start();finish(second)
    assert len(reopened.records())==1 and reopened.records()[0].file_hashes==hashes
    new=reopened.retry(original.run_id,reproduce=True);second.start();finish(second)
    comparison=compare_reproduction(reopened,original.run_id,new.run_id);assert comparison['status']=='IDENTICAL'
    export_experiment(reopened,tmp_path/'export')
    mat=loadmat(tmp_path/'export'/'experiment.mat',simplify_cells=True)
    assert json.loads(mat['metadata_json'])['validation_status']==STATUS
    assert ExperimentDefinition.model_validate(json.loads(mat['metadata_json'])['experiment'])==reopened.experiment
    assert len(json.loads(mat['run_table_json']))==2
    first=mat['runs']['run_000000'];assert len(first['time'])==len(rows)
    columns=first['channels'].tolist();assert np.array_equal(first['telemetry'],[[float(r[k]) for k in columns] for r in rows])
    assert store.get(original.run_id).file_hashes==hashes


def test_batch_cancel_and_resume(tmp_path):
    e=experiment(sweeps=[ParameterSweep(path='scenario.hs_m',values=[.3,1,2])]);store=Store.create(tmp_path,e)
    runner=BatchRunner(store);runner.start();runner.pause();runner.cancel(active=True);finish(runner)
    assert all(r.status in ('CANCELLED','COMPLETED') for r in store.records())
    old={r.run_id:file_hash(store.record_path(r.run_id)) for r in store.records()}
    runner.start();finish(runner)
    assert old=={r.run_id:file_hash(store.record_path(r.run_id)) for r in store.records()}


def test_failed_run_preserves_seed_and_error(tmp_path,monkeypatch):
    store=Store.create(tmp_path,experiment())
    def fail(*args):raise RuntimeError('intentional failure fixture')
    monkeypatch.setattr(SimulationController,'start',fail)
    runner=BatchRunner(store);runner.start();finish(runner)
    record=store.records()[0];assert record.status=='FAILED' and record.seed==42 and 'intentional failure' in record.error
    assert not store.metrics()


def test_interrupted_run_requires_explicit_retry(tmp_path):
    store=Store.create(tmp_path,experiment());r=store.records()[0];store.transition(r,'PREPARING')
    runner=BatchRunner(store);runner.start();finish(runner)
    assert store.get(r.run_id).status=='INTERRUPTED'
    assert len(store.records())==1


def test_queue_pause_finishes_active_but_not_pending(tmp_path):
    store=Store.create(tmp_path,experiment(sweeps=[ParameterSweep(path='scenario.hs_m',values=[.3,1])]))
    runner=BatchRunner(store);runner.start();runner.pause()
    deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        records=store.records()
        if not any(r.status in ('RUNNING','PREPARING') for r in records):
            time.sleep(.1)
            if runner.paused.is_set():break
        time.sleep(.02)
    assert any(r.status=='QUEUED' for r in store.records())
    assert runner.active
    runner.resume();finish(runner)
    assert all(r.status=='COMPLETED' for r in store.records())


def test_portable_copy_and_input_tamper(tmp_path):
    import shutil
    store=Store.create(tmp_path/'original',experiment())
    shutil.copytree(store.folder,tmp_path/'copied')
    copied=Store(tmp_path/'copied');assert copied.records()==store.records()
    record=copied.records()[0];path=copied.record_path(record.run_id)
    data=json.loads(path.read_text());data['project']['duration_s']=.06;path.write_text(json.dumps(data))
    with pytest.raises(ValueError,match='hash mismatch'):copied.records()


def test_atomic_manifest_retries_transient_windows_sharing(tmp_path,monkeypatch):
    from marine_sat_sim.experiments import store as storage
    original=storage.os.replace;attempts=[]
    def temporarily_busy(source,destination):
        attempts.append(1)
        if len(attempts)<3:raise PermissionError('simulated brief reader sharing violation')
        original(source,destination)
    monkeypatch.setattr(storage.os,'replace',temporarily_busy)
    storage.atomic_json(tmp_path/'manifest.json',{'status':'COMPLETED'})
    assert len(attempts)==3 and json.loads((tmp_path/'manifest.json').read_text())['status']=='COMPLETED'

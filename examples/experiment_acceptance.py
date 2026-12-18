"""Generate short deterministic software demos and measured batch/export evidence."""
import json
import time
from pathlib import Path
import numpy as np
from scipy.io import loadmat
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from marine_sat_sim.experiments.models import *
from marine_sat_sim.experiments.store import Store,atomic_json,file_hash
from marine_sat_sim.experiments.runner import BatchRunner,compare_reproduction
from marine_sat_sim.experiments.metrics import aggregate,compare
from marine_sat_sim.experiments.export import export_experiment
from marine_sat_sim.experiments.performance import peak_resident_bytes
from marine_sat_sim.application.project import save_project

ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'outputs/milestone_0_5'


def execute(name,sweeps,seeds,duration,parent):
    e=ExperimentDefinition(name=name,scenarios=[ScenarioDefinition(duration_s=duration)],sweeps=sweeps,seed_policy=seeds,
        research_question='Software demonstration of reproducible synthetic configuration comparison; no physical prediction.',
        notes=f'Short {duration:g} s transient software test. Not a steady-state seakeeping estimate.')
    store=Store.create(parent,e);runner=BatchRunner(store)
    before=peak_resident_bytes();runner.start();runner.thread.join(180)
    if runner.active:runner.cancel(True);runner.thread.join(60);raise RuntimeError('Benchmark timeout')
    if runner.error:raise RuntimeError(runner.error)
    records=store.records()
    if any(r.status!='COMPLETED' for r in records):raise RuntimeError('Failed demo runs: '+str([(r.label,r.error) for r in records if r.status!='COMPLETED']))
    memory=[json.loads(store.resolve(r.files['metadata']).read_text())['process_peak_resident_bytes'] for r in records]
    report=dict(name=name,runs=len(records),wall_clock_s=runner.elapsed_s,simulated_seconds=duration*len(records),
        simulated_seconds_per_wall_second=duration*len(records)/runner.elapsed_s,
        parent_peak_resident_before_bytes=before,parent_peak_resident_after_bytes=peak_resident_bytes(),worker_peak_resident_bytes=memory,
        memory_method='OS peak resident memory per isolated worker; parent lifetime peak, not incremental allocation. Workers exit after each run.',
        experiment=store.folder.relative_to(ROOT).as_posix(),workers=1,rendering=False,validation_status=STATUS)
    print(json.dumps(report),flush=True);return store,report


def run():
    performance=[];bench=OUT/'benchmarks';demos=OUT/'demo_experiments';exports=OUT/'export_validation'
    _,p=execute('One run',[],SeedPolicy(),.2,bench);performance.append(p)
    _,p=execute('Ten runs',[],SeedPolicy(mode='REPLICATES',count=10),.2,bench);performance.append(p)
    common=SeedPolicy(mode='REPLICATES',count=3)
    sea,p=execute('Sea State Sensitivity',[ParameterSweep(path='scenario.hs_m',values=[.3,1.,2.])],common,1.,demos);performance.append(p)
    heading,p=execute('Wave Heading Sensitivity — heading-independent fixture',[ParameterSweep(path='scenario.heading_rad',values=np.deg2rad([0,45,90,135,180]).tolist())],common,.2,demos);performance.append(p)
    pid,p=execute('PID Sensitivity',[ParameterSweep(path='pid.Kp',values=[50.,60.,70.])],common,.2,demos);performance.append(p)
    atomic_json(OUT/'batch_performance.json',dict(benchmarks=performance,real_time_claim=False,scope='Short transient software benchmarks; not long-run throughput extrapolation'))
    validations=[]
    for store in (sea,heading,pid):
        records=store.records();definition=ComparisonDefinition(baseline_hash=records[0].configuration_hash,candidate_hash=records[-1].configuration_hash,metric_id='pointing_error_deg__rms')
        out=exports/(store.experiment.id+'-snapshot');export_experiment(store,out,definition)
        mat=loadmat(out/'experiment.mat',simplify_cells=True);table=json.loads(mat['run_table_json']);metrics=json.loads(mat['metrics_json'])
        telemetry_equal=True
        for values in mat['runs'].values():
            r=store.get(values['run_id']);rows=store.rows(r);keys=values['channels'].tolist()
            telemetry_equal &= np.array_equal(values['telemetry'],[[float(row[k]) for k in keys] for row in rows])
        validations.append(dict(experiment_id=store.experiment.id,mat_run_count=len(table),metrics_count=len(metrics),all_selected_telemetry_exact=bool(telemetry_equal),
            metadata_roundtrip=ExperimentDefinition.model_validate(json.loads(mat['metadata_json'])['experiment'])==store.experiment))
        # Keep a portable project reference; no raw telemetry in .msatproj.
        project=store.experiment.baseline.project.model_copy(deep=True);project.experiment_references=[store.experiment.id+'/experiment.json']
        save_project(project,demos/(store.experiment.id+'.msatproj'))
    atomic_json(exports/'roundtrip_report.json',dict(passed=all(v['all_selected_telemetry_exact'] and v['metadata_roundtrip'] for v in validations),experiments=validations,hdf5='PENDING — optional dependency not installed/tested; not exposed in GUI'))
    # Raw data and contributor tables accompany every plot.
    plot_dir=sea.folder/'plots';plot_dir.mkdir(exist_ok=True);metrics=sea.metrics();records=sea.records();ensemble=aggregate(records,metrics)
    for metric,name in [('pointing_error_deg__rms','hs_vs_pointing_rms'),('az_motor_current_A__rms','hs_vs_az_current_rms')]:
        values=[]
        for a in ensemble:
            if a['metric_id']!=metric:continue
            r=next(r for r in records if r.configuration_hash==a['configuration_hash']);values.append((r.scenario.hs_m,a))
        values.sort(key=lambda v:v[0]);fig,ax=plt.subplots(figsize=(8,5))
        ax.errorbar([x for x,a in values],[a['mean'] for x,a in values],yerr=[a['ci95_high']-a['mean'] for x,a in values],fmt='o-',capsize=4)
        ax.set(xlabel='Hs [m]',ylabel=metric,title='Synthetic software demo · 1 s transient · n=3 wave seeds\nStudent t 95% mean CI · PHYSICAL VALIDATION PENDING');ax.grid(alpha=.2)
        fig.tight_layout();fig.savefig(plot_dir/(name+'.png'));plt.close(fig)
    fig,ax=plt.subplots(figsize=(8,5))
    for r in records:
        if r.seed!=42:continue
        rows=sea.rows(r);ax.plot([v['time_s'] for v in rows],[v['pointing_error_deg'] for v in rows],label=f'Hs {r.scenario.hs_m:g} m / seed 42')
    ax.set(xlabel='Time [s]',ylabel='Pointing error [deg]',title='Same-seed raw time-series · synthetic software demo');ax.legend();fig.tight_layout();fig.savefig(plot_dir/'time_series_comparison.png');plt.close(fig)
    original=records[0];before={k:file_hash(sea.resolve(v)) for k,v in original.files.items()}
    new=sea.retry(original.run_id,reproduce=True);runner=BatchRunner(sea);runner.start();runner.thread.join(60)
    reproduction=compare_reproduction(sea,original.run_id,new.run_id)
    reproduction['original_unchanged']=before=={k:file_hash(sea.resolve(v)) for k,v in original.files.items()}
    atomic_json(OUT/'reproduction.json',reproduction)
    atomic_json(OUT/'demo_index.json',{s.experiment.name:s.folder.relative_to(ROOT).as_posix() for s in (sea,heading,pid)})


if __name__=='__main__':run()

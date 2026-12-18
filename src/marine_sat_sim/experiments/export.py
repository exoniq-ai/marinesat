"""Experiment snapshots: long-form CSV, MATLAB structs and optional HDF5."""
import csv
import json
from pathlib import Path
import numpy as np
from scipy.io import savemat
from .models import ComparisonDefinition, utc
from .metrics import aggregate, compare
from .store import atomic_json
from marine_sat_sim.application.service import STATUS, unit_for


def write_table(path,rows):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    columns=list(dict.fromkeys(k for row in rows for k in row))
    with path.open('w',newline='',encoding='utf-8') as stream:
        writer=csv.DictWriter(stream,fieldnames=columns);writer.writeheader()
        writer.writerows({k:json.dumps(v,allow_nan=False) if isinstance(v,(list,dict)) else v for k,v in row.items()} for row in rows)


def export_experiment(store,destination,comparison=None,hdf5=False):
    """New destination required: exports never overwrite an earlier dataset snapshot."""
    out=Path(destination);out.mkdir(parents=True,exist_ok=False)
    records=store.records();metrics=store.metrics();ensemble=aggregate(records,metrics)
    metric_rows=[dict(run_id=r.run_id,configuration_hash=r.configuration_hash,seed=r.seed,
        validation_status=r.validation_status,**m.model_dump()) for r in records for m in metrics.get(r.run_id,[])]
    run_rows=[dict(run_id=r.run_id,label=r.label,status=r.status,seed=r.seed,configuration_hash=r.configuration_hash,
        input_hash=r.input_hash,hs_m=r.scenario.hs_m,tp_s=r.scenario.tp_s,heading_rad=r.scenario.heading_rad,
        duration_s=r.scenario.duration_s,overrides=r.overrides,error=r.error) for r in records]
    write_table(out/'run_table.csv',run_rows);write_table(out/'metrics.csv',metric_rows)
    write_table(out/'ensemble_statistics.csv',ensemble)
    configuration_rows={r.configuration_hash:dict(configuration_hash=r.configuration_hash,scenario=r.scenario.model_dump(),overrides=r.overrides) for r in records}
    write_table(out/'parameters.csv',list(configuration_rows.values()))
    comparison_result=compare(records,metrics,comparison) if comparison else None
    if comparison_result:
        atomic_json(out/'comparison.json',comparison_result)
        write_table(out/'comparison.csv',comparison_result.get('pairs',[comparison_result]))
    selected=store.experiment.output_channels
    run_structs={}; units={}
    for i,r in enumerate(records):
        if r.status!='COMPLETED':continue
        rows=store.rows(r);keys=selected or list(rows[0])
        missing=set(keys)-set(rows[0])
        if missing:raise ValueError('Unknown selected output channels: '+', '.join(sorted(missing)))
        keys=list(dict.fromkeys(['time_s']+keys))
        data=np.asarray([[float(row[k]) for k in keys] for row in rows])
        units.update({k:unit_for(k) for k in keys})
        write_table(out/'telemetry'/f'{r.run_id}.csv',[{k:row[k] for k in keys} for row in rows])
        # Numeric telemetry + ordered channel/unit vectors, not MATLAB field-length-dependent keys.
        run_structs[f'run_{i:06}']=dict(run_id=r.run_id,time=data[:,0],telemetry=data,channels=np.asarray(keys,dtype=object),
            units=np.asarray([units[k] for k in keys],dtype=object),manifest_json=r.model_dump_json())
    metadata=dict(experiment=store.experiment.model_dump(),exported_utc=utc(),validation_status=STATUS,
        source_folder='portable experiment folder; see original run manifests',energy_convention='Applied V * signed I; positive energy is supplied to motor, negative is returned',
        output_selection=selected or 'ALL',raw_policy='Original full-resolution raw data retained in source experiment')
    atomic_json(out/'metadata.json',metadata)
    savemat(str(out/'experiment.mat'),dict(metadata_json=json.dumps(metadata),run_table_json=json.dumps(run_rows),
        metrics_json=json.dumps(metric_rows),ensemble_json=json.dumps(ensemble),units_json=json.dumps(units),runs=run_structs),long_field_names=True,do_compression=True)
    if hdf5:
        import h5py
        with h5py.File(out/'experiment.h5','x') as file:
            file.attrs['validation_status']=STATUS
            file.create_group('experiment').attrs['json']=store.experiment.model_dump_json()
            scenarios=file.create_group('scenarios')
            for s in store.experiment.scenarios:scenarios.create_group(s.id).attrs['json']=s.model_dump_json()
            configurations=file.create_group('configurations')
            for key,value in configuration_rows.items():configurations.create_group(key).attrs['json']=json.dumps(value)
            group=file.create_group('runs')
            for values in run_structs.values():
                run=group.create_group(values['run_id']);run.attrs['manifest_json']=values['manifest_json']
                run.create_dataset('time',data=values['time']).attrs['unit']='s'
                dataset=run.create_dataset('telemetry',data=values['telemetry'],compression='gzip')
                dataset.attrs['channels']=json.dumps(values['channels'].tolist());dataset.attrs['units']=json.dumps(values['units'].tolist())
                run.create_group('metrics').attrs['json']=json.dumps([m.model_dump() for m in metrics[values['run_id']]])
            file.create_group('aggregate').attrs['json']=json.dumps(ensemble)
    lines=['# '+store.experiment.name,'',store.experiment.research_question,'',STATUS,'',
        'Deterministic software summary — no causal conclusions.',
        f'Runs: {len(records)}; completed: {sum(r.status=="COMPLETED" for r in records)}; failed: {sum(r.status=="FAILED" for r in records)}.',
        'Scenario space: '+json.dumps([s.model_dump() for s in store.experiment.scenarios]),
        'Sweeps: '+json.dumps([s.model_dump() for s in store.experiment.sweeps]),
        'Seeds: '+store.experiment.seed_policy.model_dump_json(),
        'Analysis window: '+store.experiment.analysis_window.model_dump_json(),
        'Run metrics and statistics: metrics.csv, ensemble_statistics.csv. Every statistic lists its contributing run IDs.',
        'Confidence intervals: Student t, unique wave seeds, no interval for n < 2.',
        'Visual fidelity: OPEN. Synthetic oscillator fixture, no real vessel prediction.']
    (out/'experiment_summary.md').write_text('\n\n'.join(lines),encoding='utf-8')
    return dict(destination=str(out),runs=len(records),completed=len(run_structs),mat=True,hdf5=hdf5)

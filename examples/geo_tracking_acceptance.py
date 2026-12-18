"""Normal existing experiment/batch pipeline, actual registered target, synthetic plant."""
import json
from pathlib import Path
from marine_sat_sim.application.project import new_project,save_project,load_project
from marine_sat_sim.application.modular import tracking_composition
from marine_sat_sim.experiments.models import ExperimentDefinition,RunConfiguration,ScenarioDefinition,MetricDefinition
from marine_sat_sim.experiments.store import Store,atomic_json
from marine_sat_sim.experiments.runner import BatchRunner,compare_reproduction
from marine_sat_sim.experiments.validation_metrics import compare_series

ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'outputs/geo_tracking'

def run():
    OUT.mkdir(parents=True,exist_ok=True)
    p=new_project();p.name='Türksat 5B / explicit synthetic hydro and generic antenna';p.duration_s=2.
    p.asset_composition=tracking_composition()
    save_project(p,OUT/'turksat5b.msatproj')
    assert load_project(OUT/'turksat5b.msatproj').asset_composition==p.asset_composition
    e=ExperimentDefinition(name=p.name,baseline=RunConfiguration(project=p),
        scenarios=[ScenarioDefinition(duration_s=2.)],notes='Nominal operator slot, synthetic hydro/antenna. Not measured orbit or validated hull.')
    e.metrics += [MetricDefinition(id='tracking_available_fraction',channel='tracking_available',operation='mean',unit='1')]
    store=Store.create(OUT/'experiments',e)
    runner=BatchRunner(store);runner.start();runner.thread.join(60)
    if runner.active:runner.cancel(True);raise RuntimeError('Tracking batch timeout')
    if runner.error:raise RuntimeError(runner.error)
    original=store.records()[0]
    if original.status!='COMPLETED':raise RuntimeError(original.error)
    reproduced=store.retry(original.run_id,reproduce=True)
    runner.start();runner.thread.join(60)
    if runner.active:runner.cancel(True);raise RuntimeError('Reproduction timeout')
    result=compare_reproduction(store,original.run_id,reproduced.run_id)
    a=store.rows(original);b=store.rows(store.get(reproduced.run_id))
    metric=compare_series([r['time_s'] for r in a],[r['pointing_error_rad'] for r in a],[r['pointing_error_rad'] for r in b])
    # Preserve full PSD report separately rather than losing comparison settings.
    atomic_json(OUT/'pointing_reproduction.json',metric)
    import numpy as np
    errors=np.array([r['pointing_error_rad'] for r in a])
    report=dict(experiment=str(store.folder),reproduction=result,rows=len(a),
        rms_pointing_error_deg=float(np.rad2deg(np.sqrt(np.mean(errors**2)))),
        maximum_pointing_error_deg=float(np.rad2deg(errors.max())),
        tracking_available_fraction=float(np.mean([r['tracking_available'] for r in a])),
        range_first_m=a[0]['satellite_range_m'],seed=42,duration_s=2.,dt_s=.002,
        physical_model='SYNTHETIC hydro + executable generic antenna',target='Türksat 5B nominal GEO',
        validation='LEVEL 0 deterministic reproduction; LEVEL 2/3 NOT ESTABLISHED',
        s175_execution=False,rf='pointing-error input connected; loss UNKNOWN without pattern',save_load=True)
    atomic_json(OUT/'acceptance.json',report);print(json.dumps(report,indent=2))

if __name__=='__main__':run()

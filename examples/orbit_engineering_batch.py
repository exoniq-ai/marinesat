"""Deterministic engineering batch: nominal GEO, SGP4, LEO. Isolated failures."""
import json
import traceback
from marine_sat_sim.application.modular import tracking_composition, sgp4_composition
from marine_sat_sim.experiments.store import atomic_json
try:
    from sgp4_experiment_lib import OUT, project_for, run_once, metrics_from_rows
except ImportError:
    from examples.sgp4_experiment_lib import OUT, project_for, run_once, metrics_from_rows


CASES = [
    dict(key='nominal_geo', duration=2.,
         composition=lambda: tracking_composition(),
         name='Batch / SYNTHETIC_HYDRO_GEO_REFERENCE Türksat 5B',
         notes='New batch copy of nominal GEO; does not overwrite historical geo_tracking folders.'),
    dict(key='sgp4_moving', duration=2.,
         composition=lambda: sgp4_composition('satellite.iridium-105'),
         name='Batch / SYNTHETIC_HYDRO_SGP4_REFERENCE IRIDIUM 105',
         notes='Moving-target SGP4. Different orbital conditions from GEO; not a numerical identity test vs GEO.'),
    dict(key='leo_reference', duration=2.,
         composition=lambda: sgp4_composition('satellite.iridium-165',
             simulation_start_utc='2026-09-14T11:32:05+00:00'),
         name='Batch / LEO reference IRIDIUM 165',
         notes='Short LEO window using the same synthetic hydro/antenna/controller as the other batch members.'),
]


def run():
    results = {}
    for case in CASES:
        try:
            p = project_for(case['composition'](), case['duration'], case['name'])
            store, record = run_once(OUT/'batch'/case['key'], p, case['notes'], 90)
            rows = store.rows(record)
            results[case['key']] = dict(status='COMPLETED', experiment=str(store.folder),
                experiment_id=store.experiment.id, run_id=record.run_id,
                scientific_manifest=record.scientific_manifest, **metrics_from_rows(rows))
        except Exception:
            results[case['key']] = dict(status='FAILED', error=traceback.format_exc())
    report = dict(batch_isolation=True, common='synthetic hydro + generic coupled antenna + PID',
                  not_historical_geo_folder=True, cases=results,
                  all_completed=all(v.get('status')=='COMPLETED' for v in results.values()))
    atomic_json(OUT/'batch_report.json', report)
    print(json.dumps({k: {kk: vv for kk, vv in v.items() if kk not in ('scientific_manifest', 'antenna_limits')}
                      for k, v in results.items()}, indent=2))
    return report


if __name__ == '__main__':
    run()

"""First SYNTHETIC_HYDRO_SGP4_REFERENCE closed-loop experiment. New IDs only."""
import json
from marine_sat_sim.application.modular import sgp4_composition
from marine_sat_sim.application.project import save_project, load_project
from marine_sat_sim.experiments.store import atomic_json
try:
    from sgp4_experiment_lib import OUT, project_for, run_once, reproduce, metrics_from_rows
except ImportError:
    from examples.sgp4_experiment_lib import OUT, project_for, run_once, reproduce, metrics_from_rows


def run():
    OUT.mkdir(parents=True, exist_ok=True)
    p = project_for(sgp4_composition('satellite.iridium-105'), 2.,
                    'SYNTHETIC_HYDRO_SGP4_REFERENCE / IRIDIUM 105')
    save_project(p, OUT/'iridium105.msatproj')
    assert load_project(OUT/'iridium105.msatproj').asset_composition == p.asset_composition
    notes = ('Celestrak Iridium NEXT TLE, sgp4==2.25 TEME, ECEF_PEF_NO_POLAR_MOTION. '
             'Synthetic hydro + generic coupled antenna. Not service availability. '
             'Not comparable as identical numbers to SYNTHETIC_HYDRO_GEO_REFERENCE.')
    store, original = run_once(OUT/'experiments', p, notes, 90)
    repro, _ = reproduce(store, original, 90)
    rows = store.rows(original)
    report = dict(experiment=str(store.folder), experiment_id=store.experiment.id,
        run_id=original.run_id, reproduction=repro, **metrics_from_rows(rows),
        scientific_manifest=original.scientific_manifest,
        target='satellite.iridium-105', norad=41921,
        source='Celestrak GP GROUP=iridium-NEXT',
        retrieval_utc='2026-09-15T10:54:00+00:00',
        element_epoch_utc='2026-09-14T07:40:25.244831+00:00',
        simulation_start_utc=p.asset_composition.simulation_start_utc,
        catalog_sha256='c51be5cce923cd1d915cac8f37fd0d2756adf186850553c5a68fe2b054483134',
        duration_s=2., dt_s=.002,
        physical_model='SYNTHETIC hydro + executable generic antenna',
        validation='LEVEL 0 deterministic reproduction; not experimental validation',
        s175_execution=False)
    atomic_json(OUT/'sgp4_acceptance.json', report)
    print(json.dumps(report, indent=2))
    return report


if __name__ == '__main__':
    run()

"""Iridium 165 LEO pass window. Engineering simulation, not service availability."""
import json
from marine_sat_sim.application.modular import sgp4_composition
from marine_sat_sim.experiments.store import atomic_json
try:
    from sgp4_experiment_lib import OUT, project_for, run_once, metrics_from_rows
except ImportError:
    from examples.sgp4_experiment_lib import OUT, project_for, run_once, metrics_from_rows


def run():
    composition = sgp4_composition('satellite.iridium-165',
        simulation_start_utc='2026-09-14T11:32:05+00:00')
    p = project_for(composition, 20., 'LEO reference / IRIDIUM 165 visible peak window')
    notes = ('20 s around a verified Iridium NEXT pass near 36N 30E. '
             'ENGINEERING_SIMULATION_NOT_SERVICE_AVAILABILITY. POINTING_LOSS=UNKNOWN.')
    store, record = run_once(OUT/'leo_experiments', p, notes, 300)
    rows = store.rows(record)
    report = dict(experiment=str(store.folder), experiment_id=store.experiment.id,
        run_id=record.run_id, **metrics_from_rows(rows),
        scientific_manifest=record.scientific_manifest,
        target='satellite.iridium-165', norad=int(rows[0]['norad_cat_id']),
        source='Space-Track.org gp_history, Iridium NEXT element sets',
        retrieval_utc='2026-12-20T10:20:09+00:00',
        simulation_start_utc=composition.simulation_start_utc,
        catalog_sha256='1653b17f5fb285ad9b4d9e197fb7c966cd1d3896642e4765ed3909a36a90661a',
        duration_s=20., dt_s=.002)
    atomic_json(OUT/'leo_pass.json', report)
    print(json.dumps(report, indent=2))
    return report


if __name__ == '__main__':
    run()

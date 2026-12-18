"""Natural Iridium 121 → 118 handover under KEEP_WHILE_VISIBLE_ELSE_HIGHEST."""
import json
import numpy as np
from marine_sat_sim.application.modular import constellation_composition
from marine_sat_sim.experiments.store import atomic_json
try:
    from sgp4_experiment_lib import OUT, project_for, run_once, metrics_from_rows
except ImportError:
    from examples.sgp4_experiment_lib import OUT, project_for, run_once, metrics_from_rows


def run():
    composition = constellation_composition()
    p = project_for(composition, 104., 'Constellation handover fixture / IRIDIUM 121 then 118')
    notes = ('Natural visibility handover from Celestrak Iridium NEXT members 121→118. '
             'Policy KEEP_WHILE_VISIBLE_ELSE_HIGHEST. Not a service-availability claim. '
             'Orbits were not edited to force the event.')
    store, record = run_once(OUT/'handover_experiments', p, notes, 900)
    rows = store.rows(record)
    events = [(r['time_s'], int(r['tracking_event']), int(r['active_norad_id'])) for r in rows]
    handover = next((e for e in events if e[1] == 3), None)
    if handover is None:
        norad = [int(r['active_norad_id']) for r in rows]
        change = next((i for i in range(1, len(norad)) if norad[i] != norad[0] and norad[i] != 0), None)
        if change is not None:
            handover = (rows[change]['time_s'], 3, norad[change])
    acquisition = next((e for e in events if e[1] == 1), None)
    if handover is None:
        report = dict(HANDOVER_TEST='NOT_EVALUATED_DATA_WINDOW', experiment=str(store.folder),
                      scientific_manifest=record.scientific_manifest)
        atomic_json(OUT/'handover.json', report)
        print(json.dumps(report, indent=2))
        return report
    t_h = handover[0]
    pre = [r for r in rows if t_h-2 <= r['time_s'] < t_h]
    post = [r for r in rows if t_h < r['time_s'] <= t_h+2]
    interruption = []
    active = False
    start = None
    for r in rows:
        tracking = bool(r['tracking_available'])
        if active and not tracking:
            start = r['time_s']
        if (not active) and tracking and start is not None:
            interruption.append(r['time_s']-start)
            start = None
        active = tracking
    report = dict(
        HANDOVER_TEST='EXECUTED',
        experiment=str(store.folder), experiment_id=store.experiment.id, run_id=record.run_id,
        candidate_set=['satellite.iridium-121', 'satellite.iridium-118'],
        policy='KEEP_WHILE_VISIBLE_ELSE_HIGHEST',
        acquisition_event=acquisition, handover_timestamp_s=t_h,
        selected_before=int(pre[-1]['active_norad_id']) if pre else None,
        selected_after=int(post[0]['active_norad_id']) if post else None,
        selection_reason='keep current while visible; on loss choose highest elevation',
        pre_handover_pointing_error_deg=float(np.rad2deg(np.mean([r['pointing_error_rad'] for r in pre]))) if pre else None,
        post_handover_pointing_error_deg=float(np.rad2deg(np.mean([r['pointing_error_rad'] for r in post]))) if post else None,
        post_handover_max_pointing_error_deg=float(np.rad2deg(max(r['pointing_error_rad'] for r in post))) if post else None,
        tracking_interruption_duration_s=float(sum(interruption)),
        **metrics_from_rows(rows),
        scientific_manifest=record.scientific_manifest)
    atomic_json(OUT/'handover.json', report)
    print(json.dumps(report, indent=2))
    return report


if __name__ == '__main__':
    run()

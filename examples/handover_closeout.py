"""Handover closeout: latch tracking_event, wrap-safe rates, GEO copy. New folder only."""
import json
import numpy as np
from pathlib import Path
from marine_sat_sim.application.modular import constellation_composition, tracking_composition
from marine_sat_sim.application.project import load_project
from marine_sat_sim.experiments.store import atomic_json
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.data.moving_base_report import read_rows
try:
    from sgp4_experiment_lib import OUT, project_for, run_once, metrics_from_rows
except ImportError:
    from examples.sgp4_experiment_lib import OUT, project_for, run_once, metrics_from_rows

CLOSE = OUT / 'handover_closeout'
ROOT = Path(__file__).resolve().parents[1]
FROZEN_GEO = dict(rms=0.3760943769062936, maximum=0.5052003637154175, rows=1001)


def _handover_report(store, record, rows):
    events = [(r['time_s'], int(r['tracking_event']), int(r['active_norad_id'])) for r in rows]
    latched = [e for e in events if e[1] == 3]
    norad = np.array([int(r['active_norad_id']) for r in rows])
    times = np.array([r['time_s'] for r in rows])
    change = np.where(np.diff(norad) != 0)[0]
    t_switch = float(times[int(change[0])+1]) if len(change) else None
    t_event = latched[0][0] if latched else None
    t_h = t_event if t_event is not None else t_switch
    if t_h is None:
        return dict(HANDOVER_TEST='NOT_EVALUATED_DATA_WINDOW', experiment=str(store.folder),
                    scientific_manifest=record.scientific_manifest)
    idx = int(np.argmin(np.abs(times-t_h)))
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
    naive_peak = float(np.max(np.abs([r['required_azimuth_rate_naive_rad_s'] for r in rows])))
    wrap_safe_peak = float(np.max(np.abs([r['required_azimuth_rate_rad_s'] for r in rows])))
    continuous_peak = float(np.max(np.abs([r['required_azimuth_rate_continuous_rad_s'] for r in rows])))
    antenna_peak = float(np.max(np.abs([r['antenna_azimuth_rate_rad_s'] for r in rows])))
    wrap_at_switch = bool(rows[idx].get('azimuth_wrap_discontinuity'))
    return dict(
        HANDOVER_TEST='EXECUTED',
        tracking_event_latched=bool(latched),
        tracking_event_at_switch=int(rows[idx]['tracking_event']),
        handover_timestamp_s=t_h,
        norad_switch_timestamp_s=t_switch,
        tracking_event_timestamp_s=t_event,
        timestamps_agree=t_event is not None and t_switch is not None and abs(t_event-t_switch) < 1e-9,
        previous_norad_id=int(norad[idx-1]),
        new_norad_id=int(norad[idx]),
        previous_target='satellite.iridium-121' if int(norad[idx-1])==42812 else str(int(norad[idx-1])),
        new_target='satellite.iridium-118' if int(norad[idx])==42807 else str(int(norad[idx])),
        selection_reason='keep current while visible; on loss choose highest elevation',
        pre_handover_pointing_error_deg=float(np.rad2deg(np.mean([r['pointing_error_rad'] for r in pre]))) if pre else None,
        post_handover_pointing_error_deg=float(np.rad2deg(np.mean([r['pointing_error_rad'] for r in post]))) if post else None,
        post_handover_max_pointing_error_deg=float(np.rad2deg(max(r['pointing_error_rad'] for r in post))) if post else None,
        tracking_interruption_duration_s=float(sum(interruption)),
        wrap_treatment=dict(
            naive_peak_required_az_rate_rad_s=naive_peak,
            wrap_safe_peak_required_az_rate_rad_s=wrap_safe_peak,
            continuous_peak_required_az_rate_rad_s=continuous_peak,
            wrap_safe_peak_antenna_az_rate_rad_s=antenna_peak,
            wrap_discontinuity_at_switch=wrap_at_switch,
            target_switch_discontinuity_at_switch=bool(rows[idx].get('target_switch_discontinuity')),
            note=('Naive finite difference treats principal-value jumps and target switches as motion. '
                  'required_azimuth_rate_rad_s uses principal_delta. '
                  'required_azimuth_rate_continuous_rad_s is 0 on target-switch samples. '
                  'Antenna physics were not changed.')),
        physical_peak_az_rate_after_wrap_safe_rad_s=continuous_peak,
        **metrics_from_rows(rows),
        scientific_manifest=record.scientific_manifest,
        experiment=str(store.folder), experiment_id=store.experiment.id, run_id=record.run_id,
        orbits_modified=False)


def run_handover():
    composition = constellation_composition()
    p = project_for(composition, 104., 'Handover closeout / IRIDIUM 121 then 118')
    notes = ('Closeout rerun with same-timestamp observe(t) cache. Natural Iridium NEXT handover. Orbits not edited.')
    store, record = run_once(CLOSE/'handover', p, notes, 900)
    rows = store.rows(record)
    report = _handover_report(store, record, rows)
    atomic_json(CLOSE/'handover.json', report)
    return report


def run_geo_reproduction():
    composition = tracking_composition()
    p = project_for(composition, 2., 'GEO closeout copy / Türksat 5B nominal')
    notes = 'New experiment ID; does not overwrite outputs/geo_tracking.'
    store, record = run_once(CLOSE/'geo_reproduction', p, notes, 90)
    rows = store.rows(record)
    errors = np.array([r['pointing_error_rad'] for r in rows])
    report = dict(
        experiment=str(store.folder), experiment_id=store.experiment.id, run_id=record.run_id,
        rows=len(rows), historical_folder_overwritten=False,
        rms_pointing_error_deg=float(np.rad2deg(np.sqrt(np.mean(errors**2)))),
        maximum_pointing_error_deg=float(np.rad2deg(errors.max())),
        frozen_rms_pointing_error_deg=FROZEN_GEO['rms'],
        frozen_maximum_pointing_error_deg=FROZEN_GEO['maximum'],
        rms_matches_frozen=abs(float(np.rad2deg(np.sqrt(np.mean(errors**2))))-FROZEN_GEO['rms'])<1e-12,
        max_matches_frozen=abs(float(np.rad2deg(errors.max()))-FROZEN_GEO['maximum'])<1e-12,
        historical_acceptance=str(ROOT/'outputs/geo_tracking/acceptance.json'))
    atomic_json(CLOSE/'geo_reproduction.json', report)
    return report


def run_frozen_physics():
    old = ROOT/'outputs/gui_milestone_0_4_1'
    expected = read_rows(old/'physics_before.csv')
    p = load_project(old/'physics_reference.msatproj')
    actual = SimulationEngine(p.dt_s, p.duration_s).run(build_scenario(p))
    report = dict(exact=actual==expected, rows=len(actual), channels=len(actual[0]),
                  max_difference=max(abs(float(x[k])-float(y[k])) for x,y in zip(expected,actual) for k in x))
    atomic_json(CLOSE/'frozen_physics.json', report)
    return report


def run():
    CLOSE.mkdir(parents=True, exist_ok=True)
    physics = run_frozen_physics()
    geo = run_geo_reproduction()
    handover = run_handover()
    summary = dict(frozen_physics=physics, geo_reproduction=geo,
                   handover={k: handover[k] for k in handover if k not in ('scientific_manifest','antenna_limits')})
    atomic_json(CLOSE/'closeout.json', summary)
    print(json.dumps(summary, indent=2))
    return summary


if __name__ == '__main__':
    run()

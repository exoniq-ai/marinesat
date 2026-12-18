"""Closed-loop SYNTHETIC_HYDRO_SGP4_REFERENCE helpers. New experiment IDs only."""
import json
import math
from pathlib import Path
import numpy as np
from marine_sat_sim.application.project import new_project, save_project, load_project
from marine_sat_sim.experiments.models import ExperimentDefinition, RunConfiguration, ScenarioDefinition, MetricDefinition
from marine_sat_sim.experiments.store import Store, atomic_json
from marine_sat_sim.experiments.runner import BatchRunner, compare_reproduction

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'outputs/sgp4_tracking'

LIMITS = dict(azimuth_rate='represented as motor shaft speed_limit_rad_s=30 via gear 10',
              elevation_rate='represented as motor shaft speed_limit_rad_s=30 via gear 10',
              acceleration='NOT_REPRESENTED in the active plant',
              voltage='EXECUTABLE voltage_limit_V=24',
              classification='GENERIC_COUPLED_PLANT / not Intellian dynamics')


def project_for(composition, duration_s, name):
    p = new_project()
    p.name = name
    p.duration_s = duration_s
    p.asset_composition = composition
    return p


def run_once(store_parent, project, notes, timeout_s):
    store_parent.mkdir(parents=True, exist_ok=True)
    e = ExperimentDefinition(name=project.name, baseline=RunConfiguration(project=project),
        scenarios=[ScenarioDefinition(duration_s=project.duration_s, satellite_longitude_deg=42.)],
        notes=notes)
    e.metrics += [
        MetricDefinition(id='tracking_available_fraction', channel='tracking_available', operation='mean', unit='1'),
        MetricDefinition(id='pointing_error_rms_rad', channel='pointing_error_rad', operation='rms', unit='rad'),
        MetricDefinition(id='pointing_error_max_rad', channel='pointing_error_rad', operation='max', unit='rad'),
        MetricDefinition(id='los_rate_max_rad_s', channel='satellite_los_rate_rad_s', operation='max', unit='rad/s'),
        MetricDefinition(id='az_voltage_sat_mean', channel='az_voltage_saturated', operation='mean', unit='1'),
        MetricDefinition(id='el_voltage_sat_mean', channel='el_voltage_saturated', operation='mean', unit='1'),
        MetricDefinition(id='az_speed_limit_mean', channel='az_speed_limit_active', operation='mean', unit='1'),
        MetricDefinition(id='el_speed_limit_mean', channel='el_speed_limit_active', operation='mean', unit='1'),
    ]
    store = Store.create(store_parent, e)
    runner = BatchRunner(store)
    runner.start()
    runner.thread.join(timeout_s)
    if runner.active:
        runner.cancel(True)
        raise RuntimeError('Batch timeout for '+project.name)
    if runner.error:
        raise RuntimeError(runner.error)
    record = store.records()[0]
    if record.status != 'COMPLETED':
        raise RuntimeError(record.error or record.status)
    return store, record


def reproduce(store, original, timeout_s):
    reproduced = store.retry(original.run_id, reproduce=True)
    runner = BatchRunner(store)
    runner.start()
    runner.thread.join(timeout_s)
    if runner.active:
        runner.cancel(True)
        raise RuntimeError('Reproduction timeout')
    if runner.error:
        raise RuntimeError(runner.error)
    result = compare_reproduction(store, original.run_id, reproduced.run_id)
    return result, store.get(reproduced.run_id)


def metrics_from_rows(rows):
    err = np.array([r['pointing_error_rad'] for r in rows])
    vis = np.array([r['satellite_visible'] for r in rows], float)
    avail = np.array([r['tracking_available'] for r in rows], float)
    los_rate = np.array([r['satellite_los_rate_rad_s'] for r in rows])
    az_req = np.array([r['required_azimuth_rate_rad_s'] for r in rows])
    el_req = np.array([r['required_elevation_rate_rad_s'] for r in rows])
    rng = np.array([r['satellite_range_m'] for r in rows])
    el = np.array([r['satellite_elevation_rad'] for r in rows])
    az_i = np.array([r['az_motor_current_A'] for r in rows])
    el_i = np.array([r['el_motor_current_A'] for r in rows])
    cmd_az = np.array([r['controller_az_command_V'] for r in rows])
    cmd_el = np.array([r['controller_el_command_V'] for r in rows])
    visible_idx = np.where(vis > 0)[0]
    acquisition_s = None if len(visible_idx) == 0 else float(rows[int(visible_idx[0])]['time_s'])
    loss_s = None
    if len(visible_idx):
        last = int(visible_idx[-1])
        if last < len(rows) - 1:
            loss_s = float(rows[last+1]['time_s'])
    return dict(
        samples=len(rows),
        rms_pointing_error_deg=float(np.rad2deg(np.sqrt(np.mean(err**2)))),
        maximum_pointing_error_deg=float(np.rad2deg(err.max())),
        tracking_available_fraction=float(avail.mean()),
        visibility_fraction=float(vis.mean()),
        maximum_los_angular_rate_rad_s=float(los_rate.max()),
        maximum_required_az_rate_rad_s=float(np.max(np.abs(az_req))),
        maximum_required_el_rate_rad_s=float(np.max(np.abs(el_req))),
        maximum_required_az_rate_naive_rad_s=float(np.max(np.abs([r.get('required_azimuth_rate_naive_rad_s', r['required_azimuth_rate_rad_s']) for r in rows]))),
        maximum_required_az_rate_continuous_rad_s=float(np.max(np.abs([r.get('required_azimuth_rate_continuous_rad_s', r['required_azimuth_rate_rad_s']) for r in rows]))),
        azimuth_wrap_samples=int(sum(bool(r.get('azimuth_wrap_discontinuity')) for r in rows)),
        target_switch_samples=int(sum(bool(r.get('target_switch_discontinuity')) for r in rows)),
        maximum_elevation_deg=float(np.rad2deg(el.max())),
        minimum_range_m=float(rng.min()),
        az_current_rms_A=float(np.sqrt(np.mean(az_i**2))),
        el_current_rms_A=float(np.sqrt(np.mean(el_i**2))),
        az_current_peak_A=float(np.max(np.abs(az_i))),
        el_current_peak_A=float(np.max(np.abs(el_i))),
        controller_effort_rms_V=float(np.sqrt(np.mean(cmd_az**2+cmd_el**2)/2)),
        az_voltage_saturation_fraction=float(np.mean([r['az_voltage_saturated'] for r in rows])),
        el_voltage_saturation_fraction=float(np.mean([r['el_voltage_saturated'] for r in rows])),
        az_speed_limit_fraction=float(np.mean([r.get('az_speed_limit_active', False) for r in rows])),
        el_speed_limit_fraction=float(np.mean([r.get('el_speed_limit_active', False) for r in rows])),
        rate_limit_violation_fraction=float(np.mean([r['rate_limit_violation'] for r in rows])),
        acceleration_limit='NOT_REPRESENTED',
        rf_pointing_loss='UNKNOWN',
        rf_fspl='UNKNOWN_CARRIER_FREQUENCY' if 'rf_free_space_loss_db' not in rows[0] else 'COMPUTED',
        acquisition_time_s=acquisition_s,
        loss_of_visibility_time_s=loss_s,
        classification='ENGINEERING_SIMULATION_NOT_SERVICE_AVAILABILITY',
        antenna_limits=LIMITS)

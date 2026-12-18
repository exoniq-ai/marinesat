"""Illustrative examples of the MarineSat SoftwareX manuscript.

The experiment API of ``marine_sat_sim`` is used (ExperimentDefinition, Store, BatchRunner,
metrics); Example 4 also calls the headless advanced entry point and the advanced modules. Every run is SYNTHETIC: the vessel is the six-oscillator
hydrodynamic fixture shipped with the package, not a hull, and nothing here is a
physically validated result.

    python softwarex_examples.py geo        --out RUNS   # one 60 s GEO run
    python softwarex_examples.py experiment --out RUNS --hs 1.5 --tp 6.5
    python softwarex_examples.py leo        --out RUNS --start 2026-09-14T11:31:40+00:00
    python softwarex_examples.py advanced   --out RUNS --jobs 4   # estimator x controller comparison (ADVANCED mode)

Each command creates one experiment folder below RUNS (raw 500 Hz telemetry, run
manifests, metrics) and writes ``summary.json`` next to it. Cost on a four-core desktop:
about 7-25 s of wall-clock time per simulated second, depending on how many runs share it.
Example 4 (``advanced``) runs the Example 2 sea state (Hs 1.5 m, Tp 6.5 s, Kp 60) in ADVANCED ENGINEERING mode,
five estimator/controller arms on the same four wave seeds, ``--jobs`` runs at a time; its raw telemetry is written
below ``runs/`` of its experiment folder.
"""
import argparse
import csv
import hashlib
import json
import math
import multiprocessing
import os
import time
from concurrent.futures import ProcessPoolExecutor, wait
from pathlib import Path

# One BLAS/OpenMP thread, here and in the run processes started below (they inherit the environment). The thread
# count changes the summation order inside NumPy's linear algebra, so with the default of one thread per core the
# raw telemetry differs in its last bits between machines and settings. Set before NumPy is first imported.
BLAS_THREAD_VARIABLES = ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')
for _name in BLAS_THREAD_VARIABLES:
    os.environ.setdefault(_name, '1')

from marine_sat_sim.advanced.control import AxisControlSpec
from marine_sat_sim.advanced.controllers.spec import LawSpec
from marine_sat_sim.advanced.estimator import EstimatorSpec, realistic_aided_spec
from marine_sat_sim.advanced.mode import AdvancedSpec, AxisSpec
from marine_sat_sim.advanced.realistic_aid import RealisticAidSpec
from marine_sat_sim.application.modular import sgp4_composition
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.provenance import current as provenance
from marine_sat_sim.drive_design.experiment import run_spec_advanced, spec_from_project
from marine_sat_sim.experiments.metrics import aggregate, compare, evaluate, statistics
from marine_sat_sim.experiments.models import (AnalysisWindow, ComparisonDefinition, DatasetManifest, ExperimentDefinition,
                                               MetricDefinition, ParameterSweep, RunConfiguration,
                                               ScenarioDefinition, SeedPolicy, compile_runs, digest)
from marine_sat_sim.experiments.runner import BatchRunner
from marine_sat_sim.experiments.store import Store, atomic_json

GEO_LONGITUDE_DEG = 50.0      # geostationary slot seen from the fixture position 36 N, 30 E
BASE_SEED = 2026              # wave-phase seed of the first replicate
SETTLE_S = 2.0                # start of the analysis window (initial alignment transient excluded)
REPORTED = ('pointing_error_deg__rms', 'pointing_error_deg__percentile', 'pointing_error_deg__abs_peak',
            'vessel_roll_rad__rms', 'vessel_pitch_rad__rms', 'az_motor_current_A__rms', 'el_motor_current_A__rms',
            'az_motor_voltage_V__abs_peak', 'el_motor_voltage_V__abs_peak', 'az_electrical_energy', 'el_electrical_energy')
PLOT_CHANNELS = (
    'time_s', 'wave_elevation_m', 'vessel_roll_rad', 'vessel_pitch_rad', 'vessel_yaw_rad', 'vessel_heave_m',
    'target_azimuth_rad', 'target_elevation_rad', 'command_target_azimuth_rad', 'command_target_elevation_rad',
    'antenna_azimuth_rad', 'antenna_elevation_rad', 'pointing_error_deg', 'az_motor_voltage_V', 'el_motor_voltage_V',
    'az_motor_current_A', 'el_motor_current_A', 'az_motor_speed_rad_s', 'el_motor_speed_rad_s',
    'imu_roll_measurement', 'imu_pitch_measurement', 'mount_accel_x_m_s2', 'mount_accel_y_m_s2', 'mount_accel_z_m_s2',
    'az_limit_hit', 'el_limit_hit', 'az_voltage_saturated', 'el_voltage_saturated', 'az_speed_limit_active',
    'el_speed_limit_active', 'az_current_limit_active', 'el_current_limit_active', 'satellite_visible',
    'satellite_range_m', 'satellite_azimuth_rad', 'satellite_elevation_rad', 'satellite_los_rate_rad_s',
    'required_azimuth_rate_rad_s', 'required_elevation_rate_rad_s', 'azimuth_wrap_discontinuity', 'tracking_available',
    'target_azimuth_unwrapped_rad', 'antenna_azimuth_unwrapped_rad')


def window(duration_s):
    """Analysis window: the first SETTLE_S seconds are excluded when the run is long enough."""
    return AnalysisWindow(start_s=SETTLE_S if duration_s > 2 * SETTLE_S else 0.0, end_s=duration_s)


def execute(parent, experiment, timeout_s):
    """Freeze the experiment on disk, run every queued run, return (store, wall seconds)."""
    parent = Path(parent)
    parent.mkdir(parents=True, exist_ok=True)
    store = Store.create(parent, experiment)
    runner = BatchRunner(store)
    started = time.perf_counter()
    runner.start()
    runner.thread.join(timeout_s)
    if runner.active:
        runner.cancel(True)
        raise RuntimeError('batch timeout')
    if runner.error:
        raise RuntimeError(runner.error)
    failed = [(r.label, r.status, r.error) for r in store.records() if r.status != 'COMPLETED']
    if failed:
        raise RuntimeError(f'runs not completed: {failed}')
    return store, time.perf_counter() - started


def decimate(store, record, path, step=10):
    """Copy every ``step``-th raw sample of the plotted channels (500 Hz -> 50 Hz)."""
    store.verify(record)
    with store.resolve(record.files['telemetry']).open(newline='', encoding='utf-8') as source, \
            Path(path).open('w', newline='', encoding='utf-8') as target:
        reader = csv.DictReader(source)
        names = [name for name in PLOT_CHANNELS if name in reader.fieldnames]
        writer = csv.DictWriter(target, fieldnames=names, extrasaction='ignore')
        writer.writeheader()
        for index, row in enumerate(reader):
            if index % step == 0:
                writer.writerow(row)


def summarise(store, wall_s, extra=None):
    records = store.records()
    by_run = store.metrics()
    runs = []
    for record in records:
        values = {m.metric_id: m.value for m in by_run[record.run_id] if m.status == 'OK'}
        runs.append(dict(label=record.label, run_id=record.run_id, seed=record.seed, overrides=record.overrides,
                         hs_m=record.scenario.hs_m, tp_s=record.scenario.tp_s, duration_s=record.scenario.duration_s,
                         configuration_hash=record.configuration_hash, input_hash=record.input_hash,
                         status=record.status, telemetry_sha256=record.file_hashes.get('telemetry'),
                         metrics=values, validation_status=record.validation_status))
    statistics = [a for a in aggregate(records, by_run) if a['metric_id'] in REPORTED or a['metric_id'] in (extra or {})]
    summary = dict(experiment_id=store.experiment.id, name=store.experiment.name, folder=str(store.folder),
                   wall_clock_s=wall_s, simulated_s=sum(r.scenario.duration_s for r in records),
                   analysis_window=store.experiment.analysis_window.model_dump(), provenance=provenance(),
                   blas_threads={name: os.environ.get(name) for name in BLAS_THREAD_VARIABLES},
                   runs=runs, statistics=statistics)
    summary.update(extra or {})
    (store.folder / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False), encoding='utf-8')
    return summary


def geo(out, duration_s=60.0, timeout_s=4 * 3600):
    """Example 1: one closed-loop run against a geostationary target."""
    experiment = ExperimentDefinition(
        name='SoftwareX example 1: GEO tracking in a synthetic irregular sea',
        research_question='What do the vessel motion, the commanded and achieved pedestal angles and the pointing error look like in one run?',
        baseline=RunConfiguration(project=new_project()),
        scenarios=[ScenarioDefinition(name='Hs 1.5 m, Tp 6.5 s', hs_m=1.5, tp_s=6.5,
                                      satellite_longitude_deg=GEO_LONGITUDE_DEG, duration_s=duration_s)],
        seed_policy=SeedPolicy(mode='FIXED', base=BASE_SEED),
        analysis_window=window(duration_s))
    store, wall_s = execute(Path(out) / 'ex1_geo', experiment, timeout_s)
    record = store.records()[0]
    decimate(store, record, store.folder / 'telemetry_50Hz.csv')
    return summarise(store, wall_s)


def experiment(out, hs_m, tp_s, duration_s=20.0, replicates=4, gains=(60.0, 120.0), timeout_s=8 * 3600):
    """Example 2: proportional-gain sweep with replicate wave seeds (common random numbers)."""
    definition = ExperimentDefinition(
        name=f'SoftwareX example 2: PID gain sweep, Hs {hs_m} m, Tp {tp_s} s',
        research_question='Does doubling the proportional gain of both axis controllers reduce the pointing error in this sea state?',
        baseline=RunConfiguration(project=new_project()),
        scenarios=[ScenarioDefinition(name=f'Hs {hs_m} m, Tp {tp_s} s', hs_m=hs_m, tp_s=tp_s,
                                      satellite_longitude_deg=GEO_LONGITUDE_DEG, duration_s=duration_s)],
        sweeps=[ParameterSweep(path='pid.Kp', mode='LIST', values=list(gains))],
        seed_policy=SeedPolicy(mode='REPLICATES', base=BASE_SEED, count=replicates, common_random_numbers=True),
        analysis_window=window(duration_s))
    tag = f'ex2_hs{hs_m:g}_tp{tp_s:g}'.replace('.', 'p')
    store, wall_s = execute(Path(out) / tag, definition, timeout_s)
    records = store.records()
    hashes = {r.overrides['pid.Kp']: r.configuration_hash for r in records}
    paired = compare(records, store.metrics(), ComparisonDefinition(
        baseline_hash=hashes[gains[0]], candidate_hash=hashes[gains[1]], metric_id='pointing_error_deg__rms', design='PAIRED'))
    return summarise(store, wall_s, dict(hs_m=hs_m, tp_s=tp_s, gains=list(gains),
                                         configuration_by_gain={str(k): v for k, v in hashes.items()},
                                         paired_comparison=paired))


def leo(out, start_utc, tag, duration_s=60.0, satellite='satellite.iridium-165', timeout_s=4 * 3600):
    """Example 3: SGP4-propagated low-Earth-orbit target (TLE shipped with the package)."""
    project = new_project()
    project.asset_composition = sgp4_composition(satellite, simulation_start_utc=start_utc)
    definition = ExperimentDefinition(
        name=f'SoftwareX example 3: SGP4 pass segment {tag}',
        research_question='How do the required axis rates of a low-Earth-orbit pass interact with a two-axis pedestal?',
        baseline=RunConfiguration(project=project),
        scenarios=[ScenarioDefinition(name='Hs 1.5 m, Tp 6.5 s', hs_m=1.5, tp_s=6.5, duration_s=duration_s)],
        seed_policy=SeedPolicy(mode='FIXED', base=BASE_SEED),
        analysis_window=window(duration_s))
    added = [MetricDefinition(id='required_az_rate_peak', channel='required_azimuth_rate_rad_s', operation='abs_peak', unit='rad/s'),
             MetricDefinition(id='required_el_rate_peak', channel='required_elevation_rate_rad_s', operation='abs_peak', unit='rad/s'),
             MetricDefinition(id='los_rate_max', channel='satellite_los_rate_rad_s', operation='max', unit='rad/s'),
             MetricDefinition(id='tracking_available_fraction', channel='tracking_available', operation='mean', unit='1'),
             MetricDefinition(id='az_speed_limit_fraction', channel='az_speed_limit_active', operation='mean', unit='1'),
             MetricDefinition(id='az_voltage_saturated_fraction', channel='az_voltage_saturated', operation='mean', unit='1'),
             MetricDefinition(id='el_limit_hit_fraction', channel='el_limit_hit', operation='mean', unit='1')]
    definition.metrics += added
    store, wall_s = execute(Path(out) / f'ex3_leo_{tag}', definition, timeout_s)
    record = store.records()[0]
    decimate(store, record, store.folder / 'telemetry_50Hz.csv')
    return summarise(store, wall_s, dict({m.id: None for m in added}, satellite=satellite, simulation_start_utc=start_utc,
                                         scientific_manifest=record.scientific_manifest))


ADVANCED_ARMS = (            # (arm id, estimator, controller); PID is the baseline controller, LAW is the --family Controller Lab law
    ('CF_PID', 'CF', 'PID'), ('EKF_PID', 'EKF', 'PID'), ('CF_LAW', 'CF', 'LAW'), ('EKF_LAW', 'EKF', 'LAW'),
    ('IDEAL_PID', 'IDEAL', 'PID'))
ADVANCED_DIFFERENCES = (     # (name, candidate arm, baseline arm): candidate minus baseline, per wave seed
    ('ekf_pid', 'EKF_PID', 'CF_PID'), ('ideal_pid', 'IDEAL_PID', 'CF_PID'), ('law_on_cf', 'CF_LAW', 'CF_PID'),
    ('law_on_ekf', 'EKF_LAW', 'EKF_PID'), ('ekf_law', 'EKF_LAW', 'CF_PID'))
ADVANCED_METRICS = (         # (id, channel, operation, unit, window: 'main' | 'late')
    ('pointing_error_deg__rms', 'pointing_error_deg', 'rms', 'deg', 'main'),
    ('pointing_error_deg__abs_peak', 'pointing_error_deg', 'abs_peak', 'deg', 'main'),
    ('attitude_command_error_deg__rms', 'attitude_command_error_deg', 'rms', 'deg', 'main'),
    ('servo_az_error_deg__rms', 'servo_az_error_deg', 'rms', 'deg', 'main'),
    ('servo_el_error_deg__rms', 'servo_el_error_deg', 'rms', 'deg', 'main'),
    ('pointing_error_deg__rms_late', 'pointing_error_deg', 'rms', 'deg', 'late'),
    ('attitude_command_error_deg__rms_late', 'attitude_command_error_deg', 'rms', 'deg', 'late'),
    ('az_limit_hit_fraction', 'az_limit_hit', 'mean', '1', 'main'),
    ('el_limit_hit_fraction', 'el_limit_hit', 'mean', '1', 'main'),
    ('az_voltage_saturated_fraction', 'az_voltage_saturated', 'mean', '1', 'main'),
    ('el_voltage_saturated_fraction', 'el_voltage_saturated', 'mean', '1', 'main'),
    ('az_speed_limit_fraction', 'az_speed_limit_active', 'mean', '1', 'main'),
    ('el_speed_limit_fraction', 'el_speed_limit_active', 'mean', '1', 'main'),
    ('az_current_limit_fraction', 'az_current_limit_active', 'mean', '1', 'main'),
    ('el_current_limit_fraction', 'el_current_limit_active', 'mean', '1', 'main'))
ADVANCED_PRIMARY = 'pointing_error_deg__rms'


def advanced_definition(duration_s, replicates):
    """Example 2 at Hs 1.5 m: the Kp 60 baseline project, the same seeds and the same analysis window."""
    return ExperimentDefinition(
        name='SoftwareX example 4: estimator and controller comparison in ADVANCED mode, Hs 1.5 m, Tp 6.5 s',
        research_question='Does an aided attitude estimator or a different controller family reduce the pointing error left by the default configuration?',
        baseline=RunConfiguration(project=new_project(), overrides={'pid.Kp': 60.0}),
        scenarios=[ScenarioDefinition(name='Hs 1.5 m, Tp 6.5 s', hs_m=1.5, tp_s=6.5,
                                      satellite_longitude_deg=GEO_LONGITUDE_DEG, duration_s=duration_s)],
        seed_policy=SeedPolicy(mode='REPLICATES', base=BASE_SEED, count=replicates, common_random_numbers=True),
        analysis_window=window(duration_s))


def advanced_spec(estimator, controller, family, seed):
    """AdvancedSpec of one arm. The aided-estimator noise seed equals the wave seed; sensor seeds keep their defaults."""
    if estimator == 'CF':
        kind = EstimatorSpec(kind='HISTORICAL_CF')
    elif estimator == 'EKF':
        kind = realistic_aided_spec(RealisticAidSpec(seed=seed))
    else:
        kind = EstimatorSpec(kind='GROUND_TRUTH_DIAGNOSTIC')
    axis = AxisSpec() if controller == 'PID' else AxisSpec(controller=AxisControlSpec(kind='LAB', law=LawSpec(family=family)))
    return AdvancedSpec(estimator=kind, az=axis, el=axis)


def controller_design(meta):
    """Per-axis Controller Lab design status of a run (family, status, warning, least closed-loop damping), None for the PID."""
    lab = meta.get('advanced', {}).get('controller_lab')
    if not lab:
        return None
    return {axis: dict(family=a.get('family'), status=a.get('status'), warning=a.get('warning'),
                       closed_loop_least_zeta=a.get('outputs_record', {}).get('closed_loop_least_zeta_augmented',
                                                                              a.get('outputs_record', {}).get('closed_loop_least_zeta')),
                       min_zeta=a.get('inputs_record', {}).get('parameters', {}).get('design_targets', {}).get('min_zeta'))
            for axis, a in lab.get('axes', {}).items()}


def advanced_worker(job):
    """One ADVANCED run in its own process: raw telemetry and metadata to disk, metrics back as plain data."""
    definition = ExperimentDefinition.model_validate_json(job['definition'])
    record = next(r for r in compile_runs(definition) if r.seed == job['seed'])
    spec = spec_from_project(record.project, duration_s=record.scenario.duration_s)
    started = time.perf_counter()
    rows, _, meta = run_spec_advanced(spec, None, advanced_spec(job['estimator'], job['controller'], job['family'], job['seed']))
    wall_s = time.perf_counter() - started
    folder = Path(job['folder'])
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / 'results.csv').open('w', newline='', encoding='utf-8') as target:
        writer = csv.DictWriter(target, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (folder / 'metadata.json').write_text(json.dumps(meta, indent=1, default=str), encoding='utf-8')
    for row in rows:        # servo error: commanded minus achieved joint angle (the estimator's share is the command error)
        row['servo_az_error_deg'] = math.degrees(math.remainder(row['command_target_azimuth_rad'] - row['antenna_azimuth_rad'], math.tau))
        row['servo_el_error_deg'] = math.degrees(math.remainder(row['command_target_elevation_rad'] - row['antenna_elevation_rad'], math.tau))
    duration_s = record.scenario.duration_s
    late = AnalysisWindow(start_s=10.0, end_s=duration_s) if duration_s >= 12.0 else None
    metrics = {}
    for metric_id, channel, operation, unit, which in ADVANCED_METRICS:
        if which == 'late' and late is None:
            continue
        result = evaluate(rows, [MetricDefinition(id=metric_id, channel=channel, operation=operation, unit=unit)],
                          late if which == 'late' else definition.analysis_window)[0]
        metrics[metric_id] = result.value if result.status == 'OK' else None
    advanced_meta = meta.get('advanced', {})
    arm_spec = advanced_spec(job['estimator'], job['controller'], job['family'], job['seed'])
    return dict(arm=job['arm'], seed=job['seed'], wall_s=wall_s, metrics=metrics,
                configuration_hash=record.configuration_hash, input_hash=record.input_hash, overrides=record.overrides,
                telemetry_sha256=hashlib.sha256((folder / 'results.csv').read_bytes()).hexdigest(),
                identity=meta.get('identity', {}).get('fingerprint'), advanced_spec=arm_spec.model_dump(mode='json'), model_mode=meta.get('model_mode'),
                estimator_label=advanced_meta.get('estimator_label'), controller_label=advanced_meta.get('controller_label'),
                fidelity={a: v.get('fidelity') for a, v in advanced_meta.get('per_axis', {}).items()},
                controller_design=controller_design(meta),
                has_command_error_column='attitude_command_error_deg' in rows[0])


def advanced(out, duration_s=20.0, replicates=4, family='LQI', jobs=4, skip_ideal=False, timeout_s=8 * 3600):
    """Example 4: estimator x controller comparison in ADVANCED mode on the Example 2 sea state, paired by wave seed."""
    definition = advanced_definition(duration_s, replicates)
    folder = Path(out) / 'ex4_advanced' / definition.id     # no Store.create: it would leave QUEUED run records that never run
    (folder / 'runs').mkdir(parents=True, exist_ok=False)
    atomic_json(folder / 'experiment.json', definition.model_dump())
    atomic_json(folder / 'manifest.json', DatasetManifest(experiment_id=definition.id, definition_hash=digest(definition.model_dump())).model_dump())
    arms = [a for a in ADVANCED_ARMS if not (skip_ideal and a[1] == 'IDEAL')]
    seeds = definition.seed_policy.expanded(0)
    job_list = [dict(definition=definition.model_dump_json(), arm=arm, estimator=est, controller=ctl, family=family, seed=seed,
                     folder=str(folder / 'runs' / f'{arm}_seed{seed}'))
                for seed in seeds for arm, est, ctl in arms]
    started = time.perf_counter()
    pool = ProcessPoolExecutor(max_workers=jobs, mp_context=multiprocessing.get_context('spawn'))
    futures = [pool.submit(advanced_worker, job) for job in job_list]
    _, pending = wait(futures, timeout=timeout_s)
    if pending:
        for process in list(pool._processes.values()):
            process.terminate()
        pool.shutdown(wait=False, cancel_futures=True)
        raise RuntimeError(f'batch timeout: {len(pending)} of {len(futures)} runs not finished after {timeout_s} s')
    pool.shutdown()
    results = [future.result() for future in futures]
    wall_s = time.perf_counter() - started
    by_arm = {a[0]: {r['seed']: r for r in results if r['arm'] == a[0]} for a in arms}
    runs = [dict(label=f"{r['arm']}_seed{r['seed']}", arm=r['arm'], seed=r['seed'], overrides=r['overrides'], hs_m=1.5, tp_s=6.5,
                 duration_s=duration_s, configuration_hash=r['configuration_hash'], input_hash=r['input_hash'], status='COMPLETED',
                 telemetry_sha256=r['telemetry_sha256'], wall_s=r['wall_s'], metrics=r['metrics'], identity=r['identity'],
                 estimator_label=r['estimator_label'], controller_label=r['controller_label'], fidelity=r['fidelity'],
                 controller_design=r['controller_design'], has_command_error_column=r['has_command_error_column'],
                 path=f"runs/{r['arm']}_seed{r['seed']}", advanced_spec=r['advanced_spec']) for r in results]
    arm_statistics = {arm: {m[0]: statistics([per_seed[s]['metrics'][m[0]] for s in seeds], [f'{arm}_seed{s}' for s in seeds])
                            for m in ADVANCED_METRICS if all(per_seed[s]['metrics'].get(m[0]) is not None for s in seeds)}
                      for arm, per_seed in by_arm.items()}
    paired = {}
    for name, candidate, baseline in ADVANCED_DIFFERENCES:
        if candidate in by_arm and baseline in by_arm:
            pairs = [dict(seed=s, baseline=by_arm[baseline][s]['metrics'][ADVANCED_PRIMARY],
                          candidate=by_arm[candidate][s]['metrics'][ADVANCED_PRIMARY],
                          difference=by_arm[candidate][s]['metrics'][ADVANCED_PRIMARY] - by_arm[baseline][s]['metrics'][ADVANCED_PRIMARY])
                     for s in seeds]
            paired[name] = dict(design='PAIRED', direction='candidate minus baseline', candidate=candidate, baseline=baseline,
                                metric_id=ADVANCED_PRIMARY, unit='deg', pairs=pairs,
                                summary=statistics([p['difference'] for p in pairs], [f'{candidate}_seed{p["seed"]}' for p in pairs]))
    summary = dict(experiment_id=definition.id, name=definition.name, folder=str(folder), wall_clock_s=wall_s,
                   simulated_s=sum(r['duration_s'] for r in runs), analysis_window=definition.analysis_window.model_dump(),
                   provenance=provenance(), blas_threads={name: os.environ.get(name) for name in BLAS_THREAD_VARIABLES},
                   jobs=jobs, family=family, seeds=list(seeds), arms=[dict(arm=a, estimator=e, controller=c) for a, e, c in arms],
                   runs=runs, statistics=arm_statistics, paired_comparisons=paired)
    (folder / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False), encoding='utf-8')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('example', choices=('geo', 'experiment', 'leo', 'advanced'))
    parser.add_argument('--out', required=True, help='parent folder of the experiment stores')
    parser.add_argument('--hs', type=float, default=1.5)
    parser.add_argument('--tp', type=float, default=6.5)
    parser.add_argument('--start', default='2026-09-14T11:29:35+00:00', help='UTC start of the LEO segment')
    parser.add_argument('--tag', default='rising')
    parser.add_argument('--duration', type=float, default=None)
    parser.add_argument('--replicates', type=int, default=4, help='wave seeds of example 4')
    parser.add_argument('--family', default='LQI', help='Controller Lab family compared with the baseline PID in example 4')
    parser.add_argument('--jobs', type=int, default=4, help='simultaneous runs of example 4')
    parser.add_argument('--skip-ideal', action='store_true', help='leave the ground-truth attitude arm out of example 4')
    args = parser.parse_args()
    extra = {} if args.duration is None else dict(duration_s=args.duration)
    if args.example == 'geo':
        summary = geo(args.out, **extra)
    elif args.example == 'experiment':
        summary = experiment(args.out, args.hs, args.tp, **extra)
    elif args.example == 'advanced':
        summary = advanced(args.out, replicates=args.replicates, family=args.family, jobs=args.jobs, skip_ideal=args.skip_ideal, **extra)
    else:
        summary = leo(args.out, args.start, args.tag, **extra)
    print(json.dumps({k: summary[k] for k in ('name', 'folder', 'wall_clock_s', 'simulated_s')}, indent=2))
    for run in summary['runs']:
        print(run['label'], 'seed', run['seed'], run['overrides'], 'rms_deg=%.4f' % run['metrics']['pointing_error_deg__rms'])


if __name__ == '__main__':
    main()

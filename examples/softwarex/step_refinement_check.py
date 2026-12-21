"""Step-refinement check of the SoftwareX examples 1 (GEO run) and 3 (LEO zenith pass).

The project API fixes the vessel (Cummins) step at 0.02 s and the antenna Runge-Kutta step at 0.002 s
(``Project.dt_s`` is ``Literal[.002]``, and ``application.service.build_scenario`` hard-codes 0.02 s for the
hydrodynamic solver). This script rebuilds the scenario of a published example exactly as ``build_scenario`` does, except
that both steps are divided by ``--factor``, then runs the same loop as ``core.simulation_engine.SimulationEngine`` and
evaluates the published metrics with ``experiments.metrics.evaluate``. The sensor and controller sampling period stays
0.01 s (``Scenario.sensor_ticks`` is derived from the step), and the wave, sensor and satellite seeds and the analysis
window are those of the published experiment. The step of the project is overridden with ``Project.model_copy(update=...)``,
which skips the schema check on purpose; nothing in the package is modified. A run at ``--factor 1`` must reproduce the
published results, which ``compare`` verifies before it reports the change at the refined step.

    python step_refinement_check.py run geo    --factor 1 --work WORK     # published steps (about 5 min)
    python step_refinement_check.py run geo    --factor 4 --work WORK     # 0.005 s / 0.0005 s (about 25 min)
    python step_refinement_check.py compare geo --work WORK               # writes results/step_refinement/...json

    python step_refinement_check.py run zenith --factor 1 --work WORK     # Example 3, zenith segment
    python step_refinement_check.py run zenith --factor 4 --work WORK
    python step_refinement_check.py compare zenith --work WORK

The two ``run`` commands are independent and can run at the same time. ``WORK`` is any folder for the raw channel
arrays (``<example>_x<factor>.npz``, a few tens of MB). ``MarineSat`` must be installed (Python 3.12 or newer); like
``softwarex_examples.py`` the script sets one BLAS thread unless the variables are already set.

``compare`` reports the relative change |refined - published| / |published| of every published metric of the run. For
the zenith pass it also reports the numbers quoted in Section 3 of the manuscript (culmination, peak required and
commanded azimuth rates, speed-limit fraction, pointing-error RMS before and after the first speed-limit hit,
long-way fraction, elevation-stop times), computed as ``make_figures.py`` does from the 50 Hz samples.
"""
import argparse
import json
import math
import os
import platform
import sys
import time
from pathlib import Path

for _name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_name, '1')

import numpy as np

from marine_sat_sim.application.modular import composition_summary, resolve_tracking
from marine_sat_sim.application.provenance import current as provenance
from marine_sat_sim.application.service import telemetry
from marine_sat_sim.core.scheduler import ticks_for
from marine_sat_sim.core.solver import rk4
from marine_sat_sim.environment.waves.jonswap import JONSWAP, JONSWAPParameters
from marine_sat_sim.environment.wind.steady import SteadyWind
from marine_sat_sim.experiments.metrics import evaluate
from marine_sat_sim.experiments.models import ExperimentDefinition, compile_runs
from marine_sat_sim.hydrodynamics.fixture import oscillator_fixture
from marine_sat_sim.hydrodynamics.radiation import CumminsSolver
from marine_sat_sim.hydrodynamics.response import excitation
from marine_sat_sim.satellite.geo import GEOSatellite, az_el
from marine_sat_sim.scenarios.hydrodynamic_demo import HydrodynamicDemo
from marine_sat_sim.scenarios.modular_tracking import ModularTrackingDemo

HERE = Path(__file__).resolve().parent
RESULTS = HERE / 'results'
BASE_HYDRO_DT_S = 0.02            # Cummins step of build_scenario
BASE_DT_S = 0.002                 # antenna / vessel-state Runge-Kutta step (Project.dt_s)
SETTLE_S = 2.0
DEG = 180.0 / math.pi
SGP4_MODE = 'SYNTHETIC_HYDRO_SGP4_REFERENCE'
EXAMPLES = {'geo': 'ex1_geo', 'zenith': 'ex3_leo_zenith'}
EXTRA_CHANNELS = {
    'geo': ('vessel_roll_rad', 'vessel_pitch_rad', 'vessel_yaw_rad', 'vessel_heave_m', 'pointing_error_deg'),
    'zenith': ('vessel_roll_rad', 'vessel_pitch_rad', 'vessel_yaw_rad', 'vessel_heave_m', 'pointing_error_deg',
               'satellite_elevation_rad', 'required_azimuth_rate_rad_s', 'required_elevation_rate_rad_s',
               'command_target_azimuth_rad', 'antenna_azimuth_rad', 'az_speed_limit_active', 'el_limit_hit')}
ARTICLE_GEO = tuple(f'{c}__{m}' for c in ('vessel_roll_rad', 'vessel_pitch_rad', 'vessel_yaw_rad', 'vessel_heave_m')
                    for m in ('rms', 'abs_peak')) + ('pointing_error_deg__rms', 'pointing_error_deg__abs_peak',
                                                     'pointing_error_deg__percentile')


REPORTED_GEO = ('pointing_error_deg__rms', 'pointing_error_deg__percentile', 'pointing_error_deg__abs_peak',
                'vessel_roll_rad__rms', 'vessel_pitch_rad__rms', 'az_motor_current_A__rms', 'el_motor_current_A__rms',
                'az_motor_voltage_V__abs_peak', 'el_motor_voltage_V__abs_peak', 'az_electrical_energy', 'el_electrical_energy')


def load_experiment(example):
    path = RESULTS / EXAMPLES[example] / 'experiment.json'
    experiment = ExperimentDefinition.model_validate_json(path.read_text(encoding='utf-8'))
    record = compile_runs(experiment)[0]
    assert record.seed == 2026 and record.scenario.duration_s == 60.0
    return experiment, record


def build(project, hydro_dt):
    """``build_scenario(project)`` with the Cummins step ``hydro_dt`` and the antenna step ``project.dt_s``.

    Branches that the two examples do not use (engineering assembly, experiment overrides, GEO composition) are rejected
    instead of being copied."""
    project.validate_project(executable=True)
    composition = project.asset_composition
    assert project.engineering is None and not project.experiment_overrides
    assert composition is None or composition.execution_mode == SGP4_MODE
    values = {c.type: c.parameters for c in project.graph.components}
    ocean = values['ocean']
    wave = JONSWAP(JONSWAPParameters(**{k: ocean[k] for k in ('hs_m', 'tp_s', 'gamma', 'bins', 'seed', 'direction_rad', 'omega_min', 'omega_max')}))
    dataset = oscillator_fixture()
    times = np.arange(round(project.duration_s / hydro_dt) + 1) * hydro_dt
    trajectory = CumminsSolver(dataset, hydro_dt, 12).run(excitation(dataset, wave, times))
    scenario = (ModularTrackingDemo if composition else HydrodynamicDemo)(dataset, wave, trajectory, dt_s=project.dt_s)
    scenario.wind = SteadyWind(speed_mps=values['wind']['speed'], direction_rad=values['wind']['direction'])
    scenario.satellite = GEOSatellite(longitude_rad=np.deg2rad(values['satellite']['longitude_deg']))
    if composition:
        scenario.satellite = resolve_tracking(composition)
        scenario.composition_snapshot = composition.model_dump(mode='json')
        scenario.scientific_composition = composition_summary(project)
        scenario.tracking_tolerance_rad = np.deg2rad(1.)
    los, _ = scenario.satellite.line_of_sight(scenario.latitude, scenario.longitude, scenario.altitude)
    scenario.target = az_el(los)
    scenario.initial_state[14], scenario.initial_state[17] = np.array(scenario.target) * 10
    return scenario


def recorded_channels(example, experiment):
    names = {'time_s'} | set(EXTRA_CHANNELS[example])
    for metric in experiment.metrics:
        names.add(metric.channel)
        if metric.second_channel:
            names.add(metric.second_channel)
    return sorted(names)


def run(example, factor, work):
    experiment, record = load_experiment(example)
    dt, hydro_dt = BASE_DT_S / factor, BASE_HYDRO_DT_S / factor
    project = record.project.model_copy(update={'dt_s': dt})        # not validated on purpose: the schema fixes 0.002 s
    wanted = recorded_channels(example, experiment)
    started = time.perf_counter()
    scenario = build(project, hydro_dt)
    state = scenario.initial_state.copy()
    steps = ticks_for(project.duration_s, dt)
    data = None
    for tick in range(steps + 1):
        t = tick * dt
        scenario.sample_and_control(tick, t, state)
        row = telemetry(scenario.observe(t, state))
        if not all(np.isfinite(v) for v in row.values() if isinstance(v, (float, int, np.number))):
            raise FloatingPointError('Nonfinite observable')
        if data is None:        # metric channels that the model does not write (torque limits) are N/A, as in the published run
            names = [name for name in wanted if name in row]
            assert set(EXTRA_CHANNELS[example]) | {'time_s'} <= set(names)
            data = {name: [] for name in names}
        for name in names:
            data[name].append(row[name])
        if tick != steps:
            state = scenario.project(rk4(scenario.derivatives, t, state, dt))
        if tick % round(10.0 / dt) == 0:
            print(f'{example} x{factor}: t = {t:5.1f} s, wall {time.perf_counter() - started:7.1f} s', flush=True)
    wall_s = time.perf_counter() - started
    arrays = {name: np.asarray(values, float) for name, values in data.items()}
    path = Path(work) / f'{example}_x{factor}.npz'
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez(path, wall_s=wall_s, dt_s=dt, hydro_dt_s=hydro_dt, factor=factor, **arrays)
    print(f'done {path} rows={len(arrays["time_s"])} wall={wall_s:.1f} s')


def metric_values(experiment, arrays):
    names = [n for n in arrays if n not in ('wall_s', 'dt_s', 'hydro_dt_s', 'factor')]
    rows = [dict(zip(names, values)) for values in zip(*(arrays[n].tolist() for n in names))]
    results = evaluate(rows, experiment.metrics, experiment.analysis_window)
    return {r.metric_id: r.value for r in results if r.status == 'OK'}


def read_published_50hz(example):
    import csv
    with (RESULTS / EXAMPLES[example] / 'telemetry_50Hz.csv').open(newline='', encoding='utf-8') as handle:
        rows = list(csv.DictReader(handle))

    def number(text):
        return float(text == 'True') if text in ('True', 'False') else float(text)
    return {name: np.array([number(r[name]) for r in rows]) for name in rows[0]}


def zenith_numbers(c, metrics):
    """The Example 3 (zenith) numbers of make_figures.fig5, from 50 Hz samples ``c`` and the published metrics."""
    t = c['time_s']
    w = t >= SETTLE_S
    sat_el = c['satellite_elevation_rad'] * DEG
    need = np.abs(c['required_azimuth_rate_rad_s']) * DEG
    ca, aa = c['command_target_azimuth_rad'] * DEG, c['antenna_azimuth_rad'] * DEG
    limited = c['az_speed_limit_active'] > 0.5
    first_limit_t = float(t[limited][0]) if limited.any() else float(t[-1])
    late = t >= first_limit_t
    step = (np.diff(ca) + 180.0) % 360.0 - 180.0

    def rms(x, mask):
        return float(np.sqrt(np.nanmean(x[mask] ** 2)))
    el_stop = c['el_limit_hit'] > 0.5
    return dict(
        culmination_el_deg=float(sat_el.max()), culmination_t_s=float(t[sat_el.argmax()]),
        required_az_rate_peak_deg_s=float(np.nanmax(need)),
        commanded_az_rate_peak_deg_s=float(np.nanmax(np.abs(step[w[1:]]) / np.diff(t)[w[1:]])),
        speed_limit_fraction=metrics['az_speed_limit_fraction'], first_limit_t_s=first_limit_t,
        rms_before_limit_deg=rms(c['pointing_error_deg'], w & ~late), rms_after_limit_deg=rms(c['pointing_error_deg'], late),
        long_way_fraction=float(np.mean(np.abs(ca - aa)[w] > 180.0)),
        el_stop_fraction=metrics['el_limit_hit_fraction'],
        el_stop_first_t_s=float(t[el_stop][0]) if el_stop.any() else None,
        el_stop_last_t_s=float(t[el_stop][-1]) if el_stop.any() else None)


def change(reference, value):
    """Relative change of ``value`` with respect to ``reference``; absolute change when the reference is zero or missing."""
    if reference is None or value is None:
        return dict(reference=reference, refined=value, absolute=None, relative=None)
    absolute = abs(value - reference)
    return dict(reference=reference, refined=value, absolute=absolute, relative=absolute / abs(reference) if reference else None)


def maximum(table, keys=None):
    best = max(((v['relative'], k) for k, v in table.items() if v['relative'] is not None and (keys is None or k in keys)), default=None)
    return dict(value=best[0], metric=best[1]) if best else None


def grid(arrays, stride):
    """Every ``stride``-th sample of the recorded channels (the 50 Hz file of the examples is every 10th of 500 Hz)."""
    return {k: v[::stride] for k, v in arrays.items() if k not in ('wall_s', 'dt_s', 'hydro_dt_s', 'factor')}


def compare(example, work, factor, out):
    experiment, _ = load_experiment(example)
    published = json.loads((RESULTS / EXAMPLES[example] / 'summary.json').read_text(encoding='utf-8'))['runs'][0]['metrics']
    base, fine = (dict(np.load(Path(work) / f'{example}_x{f}.npz')) for f in (1, factor))
    base_metrics, fine_metrics = metric_values(experiment, base), metric_values(experiment, fine)
    missing = sorted(set(published) - set(base_metrics))
    reproduced = {k: abs(base_metrics[k] - published[k]) for k in published if k in base_metrics}
    report = dict(
        example=EXAMPLES[example], steps=dict(published=dict(hydro_dt_s=float(base['hydro_dt_s']), dt_s=float(base['dt_s'])),
                                             refined=dict(hydro_dt_s=float(fine['hydro_dt_s']), dt_s=float(fine['dt_s']), factor=factor)),
        sampling_and_controller_period_s=0.01, seed=2026, analysis_window_s=[SETTLE_S, 60.0],
        wall_s=dict(published_steps=float(base['wall_s']), refined=float(fine['wall_s'])),
        published_steps_reproduce_published_metrics=dict(
            metrics_compared=len(reproduced), not_computed=missing, max_abs_difference=max(reproduced.values()),
            bit_identical=all(v == 0.0 for v in reproduced.values()) and not missing))
    metrics = {k: change(published[k], fine_metrics.get(k)) for k in published}
    report['metrics'] = metrics
    report['max_relative_change_all_published_metrics'] = maximum(metrics)
    report['n_published_metrics_nonzero'] = sum(v['relative'] is not None for v in metrics.values())
    report['zero_valued_published_metrics'] = {k: v for k, v in metrics.items() if v['relative'] is None}
    if example == 'geo':
        report['article_metrics'] = list(ARTICLE_GEO)
        report['max_relative_change_article_metrics'] = maximum(metrics, ARTICLE_GEO)
        report['reported_metrics_of_softwarex_examples'] = list(REPORTED_GEO)
        report['max_relative_change_reported_metrics'] = maximum(metrics, REPORTED_GEO)
    else:
        stride_base, stride_fine = round(0.02 / float(base['dt_s'])), round(0.02 / float(fine['dt_s']))
        pub50 = read_published_50hz(example)
        n_pub = zenith_numbers(pub50, published)
        n_base = zenith_numbers(grid(base, stride_base), base_metrics)
        n_fine = zenith_numbers(grid(fine, stride_fine), fine_metrics)
        numbers = {k: change(n_base[k], n_fine[k]) for k in n_base}
        for k in numbers:
            numbers[k]['published_from_50Hz_file'] = n_pub[k]
            numbers[k]['published_steps_equal_published'] = n_base[k] == n_pub[k]
        report['article_numbers'] = numbers
        report['max_relative_change_article_numbers'] = maximum(numbers)
        report['el_stop_time_shift_s'] = {k: numbers[k]['absolute'] for k in ('el_stop_first_t_s', 'el_stop_last_t_s', 'first_limit_t_s', 'culmination_t_s')}
    report['environment'] = dict(python=platform.python_version(), numpy=np.__version__, platform=platform.platform(),
                                 blas_threads={n: os.environ.get(n) for n in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')},
                                 package_version=provenance()['software']['version'], source_sha256=provenance()['source']['sha256'])
    out = Path(out) if out else RESULTS / 'step_refinement' / f'step_refinement_{EXAMPLES[example]}_x{factor}.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    headline = report['max_relative_change_article_metrics' if example == 'geo' else 'max_relative_change_article_numbers']
    print(f'wrote {out}')
    print('published steps reproduce published metrics bit for bit:', report['published_steps_reproduce_published_metrics']['bit_identical'])
    print('max relative change, article quantities: %.6g (%s)' % (headline['value'], headline['metric']))
    if example == 'geo':
        print('max relative change, REPORTED set of softwarex_examples.py: %.6g (%s)' % (report['max_relative_change_reported_metrics']['value'],
                                                                                    report['max_relative_change_reported_metrics']['metric']))
    print('max relative change, all published metrics: %.6g (%s)' % (report['max_relative_change_all_published_metrics']['value'],
                                                                     report['max_relative_change_all_published_metrics']['metric']))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('run', 'compare'))
    parser.add_argument('example', choices=tuple(EXAMPLES))
    parser.add_argument('--work', required=True, help='folder of the raw channel arrays')
    parser.add_argument('--factor', type=int, default=None, help='run: divide both steps by this (1 = published); compare: refined factor (default 4)')
    parser.add_argument('--out', default=None, help='compare: output JSON (default results/step_refinement/...)')
    args = parser.parse_args()
    if args.command == 'run':
        if args.factor is None:
            parser.error('run needs --factor')
        run(args.example, args.factor, args.work)
    else:
        compare(args.example, args.work, args.factor or 4, args.out)


if __name__ == '__main__':
    sys.exit(main())

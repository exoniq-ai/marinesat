"""MASTER STRESS DRIVER (headless, reproducible): long-duration matrix, controller comparison, reproducibility.

Usage:  PYTHONPATH=src python -X utf8 examples/master_stress.py OUT_DIR [--quick] [--workers N]

  --quick    same matrix STRUCTURE with short durations (20 s -> 2 s, 60 s -> 3 s, 120 s -> 4 s) for a smoke test.
  --workers  process count (default os.cpu_count()); every run is an independent spawned process (multiprocessing
             'spawn'), so results never depend on fork-inherited state.

Parts
  1. LONG-DURATION MATRIX — BASELINE drive (no design record) vs CANDIDATE drive
     design_record(KBMS-35X01-A, KBMS-35X01-A, Neugart PLE080 i=5, design margin 1.25). Case lists in `matrix_jobs`.
     Sea x wind combinations not in `SEA_WIND_20S` were TRIMMED for wall time (structure kept; see RESULTS.md).
  2. CONTROLLER COMPARISON — candidate hardware, identical conditions, three PID gain sets:
       (a) fixture PID 60/12/12, (b) previous package-5 tuning 320.1/64.0/16.9, (c) the current systematic design
       (sizing.controller_design via design_record). The output limits of all three are the candidate's ±V_bus
       (DC-equivalent bus of the weaker motor) so ONLY the gains differ. Linear poles: sizing.closed_loop_poles
       per axis (motor K, R, L of the candidate, shared ratio, effective inertia J_k used by the design), damping /
       natural frequency of the least-damped complex pair (sizing._pole_summary). No further tuning is done here.
  3. REPRODUCIBILITY — one case run in two separate fresh interpreters (spawn, maxtasksperchild=1) and compared
     sample by sample over every numeric channel; experiment.metadata()['scenario_id'] for the same case, for a
     GUI-only change (project.display camera) and for a physics change (wind 19 vs 20 m/s).

Per-run metrics (function `run_metrics`, all from the recorded rows; nothing recomputed by physics):
  pointing error e = pointing_error_deg            RMS = sqrt(mean e²) · p95 = 95th percentile (linear interp.) · peak = max e
      each over the WHOLE run and over t >= T_EXCL_S (1 s, labelled 'excl1s': start-up transient excluded).
  tracking-loss duration(thr) = N(e > thr)·dt, dt = median sample step, thr = 2.0° and 1.0° — the thresholds are a
      USER CRITERION CHOICE, not physics; also the longest continuous interval above thr.
  current RMS / peak per axis       from {az,el}_motor_current_A (RMS = sqrt(mean i²), peak = max |i|)
  joint torque RMS / peak per axis  from {az,el}_joint_required_torque_Nm (the channel drive_design.demand uses)
  saturation %                      100·mean( az/el current_limit_active OR az/el voltage_saturated ) — the
                                    definition of demand.tracking_metrics; per axis too.
  travel-limit events               number of OFF->ON transitions of (az_limit_hit OR el_limit_hit) (demand._events)
  NaN flag                          any non-finite value in any numeric channel of any row
  EL settling (steady wind offset)  EL error e_el = deg(target_el − antenna_el); settling time = time after the
                                    last sample with |e_el| >= 0.5° (None = not settled: still outside at the end)
  EL overshoot                      e_pk = largest |e_el| in the first 1 s (sign s); overshoot = max(−s·e_el) in
                                    [t_pk, t_pk + 2 s], deg and % of |e_pk| (sea motion contributes; labelled)
  EL steady offset                  mean and std of e_el over the second half of the run
  drive evaluation                  experiment.evaluate_run(...)['evaluation'][axis]['result'] at design margin 1.25
SIMULATION-BASED ENGINEERING RESULT under the stated model assumptions (synthetic wind-load fixture).
"""
from __future__ import annotations
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1'); os.environ.setdefault('OMP_NUM_THREADS', '1'); os.environ.setdefault('MKL_NUM_THREADS', '1')
import csv, json, math, sys, time, platform, argparse
import multiprocessing as mp
from copy import deepcopy
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src')); sys.path.insert(0, str(ROOT/'examples'))
import numpy as np

CANDIDATE = ('reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5')
DESIGN_MARGIN = 1.25
T_EXCL_S = 1.0
LOSS_THRESHOLDS_DEG = (2.0, 1.0)          # USER criterion choice, not physics
EL_BAND_DEG = 0.5
SEA_WIND_20S = (('CALM', 0.), ('MODERATE', 5.), ('MODERATE', 20.), ('ROUGH', 10.), ('ROUGH', 15.), ('ROUGH', 20.), ('HIGHEST', 15.), ('HIGHEST', 20.))
TRIMMED_SEA_WIND = [(s, v) for s in ('CALM', 'MODERATE', 'ROUGH', 'HIGHEST') for v in (0., 5., 10., 15., 20.) if (s, v) not in SEA_WIND_20S]
CONTROLLERS = {'a_fixture_60_12_12': dict(kp=60., ki=12., kd=12.), 'b_previous_pkg5': dict(kp=320.1, ki=64.0, kd=16.9), 'c_current_design': None}
LONG120_DRIVES = ('candidate',)           # 120 s baseline TRIMMED for wall time (2-CPU estimate > 75 min with it)
DECIMATE = 10                              # time-series CSV: every 10th sample (20 ms at dt 2 ms)
TS_COLUMNS = ('time_s', 'pointing_error_deg', 'az_err_deg', 'el_err_deg', 'az_motor_current_A', 'el_motor_current_A',
              'az_joint_required_torque_Nm', 'el_joint_required_torque_Nm', 'saturated', 'limit_hit')


def durations(quick):
    return (2., 3., 4.) if quick else (20., 60., 120.)


def course():
    from drive_design_envelope import COURSE
    return dict(COURSE)


def candidate_record():
    from marine_sat_sim.drive_design import apply as da
    return da.design_record(*CANDIDATE, DESIGN_MARGIN, None)


def controller_record(record, name):
    """Candidate record with the PID gains replaced (limits kept = candidate ±V_bus); (c) is the record itself."""
    gains = CONTROLLERS[name]
    if gains is None:
        return record
    rec = deepcopy(record); rec['controller'] = dict(kp=gains['kp'], ki=gains['ki'], kd=gains['kd'], lower=record['controller']['lower'],
                                                     upper=record['controller']['upper'], status=f'comparison gain set {name} (limits = candidate ±V_bus)')
    return rec


# ----------------------------------------------------------------------------------------------- metrics
def _col(rows, key):
    return np.array([float(r.get(key) or 0.) for r in rows], float)


def _flag(rows, key):
    return np.array([bool(r.get(key, False)) for r in rows])


def _events(f):
    f = f.astype(int)
    return int(np.sum(np.diff(f) > 0) + (1 if len(f) and f[0] else 0))


def _longest(mask, dt):
    best = cur = 0
    for m in mask:
        cur = cur + 1 if m else 0; best = max(best, cur)
    return best*dt


def _stats(v):
    if not len(v):
        return dict(rms=None, p95=None, peak=None)
    return dict(rms=float(np.sqrt(np.mean(v*v))), p95=float(np.percentile(v, 95.)), peak=float(np.max(v)))


def run_metrics(rows, t_excl=T_EXCL_S, thresholds=LOSS_THRESHOLDS_DEG, band=EL_BAND_DEG):
    """All per-run metrics (formulas in the module docstring)."""
    t = _col(rows, 'time_s'); dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.
    e = _col(rows, 'pointing_error_deg'); late = t >= t_excl
    el = np.degrees(_col(rows, 'target_elevation_rad') - _col(rows, 'antenna_elevation_rad'))
    az = (np.degrees(_col(rows, 'target_azimuth_rad') - _col(rows, 'antenna_azimuth_rad')) + 180.) % 360. - 180.
    out = dict(samples=len(rows), duration_s=float(t[-1]) if len(t) else 0., dt_s=dt)
    for tag, v in (('whole', e), ('excl1s', e[late])):
        for k, x in _stats(v).items():
            out[f'err_{k}_deg_{tag}'] = x
    for thr in thresholds:
        for tag, m in (('whole', e > thr), ('excl1s', (e > thr) & late)):
            out[f'loss_s_{thr:g}deg_{tag}'] = float(np.sum(m))*dt
        out[f'loss_longest_s_{thr:g}deg_excl1s'] = _longest((e > thr) & late, dt)
    rms = lambda v: float(np.sqrt(np.mean(v*v))) if len(v) else None
    pk = lambda v: float(np.max(np.abs(v))) if len(v) else None
    for a in ('az', 'el'):
        i = _col(rows, f'{a}_motor_current_A'); tq = _col(rows, f'{a}_joint_required_torque_Nm')
        out.update({f'{a}_current_rms_A': rms(i), f'{a}_current_peak_A': pk(i), f'{a}_torque_rms_Nm': rms(tq), f'{a}_torque_peak_Nm': pk(tq),
                    f'{a}_torque_peak_Nm_excl1s': pk(tq[late]),
                    f'{a}_sat_pct': 100.*float(np.mean(_flag(rows, f'{a}_current_limit_active') | _flag(rows, f'{a}_voltage_saturated')))})
    sat = (_flag(rows, 'az_current_limit_active') | _flag(rows, 'el_current_limit_active') | _flag(rows, 'az_voltage_saturated') | _flag(rows, 'el_voltage_saturated'))
    lim = _flag(rows, 'az_limit_hit') | _flag(rows, 'el_limit_hit')
    out.update(sat_pct=100.*float(np.mean(sat)), travel_limit_events=_events(lim), travel_limit_pct=100.*float(np.mean(lim)))
    out['nan'] = bool(any(isinstance(v, float) and not math.isfinite(v) for r in rows for v in r.values()))
    # EL steady wind offset: settling, overshoot, steady offset
    outside = np.where(np.abs(el) >= band)[0]
    if not len(outside):
        settle = 0.
    elif outside[-1] == len(el) - 1:
        settle = None
    else:
        settle = float(t[outside[-1] + 1])
    first = t < 1.
    if first.any() and len(el):
        k = int(np.argmax(np.abs(el[first]))); e_pk = float(el[k]); s = 1. if e_pk >= 0 else -1.
        win = (t >= t[k]) & (t <= t[k] + 2.)
        ov = max(0., float(np.max(-s*el[win])))
        out.update(el_initial_peak_deg=e_pk, el_initial_peak_t_s=float(t[k]), el_overshoot_deg=ov, el_overshoot_pct=100.*ov/abs(e_pk) if e_pk else None)
    half = t >= t[-1]/2.
    out.update(el_settle_s=settle, el_band_deg=band, el_offset_mean_deg=float(np.mean(el[half])), el_offset_std_deg=float(np.std(el[half])),
               az_err_rms_deg_excl1s=rms(az[late]), el_err_rms_deg_excl1s=rms(el[late]))
    return out


def _timeseries(rows):
    out = []
    for r in rows[::DECIMATE]:
        el = math.degrees(float(r['target_elevation_rad']) - float(r['antenna_elevation_rad']))
        az = (math.degrees(float(r['target_azimuth_rad']) - float(r['antenna_azimuth_rad'])) + 180.) % 360. - 180.
        sat = any(bool(r.get(k)) for k in ('az_current_limit_active', 'el_current_limit_active', 'az_voltage_saturated', 'el_voltage_saturated'))
        out.append([r['time_s'], r['pointing_error_deg'], az, el, r['az_motor_current_A'], r['el_motor_current_A'],
                    r['az_joint_required_torque_Nm'], r['el_joint_required_torque_Nm'], int(sat), int(bool(r.get('az_limit_hit')) or bool(r.get('el_limit_hit')))])
    return out


def linear_poles(record, J):
    """Linear closed-loop poles per axis for the record's PID on the candidate hardware (sizing.closed_loop_poles);
    J = {'az': J_az, 'el': J_el} effective inertia used by the controller design."""
    from marine_sat_sim.drive_design import apply as da
    from marine_sat_sim.drive_design.sizing import closed_loop_poles, _pole_summary
    motors, gearboxes = da.catalogue(); g = gearboxes[record['gearbox']]; c = record['controller']
    out = {}
    for axis in ('az', 'el'):
        m = motors[record[f'{axis}_motor']]
        z, wn, tau, poles = _pole_summary(closed_loop_poles(c['kp'], c['ki'], c['kd'], m.K, g.ratio, m.R, m.L, J[axis], .02))
        out[axis] = dict(zeta=z, wn_rad_s=wn, slowest_real_tau_s=tau, poles=poles, J_kg_m2=J[axis], stable=all(p[0] < 0 for p in poles))
    return out


# ----------------------------------------------------------------------------------------------- jobs
def matrix_jobs(quick):
    from marine_sat_sim.drive_design import experiment as ex
    d20, d60, d120 = durations(quick); C = course(); jobs = []

    def add(part, group, spec, drives=('baseline', 'candidate'), ctrl='c_current_design'):
        for drv in drives:
            name = f"{part}_{group}_{spec['sea']}_w{spec['wind_speed']:g}_from{spec['wind_from_deg']:g}{'_course' if spec.get('maneuver') else ''}_{spec['duration_s']:g}s_{drv}"
            if part == 'ctrl':
                name += f'_{ctrl}'
            jobs.append(dict(id=name, part=part, group=group, spec=spec, drive=drv, controller=ctrl))
    for sea, v in SEA_WIND_20S:
        add('matrix', 'sea_wind', ex.scenario_spec(sea, v, 225., None, d20))
    for dfrom in (0., 90., 180., 315.):
        add('matrix', 'direction', ex.scenario_spec('MODERATE', 20., dfrom, None, d20))
    for v in (15., 20.):
        add('matrix', 'course', ex.scenario_spec('ROUGH', v, 225., dict(C), d20))
    for sea, v, dfrom, man in (('MODERATE', 20., 315., None), ('ROUGH', 20., 225., None), ('ROUGH', 20., 225., C), ('HIGHEST', 20., 225., None)):
        add('matrix', 'long60', ex.scenario_spec(sea, v, dfrom, dict(man) if man else None, d60))
    add('matrix', 'long120', ex.scenario_spec('ROUGH', 20., 225., dict(C), d120), LONG120_DRIVES)
    # controller comparison: (c) is identical to the matrix candidate runs of the same spec (reused, see RESULTS)
    for spec in (ex.scenario_spec('MODERATE', 20., 315., None, d20), ex.scenario_spec('ROUGH', 20., 225., dict(C), d20)):
        for ctrl in ('a_fixture_60_12_12', 'b_previous_pkg5'):
            add('ctrl', 'controller', spec, ('candidate',), ctrl)
    return jobs


def run_job(job):
    """Worker: one run + metrics; writes per-run JSON and decimated time-series CSV. Never raises."""
    from marine_sat_sim.drive_design import experiment as ex
    out_dir = Path(job['out_dir']); t0 = time.perf_counter()
    res = dict(id=job['id'], part=job['part'], group=job['group'], drive=job['drive'], controller=job['controller'] if job['drive'] == 'candidate' else 'fixture (baseline)',
               spec=job['spec'], pid=os.getpid())
    try:
        record = controller_record(job['record'], job['controller']) if job['drive'] == 'candidate' else None
        rows, project = ex.run_spec(job['spec'], record)
        res['run_wall_s'] = time.perf_counter() - t0
        res['metrics'] = run_metrics(rows)
        ev = ex.evaluate_run(rows, project, record, DESIGN_MARGIN)
        res['evaluation'] = {a: dict(result=ev['evaluation'][a]['result'], required_peak_Nm=ev['evaluation'][a]['required_peak_Nm'],
                                     available_continuous_Nm=ev['evaluation'][a]['available_continuous_Nm'], torque_margin=ev['evaluation'][a]['torque_margin'])
                             for a in ('az', 'el')}
        res['scenario_id'] = ex.metadata(job['spec'], project, record, DESIGN_MARGIN)['scenario_id']
        res['controller_gains'] = {k: (record or {}).get('controller', {}).get(k, v) for k, v in dict(kp=60., ki=12., kd=12., lower=-24., upper=24.).items()}
        res['status'] = 'OK'
        with open(out_dir/'timeseries'/f"{job['id']}.csv", 'w', newline='') as fh:
            w = csv.writer(fh); w.writerow(TS_COLUMNS); w.writerows(_timeseries(rows))
        del rows
    except Exception as exc:                                     # failures are evidence: recorded, never hidden
        import traceback
        res.update(status='ERROR', error=repr(exc)[:500], traceback=traceback.format_exc()[-2000:])
    res['wall_s'] = time.perf_counter() - t0
    (out_dir/'runs'/f"{job['id']}.json").write_text(json.dumps(res, indent=2, default=str), encoding='utf-8')
    return res


def repro_worker(args):
    """Fresh interpreter: run the case, return every numeric channel as an array + scenario_id + pid."""
    spec, record = args
    from marine_sat_sim.drive_design import experiment as ex
    rows, project = ex.run_spec(spec, record)
    keys = sorted(k for k, v in rows[0].items() if isinstance(v, (int, float, bool, np.floating, np.integer)))
    arr = np.array([[float(r[k]) for k in keys] for r in rows], float)
    return dict(pid=os.getpid(), keys=keys, data=arr, scenario_id=ex.metadata(spec, project, record, DESIGN_MARGIN)['scenario_id'])


def reproducibility(record, quick):
    from marine_sat_sim.drive_design import experiment as ex
    spec = ex.scenario_spec('ROUGH', 20., 225., course(), 2. if quick else 5.)
    ctx = mp.get_context('spawn'); t0 = time.perf_counter()
    with ctx.Pool(2, maxtasksperchild=1) as pool:
        a, b = pool.map(repro_worker, [(spec, record), (spec, record)], chunksize=1)
    same_keys = a['keys'] == b['keys']
    diff = np.abs(a['data'] - b['data']) if same_keys and a['data'].shape == b['data'].shape else None
    nan_mismatch = bool(np.any(np.isnan(a['data']) != np.isnan(b['data']))) if diff is not None else None
    maxdiff = float(np.nanmax(diff)) if diff is not None else None
    worst = a['keys'][int(np.nanargmax(np.nanmax(diff, axis=0)))] if diff is not None and maxdiff > 0 else None
    bitwise = bool(diff is not None and np.array_equal(a['data'].view(np.uint64), b['data'].view(np.uint64)))
    # fingerprints
    p = ex.project_for_spec(spec, record); sid = ex.metadata(spec, p, record, DESIGN_MARGIN)['scenario_id']
    p_gui = ex.project_for_spec(spec, record); p_gui.display = dict(p_gui.display, camera=dict(mode='orbit', yaw_deg=123., pitch_deg=-17., distance_m=42.))
    sid_gui = ex.metadata(spec, p_gui, record, DESIGN_MARGIN)['scenario_id']
    spec19 = dict(spec, wind_speed=19.); p19 = ex.project_for_spec(spec19, record); sid19 = ex.metadata(spec19, p19, record, DESIGN_MARGIN)['scenario_id']
    return dict(spec=spec, pids=[a['pid'], b['pid']], separate_processes=a['pid'] != b['pid'], start_method='spawn', samples=int(a['data'].shape[0]),
                channels=len(a['keys']), same_channel_set=same_keys, max_abs_diff=maxdiff, worst_channel=worst, bitwise_identical=bitwise, nan_mismatch=nan_mismatch,
                scenario_id_run1=a['scenario_id'], scenario_id_run2=b['scenario_id'], scenario_id_main=sid,
                scenario_id_gui_camera_change=sid_gui, gui_change_fingerprint_unchanged=sid_gui == sid,
                scenario_id_wind19=sid19, physics_change_fingerprint_changed=sid19 != sid, wall_s=time.perf_counter() - t0)


# ----------------------------------------------------------------------------------------------- report
SUMMARY_KEYS = ('err_rms_deg_whole', 'err_p95_deg_whole', 'err_peak_deg_whole', 'err_rms_deg_excl1s', 'err_p95_deg_excl1s', 'err_peak_deg_excl1s',
                'loss_s_2deg_whole', 'loss_s_2deg_excl1s', 'loss_longest_s_2deg_excl1s', 'loss_s_1deg_whole', 'loss_s_1deg_excl1s', 'loss_longest_s_1deg_excl1s',
                'az_current_rms_A', 'az_current_peak_A', 'el_current_rms_A', 'el_current_peak_A',
                'az_torque_rms_Nm', 'az_torque_peak_Nm', 'az_torque_peak_Nm_excl1s', 'el_torque_rms_Nm', 'el_torque_peak_Nm', 'el_torque_peak_Nm_excl1s',
                'sat_pct', 'az_sat_pct', 'el_sat_pct', 'travel_limit_events', 'travel_limit_pct', 'nan',
                'el_settle_s', 'el_initial_peak_deg', 'el_overshoot_deg', 'el_overshoot_pct', 'el_offset_mean_deg', 'el_offset_std_deg', 'samples')


def _f(v, n=2):
    if v is None:
        return '—'
    if isinstance(v, bool):
        return 'YES' if v else 'no'
    if isinstance(v, (int, np.integer)):
        return str(int(v))
    return f'{v:.{n}f}'


def case_label(r):
    s = r['spec']
    return f"{s['sea']} {s['wind_speed']:g} m/s FROM {s['wind_from_deg']:g}{' COURSE' if s.get('maneuver') else ''} · {s['duration_s']:g} s"


def write_summary_csv(path, results):
    with open(path, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['id', 'part', 'group', 'drive', 'controller', 'sea', 'wind_mps', 'from_deg', 'course_change', 'duration_s', 'status', 'error',
                    *SUMMARY_KEYS, 'az_result', 'el_result', 'scenario_id', 'run_wall_s', 'wall_s'])
        for r in results:
            m = r.get('metrics', {}); s = r['spec']; e = r.get('evaluation', {})
            w.writerow([r['id'], r['part'], r['group'], r['drive'], r['controller'], s['sea'], s['wind_speed'], s['wind_from_deg'], bool(s.get('maneuver')), s['duration_s'],
                        r['status'], r.get('error', ''), *[m.get(k) for k in SUMMARY_KEYS], e.get('az', {}).get('result'), e.get('el', {}).get('result'),
                        r.get('scenario_id'), r.get('run_wall_s'), r.get('wall_s')])


def write_results_md(path, info, results, ctrl, repro):
    L = []; ok = [r for r in results if r['status'] == 'OK']; bad = [r for r in results if r['status'] != 'OK']
    L += ['# MarineSat master stress — results', '',
          f"Generated by `examples/master_stress.py` ({'--quick' if info['quick'] else 'full'}) on {info['date']} · {info['cpu_count']} CPU · Python {info['python']} · "
          f"workers {info['workers']} · total wall {info['total_wall_s']/60:.1f} min (matrix+controller pool {info['pool_wall_s']/60:.1f} min, reproducibility {repro['wall_s']:.0f} s).",
          f"Pilot (5 s ROUGH 20 m/s, single process, before launch): {info.get('pilot', 'see console')}.", '',
          '## Method', '',
          f"* BASELINE = fixture drive (no design record, PID 60/12/12, ±24 V). CANDIDATE = {info['candidate_label']}, design margin {DESIGN_MARGIN}, "
          f"controller from `sizing.controller_design`: kp {info['cand_ctrl']['kp']:.2f}, ki {info['cand_ctrl']['ki']:.2f}, kd {info['cand_ctrl']['kd']:.3f}, limits ±{info['cand_ctrl']['upper']:.1f} V.",
          '* Runs: `experiment.run_spec` (headless, dt 2 ms, same seeds/initial state per case). Each run in its own spawned process. Metrics: `run_metrics` (formulas in the script docstring).',
          f"* Pointing error from `pointing_error_deg`; 'whole' = entire run, 'excl1s' = t ≥ {T_EXCL_S:g} s. Tracking-loss duration = time with error > threshold; "
          f"thresholds {LOSS_THRESHOLDS_DEG[0]:g}° (primary) and {LOSS_THRESHOLDS_DEG[1]:g}° are a USER CRITERION CHOICE, not physics.",
          '* Torque = recorded `{az,el}_joint_required_torque_Nm` (demand-module channel). Saturation % = share of samples with any current-limit or voltage-saturation flag (demand.tracking_metrics definition).',
          f"* EL settling = time after the last sample with |EL error| ≥ {EL_BAND_DEG}° ('—' = not settled at end of run). Overshoot = largest opposite-sign EL excursion within 2 s after the initial (t < 1 s) peak; "
          'sea motion contributes to both (no separation attempted).',
          f"* Drive verdict (PASS/MARGINAL/FAIL) = `evaluate_run` at design margin {DESIGN_MARGIN}.", '',
          '## Trimmed (wall-time budget, 2 CPU)', '',
          f"* 20 s sea×wind: ran {len(SEA_WIND_20S)} of 20 combinations (the required set). Not run: " + ', '.join(f'{s} {v:g}' for s, v in TRIMMED_SEA_WIND) + '.',
          ('* 120 s ROUGH 20 COURSE CHANGE: candidate only; the optional baseline was NOT run (estimated +12 min on 2 CPU would exceed the ~75 min budget).'
           if LONG120_DRIVES == ('candidate',) else '* 120 s case run for both drives.'),
          '* Everything else in the requested matrix was run.',
          '* Controller (c) is not re-run: it is the identical candidate matrix run of the same spec (same record, same spec; determinism shown in the reproducibility section).', '']
    # matrix table
    L += ['## 1. Long-duration matrix — baseline vs candidate', '',
          'err = pointing error (deg); loss = tracking-loss time (s) at 2.0° / 1.0°, t ≥ 1 s; I = peak current (A) AZ/EL; T = peak joint torque t ≥ 1 s (N m) AZ/EL; sat = saturation %; lim = travel-limit events; verdict AZ/EL.', '',
          '| case | drive | err RMS whole / excl1s | err p95 excl1s | err peak whole / excl1s | loss 2° / 1° | I rms AZ/EL | I peak AZ/EL | T rms AZ/EL | T peak AZ/EL | sat % | lim | NaN | verdict | wall s |',
          '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in sorted([r for r in results if r['part'] == 'matrix'], key=lambda r: (r['spec']['duration_s'], r['group'], case_label(r), r['drive'])):
        if r['status'] != 'OK':
            L.append(f"| {case_label(r)} | {r['drive']} | **ERROR** {r.get('error', '')[:120]} | | | | | | | | | | | | {_f(r['wall_s'], 0)} |"); continue
        m = r['metrics']; e = r['evaluation']
        L.append(f"| {case_label(r)} | {r['drive']} | {_f(m['err_rms_deg_whole'])} / {_f(m['err_rms_deg_excl1s'])} | {_f(m['err_p95_deg_excl1s'])} | "
                 f"{_f(m['err_peak_deg_whole'])} / {_f(m['err_peak_deg_excl1s'])} | {_f(m['loss_s_2deg_excl1s'])} / {_f(m['loss_s_1deg_excl1s'])} | "
                 f"{_f(m['az_current_rms_A'])} / {_f(m['el_current_rms_A'])} | {_f(m['az_current_peak_A'])} / {_f(m['el_current_peak_A'])} | "
                 f"{_f(m['az_torque_rms_Nm'], 1)} / {_f(m['el_torque_rms_Nm'], 1)} | {_f(m['az_torque_peak_Nm_excl1s'], 1)} / {_f(m['el_torque_peak_Nm_excl1s'], 1)} | "
                 f"{_f(m['sat_pct'], 1)} | {m['travel_limit_events']} | {_f(m['nan'])} | {e['az']['result']}/{e['el']['result']} | {_f(r['wall_s'], 0)} |")
    # controller table
    L += ['', '## 2. Controller comparison (candidate hardware, identical conditions)', '',
          'Methodology: same candidate motors/gearbox, same spec, same output limits (±V_bus); only kp/ki/kd differ. Linear poles from `sizing.closed_loop_poles` '
          '(continuous time, PID with 20 ms derivative filter, R-L winding, back-EMF, rigid inertia J_k from the design; 100 Hz sampling and limiters NOT modelled); '
          'ζ / ω_n = least-damped complex pair per axis. Run metrics as above. No retuning.', '',
          '| gain set | kp / ki / kd | AZ ζ / ω_n (rad/s) | EL ζ / ω_n (rad/s) | linear stable |', '|---|---|---|---|---|']
    for name, c in ctrl['linear'].items():
        g = c['gains']
        L.append(f"| {name} | {g['kp']:.2f} / {g['ki']:.2f} / {g['kd']:.3f} | {_f(c['az']['zeta'], 3)} / {_f(c['az']['wn_rad_s'], 1)} | "
                 f"{_f(c['el']['zeta'], 3)} / {_f(c['el']['wn_rad_s'], 1)} | {_f(c['az']['stable'] and c['el']['stable'])} |")
    L += ['', f"Linear inertias used: J_az {ctrl['J']['az']:.4f}, J_el {ctrl['J']['el']:.4f} kg m² ({ctrl['J_source']}).", '',
          '| case | gain set | err RMS excl1s | err p95 excl1s | err peak excl1s | loss 2° / 1° (s) | EL settle (s, 0.5°) | EL initial peak (deg) | EL overshoot deg (%) | EL offset mean ± std, 2nd half (deg) | I peak AZ/EL | sat % | lim | NaN |',
          '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for case, rows in ctrl['runs'].items():
        for name, r in rows.items():
            if r is None or r['status'] != 'OK':
                L.append(f"| {case} | {name} | **{'MISSING' if r is None else 'ERROR ' + r.get('error', '')[:100]}** | | | | | | | | | | | |"); continue
            m = r['metrics']
            L.append(f"| {case} | {name} | {_f(m['err_rms_deg_excl1s'])} | {_f(m['err_p95_deg_excl1s'])} | {_f(m['err_peak_deg_excl1s'])} | "
                     f"{_f(m['loss_s_2deg_excl1s'])} / {_f(m['loss_s_1deg_excl1s'])} | {_f(m['el_settle_s'])} | {_f(m.get('el_initial_peak_deg'), 3)} | "
                     f"{_f(m.get('el_overshoot_deg'), 3)} ({_f(m.get('el_overshoot_pct'), 0)}) | {_f(m['el_offset_mean_deg'], 3)} ± {_f(m['el_offset_std_deg'], 3)} | "
                     f"{_f(m['az_current_peak_A'])} / {_f(m['el_current_peak_A'])} | {_f(m['sat_pct'], 1)} | {m['travel_limit_events']} | {_f(m['nan'])} |")
    # reproducibility
    rp = repro
    L += ['', '## 3. Reproducibility', '',
          f"Case: {rp['spec']['sea']} {rp['spec']['wind_speed']:g} m/s FROM {rp['spec']['wind_from_deg']:g} COURSE CHANGE, {rp['spec']['duration_s']:g} s, candidate. "
          f"Two fresh interpreters ({rp['start_method']}, pids {rp['pids'][0]} / {rp['pids'][1]}, separate = {rp['separate_processes']}).", '',
          '| check | result |', '|---|---|',
          f"| samples × numeric channels | {rp['samples']} × {rp['channels']} (same channel set: {rp['same_channel_set']}) |",
          f"| max abs difference over all numeric channels | {rp['max_abs_diff']!r}{' (worst: ' + rp['worst_channel'] + ')' if rp['worst_channel'] else ''} |",
          f"| bit-for-bit identical (IEEE-754 bit patterns) | {rp['bitwise_identical']} |",
          f"| NaN pattern mismatch | {rp['nan_mismatch']} |",
          f"| scenario_id run 1 / run 2 / main process | {rp['scenario_id_run1']} / {rp['scenario_id_run2']} / {rp['scenario_id_main']} |",
          f"| GUI-only change (project.display camera) → scenario_id | {rp['scenario_id_gui_camera_change']} — unchanged: {rp['gui_change_fingerprint_unchanged']} |",
          f"| physics change (wind 19 vs 20 m/s) → scenario_id | {rp['scenario_id_wind19']} — changed: {rp['physics_change_fingerprint_changed']} |", '']
    # failures
    L += ['## Failures and flags (listed plainly)', '']
    flags = []
    for r in bad:
        flags.append(f"* RUN ERROR {r['id']}: {r.get('error')}")
    for r in ok:
        m = r['metrics']; e = r['evaluation']; tag = f"{r['id']}"
        if m['nan']:
            flags.append(f'* NaN in {tag}')
        fails = [a.upper() for a in ('az', 'el') if e[a]['result'] == 'FAIL']
        if fails:
            flags.append(f"* drive verdict FAIL ({'/'.join(fails)}) in {tag}")
        if m['loss_s_2deg_excl1s'] > 0:
            flags.append(f"* tracking loss > 2° for {m['loss_s_2deg_excl1s']:.2f} s (t ≥ 1 s) in {tag}")
        if m['travel_limit_events']:
            flags.append(f"* {m['travel_limit_events']} travel-limit event(s) in {tag}")
        if m['sat_pct'] >= 5.:
            flags.append(f"* saturation {m['sat_pct']:.1f} % in {tag}")
    for k, v in (('repro: not bit-identical', not rp['bitwise_identical']), ('repro: GUI change altered fingerprint', not rp['gui_change_fingerprint_unchanged']),
                 ('repro: physics change did NOT alter fingerprint', not rp['physics_change_fingerprint_changed'])):
        if v:
            flags.append(f'* {k}')
    L += flags or ['* none']
    L += ['', '## Wall times', '', '| run | wall s |', '|---|---|'] + [f"| {r['id']} | {_f(r['wall_s'], 1)} |" for r in sorted(results, key=lambda r: -r['wall_s'])]
    L += ['', 'Outputs: `runs/*.json` (per run), `timeseries/*.csv` (every 10th sample), `summary.csv`, `controller_comparison.json`, `reproducibility.json`, `all_results.json`.',
          'SIMULATION-BASED ENGINEERING RESULT under the stated model assumptions (synthetic wind-load fixture, software-verified, physical validation pending).']
    Path(path).write_text('\n'.join(L) + '\n', encoding='utf-8')


# ----------------------------------------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('out_dir'); ap.add_argument('--quick', action='store_true'); ap.add_argument('--workers', type=int, default=os.cpu_count() or 1)
    ap.add_argument('--pilot', default=None, help='free-text pilot timing recorded in RESULTS.md')
    a = ap.parse_args(argv)
    out = Path(a.out_dir); (out/'runs').mkdir(parents=True, exist_ok=True); (out/'timeseries').mkdir(exist_ok=True)
    T0 = time.perf_counter()
    record = candidate_record()
    J = dict(record['controller']['effective_inertia_per_axis_kg_m2'])
    jobs = matrix_jobs(a.quick)
    for j in jobs:
        j['record'] = record; j['out_dir'] = str(out)
    jobs.sort(key=lambda j: -j['spec']['duration_s'])                     # longest first (balanced pool)
    print(f'{len(jobs)} runs, {sum(j["spec"]["duration_s"] for j in jobs):g} simulated s, {a.workers} workers', flush=True)
    results = []; tp = time.perf_counter()
    with mp.get_context('spawn').Pool(a.workers, maxtasksperchild=1) as pool:
        for r in pool.imap_unordered(run_job, jobs, chunksize=1):
            results.append(r); m = r.get('metrics', {})
            print(f"[{len(results)}/{len(jobs)} {time.perf_counter()-T0:6.0f}s] {r['status']} {r['id']} wall {r['wall_s']:.0f}s "
                  f"errRMS {m.get('err_rms_deg_excl1s')} sat {m.get('sat_pct')}", flush=True)
    pool_wall = time.perf_counter() - tp
    # controller comparison assembly (c) = matrix candidate run of the same spec
    linear = {}
    for name in CONTROLLERS:
        rec = controller_record(record, name)
        linear[name] = dict(gains={k: rec['controller'][k] for k in ('kp', 'ki', 'kd', 'lower', 'upper')}, **linear_poles(rec, J))
    d20 = durations(a.quick)[0]; runs = {}
    for label, sea, frm, man in (('MODERATE 20 m/s FROM 315', 'MODERATE', 315., False), ('ROUGH 20 m/s COURSE CHANGE', 'ROUGH', 225., True)):
        sel = lambda r: r['spec']['sea'] == sea and r['spec']['wind_speed'] == 20. and r['spec']['wind_from_deg'] == frm and bool(r['spec'].get('maneuver')) == man and r['spec']['duration_s'] == d20 and r['drive'] == 'candidate'
        runs[f'{label} · {d20:g} s'] = {name: next((r for r in results if sel(r) and r['controller'] == name), None) for name in CONTROLLERS}
    ctrl = dict(linear=linear, J=J, J_source=record['controller']['inertia_source'],
                runs={k: {n: (None if r is None else dict(id=r['id'], status=r['status'], metrics=r.get('metrics'), error=r.get('error'))) for n, r in v.items()} for k, v in runs.items()})
    (out/'controller_comparison.json').write_text(json.dumps(ctrl, indent=2, default=str), encoding='utf-8')
    print('reproducibility ...', flush=True)
    repro = reproducibility(record, a.quick)
    (out/'reproducibility.json').write_text(json.dumps(repro, indent=2, default=str), encoding='utf-8')
    results.sort(key=lambda r: r['id'])
    write_summary_csv(out/'summary.csv', results)
    info = dict(quick=a.quick, date=time.strftime('%Y-%m-%d %H:%M UTC', time.gmtime()), cpu_count=os.cpu_count(), python=platform.python_version(), workers=a.workers,
                total_wall_s=time.perf_counter() - T0, pool_wall_s=pool_wall, candidate_label=record['label'], pilot=a.pilot,
                cand_ctrl={k: record['controller'][k] for k in ('kp', 'ki', 'kd', 'lower', 'upper')})
    (out/'all_results.json').write_text(json.dumps(dict(info=info, record=record, results=results, controller=ctrl, reproducibility=repro), indent=2, default=str), encoding='utf-8')
    write_results_md(out/'RESULTS.md', info, results, ctrl, repro)
    print(f"done in {info['total_wall_s']/60:.1f} min -> {out/'RESULTS.md'}", flush=True)


if __name__ == '__main__':
    main()

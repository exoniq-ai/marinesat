#!/usr/bin/env python3
"""ESTIMATOR STUDY (headless, resumable, no GUI): estimators x ONE fixed controller on the reference scenario (MASTER COMPLETION G-007 / G-015).

Separate from the controller comparison: controller HISTORICAL_PID (record gains), drive USER (project drive), reference scenario of
examples/controller_lab_studies.py (MODERATE Hs 1.0 Tp 7, wind FROM 225 deg, 14 m/s, straight, 20 s), requirement 0.25 deg; only the
estimator changes.  Every closed-loop run goes through drive_design.experiment.run_spec_advanced (same path, descriptor and verdict code as
controller_lab_studies; the descriptor gains x['est'] = {k: 'REAL', ...} for REALISTIC_AIDED_EKF).  Own cache:
<out>/cache (outputs/master_completion/studies/estimator/cache), resumable.

Parts
  main     {HISTORICAL_CF, AIDED_CF (ideal aid, DIAGNOSTIC), SENSOR_AIDED_CF (MID corner, exact-yaw arm), REALISTIC_AIDED_EKF (defaults),
           GROUND_TRUTH_DIAGNOSTIC (DIAGNOSTIC)} x wave seeds
  sweep    REALISTIC_AIDED_EKF aid error level {LOW, MID, HIGH} x latency {0, 50, 200 ms} (no latency compensation) x wave seeds, plus
           MID / 200 ms with STAMPED compensation.  A REQUIREMENT ON THE SENSOR is read from it, not a claim about any product.
  offline  command error only, by replaying the recorded 100 Hz motion + IMU stream of the reference scenario through the production hook
           (examples/aid_replay_sweep.replay; checked against the closed-loop run of the default REALISTIC_AIDED_EKF): heading bias x latency
           and velocity noise x latency grids, to place the sensor requirement between the closed-loop cells.

Usage (project root, .venv python, -X utf8):
  python examples/estimator_study.py [--jobs 3] [--seeds 3] [--dry] [--skip-sweep] [--skip-offline]

CONSTANTS
  | name          | value                                          | status                                                                   |
  | reference     | controller_lab_studies.REFERENCE, 14 m/s, 20 s | MASTER COMPLETION reference scenario (reference_scenario.json)           |
  | REQUIREMENT   | 0.25 deg                                       | USER requirement (controller_lab_studies / phase2_studies)               |
  | SEEDS         | first N of <studies>/seeds.json (Phase-3 draw) | wave seeds; the aid noise seed = the wave seed (common random numbers)   |
  | LATE_S        | 5 s                                            | ASSUMED reporting window start for the "settled" numbers (EKF cold-start transient ~1 s); full-run numbers always reported |
  | LEVELS        | LOW / MID / HIGH below                         | sweep cells (sensor-requirement exploration); MID = the ASSUMED defaults  |
  | LATENCIES     | 0, 0.05, 0.2 s                                 | sweep cells; 0.05 = ASSUMED default                                      |
  | REAL_VERSION  | 1                                              | cache key of the REALISTIC_AIDED_EKF code; bump when realistic_aid.py changes |
SOFTWARE-VERIFIED, NOT PHYSICALLY VALIDATED.  GROUND_TRUTH_DIAGNOSTIC and the AIDED_CF ideal aid are DIAGNOSTIC ONLY - NOT A SENSOR.
"""
from __future__ import annotations

import argparse
import csv
import io
import json
import math
import statistics
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import controller_lab_studies as L  # noqa: E402
import phase2_studies as P  # noqa: E402
import phase3_studies as P3  # noqa: E402

ROOT = HERE.parent
STUDIES = ROOT / 'outputs' / 'master_completion' / 'studies'
OUT = STUDIES / 'estimator'
V_REF, T_REF = 14., 20.
LATE_S = 5.
REAL_VERSION = 1
LEVELS = dict(LOW=dict(v_noise=.01, h_noise=.01, h_bias=.02, walk=.2), MID=dict(v_noise=.05, h_noise=.05, h_bias=.1, walk=1.),
              HIGH=dict(v_noise=.2, h_noise=.2, h_bias=.5, walk=4.))
LATENCIES = (0., .05, .2)
OFFLINE_HEADING_BIAS = (0., .05, .1, .15, .2, .3, .4, .5)
OFFLINE_V_NOISE = (.01, .05, .1, .2)
BASELINE_ARM = dict(name=L.BASELINE, law=None, est='HCF', diagnostic=False, kind='HISTORICAL')


# ============================================================================ estimator descriptors (worker patch for x['est']['k'] == 'REAL')
_ORIGINAL_FROM_X = P3.estimator_from_x


def estimator_from_x(est):
    if est.get('k') == 'REAL':
        from marine_sat_sim.advanced import estimator as E
        from marine_sat_sim.advanced import realistic_aid as RA
        return E.realistic_aided_spec(RA.RealisticAidSpec.model_validate(est['aid']))
    return _ORIGINAL_FROM_X(est)


P3.estimator_from_x = estimator_from_x          # this module's processes only (the spawn workers import it); phase3_studies.py is unchanged


def real_x(spec):
    return dict(k='REAL', v=REAL_VERSION, aid=spec.model_dump(mode='json'))


def cell_spec(level, latency, seed, comp='NONE'):
    from marine_sat_sim.advanced import realistic_aid as RA
    lv = LEVELS[level]
    v = RA.VelocityChannelSpec(noise_std=lv['v_noise'], bias_rw=RA.VelocityChannelSpec().bias_rw * lv['walk'], latency_s=latency)
    h = RA.HeadingChannelSpec(noise_std=lv['h_noise'], bias_const=lv['h_bias'], bias_rw=RA.HeadingChannelSpec().bias_rw * lv['walk'], latency_s=latency)
    return RA.RealisticAidSpec(velocity=v, heading=h, seed=int(seed), latency_compensation=comp)


def arms():
    """(key, est, x_est(seed) or None, kind, label tag)."""
    from marine_sat_sim.advanced import realistic_aid as RA
    return [('HISTORICAL_CF', 'HCF', None),
            ('AIDED_CF', 'AIDED', None),
            ('SENSOR_AIDED_CF', 'HCF', lambda s: dict(k='M1', corner='MID', seed=int(s), heading=None)),
            ('REALISTIC_AIDED_EKF', 'HCF', lambda s: real_x(RA.RealisticAidSpec(seed=int(s)))),
            ('GROUND_TRUTH_DIAGNOSTIC', 'GT', None)]


def desc(seed, est, x_est=None, req=P.REQUIREMENT_DEG):
    return L.lab_desc(BASELINE_ARM, V_REF, T_REF, req, seed=seed, est=est, est_x=x_est)


def spec_of(key, seed):
    """EstimatorSpec of a main arm (labels, truth use)."""
    from marine_sat_sim.advanced import estimator as E
    est, xf = {k: (e, x) for k, e, x in arms()}[key]
    if xf:
        return estimator_from_x(xf(seed))
    return E.EstimatorSpec(kind={'HCF': 'HISTORICAL_CF', 'AIDED': 'AIDED_CF', 'GT': 'GROUND_TRUTH_DIAGNOSTIC'}[est])


# ============================================================================ worker
def _rms(x):
    x = np.asarray(x, float)
    return float(np.sqrt(np.mean(np.square(x)))) if x.size else None


def extra_metrics(rows, req):
    """Settled-window numbers and the attitude-error split from the rows (the verdict numbers come from run_verdict)."""
    from marine_sat_sim.drive_design.demand import SETTLE_S
    t = np.array([float(r['time_s']) for r in rows])
    pe = np.array([float(r['pointing_error_deg']) for r in rows])
    ce = np.array([float(r.get('attitude_command_error_deg', 0.)) for r in rows])
    late, settle = t >= LATE_S, t >= SETTLE_S
    out = dict(cmd_rms_settle_deg=_rms(ce[settle]), cmd_rms_late_deg=_rms(ce[late]), pointing_rms_late_deg=_rms(pe[late]),
               within_late=float(np.mean(pe[late] <= req)), late_from_s=LATE_S)
    for a in ('roll', 'pitch', 'yaw'):
        k = f'attitude_error_{a}_rad'
        vals = np.degrees([float(r.get(k, 0.)) for r in rows]) if k in rows[-1] else np.zeros(t.size)
        out[f'{a}_err_rms_late_deg'] = _rms(vals[late])
    out['cmd_ticks_deg'] = [float(r.get('attitude_command_error_deg', 0.)) for r in rows[::5]]       # 2 ms rows, 100 Hz control tick
    return out


def execute_est(job):
    """controller_lab_studies.execute_lab + the settled-window metrics (rows are not cached)."""
    d, user, req = job['d'], job['user'], job['req']
    t0 = time.time()
    try:
        from marine_sat_sim.drive_design import experiment as ex
        spec = P._spec(d, user)
        record = L._record_lab(d, user, req)
        adv = L._advanced_spec_lab(d)
        rows, p, meta = ex.run_spec_advanced(spec, record, adv)
        wall_run = time.time() - t0
        res = L.summarise_run(rows, p, meta, adv, d, req, P.key_of(d))
        res.pop('record', None)
        res.update(extra_metrics(rows, req))
        res.update(ok=True, descriptor=d, path='drive_design.experiment.run_spec_advanced', wall_s=time.time() - t0, wall_run_s=wall_run,
                   hook_labels={k: v for k, v in ((meta.get('advanced') or {}).get('hook_labels') or {}).items() if k.startswith('estimator_')},
                   identity=(meta.get('identity') or {}).get('fingerprint'))
        return P.key_of(d), res
    except Exception as e:
        import traceback
        return P.key_of(d), dict(ok=False, descriptor=d, error=f'{type(e).__name__}: {e}', traceback=traceback.format_exc()[-3000:], wall_s=time.time() - t0)


class RunnerEst(L.RunnerLab):
    def ensure(self, descs):
        todo = self.todo(descs)
        if not todo:
            return
        print(f'[runs] {len(todo)} new runs ({sum(d["T"] for d in todo):.0f} simulated s), jobs={self.jobs}', flush=True)
        jobs = [dict(d=d, user=self.user, req=self.req) for d in todo]
        t0 = time.time()
        if self.jobs > 1:
            import multiprocessing as mp
            with mp.get_context('spawn').Pool(self.jobs, maxtasksperchild=4) as pool:
                for i, (k, res) in enumerate(pool.imap_unordered(execute_est, jobs), 1):
                    self._store(k, res, i, len(jobs), t0)
        else:
            for i, j in enumerate(jobs, 1):
                k, res = execute_est(j)
                self._store(k, res, i, len(jobs), t0)


# ============================================================================ plans
def plan_main(seeds):
    return [(key, s, desc(s, est, xf(s) if xf else None)) for key, est, xf in arms() for s in seeds]


def plan_sweep(seeds):
    out = [((lv, lat, 'NONE'), s, desc(s, 'HCF', real_x(cell_spec(lv, lat, s)))) for lv in LEVELS for lat in LATENCIES for s in seeds]
    out += [(('MID', .2, 'STAMPED'), s, desc(s, 'HCF', real_x(cell_spec('MID', .2, s, 'STAMPED')))) for s in seeds]
    return out


# ============================================================================ offline replay (command error only)
def reference_stream(seed, user, req):
    """100 Hz motion + IMU stream of the reference run of this wave seed, built exactly as run_spec_advanced builds the scenario."""
    import aid_replay_sweep as S
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.drive_design.apply import apply_to_scenario
    from marine_sat_sim.drive_design.experiment import project_for_spec
    d = desc(seed, 'HCF')
    spec = P._spec(d, user)
    record = L._record_lab(d, user, req)
    p = project_for_spec(spec, record, None)
    s = build_scenario(p)
    if record:
        apply_to_scenario(s, record)
    stream = S.stream_from_scenario(s, p.duration_s, p.dt_s)
    installed = getattr(s, 'installed_imu', None)
    imu = installed.sensor.parameters if installed is not None else s.imu.parameters
    return stream, imu


def replay_cmd(stream, imu, spec):
    """Command error (deg) per control tick of an EstimatorSpec replayed through the production hook (aid_replay_sweep.replay with the
    project IMU parameters visible to the hook, as in the closed loop)."""
    import aid_replay_sweep as S
    from marine_sat_sim.advanced import estimator as E
    from types import SimpleNamespace
    stub = S._stub(stream)
    stub.imu = SimpleNamespace(parameters=imu)
    hook = E.make_attitude_hook(spec.model_copy(update=dict(ideal_command_columns=False)), stub, float(stream['dt']))
    out = np.empty((stream['t'].size, 3))
    v = S._ImuView()
    for k in range(stream['t'].size):
        v.time_s, v.measured_gyro, v.measured_specific_force, v.roll, v.pitch = (stream['imu_t'][k], stream['gyro'][k], stream['f'][k],
                                                                                  stream['hist_roll'][k], stream['hist_pitch'][k])
        out[k] = hook.attitude(float(stream['t'][k]), stream['state'][k], stream['rhs'][k], v)
    return S.command_error_deg(stream, out)


def offline(seeds, user, req, main_results):
    from marine_sat_sim.advanced import estimator as E
    from marine_sat_sim.advanced import realistic_aid as RA
    from marine_sat_sim.drive_design.demand import SETTLE_S
    rows, check = [], []
    for s in seeds:
        stream, imu = reference_stream(s, user, req)
        t = stream['t']
        settle, late = t >= SETTLE_S, t >= LATE_S
        cl = main_results.get(s)
        if cl and cl.get('cmd_ticks_deg'):
            rep = replay_cmd(stream, imu, E.realistic_aided_spec(RA.RealisticAidSpec(seed=int(s))))
            n = min(len(rep), len(cl['cmd_ticks_deg']))
            check.append(dict(seed=s, ticks=n, max_abs_diff_deg=float(np.max(np.abs(rep[:n] - np.asarray(cl['cmd_ticks_deg'][:n]))))))
        cells = [('heading_bias', hb, lat, dict(heading=RA.HeadingChannelSpec(bias_const=hb, latency_s=lat), velocity=RA.VelocityChannelSpec(latency_s=lat)))
                 for hb in OFFLINE_HEADING_BIAS for lat in LATENCIES]
        cells += [('velocity_noise', vn, lat, dict(heading=RA.HeadingChannelSpec(bias_const=0., latency_s=lat),
                                                   velocity=RA.VelocityChannelSpec(noise_std=vn, latency_s=lat))) for vn in OFFLINE_V_NOISE for lat in LATENCIES]
        for grid, value, lat, kw in cells:
            err = replay_cmd(stream, imu, E.realistic_aided_spec(RA.RealisticAidSpec(seed=int(s), **kw)))
            rows.append(dict(grid=grid, value=value, latency_s=lat, seed=s, cmd_rms_settle_deg=_rms(err[settle]), cmd_rms_late_deg=_rms(err[late]),
                             cmd_within_late=float(np.mean(err[late] <= req))))
        print(f'[offline] seed {s}: {len(cells)} replays', flush=True)
    return rows, check


# ============================================================================ tables
def med(vals):
    vals = [v for v in vals if v is not None and not (isinstance(v, float) and math.isnan(v))]
    return statistics.median(vals) if vals else None


def f(v, nd=3):
    return '—' if v is None else (f'{v:.{nd}f}' if isinstance(v, float) else str(v))


def spread(vals, nd=3):
    vals = [v for v in vals if v is not None]
    if not vals:
        return '—'
    return f'{f(med(vals), nd)} [{f(min(vals), nd)}–{f(max(vals), nd)}]'


def run_row(group, seed, res):
    split = (res or {}).get('split') or {}
    ok = bool(res and res.get('ok'))
    return dict(group=group, seed=seed, status=res.get('status') if ok else ('RUN ERROR' if res else 'NOT RUN'),
                rms_deg=res.get('rms_deg') if ok else None, p95_deg=res.get('p95_deg') if ok else None,
                fraction_within=res.get('fraction_within') if ok else None, command_rms_deg=split.get('command_rms_deg'),
                servo_rms_deg=split.get('servo_rms_deg'), dominant=split.get('dominant_on_exceeding'),
                cmd_rms_late_deg=res.get('cmd_rms_late_deg') if ok else None, pointing_rms_late_deg=res.get('pointing_rms_late_deg') if ok else None,
                within_late=res.get('within_late') if ok else None, roll_err_rms_late_deg=res.get('roll_err_rms_late_deg') if ok else None,
                pitch_err_rms_late_deg=res.get('pitch_err_rms_late_deg') if ok else None, yaw_err_rms_late_deg=res.get('yaw_err_rms_late_deg') if ok else None,
                failure_class=((res.get('failure_class') or {}).get('name') if ok else None), manifest_id=res.get('manifest_id') if ok else None,
                error=None if ok or not res else res.get('error'))


COLS = ['group', 'seed', 'status', 'rms_deg', 'p95_deg', 'fraction_within', 'command_rms_deg', 'servo_rms_deg', 'dominant', 'cmd_rms_late_deg',
        'pointing_rms_late_deg', 'within_late', 'roll_err_rms_late_deg', 'pitch_err_rms_late_deg', 'yaw_err_rms_late_deg', 'failure_class',
        'manifest_id', 'error']


def csv_text(rows, cols):
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=cols, extrasaction='ignore', lineterminator='\n')
    w.writeheader()
    for r in rows:
        w.writerow({k: r.get(k) for k in cols})
    return buf.getvalue()


def summary_line(name, rows):
    g = lambda k: [r[k] for r in rows]  # noqa: E731
    st = [r['status'] for r in rows]
    return (f"| {name} | {len(rows)} | {st.count('MET')}/{len(st)} | {spread(g('rms_deg'))} | {spread(g('fraction_within'))} | "
            f"{spread(g('command_rms_deg'))} | {spread(g('servo_rms_deg'))} | {spread(g('cmd_rms_late_deg'))} | {spread(g('yaw_err_rms_late_deg'))} |\n")


TABLE_HEAD = ('| estimator / cell | n | MET | pointing RMS ° | fraction ≤ req | command RMS ° | servo RMS ° | command RMS ° (t ≥ 5 s) | yaw error RMS ° (t ≥ 5 s) |\n'
              '|---|---|---|---|---|---|---|---|---|\n')


def write(out, name, text):
    out.mkdir(parents=True, exist_ok=True)
    P3.atomic_write(out / name, text)


# ============================================================================ main
def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--out', default=str(OUT))
    ap.add_argument('--studies', default=str(STUDIES), help='seeds.json location (shared with controller_lab_studies)')
    ap.add_argument('--user-project', default=str(P3.USER_PROJECT))
    ap.add_argument('--requirement-deg', type=float, default=P.REQUIREMENT_DEG)
    ap.add_argument('--jobs', type=int, default=3)
    ap.add_argument('--seeds', type=int, default=3)
    ap.add_argument('--dry', action='store_true')
    ap.add_argument('--retry-errors', action='store_true')
    ap.add_argument('--skip-sweep', action='store_true')
    ap.add_argument('--skip-offline', action='store_true')
    return ap.parse_args(argv)


def main(argv=None):
    a = parse_args(argv)
    out = Path(a.out)
    seeds = L.seeds_n(a.studies, a.seeds)
    R = RunnerEst(out, a.user_project, a.requirement_deg, a.jobs, a.retry_errors)
    main_plan = plan_main(seeds)
    sweep_plan = [] if a.skip_sweep else plan_sweep(seeds)
    descs = [d for _, _, d in main_plan + sweep_plan]
    if a.dry:
        todo = R.todo(descs)
        print(f'[dry] seeds {seeds}; {len(todo)} runs missing of {len(descs)} planned ({len({P.key_of(d) for d in descs})} distinct), '
              f'{sum(d["T"] for d in todo):.0f} simulated s')
        return
    t0 = time.time()
    R.ensure(descs)
    req = a.requirement_deg
    from marine_sat_sim.advanced import realistic_aid as RA

    main_rows = [run_row(key, s, R.get(d)) for key, s, d in main_plan]
    sweep_rows = [run_row(f'{lv}/{lat * 1e3:g} ms/{comp}', s, R.get(d)) for (lv, lat, comp), s, d in sweep_plan]
    real_default = {s: R.get(d) for key, s, d in main_plan if key == 'REALISTIC_AIDED_EKF'}
    off_rows, check = ([], []) if a.skip_offline else offline(seeds, a.user_project, req, real_default)

    truth = {key: spec_of(key, seeds[0]).truth_use() for key, _, _ in arms()}
    labels = {key: spec_of(key, seeds[0]).display_label() for key, _, _ in arms()}
    payload = dict(label=P.LABEL_VALIDATION, reference=dict(L.REFERENCE, speed_m_s=V_REF, duration_s=T_REF, controller=L.BASELINE, drive='USER'),
                   requirement_deg=req, seeds=seeds, late_from_s=LATE_S, truth_use=truth, estimator_labels=labels,
                   realistic_defaults=RA.RealisticAidSpec().model_dump(mode='json'), realistic_provenance=spec_of('REALISTIC_AIDED_EKF', 0).provenance(),
                   levels=LEVELS, latencies_s=list(LATENCIES), main=main_rows, sweep=sweep_rows, offline=off_rows, replay_check=check)
    write(out, 'estimator_realistic.json', json.dumps(payload, indent=1, default=str))
    write(out, 'estimator_realistic.csv', csv_text(main_rows, COLS))
    write(out, 'sweep_realistic.csv', csv_text(sweep_rows, COLS))
    if off_rows:
        write(out, 'offline_replay_realistic.csv', csv_text(off_rows, list(off_rows[0])))
    write(out, 'estimator_realistic.md', markdown(payload, req))
    print(f'[done] estimator study {time.time() - t0:.0f} s -> {out}', flush=True)


def markdown(pl, req):
    md = [f"# Estimator study — fixed controller {L.BASELINE}, drive USER (MASTER COMPLETION G-007 / G-015)\n\n",
          f"**{pl['label']}.** GROUND_TRUTH_DIAGNOSTIC and the AIDED_CF ideal aid are DIAGNOSTIC ONLY — NOT A SENSOR. SENSOR_AIDED_CF and "
          "REALISTIC_AIDED_EKF are RESEARCH / SYNTHETIC AID: simulated sensors with ASSUMED parameters, no product claim.\n\n",
          f"Reference scenario: MODERATE Hs 1.0 m Tp 7 s, wind FROM 225°, {V_REF:g} m/s, straight, {T_REF:g} s, USER project drive, controller "
          f"{L.BASELINE} (record gains); requirement {req:g}° on the pointing error. Only the estimator changes. Wave seeds {pl['seeds']} "
          "(first of the Phase-3 seed file); the aid noise seed of SENSOR_AIDED_CF and REALISTIC_AIDED_EKF = the wave seed. "
          "Statistics: median [min–max] over seeds. pointing RMS / fraction / command / servo = application/run_verdict on the run (whole run after "
          f"SETTLE_S); 't ≥ {LATE_S:g} s' columns from the rows (EKF cold-start transient excluded, labelled).\n\n",
          "## What each estimator takes from truth (G-015 audit)\n\n| estimator | roll / pitch | yaw (enters the command) | status |\n|---|---|---|---|\n"]
    for k, t in pl['truth_use'].items():
        md.append(f"| {k} | {t['tilt']} | {t['yaw']} | {t['status']} |\n")
    first = next(iter(pl['truth_use'].values()))
    md.append(f"\nEvery estimator: {first['los']}; {first['sensors']}. SENSOR_AIDED_CF here is the MID corner exact-yaw arm: "
              "YAW FROM TRUTH (no heading sensor model).\n\n")
    md.append("## Closed loop: estimators\n\n" + TABLE_HEAD)
    by = {}
    for r in pl['main']:
        by.setdefault(r['group'], []).append(r)
    for k, rows in by.items():
        md.append(summary_line(k, rows))
    md.append("\nPer-run rows: estimator_realistic.csv. Labels: " + '; '.join(f'{k} = {v}' for k, v in pl['estimator_labels'].items()) + '.\n\n')
    gt = by.get('GROUND_TRUTH_DIAGNOSTIC', [])
    gt_servo = med([r['servo_rms_deg'] for r in gt])
    gt_rms = med([r['rms_deg'] for r in gt])
    md.append("## Closed loop: REALISTIC_AIDED_EKF sensitivity (aid error level × latency, no latency compensation)\n\n"
              "Levels (velocity σ m/s, heading σ °, heading constant bias °, bias-walk factor × default): "
              + '; '.join(f"{k} = {v['v_noise']:g} / {v['h_noise']:g} / {v['h_bias']:g} / ×{v['walk']:g}" for k, v in pl['levels'].items())
              + ". Rate 10 Hz, dropout 0.01 (ASSUMED defaults). MID / 50 ms = the default arm above.\n\n" + TABLE_HEAD)
    sw = {}
    for r in pl['sweep']:
        sw.setdefault(r['group'], []).append(r)
    for k, rows in sw.items():
        md.append(summary_line(k, rows))
    if pl['offline']:
        md.append("\n## Offline replay (command error only)\n\nThe recorded 100 Hz motion + IMU stream of each seed's reference run replayed through the "
                  "production hook; MID defaults except the swept field. Replay ↔ closed loop (default REALISTIC_AIDED_EKF, per control tick): "
                  + '; '.join(f"seed {c['seed']}: max |Δ| = {c['max_abs_diff_deg']:.2e}° over {c['ticks']} ticks" for c in pl['replay_check'])
                  + ".\n\n| grid | value | latency ms | command RMS ° (t ≥ 0.3 s) | command RMS ° (t ≥ 5 s) |\n|---|---|---|---|---|\n")
        cells = {}
        for r in pl['offline']:
            cells.setdefault((r['grid'], r['value'], r['latency_s']), []).append(r)
        for (g, v, lat), rows in cells.items():
            unit = '° heading bias' if g == 'heading_bias' else ' m/s velocity σ (heading bias 0)'
            md.append(f"| {g} | {v:g}{unit} | {lat * 1e3:g} | {spread([r['cmd_rms_settle_deg'] for r in rows])} | {spread([r['cmd_rms_late_deg'] for r in rows])} |\n")
    md.append(sensor_requirement(pl, req, gt_rms, gt_servo))
    md.append("\n## Limits (read before using a number)\n\n"
              "- Every aid parameter is ASSUMED (labelled per field in estimator_realistic.json `realistic_provenance`); none is a product spec. "
              "The sweep states what a sensor would have to deliver, it does not say any sensor does.\n"
              "- Constant heading bias is unobservable with these channels and passes 1:1 into the yaw; the EKF is told the white-noise σ only.\n"
              "- LOS comes from the truth vessel position in every estimator (negligible for GEO). The plant IMU has gyro and accelerometer bias 0 "
              "and the encoder has no bias or latency (locked packages, G-015): those error sources are absent from every row.\n"
              "- The EKF starts cold (tilt σ 2° ASSUMED, accelerometer levelling); its first ~1 s carries a transient that enters the whole-run "
              "numbers; the t ≥ 5 s columns exclude it.\n"
              "- 3 seeds × 20 s: a screening, not a confirmation.\n")
    return ''.join(md)


def sensor_requirement(pl, req, gt_rms, gt_servo):
    sw = {}
    for r in pl['sweep']:
        sw.setdefault(r['group'], []).append(r)
    ok_full = [k for k, rows in sw.items() if all((r['command_rms_deg'] or 9) <= req for r in rows)]
    ok_late = [k for k, rows in sw.items() if all((r['cmd_rms_late_deg'] or 9) <= req for r in rows)]
    off = {}
    for r in pl['offline']:
        off.setdefault((r['grid'], r['value'], r['latency_s']), []).append(r)

    def largest(grid, key):
        """{latency: largest grid value whose command RMS (key) <= req on every seed, scanning up from the smallest; None = none}"""
        out = {}
        for lat in LATENCIES:
            best = None
            for v in sorted(v for (g, v, l) in off if g == grid and l == lat):
                if all(r[key] <= req for r in off[(grid, v, lat)]):
                    best = v
                else:
                    break
            out[lat] = best
        return out

    def fmt(found, unit):
        return '; '.join(f"{lat * 1e3:g} ms → {('≤ ' + format(v, 'g') + unit) if v is not None else 'none in grid'}" for lat, v in found.items())
    text = ["\n## Sensor quality needed for the 0.25° requirement (a requirement on the sensor, not a claim)\n\n",
            f"- Pointing (total) error: GROUND_TRUTH_DIAGNOSTIC (perfect attitude) reads {f(gt_rms)}° RMS, servo share {f(gt_servo)}° — the "
            f"{req:g}° requirement is NOT reachable with {L.BASELINE} + the USER drive by any estimator; with a servo error above {req:g}° "
            "no command-error budget remains (RSS). The numbers below are therefore NECESSARY conditions on the estimator, met or not.\n",
            f"- Closed-loop cells whose command RMS ≤ {req:g}° on every seed (whole run): {', '.join(ok_full) or 'none'}; "
            f"after t ≥ {LATE_S:g} s: {', '.join(ok_late) or 'none'}.\n"]
    if pl['offline']:
        text.append(f"- Offline replay, command RMS ≤ {req:g}° on every seed, MID noise otherwise, no latency compensation. Largest constant heading "
                    f"bias: whole run {fmt(largest('heading_bias', 'cmd_rms_settle_deg'), '°')}; t ≥ {LATE_S:g} s "
                    f"{fmt(largest('heading_bias', 'cmd_rms_late_deg'), '°')}. Largest velocity σ (heading bias 0): whole run "
                    f"{fmt(largest('velocity_noise', 'cmd_rms_settle_deg'), ' m/s')}; t ≥ {LATE_S:g} s {fmt(largest('velocity_noise', 'cmd_rms_late_deg'), ' m/s')}. "
                    "The whole-run limits include the EKF cold-start transient.\n")
    return ''.join(text)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""PHASE-3 STUDIES (headless, resumable, no GUI): multi-seed statistics, aid corners, rotor-inertia study, 14/15/20 m/s comparison.

Reuses examples/phase2_studies.py (descriptor, worker side, metrics, verdict, Runner). Phase 2 is not changed except that desc() adds
'seed' only when it is not None (all old descriptor keys are unchanged, so the phase-2 cache is reusable as it is).
Every run goes through drive_design.experiment.run_spec_advanced (REAL execution path). Nothing under src/ is edited.
RESEARCH / SYNTHETIC AID rows: simulated GNSS/heading sensor, parameters swept, no product claim.
SOFTWARE-VERIFIED, NOT PHYSICALLY VALIDATED.

Usage (project root, .venv python, -X utf8):
  python examples/phase3_studies.py seeds                      # 12 seeds (os.urandom) -> studies/seeds.json, written BEFORE any run
  python examples/phase3_studies.py multiseed  [--jobs 2]      # S1/S2/S3 arms x 12 seeds + seed-42 reference row, HYPOTHESES.md first
  python examples/phase3_studies.py aidcorners [--jobs 2]      # M1 OPT/MID/PESS x 12 seeds x S1,S3 (+ MID heading arm), replay check
  python examples/phase3_studies.py rotor      [--jobs 2]      # SYNTHETIC PARAMETRIC STUDY: datasheet J x factor, arms R and U
  python examples/phase3_studies.py cmp14      [--jobs 2]      # 14/15/20 m/s, HISTORICAL fixture vs ADVANCED candidate, factors separately
  python examples/phase3_studies.py seed42     [--jobs 1]      # acceptance: seed 42 explicit == phase-2 cache (max |delta| = 0), one 20 s run
Options: --smoke (3 s runs, 1 seed, separate folder studies/_smoke), --dry (count runs + rough time, nothing is run),
         --retry-errors, --skip-replay, --user-project, --requirement-deg, --out.
Results: <out>/cache/<key>.json (+ <key>.npz raw columns), written atomically; an interrupted invocation resumes (existing keys are skipped).
The phase-2 cache is copied into <out>/cache once (copy, never written back).

CONSTANTS (no hidden tuning)
  | name              | value                      | status                                                                           |
  | N_SEEDS           | 12                         | USER brief                                                                       |
  | RESERVED_SEEDS    | 42 + red-team seeds        | excluded from the draw (outputs/phase2_20261101/docs/REDTEAM.md); 42 = separate reference row |
  | SMOKE_T_S         | 3 s                        | smoke duration (pipeline check only)                                             |
  | MEDIAN_CI_RANKS   | x(3), x(10) of 12          | order-statistic CI of the median, coverage computed exactly (96.1 %)             |
  | CP_ALPHA          | 0.05                       | two-sided Clopper-Pearson 95 %                                                   |
  | ROTOR_FACTORS     | 1e-3,.25,.5,1,2,4          | SYNTHETIC PARAMETRIC STUDY (multiples of the datasheet J)                        |
  | J_MATERIAL        | 0.10                       | ASSUMED materiality (relative change of the median pointing RMS)                 |
  | HEADING_MID       | 10 Hz, 0.5 deg, 0.05 deg, tau 5 s | ASSUMED - NO DATA (0.5 deg = MTi-680G record value, unverified; rest = SMOKE_HEADING_GRID of aid_replay_sweep) |
  | REPLAY_TOL_DEG    | 1e-9                       | replay vs closed-loop command error tolerance (same as tests/test_sensor_aid.py) |
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import phase2_studies as P  # noqa: E402

ROOT = HERE.parent
OUT = ROOT / 'outputs' / 'phase3_20261104' / 'studies'
OLD_CACHE = ROOT / 'outputs' / 'phase2_20261101' / 'studies' / 'cache'
USER_PROJECT = ROOT / 'outputs' / 'master_20261031' / 'm1_drive' / 'design_project.json'
N_SEEDS = 12
RESERVED_SEEDS = (42, 88625881, 1009191004, 1377869228, 265544035, 225149914, 398892956, 734512091, 851859788, 551902337,
                  1531869492, 1981119441, 1808942094)
SMOKE_T_S = 3.
CP_ALPHA = .05
MEDIAN_CI_RANKS = (3, 10)
ROTOR_FACTORS = (1e-3, .25, .5, 1., 2., 4.)
J_MATERIAL = .10
HEADING_MID = dict(rate_hz=10., bias_deg=.5, noise_std_deg=.05, tau_s=5.)
REPLAY_TOL_DEG = 1e-9
RESEARCH = 'RESEARCH / SYNTHETIC AID'
ROTOR_LABEL = 'SYNTHETIC PARAMETRIC STUDY — datasheet J × factor'
LABEL = P.LABEL_VALIDATION
RAW_FLOAT = ('time_s', 'pointing_error_deg', 'attitude_command_error_deg')
RAW_FLAGS = ('az_limit_hit', 'el_limit_hit', 'az_current_limit_active', 'el_current_limit_active')


# ============================================================================ files
def atomic_write(path, text):
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + f'.tmp{os.getpid()}')
    tmp.write_text(text, encoding='utf-8'); os.replace(tmp, path)


def write3(out, name, payload, md):
    atomic_write(Path(out) / f'{name}.json', json.dumps(payload, indent=1, default=str))
    atomic_write(Path(out) / f'{name}.md', md)
    print(f'[study] wrote {Path(out) / name}.json / .md', flush=True)


def generate_seeds(n=N_SEEDS, rng=os.urandom):
    seeds = []
    while len(seeds) < n:
        s = int.from_bytes(rng(4), 'little') % (2 ** 31 - 1)
        if s > 0 and s not in RESERVED_SEEDS and s not in seeds:
            seeds.append(s)
    return seeds


def get_seeds(out, n):
    """seeds.json is written once, before any run; later invocations reuse it."""
    f = Path(out) / 'seeds.json'
    if f.exists():
        data = json.loads(f.read_text())
        if len(data['seeds']) < n:
            raise SystemExit(f'{f} holds {len(data["seeds"])} seeds, {n} needed')
        return data['seeds'][:n]
    seeds = generate_seeds(n)
    atomic_write(f, json.dumps(dict(seeds=seeds, source='os.urandom', reference_seed=42, reserved_excluded=list(RESERVED_SEEDS),
                                    created=time.strftime('%Y-%m-%d %H:%M:%S')), indent=1))
    print(f'[seeds] wrote {f}', flush=True)
    return seeds


# ============================================================================ descriptors
def desc3(x=None, **kw):
    d = P.desc(**kw)
    if x:
        d['x'] = x
    return d


def short3(d):
    return P.short(d) + (f":seed={d['seed']}" if d.get('seed') is not None else '') + (f":x={json.dumps(d['x'], sort_keys=True)}" if d.get('x') else '')


def estimator_from_x(est):
    from marine_sat_sim.advanced import estimator as E
    from marine_sat_sim.advanced import sensor_aid as A
    if est['k'] == 'M0':
        return E.EstimatorSpec(kind='AIDED_CF', tau_s=float(est['tau']), accel_aid='NONE', init='ACCELEROMETER')
    if est['k'] == 'M1':
        h = est.get('heading')
        return E.sensor_aided_spec(A.aid_corner(est['corner'], seed=int(est['seed']), heading=A.HeadingAidSpec(**h) if h else None),
                                   tau_s=A.CORNER_TAU_S)
    raise ValueError(f'unknown estimator {est!r}')


def _advanced_spec3(d):
    from marine_sat_sim.advanced import motor_models as mm
    from marine_sat_sim.advanced.mode import GearSelection, MotorSelection, Override
    adv = P._advanced_spec(d)
    x = d.get('x') or {}
    upd = {}
    if 'est' in x:
        upd['estimator'] = estimator_from_x(x['est'])
    if 'jfac' in x:
        rid = 'fixture' if x.get('arm') == 'U' else P.KBMS
        ov = {}
        if float(x['jfac']) != 1.:
            j0 = float(mm.adapt(rid).values['J']['value'])
            ov = {'J': Override(value=j0 * float(x['jfac']), reason=f'{ROTOR_LABEL} (factor {x["jfac"]:g})')}
        for a in ('az', 'el'):
            ax = getattr(adv, a)
            if x.get('arm') == 'U':
                ax = ax.model_copy(update=dict(motor=MotorSelection(record_id='fixture', overrides=ov), gear=GearSelection(ratio=12.25)))
            else:
                ax = ax.model_copy(update=dict(motor=MotorSelection(record_id=P.KBMS, overrides=ov), gear=ax.gear))
            upd[a] = ax
    return adv.model_copy(update=upd) if upd else adv


# ============================================================================ worker
def _save_npz(path, rows):
    import numpy as np
    keys = set(rows[-1].keys())
    data = {k: np.array([float(r[k]) for r in rows]) for k in RAW_FLOAT if k in keys}
    data.update({k: (np.array([float(r[k]) for r in rows]) > .5).astype(np.uint8) for k in RAW_FLAGS if k in keys})
    path = Path(path); tmp = path.with_name(path.stem + f'.tmp{os.getpid()}.npz')
    np.savez_compressed(tmp, **data); os.replace(tmp, path)


def execute3(job):
    d, user, req, npz = job['d'], job['user'], job['req'], job['npz']
    t0 = time.time()
    try:
        from marine_sat_sim.drive_design import experiment as ex
        spec = P._spec(d, user); record = P._record(d, user, req); adv = _advanced_spec3(d)
        rows, p, meta = ex.run_spec_advanced(spec, record, adv)
        wall_run = time.time() - t0
        _save_npz(npz, rows)
        res = P.metrics(rows, p, record, req, P._travel(d, user, req))
        am = meta.get('advanced', {})
        res.update(ok=True, descriptor=d, path='drive_design.experiment.run_spec_advanced', wall_s=time.time() - t0, wall_run_s=wall_run,
                   estimator_label=am.get('estimator_label'), controller_label=am.get('controller_label'), per_axis=am.get('per_axis'),
                   requirement_deg=req, raw_columns=Path(npz).name, platform=P.platform.platform(), python=P.platform.python_version())
        res['attitude_command_error_deg'] = P._st(_col(rows, 'attitude_command_error_deg'))
        if d['est'] == 'GT':
            res['diagnostic_label'] = P.GT_LABEL
        return P.key_of(d), res
    except Exception as e:
        import traceback
        return P.key_of(d), dict(ok=False, descriptor=d, error=f'{type(e).__name__}: {e}', traceback=traceback.format_exc()[-3000:], wall_s=time.time() - t0)


def _col(rows, k):
    import numpy as np
    return np.array([float(r.get(k, np.nan)) for r in rows])


class Runner3(P.Runner):
    def __init__(self, out, user, req, jobs, retry=False):
        super().__init__(out, user, req, jobs)
        self.retry = retry

    def have(self, d):
        p = self.path(d)
        return p.exists() and (not self.retry or json.loads(p.read_text()).get('ok'))

    def todo(self, descs):
        todo, seen = [], set()
        for d in descs:
            k = P.key_of(d)
            if k in seen or self.have(d):
                continue
            if (d['base'] == 'user' or d['drive'] == 'USER') and not self.user:
                raise SystemExit(f'{short3(d)} needs --user-project')
            seen.add(k); todo.append(d)
        todo.sort(key=lambda d: -d['T'])
        return todo

    def ensure(self, descs):
        todo = self.todo(descs)
        if not todo:
            return
        print(f'[runs] {len(todo)} new runs ({sum(d["T"] for d in todo):.0f} simulated s), jobs={self.jobs}', flush=True)
        jobs = [dict(d=d, user=self.user, req=self.req, npz=str(self.cache / f'{P.key_of(d)}.npz')) for d in todo]
        t0 = time.time()
        if self.jobs > 1:
            import multiprocessing as mp
            with mp.get_context('spawn').Pool(self.jobs, maxtasksperchild=4) as pool:
                for i, (k, res) in enumerate(pool.imap_unordered(execute3, jobs), 1):
                    self._store(k, res, i, len(jobs), t0)
        else:
            for i, j in enumerate(jobs, 1):
                k, res = execute3(j); self._store(k, res, i, len(jobs), t0)

    def _store(self, k, res, i, n, t0):
        atomic_write(self.cache / f'{k}.json', json.dumps(res, indent=1, default=str))
        tag = 'ok' if res.get('ok') else 'ERROR ' + res.get('error', '')[:200]
        print(f'[runs] {i}/{n} {short3(res["descriptor"])} {res["wall_s"]:.0f} s wall ({time.time()-t0:.0f} s elapsed) {tag}', flush=True)


def prepare_cache(out, smoke):
    cache = Path(out) / 'cache'; cache.mkdir(parents=True, exist_ok=True)
    if smoke or not OLD_CACHE.is_dir():
        return 0
    n = 0
    for f in OLD_CACHE.glob('*.json'):
        if not (cache / f.name).exists():
            shutil.copy2(f, cache / f.name); n += 1
    if n:
        print(f'[cache] copied {n} phase-2 cache files into {cache}', flush=True)
    return n


def est_seconds(todo, jobs):
    """Rough wall time from the phase-2 cache (those runs shared the CPU, so this is an upper-bound style estimate)."""
    import statistics
    by = {}
    for f in OLD_CACHE.glob('*.json') if OLD_CACHE.is_dir() else []:
        r = json.loads(f.read_text())
        if r.get('ok'):
            by.setdefault(r['descriptor']['T'], []).append(r['wall_s'])
    med = {t: statistics.median(v) for t, v in by.items()}
    def w(T):
        if T in med:
            return med[T]
        ts = sorted(med)
        return med[ts[0]] * T / ts[0] if ts else 60. * T / 20.
    return sum(w(d['T']) for d in todo) / max(1, jobs)


# ============================================================================ statistics (no mean, no t-CI)
def clopper_pearson(k, n, alpha=CP_ALPHA):
    from scipy.stats import beta
    lo = 0. if k == 0 else float(beta.ppf(alpha / 2, k, n - k + 1))
    hi = 1. if k == n else float(beta.ppf(1 - alpha / 2, k + 1, n - k))
    return lo, hi


def median_ci_coverage(n=N_SEEDS, ranks=MEDIAN_CI_RANKS):
    lo, hi = ranks
    return sum(math.comb(n, k) for k in range(lo, hi)) / 2 ** n


def sign_test(ratios):
    from scipy.stats import binomtest
    plus = sum(1 for r in ratios if r > 1.); minus = sum(1 for r in ratios if r < 1.)
    n = plus + minus
    return dict(n_gt1=plus, n_lt1=minus, n_tied=len(ratios) - n, p_two_sided=float(binomtest(plus, n, .5).pvalue) if n else None)


def robust(vals):
    import numpy as np
    x = np.sort(np.asarray(vals, float)); n = len(x)
    if not n:
        return None
    q1, med, q3 = (float(v) for v in np.percentile(x, [25, 50, 75]))
    out = dict(n=n, median=med, q1=q1, q3=q3, min=float(x[0]), max=float(x[-1]), median_ci=None, median_ci_coverage=None)
    if n == N_SEEDS:
        out['median_ci'] = [float(x[MEDIAN_CI_RANKS[0] - 1]), float(x[MEDIAN_CI_RANKS[1] - 1])]
        out['median_ci_coverage'] = median_ci_coverage()
    return out


def lock_stat(flags):
    n = len(flags); k = int(sum(bool(f) for f in flags))
    lo, hi = clopper_pearson(k, n) if n else (None, None)
    return dict(k=k, n=n, cp_lo=lo, cp_hi=hi)


def paired(a_vals, b_vals):
    """per-seed ratio a/b (dicts seed -> value), sign test."""
    seeds = [s for s in a_vals if s in b_vals and b_vals[s]]
    r = {s: a_vals[s] / b_vals[s] for s in seeds}
    out = dict(n=len(r), ratios=r, **sign_test(list(r.values())))
    out['median_ratio'] = float(__import__('numpy').median(list(r.values()))) if r else None
    out['min_ratio'] = min(r.values()) if r else None
    out['max_ratio'] = max(r.values()) if r else None
    return out


def run_values(res):
    pd = res['pointing_deg']
    return dict(rms=pd['rms'], p95=pd['p95'], in_req=100. * res['in_requirement_fraction'], lock=bool(res['lock_lost']),
                cmd_rms=(res.get('attitude_command_error_deg') or res.get('command_error_deg') or {}).get('rms'))


def arm_summary(per_seed):
    """per_seed: {seed: result}; failed runs are counted, not guessed."""
    ok = {s: run_values(r) for s, r in per_seed.items() if r and r.get('ok')}
    out = dict(n_ok=len(ok), n_missing_or_failed=len(per_seed) - len(ok))
    for k in ('rms', 'p95', 'in_req'):
        out[k] = robust([v[k] for v in ok.values()])
    out['cmd_rms'] = robust([v['cmd_rms'] for v in ok.values() if v['cmd_rms'] is not None])
    out['lock'] = lock_stat([v['lock'] for v in ok.values()])
    out['values'] = ok
    return out


# ============================================================================ formatting
def fr(s, k='rms', nd=3):
    if not s:
        return '—'
    ci = f" CI[{s['median_ci'][0]:.{nd}f}, {s['median_ci'][1]:.{nd}f}]" if s.get('median_ci') else ''
    return f"{s['median']:.{nd}f}{ci} IQR {s['q1']:.{nd}f}–{s['q3']:.{nd}f} min/max {s['min']:.{nd}f}/{s['max']:.{nd}f}"


def fl(l):
    if not l['n']:
        return '—'
    return f"{l['k']}/{l['n']} CP95 [{100*l['cp_lo']:.0f}, {100*l['cp_hi']:.0f}] %"


def fpair(p):
    if not p['n']:
        return '—'
    pv = '—' if p['p_two_sided'] is None else f"{p['p_two_sided']:.3f}"
    return f"n={p['n']}; median {p['median_ratio']:.3f} (min {p['min_ratio']:.3f}, max {p['max_ratio']:.3f}); <1: {p['n_lt1']}, >1: {p['n_gt1']}, tied {p['n_tied']}; sign test p={pv}"


STAT_NOTE = ('Statistics: median, IQR (numpy linear percentiles 25/75), min/max over seeds. Median CI = [x(3), x(10)] of 12 ordered values, exact '
             f'coverage {100*median_ci_coverage():.1f} % (binomial). Rates k/n with two-sided Clopper-Pearson 95 %. Paired ratios: per-seed ratio of pointing RMS, '
             'median ratio and exact two-sided sign test (ties dropped). No mean, no t-interval. Seed 42 is a separate reference row, not in the statistics. '
             '"lock lost" = travel-limit contact or latched current limit (phase-2 definition).')


def realized_hs(sea, seed, T):
    import numpy as np
    from marine_sat_sim.drive_design import experiment as ex
    from marine_sat_sim.environment.waves.jonswap import JONSWAP, JONSWAPParameters
    spec = ex.scenario_spec(sea, 20., 225., None, T)
    if seed is not None:
        spec['seed'] = int(seed)
    p = ex.project_for_spec(spec, None, None)
    oc = next(c for c in p.graph.components if c.type == 'ocean').parameters
    w = JONSWAP(JONSWAPParameters(**{k: oc[k] for k in ('hs_m', 'tp_s', 'gamma', 'bins', 'seed', 'direction_rad', 'omega_min', 'omega_max')}))
    t = np.arange(round(T / .02) + 1) * .02
    eta = np.cos(np.outer(t, w.omega) + w.phases) @ w.amplitudes
    return dict(seed=int(oc['seed']), sea=sea, nominal_hs_m=float(oc['hs_m']), tp_s=float(oc['tp_s']), spectral_hs_m=float(w.hs_estimated),
                realized_hs_m=float(4. * eta.std()), realized_definition='4 x std of the JONSWAP surface elevation at the origin over the run duration (0.02 s grid)')


# ============================================================================ study: seeds
def study_seeds(a, R, seeds):
    md = (f'# Seeds (os.urandom)\n\n{len(seeds)} wave seeds, drawn once before any run; reserved seeds (42 and the red-team seeds) excluded.\n\n'
          + ''.join(f'- {s}\n' for s in seeds) + '\nSeed 42 = the default sea realisation, run as a separate reference row (phase-2 cache).\n')
    write3(a.out, 'seeds_report', dict(seeds=seeds, reference_seed=42, reserved_excluded=list(RESERVED_SEEDS)), md)


# ============================================================================ study: multiseed
ARMS12 = dict(A=dict(drive='PREV', est='HCF'), B=dict(drive='PREV', est='GT'), C=dict(drive='PREV', est='AIDED'),
              D=dict(drive='CAND', est='AIDED'), E=dict(drive='CAND', est='AIDED', ctrl='TA_DESIGN'))
ARMS3 = dict(C=dict(est='AIDED', ctrl='HIST'), B=dict(est='GT', ctrl='HIST'), E=dict(est='AIDED', ctrl='TA_DESIGN'), F=dict(est='GT', ctrl='TA_DESIGN'))
ARM_TEXT = {'A': 'A HISTORICAL_CF + PREV drive', 'B': f'B GROUND_TRUTH ({P.GT_LABEL}) + PREV', 'C': 'C AIDED_CF (ideal aid, eps 0.10) + PREV',
            'D': 'D AIDED_CF + CAND drive', 'E': 'E AIDED_CF + CAND + TRAVEL_AWARE design_axis', 'F': f'F GROUND_TRUTH ({P.GT_LABEL}) + CAND + design_axis'}
ARM_TEXT3 = {'C': 'C AIDED_CF × record PID (CAND)', 'B': f'B GROUND_TRUTH ({P.GT_LABEL}) × record PID', 'E': 'E AIDED_CF × design_axis',
             'F': f'F GROUND_TRUTH ({P.GT_LABEL}) × design_axis'}
PAIRS = (('A', 'C'), ('C', 'B'), ('C', 'E'))
PAIRS3 = (('C', 'B'), ('C', 'E'))


def tdur(a, full):
    return SMOKE_T_S if a.smoke else full


def ms_plan(a, seeds):
    """[(scenario, arm, seed, descriptor)]; seed None = reference seed 42 (phase-2 key)."""
    out = []
    for sc, sea, man, T in (('S1', 'HIGHEST', 'STRAIGHT', 60.), ('S2', 'ROUGH', 'COURSE', 120.)):
        for i, sd in enumerate([None] + list(seeds)):
            for arm, kw in ARMS12.items():
                if arm == 'D' and (sc != 'S1' or (sd is not None and i > 2)):
                    continue
                out.append((sc, arm, sd, P.desc(base='new', sea=sea, V=20., frm=225., man=man, T=tdur(a, T), seed=sd, **kw)))
    for sd in [None] + list(seeds):
        for arm, kw in ARMS3.items():
            out.append(('S3', arm, sd, P.desc(base='new', sea='HIGHEST', V=20., frm=225., man='COURSE', T=tdur(a, 60.), drive='CAND', seed=sd, **kw)))
    return out


HYPOTHESES = """# HYPOTHESES (written before the multiseed runs; thresholds ASSUMED, fixed here and not changed after the data)

{label}. Requirement 0.25 deg (USER). 12 wave seeds drawn with os.urandom (seeds.json); seed 42 = separate reference row, not in the statistics.
S1 = HIGHEST + 20 m/s FROM 225 deg, straight, 60 s. S2 = ROUGH + 20 m/s, course change 70->110 deg, 120 s (arms A, B, C, E). S3 = master 2x2
(HIGHEST + 20 m/s + course change, 60 s, CAND drive; C = AIDED_CF x record PID, B = GROUND_TRUTH x record PID, E = AIDED_CF x design_axis,
F = GROUND_TRUTH x design_axis). D (AIDED_CF + CAND drive) only for 2 seeds in S1.
Arms: A HISTORICAL_CF + PREV drive; B GROUND_TRUTH_DIAGNOSTIC + PREV (DIAGNOSTIC ONLY - NOT A SENSOR); C AIDED_CF (ideal truth-derived aid, eps 0.10 ASSUMED)
+ PREV; E AIDED_CF + CAND + TRAVEL_AWARE design_axis.

Decision quantities: pointing RMS, p95, fraction of t >= 0.3 s within 0.25 deg; lock lost (limit contact or latched current limit) as k/12.
Rules (ASSUMED): a paired ratio is called *material* when its median is outside 1 +/- 0.10 (same 10 % as phase-2 CF_MATERIALITY) AND the exact two-sided
sign test gives p < 0.05; otherwise "not distinguishable at n=12".

H1 (historical estimator fails, S1/S2): ratio A/C median > 1.10 and A loses lock in >= 6/12 seeds. Rejected if the median A/C is within 1 +/- 0.10 or A loses lock in <= 2/12.
H2 (ideal aid is close to ground truth): C/B median in [1.00, 1.50]. Rejected if the median C/B > 1.50 (aid error, not only tracking, dominates) or < 1.00 (aid beats truth).
H3 (designed controller helps on top of the aid): C/E median > 1.10 with sign-test p < 0.05 in S1, S2 and S3. Rejected if the median C/E is within 1 +/- 0.10.
H4 (the 0.25 deg requirement is not met with the ideal aid at every seed): the fraction within 0.25 deg of arm C has median < 99 % in S1 and S3; the claim holds for a
scenario if < 99 % at >= 1 seed. Reported as k/12 seeds below 99 % with Clopper-Pearson 95 %.
H5 (seed 42 is not special): the seed-42 reference RMS of each arm lies inside the min/max of the 12 random seeds. Outside = seed 42 is an outlier for that arm and is said so.
No mean or t-interval is reported anywhere. D is reported but not used for any hypothesis (2 seeds).
"""


def study_multiseed(a, R, seeds):
    plan = ms_plan(a, seeds)
    hy = Path(a.out) / 'HYPOTHESES.md'
    if not hy.exists():
        atomic_write(hy, HYPOTHESES.format(label=LABEL))
        print(f'[hypotheses] wrote {hy} (before any run)', flush=True)
    R.ensure([d for *_, d in plan])
    data = {}
    for sc, arm, sd, d in plan:
        data.setdefault((sc, arm), {})[sd] = R.get(d)
    hs = {}
    for sc, sea, T in (('S1', 'HIGHEST', 60.), ('S2', 'ROUGH', 120.), ('S3', 'HIGHEST', 60.)):
        hs[sc] = {str(sd): realized_hs(sea, sd, tdur(a, T)) for sd in [None] + list(seeds)}
    out, md = {}, [f'# Multi-seed statistics ({"SMOKE " if a.smoke else ""}{len(seeds)} seeds + seed-42 reference)\n\n{LABEL}. Requirement {R.req} deg. {STAT_NOTE}\n']
    for sc, title in (('S1', 'S1 HIGHEST + 20 m/s FROM 225°, straight, 60 s'), ('S2', 'S2 ROUGH + 20 m/s FROM 225°, course change 70→110°, 120 s'),
                      ('S3', 'S3 master 2×2 (HIGHEST + 20 m/s + course change, 60 s, CAND drive)')):
        arms = {k[1]: v for k, v in data.items() if k[0] == sc}
        if sc == 'S2':
            arms = {k: v for k, v in arms.items() if k in 'ABCE'}
        texts = ARM_TEXT3 if sc == 'S3' else ARM_TEXT
        so = {}
        for arm, per in arms.items():
            ref = per.get(None)
            so[arm] = dict(label=texts[arm], stats=arm_summary({s: r for s, r in per.items() if s is not None}),
                           reference_seed42=run_values(ref) if ref and ref.get('ok') else None,
                           runs={str(s): P.key_of(d) for c, ar, s, d in plan if c == sc and ar == arm and s is not None})
            so[arm]['reference_outside_range'] = (None if not so[arm]['reference_seed42'] or not so[arm]['stats']['rms'] else
                                                  not (so[arm]['stats']['rms']['min'] <= so[arm]['reference_seed42']['rms'] <= so[arm]['stats']['rms']['max']))
        pr = {}
        for x, y in (PAIRS3 if sc == 'S3' else PAIRS):
            if x in so and y in so:
                pr[f'{x}/{y}'] = paired({s: v['rms'] for s, v in so[x]['stats']['values'].items()}, {s: v['rms'] for s, v in so[y]['stats']['values'].items()})
        out[sc] = dict(title=title, arms=so, paired=pr, realized_hs=hs[sc])
        md.append(f'\n## {title}\n\n| arm | n | RMS ° median [CI] IQR min/max | p95 ° | % ≤ {R.req} ° | lock lost | seed-42 ref RMS ° (outside 12-seed range?) |\n|---|---|---|---|---|---|---|\n')
        for arm, v in so.items():
            s = v['stats']; rf = v['reference_seed42']
            md.append(f"| {v['label']} | {s['n_ok']} | {fr(s['rms'])} | {fr(s['p95'])} | {fr(s['in_req'], nd=1)} | {fl(s['lock'])} | "
                      f"{'—' if not rf else format(rf['rms'], '.3f')} ({ {None: '—', True: 'YES', False: 'no'}[v['reference_outside_range']] }) |\n")
        md.append('\nPaired RMS ratios (per seed):\n\n' + ''.join(f'- {k}: {fpair(v)}\n' for k, v in pr.items()))
        md.append('\nRealized Hs per seed (4 × std of the surface elevation at the origin over the run; nominal in brackets):\n\n| seed | realized Hs m | spectral Hs m | nominal Hs m |\n|---|---|---|---|\n' +
                  ''.join(f"| {'42 (ref)' if s == 'None' else s} | {h['realized_hs_m']:.3f} | {h['spectral_hs_m']:.3f} | {h['nominal_hs_m']:.3f} |\n" for s, h in hs[sc].items()))
    md.append('\nHypotheses and thresholds: HYPOTHESES.md (written before the runs). Raw columns: cache/<key>.npz; independent recomputation: examples/phase3_recheck.py.\n')
    write3(a.out, 'multiseed', dict(label=LABEL, requirement_deg=R.req, seeds=list(seeds), scenarios=out, note=STAT_NOTE), ''.join(md))
    return out


# ============================================================================ study: aidcorners
CORNERS = ('OPT', 'MID', 'PESS')
AID_SCEN = dict(S1=dict(sea='HIGHEST', man='STRAIGHT', T=60., drive='PREV', ctrl='HIST'),
                S3=dict(sea='HIGHEST', man='COURSE', T=60., drive='CAND', ctrl='HIST'))


def ac_plan(a, seeds):
    out = []
    for sc, c in AID_SCEN.items():
        for sd in [None] + list(seeds):
            s_aid = 42 if sd is None else sd
            b = dict(base='new', sea=c['sea'], V=20., frm=225., man=c['man'], T=tdur(a, c['T']), drive=c['drive'], ctrl=c['ctrl'], seed=sd)
            out.append((sc, 'C', sd, desc3(est='AIDED', **b)))
            out.append((sc, 'M0', sd, desc3(x=dict(est=dict(k='M0', tau=5.)), est='HCF', **b)))
            for cn in CORNERS:
                out.append((sc, f'M1-{cn}', sd, desc3(x=dict(est=dict(k='M1', corner=cn, seed=s_aid, heading=None)), est='HCF', **b)))
            out.append((sc, 'M2-MID-heading', sd, desc3(x=dict(est=dict(k='M1', corner='MID', seed=s_aid, heading=dict(HEADING_MID))), est='HCF', **b)))
    return out


def replay_check(a, plan, R):
    import numpy as np
    import aid_replay_sweep as W
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.drive_design import experiment as ex
    streams, rows = {}, []
    for sc, arm, sd, d in plan:
        if not arm.startswith('M1') and not arm.startswith('M2'):
            continue
        f = R.cache / f'{P.key_of(d)}.npz'
        if not f.exists():
            continue
        c = AID_SCEN[sc]; key = (sc, sd)
        if key not in streams:
            spec = ex.scenario_spec(c['sea'], 20., 225., dict(P.COURSE) if c['man'] == 'COURSE' else None, d['T'])
            if sd is not None:
                spec['seed'] = int(sd)
            p = ex.project_for_spec(spec, None, None)
            streams[key] = W.stream_from_scenario(build_scenario(p), d['T'], p.dt_s)
        cl = np.load(f)['attitude_command_error_deg'][::5]
        st = streams[key]
        if len(cl) != len(st['t']):
            rows.append(dict(scenario=sc, arm=arm, seed=sd, error=f'length {len(cl)} vs {len(st["t"])}')); continue
        rp = W.command_error_deg(st, W.replay(st, estimator_from_x(d['x']['est'])))
        rows.append(dict(scenario=sc, arm=arm, seed=sd, max_abs_diff_deg=float(np.abs(rp - cl).max())))
    mx = max((r['max_abs_diff_deg'] for r in rows if 'max_abs_diff_deg' in r), default=None)
    return dict(tolerance_deg=REPLAY_TOL_DEG, n_checked=len(rows), max_abs_diff_deg=mx, ok=bool(mx is not None and mx <= REPLAY_TOL_DEG and all('error' not in r for r in rows)),
                rows=rows)


def study_aidcorners(a, R, seeds):
    plan = ac_plan(a, seeds)
    R.ensure([d for *_, d in plan])
    data = {}
    for sc, arm, sd, d in plan:
        data.setdefault((sc, arm), {})[sd] = R.get(d)
    out = {}
    md = [f'# Aid corners M1 (closed loop) — {RESEARCH}\n\n**{RESEARCH} — simulated GNSS/heading sensor; parameters swept; corners are synthetic bounds, not a design point; no product claim; {LABEL}**\n\n'
          f'Arms: C = AIDED_CF ideal truth-derived aid (DIAGNOSTIC / NOT A SENSOR); M0 = AIDED_CF, accel_aid NONE, init ACCELEROMETER (tilt reads no truth); '
          f'M1-OPT/MID/PESS = SENSOR_AIDED_CF exact-yaw arm (EXACT YAW: ideal heading, not a measurement); M2-MID-heading = MID + simulated heading '
          f'{HEADING_MID} (ASSUMED - NO DATA; 0.5 deg = MTi-680G record value, unverified). Aid noise seed = wave seed (common random numbers). '
          f'S1 = HIGHEST + 20 m/s straight 60 s, PREV drive, record PID; S3 = HIGHEST + 20 m/s + course change 60 s, CAND drive, record PID. {STAT_NOTE}\n']
    for sc in AID_SCEN:
        arms = {k[1]: v for k, v in data.items() if k[0] == sc}
        so = {arm: dict(stats=arm_summary({s: r for s, r in per.items() if s is not None}),
                        reference_seed42=run_values(per[None]) if per.get(None) and per[None].get('ok') else None) for arm, per in arms.items()}
        pr = {}
        for arm in so:
            if arm.startswith('M1') or arm.startswith('M2'):
                pr[f'{arm}/M0'] = paired({s: v['rms'] for s, v in so[arm]['stats']['values'].items()}, {s: v['rms'] for s, v in so['M0']['stats']['values'].items()})
        out[sc] = dict(arms=so, paired_vs_M0=pr)
        md.append(f'\n## {sc}\n\n| arm | n | command-error RMS ° median IQR min/max | pointing RMS ° | % ≤ {R.req} ° | lock lost | seed-42 ref pointing RMS ° |\n|---|---|---|---|---|---|---|\n')
        for arm, v in so.items():
            s = v['stats']; rf = v['reference_seed42']
            md.append(f"| {arm} | {s['n_ok']} | {fr(s['cmd_rms'])} | {fr(s['rms'])} | {fr(s['in_req'], nd=1)} | {fl(s['lock'])} | {'—' if not rf else format(rf['rms'], '.3f')} |\n")
        md.append('\nPaired pointing-RMS ratios vs M0 (per seed):\n\n' + ''.join(f'- {k}: {fpair(v)}\n' for k, v in pr.items()))
    rc = None
    if not a.skip_replay:
        rc = replay_check(a, plan, R)
        md.append(f"\n## Replay ↔ closed-loop command error\n\nOffline replay (examples/aid_replay_sweep.replay) vs the closed-loop attitude_command_error_deg at the 100 Hz control rows: "
                  f"{rc['n_checked']} runs, max |Δ| = {rc['max_abs_diff_deg']} deg (tolerance {REPLAY_TOL_DEG:g}) -> {'OK' if rc['ok'] else 'NOT OK'}.\n")
    write3(a.out, 'aidcorners', dict(label=f'{RESEARCH}; {LABEL}', heading_mid=HEADING_MID, scenarios=out, replay_check=rc, seeds=list(seeds)), ''.join(md))
    return out


# ============================================================================ study: rotor
def rotor_plan(a, seeds):
    out = []
    factors = (1e-3, 1., 4.) if a.smoke else ROTOR_FACTORS
    sd_list = list(seeds[:1] if a.smoke else seeds[:3])
    for f in factors:
        for sd in sd_list:
            for ctrl in ('HIST', 'TA_DESIGN'):
                out.append(('R', f, ctrl, None, sd, desc3(x=dict(arm='R', jfac=f), base='new', sea='HIGHEST', V=20., frm=225., man='STRAIGHT', T=tdur(a, 60.),
                                                       drive='CAND', est='AIDED', ctrl=ctrl, seed=sd)))
            for V in ((15.,) if a.smoke else (14.5, 15.)):
                out.append(('U', f, 'HIST', V, sd, desc3(x=dict(arm='U', jfac=f), base='user', sea='USER', V=V, frm=225., man='STRAIGHT', T=tdur(a, 20.),
                                                       drive='USER', est='HCF', ctrl='HIST', seed=sd)))
    return out


def study_rotor(a, R, seeds):
    plan = rotor_plan(a, seeds)
    R.ensure([d for *_, d in plan])
    out = dict(R={}, U={})
    md = [f'# Rotor-inertia study — {ROTOR_LABEL}\n\n**{ROTOR_LABEL}**; {LABEL}. J of the Advanced motor model is overridden through AdvancedSpec motor overrides["J"] '
          f'(advanced/mode.py _resolve_motor, USER OVERRIDE); factor 1 = no override. Factors {list(ROTOR_FACTORS)} × {len(set(p[4] for p in plan))} wave seeds. '
          f'Materiality threshold {100*J_MATERIAL:.0f} % of the factor-1 median pointing RMS is ASSUMED. '
          '**HISTORICAL binding: rotor J is not bound there, so no comparison with HISTORICAL rows is made.** '
          f'Arm R = CAND (KBMS-35X01-A + PLE080 i=5) + AIDED_CF, HIGHEST + 20 m/s FROM 225°, {tdur(a, 60.):g} s, gains fixed (record PID, HIST) vs per-axis design_axis (TA_DESIGN). '
          f'Arm U = fixture motor model (J fixture value × factor, labelled datasheet-J only by analogy) + i = 12.25, HISTORICAL_CF, user project, 14.5 / 15 m/s {tdur(a, 20.):g} s, '
          'Vcrit shift = change of the lost/held outcome per speed. Statistics: median, IQR, min/max over the seeds used (n small, no CI); lock k/n.\n']
    for arm in ('R', 'U'):
        cells = {}
        for ar, f, ctrl, V, sd, d in plan:
            if ar == arm:
                cells.setdefault((ctrl, V, f), {})[sd] = R.get(d)
        rows = []
        for (ctrl, V, f), per in sorted(cells.items(), key=lambda kv: (kv[0][0], kv[0][1] or 0, kv[0][2])):
            s = arm_summary(per); rows.append(dict(ctrl=ctrl, V=V, factor=f, stats=s))
        base = {(r['ctrl'], r['V']): r['stats']['rms']['median'] for r in rows if r['factor'] == 1. and r['stats']['rms']}
        for r in rows:
            b = base.get((r['ctrl'], r['V']))
            r['rel_to_factor1'] = (r['stats']['rms']['median'] / b) if b and r['stats']['rms'] else None
            r['material'] = None if r['rel_to_factor1'] is None else abs(r['rel_to_factor1'] - 1.) >= J_MATERIAL
        out[arm] = rows
        md.append(f'\n## Arm {arm}\n\n| gains | V m/s | J factor | n | pointing RMS ° median IQR min/max | median ratio vs factor 1 | material (≥{100*J_MATERIAL:.0f} %, ASSUMED) | % ≤ {R.req} ° | lock lost |\n|---|---|---|---|---|---|---|---|---|\n' +
                  ''.join(f"| {r['ctrl'] if arm == 'R' else 'record PID'} | {'—' if r['V'] is None else format(r['V'], 'g')} | {r['factor']:g} | {r['stats']['n_ok']} | {fr(r['stats']['rms'])} | "
                          f"{'—' if r['rel_to_factor1'] is None else format(r['rel_to_factor1'], '.3f')} | {r['material']} | {fr(r['stats']['in_req'], nd=1)} | {fl(r['stats']['lock'])} |\n" for r in rows))
    vc = {}
    for r in out['U']:
        vc.setdefault(r['factor'], {})[r['V']] = r['stats']['lock']
    out['U_vcrit_shift'] = {str(f): {str(V): f"{l['k']}/{l['n']} lost" for V, l in sorted(v.items())} for f, v in sorted(vc.items())}
    md.append('\n## Vcrit shift (arm U, lost runs per speed)\n\n' + ''.join(f'- J × {f}: {v}\n' for f, v in out['U_vcrit_shift'].items()))
    write3(a.out, 'rotor', dict(label=f'{ROTOR_LABEL}; {LABEL}', factors=list(ROTOR_FACTORS), j_material_assumed=J_MATERIAL, seeds=list(seeds), arms=out), ''.join(md))
    return out


# ============================================================================ study: cmp14
CMP_EST = {'HCF': ('HISTORICAL_CF', dict(est='HCF'), None), 'AIDED': ('AIDED_CF ideal aid (DIAGNOSTIC / NOT A SENSOR)', dict(est='AIDED'), None),
           'M0-t5': ('M0 AIDED_CF no aid, tau 5 s', dict(est='HCF'), dict(est=dict(k='M0', tau=5.))),
           'M0-t20': ('M0 AIDED_CF no aid, tau 20 s', dict(est='HCF'), dict(est=dict(k='M0', tau=20.))),
           'M1-MID': (f'M1 MID SENSOR_AIDED_CF exact-yaw, tau 5 s ({RESEARCH})', dict(est='HCF'), dict(est=dict(k='M1', corner='MID', seed=42, heading=None)))}
CMP_DRIVE = {'USER': 'HISTORICAL fixture (user design as applied: fixture motor, i = 12.25, record PID)', 'CAND': 'ADVANCED candidate KBMS-35X01-A + PLE080 i=5'}


def cmp_plan(a):
    out = []
    for V in ((15.,) if a.smoke else (14., 15., 20.)):
        for dv in CMP_DRIVE:
            for ek, (_, kw, x) in CMP_EST.items():
                out.append((V, dv, ek, desc3(x=x, base='user', sea='USER', V=V, frm=225., man='STRAIGHT', T=tdur(a, 20.), drive=dv, ctrl='HIST', **kw)))
    return out


def study_cmp14(a, R, seeds):
    plan = cmp_plan(a)
    R.ensure([d for *_, d in plan])
    rows = []
    for V, dv, ek, d in plan:
        r = R.get(d); v, cat, sec, _ = P.verdict(r) if r else ('NOT RUN', '—', [], {})
        rows.append(dict(V=V, drive=dv, estimator=ek, verdict=v, category=cat, **(run_values(r) if r and r.get('ok') else {}), run=short3(d)))
    ref = {(r['V']): r for r in rows if r['drive'] == 'USER' and r['estimator'] == 'HCF'}
    def delta(r):
        b = ref.get(r['V']); return None if not b or 'rms' not in r or 'rms' not in b else r['rms'] - b['rms']
    md = [f'# 14 / 15 / 20 m/s — HISTORICAL fixture vs ADVANCED candidate, factors separately\n\n{LABEL}. User project {Path(R.user).name}, MODERATE Hs 1 m Tp 7 s seed 42, FROM 225°, '
          f'straight, {tdur(a, 20.):g} s, requirement {R.req}°, record PID. Drive USER = {CMP_DRIVE["USER"]}; CAND = {CMP_DRIVE["CAND"]}. Estimators: '
          + '; '.join(f'{k} = {v[0]}' for k, v in CMP_EST.items()) + '. Baseline of the deltas = USER drive + HISTORICAL_CF. '
          '"Drive only" = CAND + HISTORICAL_CF; "estimator only" = USER drive + the estimator; "both" = CAND + the estimator. Single seed (42): no statistics.\n\n'
          '| V m/s | drive | estimator | verdict | category | pointing RMS ° | Δ RMS vs baseline ° | % ≤ limit | lock lost |\n|---|---|---|---|---|---|---|---|---|\n']
    for r in rows:
        dl = delta(r)
        md.append(f"| {r['V']:g} | {r['drive']} | {r['estimator']} | {r['verdict']} | {r['category']} | {format(r['rms'], '.3f') if 'rms' in r else '—'} | "
                  f"{'—' if dl is None else format(dl, '+.3f')} | {format(r['in_req'], '.1f') if 'in_req' in r else '—'} | {r.get('lock', '—')} |\n")
    md.append('\n' + P.VERDICT_RULE + '\n')
    write3(a.out, 'cmp14', dict(label=LABEL, rows=rows), ''.join(md))
    return rows


# ============================================================================ acceptance: seed 42 explicit == phase-2 cache
def _leaves(x, pre=''):
    if isinstance(x, dict):
        for k, v in x.items():
            yield from _leaves(v, f'{pre}.{k}')
    elif isinstance(x, (list, tuple)):
        for i, v in enumerate(x):
            yield from _leaves(v, f'{pre}[{i}]')
    elif isinstance(x, (int, float)) and not isinstance(x, bool):
        yield pre, float(x)


def study_seed42(a, R, seeds):
    d_old = P.desc(base='user', sea='USER', V=13., frm=225., man='STRAIGHT', T=20., drive='USER', est='HCF')
    old_f = OLD_CACHE / f'{P.key_of(d_old)}.json'
    if not old_f.exists():
        raise SystemExit(f'phase-2 cache entry {old_f} not found')
    d_new = P.desc(base='user', sea='USER', V=13., frm=225., man='STRAIGHT', T=20., drive='USER', est='HCF', seed=42)
    R.ensure([d_new])
    old, new = json.loads(old_f.read_text()), R.get(d_new)
    skip = ('wall_s', 'wall_run_s')
    lo = {k: v for k, v in _leaves({k: v for k, v in old.items() if k not in ('descriptor',)}) if not k.endswith(skip)}
    ln = {k: v for k, v in _leaves({k: v for k, v in new.items() if k not in ('descriptor',)}) if not k.endswith(skip)}
    common = [k for k in lo if k in ln]
    sim = [k for k in common if not k.startswith('.drive_evaluation')]
    mx = max((abs(lo[k] - ln[k]) for k in sim), default=None)
    mx_drive = max((abs(lo[k] - ln[k]) for k in common if k.startswith('.drive_evaluation')), default=None)
    drive_diff = {k: (lo[k], ln[k]) for k in common if k.startswith('.drive_evaluation') and lo[k] != ln[k]}
    res = dict(old_key=P.key_of(d_old), new_key=P.key_of(d_new), compared_values=len(common), simulation_values=len(sim),
               only_old=sorted(set(lo) - set(ln))[:10], only_new=sorted(set(ln) - set(lo))[:10], max_abs_diff_simulation=mx,
               max_abs_diff_drive_evaluation=mx_drive, drive_evaluation_differences=drive_diff)
    lines = ['# seed 42 explicit vs phase-2 cache', '', f'run {short3(d_new)} vs {old_f.name}', '',
             f'- compared numeric values: {len(common)} ({len(sim)} simulation metrics + drive_evaluation sizing values)',
             f'- max abs delta, simulation metrics (pointing, errors, currents, torques, flags, windows) = {mx}',
             f'- max abs delta, drive_evaluation (drive_design.sizing post-processing) = {mx_drive}: {drive_diff}']
    write3(a.out, 'seed42_check', res, chr(10).join(lines) + chr(10))
    return res


STUDIES = dict(seeds=study_seeds, multiseed=study_multiseed, aidcorners=study_aidcorners, rotor=study_rotor, cmp14=study_cmp14, seed42=study_seed42)
PLANS = dict(multiseed=lambda a, s: [d for *_, d in ms_plan(a, s)], aidcorners=lambda a, s: [d for *_, d in ac_plan(a, s)],
             rotor=lambda a, s: [d for *_, d in rotor_plan(a, s)], cmp14=lambda a, s: [d for *_, d in cmp_plan(a)])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('study', choices=list(STUDIES))
    ap.add_argument('--out', default=None)
    ap.add_argument('--user-project', default=str(USER_PROJECT))
    ap.add_argument('--requirement-deg', type=float, default=P.REQUIREMENT_DEG)
    ap.add_argument('--jobs', type=int, default=2)
    ap.add_argument('--smoke', action='store_true')
    ap.add_argument('--dry', action='store_true')
    ap.add_argument('--retry-errors', action='store_true')
    ap.add_argument('--skip-replay', action='store_true')
    a = ap.parse_args(argv)
    base = Path(a.out) if a.out else OUT
    a.out = str(base / '_smoke') if a.smoke else str(base)
    if a.study == 'seed42':
        a.out = str(base / '_seed42')
    seeds = get_seeds(a.out if a.smoke else base, 1 if a.smoke else N_SEEDS)
    prepare_cache(a.out, a.smoke or a.study == 'seed42')
    R = Runner3(a.out, a.user_project, a.requirement_deg, a.jobs, a.retry_errors)
    if a.dry:
        todo = R.todo(PLANS[a.study](a, seeds)) if a.study in PLANS else []
        print(f'[dry] {a.study}: {len(todo)} runs missing, {sum(d["T"] for d in todo):.0f} simulated s, '
              f'rough wall {est_seconds(todo, a.jobs)/60:.0f} min at jobs={a.jobs} (phase-2 cache wall times, which shared the CPU)')
        return
    t0 = time.time()
    STUDIES[a.study](a, R, seeds)
    print(f'[done] {a.study} {time.time()-t0:.0f} s', flush=True)


if __name__ == '__main__':
    main()

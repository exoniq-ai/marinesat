#!/usr/bin/env python3
"""Independent recomputation of the phase-3 run metrics and multiseed medians from the raw npz columns.

Uses numpy and json only (no phase2_studies, no marine_sat_sim). For every cache entry that has a <key>.npz it recomputes pointing RMS / p95,
the fraction within the requirement, and lock-lost (limit contact or latched current limit) and compares them with the stored json; then it
recomputes median / Q1 / Q3 / min / max of the per-arm RMS listed in multiseed.json and compares.
Phase-2 cache entries copied into the folder have no npz and are reported as not rechecked.

Usage: python -X utf8 examples/phase3_recheck.py [--dir outputs/phase3_20261104/studies] [--tol 1e-9]
Exit code 0 = every rechecked value agrees within --tol.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

LATCH_WINDOW_S = 1.0
LATCH_FRACTION = 0.9


def recompute(npz, settle_s, req):
    t, pe = npz['time_s'], npz['pointing_error_deg']
    m = t >= settle_s
    x = np.abs(pe[m]); x = x[np.isfinite(x)]
    out = dict(rms=float(np.sqrt(np.mean(x ** 2))), p95=float(np.percentile(x, 95)), in_req=float(np.mean(pe[m] <= req)))
    dt = float(np.median(np.diff(t))); nlast = max(1, int(round(LATCH_WINDOW_S / dt)))
    events, latched = 0, False
    for ax in ('az', 'el'):
        hit = npz[f'{ax}_limit_hit'] > 0
        events += int(np.count_nonzero(hit & ~np.r_[False, hit[:-1]]))
        latched |= bool(np.mean(npz[f'{ax}_current_limit_active'][-nlast:] > 0) >= LATCH_FRACTION)
    out['lock'] = bool(events > 0 or latched)
    return out


def percentiles(v):
    x = np.sort(np.asarray(v, float))
    return dict(median=float(np.median(x)), q1=float(np.percentile(x, 25)), q3=float(np.percentile(x, 75)), min=float(x[0]), max=float(x[-1]))


def recheck_dir(folder, tol=1e-9):
    cache = Path(folder) / 'cache'
    report = dict(checked=0, skipped_no_npz=0, mismatches=[], max_abs_diff=0.0)
    mine = {}
    for f in sorted(cache.glob('*.json')):
        res = json.loads(f.read_text())
        npz_f = f.with_suffix('.npz')
        if not res.get('ok'):
            continue
        if not npz_f.exists():
            report['skipped_no_npz'] += 1; continue
        r = recompute(np.load(npz_f), res['settle_s'], res['requirement_deg'])
        mine[f.stem] = r
        report['checked'] += 1
        for k, stored in (('rms', res['pointing_deg']['rms']), ('p95', res['pointing_deg']['p95']), ('in_req', res['in_requirement_fraction'])):
            d = abs(r[k] - stored); report['max_abs_diff'] = max(report['max_abs_diff'], d)
            if d > tol:
                report['mismatches'].append(dict(key=f.stem, field=k, recomputed=r[k], stored=stored))
        if r['lock'] != bool(res['lock_lost']):
            report['mismatches'].append(dict(key=f.stem, field='lock_lost', recomputed=r['lock'], stored=res['lock_lost']))
    ms = Path(folder) / 'multiseed.json'
    report['multiseed_arms_checked'] = 0
    if ms.exists():
        for sc, sv in json.loads(ms.read_text())['scenarios'].items():
            for arm, av in sv['arms'].items():
                vals = [mine[k]['rms'] for k in av['runs'].values() if k in mine]
                if not vals or len(vals) != av['stats']['n_ok']:
                    continue
                report['multiseed_arms_checked'] += 1
                for k, v in percentiles(vals).items():
                    d = abs(v - av['stats']['rms'][k]); report['max_abs_diff'] = max(report['max_abs_diff'], d)
                    if d > tol:
                        report['mismatches'].append(dict(scenario=sc, arm=arm, field=f'rms.{k}', recomputed=v, stored=av['stats']['rms'][k]))
    report['ok'] = not report['mismatches']
    return report


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default=str(Path(__file__).resolve().parents[1] / 'outputs' / 'phase3_20261104' / 'studies'))
    ap.add_argument('--tol', type=float, default=1e-9)
    a = ap.parse_args(argv)
    rep = recheck_dir(a.dir, a.tol)
    print(json.dumps({k: v for k, v in rep.items() if k != 'mismatches'}, indent=1), f"mismatches: {len(rep['mismatches'])}")
    for m in rep['mismatches'][:20]:
        print(m)
    return 0 if rep['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())

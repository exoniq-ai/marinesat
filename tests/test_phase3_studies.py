"""examples/phase3_studies.py and phase3_recheck.py: statistics, seeds, descriptors, plans, atomic files, recheck (no long runs)."""
import json
import math
import sys
from argparse import Namespace
from pathlib import Path

import numpy as np
import pytest

EXAMPLES = Path(__file__).resolve().parents[1] / 'examples'
if str(EXAMPLES) not in sys.path:
    sys.path.insert(0, str(EXAMPLES))
import phase2_studies as P2  # noqa: E402
import phase3_recheck as RC  # noqa: E402
import phase3_studies as P3  # noqa: E402


def test_phase2_descriptor_keys_unchanged_without_seed():
    d = P2.desc(base='new', sea='HIGHEST', V=20., frm=225., man='STRAIGHT', T=60., drive='PREV', est='HCF')
    assert 'seed' not in d
    assert list(d) == ['base', 'sea', 'V', 'frm', 'man', 'T', 'drive', 'est', 'ctrl', 'num', 'enc', 'imu']
    assert P2.key_of(P2.desc(seed=42)) != P2.key_of(P2.desc())
    assert P3.desc3() == P2.desc()
    assert 'x' in P3.desc3(x=dict(est=dict(k='M0', tau=5.)))


def test_seeds_exclude_reserved_and_are_distinct():
    seeds = P3.generate_seeds()
    assert len(seeds) == 12 == len(set(seeds))
    assert not set(seeds) & set(P3.RESERVED_SEEDS) and 42 in P3.RESERVED_SEEDS
    stubborn = iter([(42).to_bytes(4, 'little'), (88625881).to_bytes(4, 'little')] + [(1000 + i).to_bytes(4, 'little') for i in range(20)])
    assert 42 not in P3.generate_seeds(3, rng=lambda n: next(stubborn))


def test_seeds_file_written_once(tmp_path):
    first = P3.get_seeds(tmp_path, 12)
    assert (tmp_path / 'seeds.json').exists()
    assert P3.get_seeds(tmp_path, 12) == first and P3.get_seeds(tmp_path, 3) == first[:3]


def test_median_ci_coverage_and_clopper_pearson():
    assert P3.median_ci_coverage() == pytest.approx(0.9614, abs=5e-5)
    lo, hi = P3.clopper_pearson(0, 12)
    assert lo == 0 and hi == pytest.approx(1 - 0.025 ** (1 / 12))
    lo, hi = P3.clopper_pearson(12, 12)
    assert hi == 1 and lo == pytest.approx(0.025 ** (1 / 12))
    lo, hi = P3.clopper_pearson(6, 12)
    assert lo < .5 < hi


def test_robust_uses_order_statistics_and_no_mean():
    r = P3.robust(list(range(1, 13)))
    assert r['median'] == 6.5 and r['min'] == 1 and r['max'] == 12 and r['median_ci'] == [3, 10]
    assert 'mean' not in r
    assert P3.robust([1, 2, 3])['median_ci'] is None


def test_sign_test_and_paired_ratio():
    st = P3.sign_test([2.] * 10 + [.5] * 2 + [1.])
    assert (st['n_gt1'], st['n_lt1'], st['n_tied']) == (10, 2, 1)
    assert st['p_two_sided'] == pytest.approx(0.0386, abs=1e-3)
    p = P3.paired({1: 2., 2: 4.}, {1: 1., 2: 2., 3: 1.})
    assert p['n'] == 2 and p['median_ratio'] == 2.


def test_multiseed_plan_shape():
    a = Namespace(smoke=False)
    seeds = list(range(1000, 1012))
    plan = P3.ms_plan(a, seeds)
    arms = lambda sc: {(arm) for s, arm, _, _ in plan if s == sc}
    assert arms('S1') == set('ABCDE') and arms('S2') == set('ABCE') and arms('S3') == set('CBEF')
    d_seeds = {sd for s, arm, sd, _ in plan if s == 'S1' and arm == 'D'}
    assert d_seeds == {None, 1000, 1001}
    assert sum(1 for s, arm, sd, _ in plan if s == 'S1' and arm == 'A') == 13
    ref = [d for s, arm, sd, d in plan if sd is None]
    assert all('seed' not in d for d in ref)
    assert {d['T'] for s, _, _, d in plan if s == 'S2'} == {120.}
    assert {d['T'] for s, _, _, d in P3.ms_plan(Namespace(smoke=True), seeds[:1])} == {P3.SMOKE_T_S}


def test_reference_rows_hit_the_phase2_cache_keys():
    plan = P3.ms_plan(Namespace(smoke=False), [1000])
    d = next(d for s, arm, sd, d in plan if s == 'S1' and arm == 'C' and sd is None)
    assert P2.key_of(d) == P2.key_of(P2.desc(base='new', sea='HIGHEST', V=20., frm=225., man='STRAIGHT', T=60., drive='PREV', est='AIDED'))


def test_other_plans_counts():
    seeds = list(range(1000, 1012))
    a = Namespace(smoke=False)
    assert len(P3.ac_plan(a, seeds)) == 2 * 13 * 6
    assert len(P3.rotor_plan(a, seeds)) == 6 * 3 * (2 + 2)
    assert len(P3.cmp_plan(a)) == 3 * 2 * 5
    assert {d['V'] for *_, d in P3.cmp_plan(a)} == {14., 15., 20.}


def test_estimator_and_rotor_specs_build_without_running():
    from marine_sat_sim.advanced import motor_models as mm
    m1 = P3.estimator_from_x(dict(k='M1', corner='MID', seed=5, heading=None))
    assert m1.kind == 'SENSOR_AIDED_CF' and m1.aid.corner == 'MID' and m1.aid.seed == 5 and m1.aid.heading is None
    m2 = P3.estimator_from_x(dict(k='M1', corner='MID', seed=5, heading=dict(P3.HEADING_MID)))
    assert m2.aid.heading.bias_deg == .5
    m0 = P3.estimator_from_x(dict(k='M0', tau=20.))
    assert (m0.kind, m0.accel_aid, m0.init, m0.tau_s) == ('AIDED_CF', 'NONE', 'ACCELEROMETER', 20.)
    d = P3.desc3(x=dict(arm='R', jfac=4.), base='new', drive='CAND', est='AIDED')
    adv = P3._advanced_spec3(d)
    j0 = mm.adapt(P2.KBMS).values['J']['value']
    assert adv.az.motor.overrides['J'].value == pytest.approx(4. * j0)
    assert not P3._advanced_spec3(P3.desc3(x=dict(arm='R', jfac=1.), base='new', drive='CAND', est='AIDED')).az.motor.overrides
    u = P3._advanced_spec3(P3.desc3(x=dict(arm='U', jfac=.5), base='user', drive='USER', est='HCF'))
    assert u.el.motor.record_id == 'fixture' and u.el.gear.ratio == 12.25
    assert u.el.motor.overrides['J'].value == pytest.approx(.5 * mm.adapt('fixture').values['J']['value'])


def test_atomic_write_leaves_no_temp(tmp_path):
    P3.atomic_write(tmp_path / 'a' / 'x.json', '{}')
    assert [p.name for p in (tmp_path / 'a').iterdir()] == ['x.json']


def test_recheck_agrees_with_stored_and_flags_a_change(tmp_path):
    cache = tmp_path / 'cache'; cache.mkdir()
    t = np.arange(0, 10, .002)
    pe = .1 + .05 * np.sin(t)
    zeros = np.zeros(t.size, np.uint8)
    np.savez_compressed(cache / 'k1.npz', time_s=t, pointing_error_deg=pe, az_limit_hit=zeros, el_limit_hit=zeros,
                        az_current_limit_active=zeros, el_current_limit_active=zeros)
    m = t >= .3
    stored = dict(ok=True, settle_s=.3, requirement_deg=.25, lock_lost=False, in_requirement_fraction=float(np.mean(pe[m] <= .25)),
                  pointing_deg=dict(rms=float(np.sqrt(np.mean(pe[m] ** 2))), p95=float(np.percentile(pe[m], 95)), max=float(pe.max())))
    (cache / 'k1.json').write_text(json.dumps(stored))
    assert RC.recheck_dir(tmp_path)['ok']
    stored['pointing_deg']['rms'] += 1e-3
    (cache / 'k1.json').write_text(json.dumps(stored))
    assert not RC.recheck_dir(tmp_path)['ok']


def test_one_second_run_end_to_end(tmp_path):
    d = P2.desc(base='new', sea='HIGHEST', V=20., frm=225., man='STRAIGHT', T=1., drive='PREV', est='HCF', seed=7)
    key, res = P3.execute3(dict(d=d, user=None, req=.25, npz=str(tmp_path / 'r.npz')))
    assert res['ok'], res.get('error')
    (tmp_path / 'cache').mkdir()
    (tmp_path / 'cache' / (key + '.json')).write_text(json.dumps(res, default=str))
    (tmp_path / 'r.npz').replace(tmp_path / 'cache' / (key + '.npz'))
    rep = RC.recheck_dir(tmp_path)
    assert rep['checked'] == 1 and rep['ok'], rep

"""examples/controller_lab_studies.py (MASTER COMPLETION U9): bisection, arm selection, fairness, ranking, --dry counts, decomposition (fake Runner,
no simulation) and one real smoke run (one arm, 14 m/s, 2 s)."""
import json
import sys
from argparse import Namespace
from pathlib import Path

import pytest

EXAMPLES = Path(__file__).resolve().parents[1] / 'examples'
if str(EXAMPLES) not in sys.path:
    sys.path.insert(0, str(EXAMPLES))
import controller_lab_studies as CL  # noqa: E402
import phase2_studies as P2  # noqa: E402

from marine_sat_sim.advanced import controllers as C  # noqa: E402

REQ = 0.25
ARM_A = dict(name='PASSTHROUGH_PID', law='PASSTHROUGH_PID', est='HCF', diagnostic=False, kind='LAB')
BASE = dict(name=CL.BASELINE, law=None, est='HCF', diagnostic=False, kind='HISTORICAL')
ARM_B = dict(name='NEWLAW', law='NEWLAW', est='HCF', diagnostic=False, kind='LAB')
ARM_I = dict(name=CL.IDEAL, law=CL.IDEAL, est='GT', diagnostic=True, kind='LAB')


class FakeRunner:
    """No simulation: fn(descriptor) -> result dict; ensure() stores, get() reads, todo() lists what is missing."""
    def __init__(self, fn):
        self.fn, self.store, self.generations = fn, {}, []

    def ensure(self, descs):
        new = [d for d in descs if P2.key_of(d) not in self.store]
        self.generations.append(len({P2.key_of(d) for d in new}))
        for d in new:
            self.store[P2.key_of(d)] = self.fn(d)

    def get(self, d):
        return self.store.get(P2.key_of(d))

    def todo(self, descs):
        return [d for d in {P2.key_of(d): d for d in descs}.values() if P2.key_of(d) not in self.store]


def res(status, rms=0.2, **kw):
    return dict(ok=True, status=status, rms_deg=rms, p95_deg=rms, peak_deg=2 * rms, fraction_within=1. if status == CL.MET else .5, failure_class=None, split={},
                manifest_id='m' * 16, record=None, drive_demand={}, **kw)


def vc_runner(rule):
    """rule(arm, V) -> status."""
    return FakeRunner(lambda d: res(rule(d['x']['arm'], CL.eff_speed(d))))


def search(rule, arm=ARM_A, seeds=(42,)):
    R = vc_runner(rule)
    combos = [(arm['name'], s) for s in seeds]
    known = CL.vcrit_search(R, combos, lambda c, V: CL.lab_desc(arm, V, 20., REQ, seed=c[1]))
    return R, known


# ---------------------------------------------------------------- bisection
def test_bisection_monotone_four_runs_after_the_coarse_sweep():
    R, known = search(lambda a, V: CL.MET if V <= 27.3 else CL.NOT_MET)
    s = CL.vcrit_summary(known[('PASSTHROUGH_PID', 42)])
    assert R.generations[0] == 7 and sum(R.generations[1:]) == 4 and len(R.generations) == 5      # 7 coarse, then 4 generations of one run
    assert 26.8 <= s['vcrit_mps'] <= 27.3 and s['bracket'][1] - s['bracket'][0] <= CL.BISECT_TOL and s['state'] == 'BRACKETED'
    assert not s['non_monotone'] and s['lowest_failing_V'] > 27.3


def test_bisection_non_monotone_flags_and_keeps_the_first_interval():
    met = {10., 15., 25.}
    R, known = search(lambda a, V: CL.MET if (V in met or V <= 17.2) else CL.NOT_MET)
    s = CL.vcrit_summary(known[('PASSTHROUGH_PID', 42)])
    assert s['non_monotone'] and s['lowest_failing_V'] == 17.5
    assert 17.0 <= s['vcrit_mps'] <= 17.2 and s['bracket'][1] - s['bracket'][0] <= CL.BISECT_TOL       # bisection ran in 15 -> 20, not in 25 -> 30
    assert all(v <= 20. for v in known[('PASSTHROUGH_PID', 42)] if v not in CL.COARSE_V)


def test_bisection_all_met_and_all_not_met_need_no_bisection():
    R, known = search(lambda a, V: CL.MET)
    s = CL.vcrit_summary(known[('PASSTHROUGH_PID', 42)])
    assert R.generations == [7] and s['vcrit_mps'] is None and s['state'].startswith('ABOVE GRID') and not s['non_monotone']
    R, known = search(lambda a, V: CL.NOT_MET)
    s = CL.vcrit_summary(known[('PASSTHROUGH_PID', 42)])
    assert R.generations == [7] and s['vcrit_mps'] is None and s['state'].startswith('BELOW GRID') and s['lowest_failing_V'] == 10.


def test_not_evaluated_neither_closes_nor_is_bisected_and_is_listed():
    # RT6-02 (DESIGN §3): only MET -> NOT_MET brackets; a NOT_EVALUATED speed inside the bracket stops the bisection and leaves Vcrit undetermined
    R, known = search(lambda a, V: CL.MET if V <= 20 else CL.NOT_EVALUATED if V == 25 else CL.NOT_MET)
    s = CL.vcrit_summary(known[('PASSTHROUGH_PID', 42)])
    assert R.generations == [7] and 25. in s['not_evaluated_V'] and s['vcrit_mps'] is None and not s['vcrit_valid']
    assert s['bracket'] == [20., 30.] and s['state'].startswith('NOT DETERMINED') and s['lowest_failing_V'] == 30.


def test_vcrit_statistics_over_seeds():
    st = CL._vcrit_stats([dict(vcrit_mps=v, vcrit_valid=True, state='BRACKETED', not_evaluated_V=[], non_monotone=False, lowest_failing_V=v + 1) for v in (14., 16., 18.)]
                         + [dict(vcrit_mps=None, vcrit_valid=False, state='BELOW GRID', not_evaluated_V=[], non_monotone=True, lowest_failing_V=10.)])
    assert st['vcrit_median'] == 16. and st['vcrit_min'] == 14. and st['n_with_vcrit'] == 3 and st['n_non_monotone'] == 1 and st['lowest_failing_V'] == 10.


# ---------------------------------------------------------------- arms follow the registry
def test_arm_selection_follows_the_registry(monkeypatch):
    arms, skipped = CL.select_arms()
    assert [a['name'] for a in arms][:2] == [CL.BASELINE, 'PASSTHROUGH_PID']
    assert {s['name'] for s in skipped} | {a['name'] for a in arms} == set(C.FAMILIES) | {CL.BASELINE}
    assert all(s['reason'] and s['state'] for s in skipped)
    monkeypatch.setitem(C.FAMILIES, 'NEWLAW', C.Family(C.AVAILABLE, 'test double', lambda spec, ctx: None))
    monkeypatch.setitem(C.FAMILIES, CL.IDEAL, C.Family(C.AVAILABLE, 'test double', lambda spec, ctx: None))
    arms, skipped = CL.select_arms()
    names = [a['name'] for a in arms]
    assert 'NEWLAW' in names and names[-1] == CL.IDEAL and arms[-1]['diagnostic'] and arms[-1]['est'] == 'GT'
    assert CL.IDEAL not in [a['name'] for a in CL.deployable(arms)] and 'NEWLAW' in [a['name'] for a in CL.lab_arms(arms)]
    assert 'NEWLAW' not in {s['name'] for s in skipped} and CL.IDEAL not in {s['name'] for s in skipped}
    monkeypatch.setitem(C.FAMILIES, 'NEWLAW', C.Family(C.PLANNED, 'not yet', 'nowhere:make'))
    arms, skipped = CL.select_arms()
    assert 'NEWLAW' not in [a['name'] for a in arms] and 'NEWLAW' in {s['name'] for s in skipped}


# ---------------------------------------------------------------- fairness
def test_every_arm_shares_all_non_controller_fields():
    base = CL.lab_desc(BASE, 15., 20., REQ)
    for arm in (ARM_A, ARM_B):
        d = CL.lab_desc(arm, 15., 20., REQ)
        assert {k for k in d if d[k] != base[k]} == {'x'}
        assert {k for k in d['x'] if d['x'][k] != base['x'].get(k)} == {'arm', 'law'}
    ideal = CL.lab_desc(ARM_I, 15., 20., REQ)
    assert {k for k in ideal if ideal[k] != base[k]} == {'x', 'est'} and ideal['est'] == 'GT'
    assert ideal == CL.ideal_partner_desc(CL.lab_desc(ARM_A, 15., 20., REQ)) and CL.lab_desc(ARM_A, 15., 20., REQ)['est'] == 'HCF'
    for d in (base, CL.lab_desc(ARM_A, 15., 20., REQ)):
        assert (d['base'], d['sea'], d['frm'], d['man'], d['T'], d['drive'], d['ctrl'], d['seed']) == ('user', 'USER', 225., 'STRAIGHT', 20., 'USER', 'HIST', 42)
        assert 'wind' not in d['x'] and d['V'] == 15.
    # the plans of a study differ between arms only by arm / law as well
    a = Namespace(arm_list=[BASE, ARM_A, ARM_B], duration=20., requirement_deg=REQ, speeds=(14., 15., 20.), gust_gain=0.)
    plan = CL.plan_reference(a)
    assert len(plan) == 9 and len({P2.key_of(d) for d in plan}) == 9


def test_wind_above_the_envelope_goes_through_the_advanced_wind_override():
    d = CL.lab_desc(ARM_A, 30., 20., REQ)
    assert d['V'] == 20. and d['x']['wind'] == dict(speed_m_s=30., gust_gain=0., gust_seed=1) and CL.eff_speed(d) == 30.
    g = CL.lab_desc(ARM_A, 14., 20., REQ, gain=1., gust_seed=2)
    assert g['V'] == 14. and g['x']['wind'] == dict(speed_m_s=None, gust_gain=1., gust_seed=2) and CL.eff_speed(g) == 14.


# ---------------------------------------------------------------- ranking
def rows_for(table):
    out = []
    for (arm, V), (status, rms) in table.items():
        d = CL.lab_desc(dict(BASE, name=arm, law=None if arm == CL.BASELINE else arm, est='GT' if arm == CL.IDEAL else 'HCF'), V, 20., REQ)
        out.append(CL.row_of(d, res(status, rms)))
    return out


def test_ideal_upper_bound_is_kept_out_of_the_ranking():
    rows = rows_for({(CL.BASELINE, 14.): (CL.NOT_MET, 0.5), ('A', 14.): (CL.MET, 0.2), ('B', 14.): (CL.NOT_MET, 0.3), (CL.IDEAL, 14.): (CL.MET, 0.01)})
    rk = CL.rank_arms(rows)
    assert [e['arm'] for e in rk['ranking']] == ['A', 'B', CL.BASELINE] and rk['excluded'] == [CL.IDEAL]
    assert all(r['label'] == CL.DIAGNOSTIC for r in rows if r['arm'] == CL.IDEAL)
    ne = rows_for({('A', 14.): (CL.NOT_EVALUATED, 0.1), ('B', 14.): (CL.MET, 0.2)})
    assert CL.rank_arms(ne)['unrankable'] == ['A']


def test_leading_arms_are_the_best_lab_arms_plus_the_baseline(monkeypatch):
    monkeypatch.setattr(CL, 'select_arms', lambda: ([BASE, ARM_A, ARM_B, ARM_I], []))
    a = CL.parse_args(['multiseed', '--out', 'x'])
    rms = {CL.BASELINE: .5, 'PASSTHROUGH_PID': .3, 'NEWLAW': .2, CL.IDEAL: .01}
    R = FakeRunner(lambda d: res(CL.MET, rms[d['x']['arm']]))
    assert CL.leading_arms(R, a, 1) == (['NEWLAW', CL.BASELINE], False)
    assert CL.leading_arms(R, a, 2) == (['NEWLAW', 'PASSTHROUGH_PID', CL.BASELINE], False)
    empty = FakeRunner(lambda d: res(CL.MET))
    assert CL.leading_arms(empty, a, 1, dry=True) == (['PASSTHROUGH_PID', CL.BASELINE], True) and not empty.store      # dry: provisional, nothing run


# ---------------------------------------------------------------- --dry
def test_dry_counts(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(CL, 'select_arms', lambda: ([BASE, ARM_A, ARM_B, ARM_I], [dict(name='MPC', state='PLANNED / NOT INSTALLED', reason='r')]))
    out = ['--out', str(tmp_path)]

    def count(study, *extra):
        CL.main([study, '--dry'] + out + list(extra))
        text = capsys.readouterr().out
        return int(text.split(f'[dry] {study}: ')[1].split(' runs missing')[0]), text
    assert count('reference')[0] == 4 * 3 and count('reference', '--gust-gain', '1')[0] == 4 * 3 * 2
    n, text = count('vcrit')
    assert n == 4 * 7 and 'up to 16 more' in text and 'MPC' in text
    assert count('vcrit', '--vcrit-seeds', '3')[0] == 4 * 3 * 7
    assert count('estimator')[0] == 6 * 3                       # six estimators (5 phase-3 + ground truth), fixed baseline controller
    assert count('multiseed', '--seeds', '5')[0] == 3 * 2 * 5   # 2 leading + baseline x 2 speeds x 5 seeds
    assert count('duration')[0] == 3 * 3 * 3
    assert count('highwind')[0] == 3 * 5 * 4                    # 2 leading + baseline x 5 speeds x (steady + 3 gust seeds)
    assert count('codesign')[0] == 6 * 3                        # base, ctrl, drive, both, ground-truth estimator, ideal x 3 speeds


def test_dry_resume_skips_cached_runs(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(CL, 'select_arms', lambda: ([BASE, ARM_A], []))
    a = CL.parse_args(['reference', '--out', str(tmp_path)])
    R = CL.RunnerLab(tmp_path, a.user_project, REQ, 1)
    plan = CL.plan_reference(a)
    assert len(R.todo(plan)) == 6
    R.path(plan[0]).write_text('{}')
    assert len(R.todo(plan)) == 5
    CL.main(['reference', '--dry', '--out', str(tmp_path)])
    assert '5 runs missing of 6 planned' in capsys.readouterr().out


# ---------------------------------------------------------------- decomposition
def test_contribution_decomposition_arithmetic():
    c = CL.contribution_shares(dict(base=1.0, ctrl=0.8, drive=0.7, both=0.4, ideal=0.2, gt=0.9))
    assert c['delta_controller'] == pytest.approx(.2) and c['delta_hardware'] == pytest.approx(.3) and c['delta_estimator'] == pytest.approx(.1)
    assert c['delta_both'] == pytest.approx(.6) and c['interaction'] == pytest.approx(.1)            # .6 - .2 - .3
    assert c['sum_of_contributions'] == pytest.approx(.7)
    assert c['shares'] == pytest.approx(dict(controller=.2 / .7, hardware=.3 / .7, estimator=.1 / .7, interaction=.1 / .7))
    assert sum(c['shares'].values()) == pytest.approx(1.)
    assert c['headroom_to_ideal'] == pytest.approx(.8) and c['gap_after_both_to_ideal'] == pytest.approx(.2)


def test_contribution_decomposition_edge_cases():
    worse = CL.contribution_shares(dict(base=1.0, ctrl=1.2, drive=1.1, both=1.3, ideal=0.2, gt=1.0))
    assert worse['shares'] is None and worse['sum_of_contributions'] <= 0                  # no positive total: no shares invented
    part = CL.contribution_shares(dict(base=1.0, ctrl=0.8, drive=None, both=None, ideal=None, gt=0.9))
    assert part['delta_controller'] == pytest.approx(.2) and part['interaction'] is None and part['shares'] is None and part['headroom_to_ideal'] is None
    assert CL.contribution_shares(dict(base=None))['note'] == 'no baseline cell'
    assert 'interaction' in CL.CONTRIBUTION_TEXT and 'Shapley' in CL.CONTRIBUTION_TEXT


def test_decomposition_study_reads_cells_from_the_cache(monkeypatch, tmp_path):
    monkeypatch.setattr(CL, 'select_arms', lambda: ([BASE, ARM_A, ARM_I], []))
    a = CL.parse_args(['decomposition', '--out', str(tmp_path), '--speeds', '14'])
    rms = {(CL.BASELINE, 'USER', 'HCF'): 1.0, ('PASSTHROUGH_PID', 'USER', 'HCF'): .8, (CL.BASELINE, 'USER', 'GT'): .9, (CL.IDEAL, 'USER', 'GT'): .2}
    R = FakeRunner(lambda d: res(CL.NOT_MET, rms[(d['x']['arm'], d['drive'], d['est'])]))
    for arm, drive, est, pk in CL.codesign_cells(a, 'PASSTHROUGH_PID', None).values():
        R.ensure([CL.lab_desc(arm, 14., 20., REQ, est=est, drive=drive)])
    dec = CL.study_decomposition(a, R)
    e = dec[(14., 42)]['shares']
    assert e['delta_controller'] == pytest.approx(.2) and e['delta_estimator'] == pytest.approx(.1) and e['delta_hardware'] is None and e['shares'] is None
    assert (tmp_path / 'decomposition' / 'decomposition.md').read_text(encoding='utf-8').count('CONTRIBUTION DECOMPOSITION') == 1
    assert json.loads((tmp_path / 'decomposition' / 'decomposition.json').read_text(encoding='utf-8'))['decomposition'][0]['V'] == 14.


# ---------------------------------------------------------------- high wind and rows
def test_highwind_labels_classes_and_refuses_outside(monkeypatch, tmp_path):
    monkeypatch.setattr(CL, 'select_arms', lambda: ([BASE, ARM_A], []))
    monkeypatch.setattr(CL, 'HIGH_SPEEDS', (25., 50., 60.))
    a = CL.parse_args(['highwind', '--out', str(tmp_path), '--leading', '1'])
    R = FakeRunner(lambda d: res(CL.NOT_EVALUATED if CL.eff_speed(d) > 41.2 else CL.NOT_MET))
    plan = CL.plan_highwind(a, R)
    assert not any(CL.eff_speed(d) > 56.6 for d in plan) and len(plan) == 2 * 2 * 4                  # 2 arms x (25, 50) x (steady + 3 gust seeds)
    rows = CL.study_highwind(a, R)
    outside = [r for r in rows if r['V'] == 60.]
    assert outside and all(r['status'] == CL.NOT_EVALUATED and r['failure_class'] == 'MODEL-VALIDITY LIMITED' for r in outside)
    assert all(r['stress'] == 'WIND-ONLY STRESS — SEA STATE NOT CO-SCALED' and r['wind_class'] in ('SEVERE', 'SURVIVAL', 'OUTSIDE') for r in rows)
    assert {r['wind_class'] for r in rows if r['V'] == 50.} == {'SURVIVAL'} and all(r['tracking_region'] == 'NOT DETERMINED' for r in rows)
    md = (tmp_path / 'highwind' / 'highwind.md').read_text(encoding='utf-8')
    assert 'WIND-ONLY STRESS' in md and (tmp_path / 'highwind' / 'highwind.csv').exists()


def test_row_of_marks_missing_and_failed_runs():
    d = CL.lab_desc(ARM_A, 14., 20., REQ)
    assert CL.row_of(d, None)['failure_class'] == 'NOT RUN' and CL.row_of(d, None)['status'] == CL.NOT_EVALUATED
    err = CL.row_of(d, dict(ok=False, error='ValueError: x'))
    assert err['status'] == CL.NOT_EVALUATED and err['failure_class'] == 'RUN ERROR' and err['failure_evidence'] == 'ValueError: x'
    ok = CL.row_of(d, dict(res(CL.NOT_MET, .4), failure_class=dict(name='SPEED-LIMITED', reason='AZ az_speed_exceeded on 3 of 9', next_step='FIND SUITABLE DRIVE'),
                           split=dict(command_rms_deg=.1, servo_rms_deg=.3)))
    assert ok['failure_class'] == 'SPEED-LIMITED' and ok['servo_rms_deg'] == .3 and ok['command_rms_deg'] == .1 and ok['next_step'] == 'FIND SUITABLE DRIVE'
    assert set(CL.RUN_COLS) <= set(ok)


def test_reference_scenario_is_written_with_project_values(tmp_path):
    data = CL.write_reference_scenario(tmp_path / 'ref.json', CL.P3.USER_PROJECT)
    saved = json.loads((tmp_path / 'ref.json').read_text(encoding='utf-8'))
    assert saved['hs_m'] == 1.0 and saved['tp_s'] == 7.0 and saved['wave_seed'] == 42 and saved['wind_from_deg'] == 225. and saved['requirement_deg'] == REQ
    assert data.get('sea_matches_reference') is True and data['sensor_seeds']['wave'] == 42 and 'project_read_error' not in data


# ---------------------------------------------------------------- one real run
def test_smoke_one_arm_14_ms_2_s(tmp_path):
    from marine_sat_sim.application import run_manifest as rm
    d = CL.lab_desc(ARM_A, 14., 2., REQ)
    R = CL.RunnerLab(tmp_path, str(CL.P3.USER_PROJECT), REQ, 1)
    R.ensure([d])
    got = R.get(d)
    assert got is not None and got['ok'], got and got.get('error')
    assert got['status'] in (CL.MET, CL.NOT_MET, CL.NOT_EVALUATED) and len(got['manifest_id']) == 64 and got['requirement_deg'] == REQ
    assert got['rms_deg'] is not None and got['peak_deg'] is not None and set(got['drive_demand']) == {'az', 'el'}
    assert rm.verified_result(got['record']) == got['record']['result'] and got['record']['model_mode'] == 'ADVANCED'
    row = CL.row_of(d, got)
    assert row['arm'] == 'PASSTHROUGH_PID' and row['V'] == 14. and row['duration_s'] == 2. and row['manifest_id'] == got['manifest_id']
    assert R.todo([d]) == []                                    # resume: the cache entry stands
    rows = CL.collect(R, [d])
    assert rows[0]['status'] == got['status']


# ---------------------------------------------------------------- aided study (planning only, no simulation)
PICK = dict(az=dict(motor='m', bus=dict(V_bus=831.4, provenance='ASSUMED', mode='LIBRARY_ASSUMED')), el=dict(motor='m', bus=dict(V_bus=831.4, provenance='ASSUMED', mode='LIBRARY_ASSUMED')),
            gearbox='g', design_margin=1.25, criteria='CONSERVATIVE')


def test_aided_plan_holds_estimator_and_drive_identical_and_keeps_ideal_diagnostic(monkeypatch):
    monkeypatch.setattr(CL, 'select_arms', lambda: ([BASE, ARM_A, ARM_B, ARM_I], []))
    a = CL.parse_args(['aided', '--out', 'x'])
    plan = CL.plan_aided(a, None, pick=PICK)
    ideal = [d for d in plan if d['x']['arm'] == CL.IDEAL]
    others = [d for d in plan if d['x']['arm'] != CL.IDEAL and d['drive'] == 'IMPR']
    assert ideal and others
    assert {d['est'] for d in others} == {'HCF'} and {json.dumps(d['x']['est'], sort_keys=True) for d in others} == {json.dumps(CL.aided_est_x(), sort_keys=True)}
    assert CL.aided_est_x()['k'] == 'REAL' and {d['drive'] for d in plan} == {'IMPR', 'USER'}
    assert {json.dumps(d['x']['pick'], sort_keys=True) for d in plan if d['drive'] == 'IMPR'} == {json.dumps(PICK, sort_keys=True)}
    arm_runs = [d for d in others if d['drive'] == 'IMPR' and d['T'] == 20.]
    assert len(arm_runs) == 3 * 5                                            # every deployable arm on 10 / 14 / 15 / 20 / 25 m/s (reference + stage-1 Vcrit grid)
    for d in arm_runs:
        ref = CL.aided_desc(BASE, CL.eff_speed(d), 20., REQ, PICK)
        assert {k for k in d if d[k] != ref[k]} <= {'x'} and {k for k in d['x'] if d['x'][k] != ref['x'].get(k)} <= {'arm', 'law'}
    assert all(d['est'] == 'GT' and 'est' not in d['x'] and d['drive'] == 'IMPR' for d in ideal)
    d0 = CL.aided_desc(ARM_A, 14., 20., REQ, PICK)
    assert CL.aided_partner_desc(d0) == CL.aided_desc(ARM_I, 14., 20., REQ, PICK)
    rows = [CL.row_of(d, res(CL.MET if d['x']['arm'] == CL.IDEAL else CL.NOT_MET, .01 if d['x']['arm'] == CL.IDEAL else .5)) for d in plan if d['T'] == 20. and d['drive'] == 'IMPR']
    rk = CL.rank_arms(rows)
    assert CL.IDEAL in rk['excluded'] and CL.IDEAL not in [e['arm'] for e in rk['ranking']]
    summ = [dict(arm=n, vcrit_valid=True, vcrit_mps=v, statuses={}, state='BRACKETED') for n, v in ((CL.BASELINE, 30.), ('PASSTHROUGH_PID', 20.), ('NEWLAW', 25.), (CL.IDEAL, 41.))]
    assert CL.aided_best(summ, rows, a) == ['NEWLAW', 'PASSTHROUGH_PID']        # baseline and IDEAL are never best controllers


def test_aided_is_additive_existing_plans_keep_their_cache_keys():
    a = CL.parse_args(['reference'])
    before = {n: sorted(P2.key_of(d) for d in f(a)) for n, f in (('reference', CL.plan_reference), ('vcrit', CL.plan_vcrit))}
    CL.plan_aided(a, None, pick=PICK)
    after = {n: sorted(P2.key_of(d) for d in f(a)) for n, f in (('reference', CL.plan_reference), ('vcrit', CL.plan_vcrit))}
    assert before == after and all(d['est'] == ('GT' if d['x']['arm'] == CL.IDEAL else 'HCF') and d['drive'] == 'USER' and 'est' not in d['x'] for d in CL.plan_reference(a))
    cache = Path(CL.OUT) / 'cache'
    if cache.is_dir():                                                        # the reference runs already cached keep their keys
        assert all((cache / f'{k}.json').exists() for k in before['reference'])

#!/usr/bin/env python3
"""CONTROLLER LAB STUDIES (headless, resumable, no GUI): controller comparison on one fixed reference scenario (MASTER COMPLETION U9).

Reuses examples/phase2_studies.py (descriptor, Runner, sha1 cache, spawn pool) and examples/phase3_studies.py (seeds, statistics, estimators).
Every run goes through drive_design.experiment.run_spec_advanced (REAL execution path); the verdict is application/run_verdict.evaluate on the
manifest of the run (MET / NOT_MET / NOT_EVALUATED) and the class is application/failure_class. Nothing under src/ is edited.
SOFTWARE-VERIFIED, NOT PHYSICALLY VALIDATED. Results of IDEAL_UPPER_BOUND and of GROUND_TRUTH_DIAGNOSTIC runs are DIAGNOSTIC ONLY - NOT DEPLOYABLE.

Usage (project root, .venv python, -X utf8):
  python examples/controller_lab_studies.py reference     [--jobs 4]   # every arm x 14/15/20 m/s, seed 42, 20 s
  python examples/controller_lab_studies.py vcrit         [--jobs 4]   # coarse 10..41.2 m/s + bisection to 0.5 m/s, per seed, median/min
  python examples/controller_lab_studies.py multiseed     [--seeds 12] # leading arms + baseline x seeds (phase-3 seed file)
  python examples/controller_lab_studies.py duration                   # leading arms + baseline x 20/60/120 s
  python examples/controller_lab_studies.py codesign                   # 2x2 drive x controller + contribution decomposition
  python examples/controller_lab_studies.py estimator                  # estimators x one fixed controller
  python examples/controller_lab_studies.py highwind                   # WIND-ONLY STRESS above 20 m/s, steady + gust seeds
  python examples/controller_lab_studies.py decomposition              # read-only: contribution decomposition from the cache
  python examples/controller_lab_studies.py aided                      # REALISTIC_AIDED_EKF + improved drive for every arm: grid, Vcrit, duration, decomposition
  python examples/controller_lab_studies.py arms                       # registry snapshot (executable / skipped) + reference_scenario.json
Options: --dry (run counts, nothing is run), --jobs, --out, --user-project, --requirement-deg, --duration, --speeds, --seeds, --leading,
         --durations, --controller, --design-margin, --gust-gain, --retry-errors.
Results: <out>/cache/<sha1>.json (shared by all studies, resumable) and <out>/<study>/<name>.csv|json|md.

CONSTANTS
  | name               | value                                   | status                                                                            |
  | reference scenario | REFERENCE below, reference_scenario.json | every value read from the Phase-3 user project / phase2 constants, see the file  |
  | REQUIREMENT        | 0.25 deg                                | USER value of the Phase-3 user flow (phase3_user_flow.REQUIREMENT, P.REQUIREMENT_DEG); the project file stores 2.0 as display value |
  | COARSE_V           | 10 15 20 25 30 35 41.2 m/s              | DESIGN §3 (41.2 = SAILOR 80 kt reference bound, advanced/wind.SEVERE_MAX_MPS)     |
  | BISECT_TOL         | 0.5 m/s                                 | DESIGN §3                                                                         |
  | GUST_SEEDS         | 1 2 3 (reference gust seed 1)           | SOFTWARE CHOICE (arbitrary fixed seeds; gust off by default)                      |
  | HIGH_SPEEDS        | 25 30 35 41.2 50 m/s                    | SOFTWARE CHOICE; 50 is in the SURVIVAL class (NOT_EVALUATED by the failure-class gate) |
  | DESIGN_MARGIN      | 1.25                                    | ASSUMED, as the candidate drive of phase2_studies                                 |
"""
from __future__ import annotations

import argparse
import copy
import csv
import io
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import phase2_studies as P  # noqa: E402
import phase3_studies as P3  # noqa: E402

ROOT = HERE.parent
OUT = ROOT / 'outputs' / 'master_completion' / 'studies'
REFERENCE_JSON = ROOT / 'outputs' / 'master_completion' / 'reference_scenario.json'
LABEL = P.LABEL_VALIDATION
DIAGNOSTIC = 'DIAGNOSTIC ONLY — NOT DEPLOYABLE'
BASELINE = 'HISTORICAL_PID'
IDEAL = 'IDEAL_UPPER_BOUND'
MET, NOT_MET, NOT_EVALUATED = 'MET', 'NOT_MET', 'NOT_EVALUATED'
REFERENCE_SEED = 42
REF_SPEEDS = (14., 15., 20.)
SCREEN_T = 20.
CONFIRM_T = (60., 120.)
COARSE_V = (10., 15., 20., 25., 30., 35., 41.2)
BISECT_TOL = 0.5
GUST_SEEDS = (1, 2, 3)
GUST_GAIN = 1.0
HIGH_SPEEDS = (25., 30., 35., 41.2, 50.)
MS_SPEEDS = (14., 15.)
DESIGN_MARGIN = 1.25
NORMAL_MAX = 20.
REFERENCE = dict(
    sea='MODERATE', hs_m=1.0, tp_s=7.0, wave_seed=REFERENCE_SEED, wind_from_deg=225., speeds_m_s=REF_SPEEDS,
    gust=dict(gain=0., seed=GUST_SEEDS[0], note='gust OFF in the controller comparison; a separate gust arm (--gust-gain, highwind) turns it on'),
    maneuver='STRAIGHT (no prescribed heading maneuver)', durations_s=dict(screening=SCREEN_T, confirmation=CONFIRM_T),
    requirement_deg=P.REQUIREMENT_DEG, estimator='HISTORICAL_CF', drive='USER', drive_text=P.DRIVE_TEXT['USER'])


# ============================================================================ arms (registry at run time)
REFERENCE_LEVEL = 'HISTORICAL BINDING'      # every comparison arm runs the USER project drive (no ADVANCED motor selection): historical binding
SKIPPED_AT_LEVEL = 'NOT DESIGNABLE AT THE REFERENCE LEVEL'


def level_refusal(name, level=REFERENCE_LEVEL):
    """Why family `name` refuses its design at `level` (the law module's own refusal text), else None. The level maps to the design-model
    form through controllers/model.FORM_OF_LEVEL; the level capability is the one the law modules state and enforce at design time:
    SUPER_TWISTING (nonlinear.STA_LEVEL_A_REASON) and ADRC (observers.ADRC_LEVEL_A_REASON) refuse form A (LEVELS A-QS and B only).
    The tau_e of the ADRC text is read from the fixture motor (the USER project drive of the reference scenario)."""
    from marine_sat_sim.advanced import motor_models as mm
    from marine_sat_sim.advanced.controllers import nonlinear, observers
    from marine_sat_sim.advanced.controllers.model import FORM_OF_LEVEL
    form = FORM_OF_LEVEL.get(level)
    if form != 'A':
        return None
    if name == 'SUPER_TWISTING':
        return f'{nonlinear.STA_LEVEL_A_REASON} (reference level {level}, design-model form {form})'
    if name == 'ADRC':
        fx = mm.fixture_motor_values()
        return f"{observers.ADRC_LEVEL_A_REASON.format(tau_e=fx['L']['value'] / fx['R']['value'])} (reference level {level}, design-model form {form})"
    return None


def select_arms(level=REFERENCE_LEVEL):
    """(arms, skipped). arms: [dict(name, law, est, diagnostic, kind)] = HISTORICAL_PID baseline, every EXECUTABLE deployable family of the
    registry (PASSTHROUGH_PID among them) that can be designed at the reference level, then IDEAL_UPPER_BOUND when executable (DIAGNOSTIC,
    partner of the failure class). skipped: [dict(name, state, reason)] for every other registered family, and for an executable family that
    refuses its design at the reference level (state SKIPPED_AT_LEVEL, the law's own reason): such an arm would only produce RUN ERROR rows."""
    from marine_sat_sim.advanced import controllers as C
    arms = [dict(name=BASELINE, law=None, est='HCF', diagnostic=False, kind='HISTORICAL')]
    ideal = None
    skipped = []
    for name, fam in list(C.FAMILIES.items()):
        refusal = level_refusal(name, level) if C.executable(name) else None
        if refusal:
            skipped.append(dict(name=name, state=SKIPPED_AT_LEVEL, reason=refusal))
        elif C.executable(name):
            arm = dict(name=name, law=name, est='GT' if name == IDEAL else 'HCF', diagnostic=bool(C.is_diagnostic(name)), kind='LAB')
            if name == IDEAL:
                ideal = arm
            else:
                arms.append(arm)
        else:
            skipped.append(dict(name=name, state=C.state(name), reason=fam.reason))
    if ideal is not None:
        arms.append(ideal)
    return arms, skipped


def deployable(arms):
    return [a for a in arms if not a['diagnostic'] and a['name'] != IDEAL]


def lab_arms(arms):
    return [a for a in deployable(arms) if a['kind'] == 'LAB']


# ============================================================================ descriptors
def wind_x(V, gain=0., gust_seed=GUST_SEEDS[0]):
    """AdvancedWindSpec fields of a run: needed above the project envelope (20 m/s) and for a gust arm; None = the project's steady wind."""
    if V <= NORMAL_MAX and not gain:
        return None
    return dict(speed_m_s=float(V) if V > NORMAL_MAX else None, gust_gain=float(gain), gust_seed=int(gust_seed))


BUDGET_FAMILIES = ('SMC', 'SUPER_TWISTING', 'LQR', 'LQI')     # the laws that read controllers/budget.disturbance_budget (nonlinear._Sliding, lq.LQR)
BUDGET_RULE = 'estimator-independent attitude-error bound (controllers/budget.py, RT6-09)'


def lab_desc(arm, V, T, req, seed=REFERENCE_SEED, gain=0., gust_seed=GUST_SEEDS[0], est=None, est_x=None, drive='USER', pick=None):
    """Descriptor of one run. Everything except x['arm'], x['law'] (and est for the ground-truth arm) is the same for every arm.
    x['budget'] is a CACHE-KEY TAG only (no run parameter): a budget law under GROUND_TRUTH_DIAGNOSTIC was designed with eps_att = 0 before
    RT6-09 (controllers/budget.py); the tag keeps such stale cache entries from being reused (HISTORICAL_CF rows keep their keys)."""
    x = dict(arm=arm['name'], law=arm['law'], req=float(req))
    if (est or arm['est']) == 'GT' and arm['law'] in BUDGET_FAMILIES:
        x['budget'] = BUDGET_RULE
    w = wind_x(V, gain, gust_seed)
    if w:
        x['wind'] = w
    if est_x:
        x['est'] = est_x
    if pick:
        x['pick'] = pick
    return P3.desc3(x=x, base='user', sea='USER', V=min(float(V), NORMAL_MAX), frm=REFERENCE['wind_from_deg'], man='STRAIGHT', T=float(T),
                    drive=drive, est=est or arm['est'], ctrl='HIST', seed=int(seed))


def eff_speed(d):
    w = (d.get('x') or {}).get('wind') or {}
    return float(w.get('speed_m_s') or d['V'])


def ideal_partner_desc(d):
    """The IDEAL_UPPER_BOUND run that shares everything with `d` except controller and estimator."""
    p = copy.deepcopy(d)
    p['est'] = 'GT'
    p['x'] = dict(p['x'], arm=IDEAL, law=IDEAL)
    return p


# ============================================================================ worker side
def _advanced_spec_lab(d):
    from marine_sat_sim.advanced.control import AxisControlSpec
    from marine_sat_sim.advanced.controllers.spec import LawSpec
    from marine_sat_sim.advanced.mode import AdvancedWindSpec, DriveSpec, GearSelection, MotorSelection
    adv = P3._advanced_spec3(d)
    x = d.get('x') or {}
    upd = {}
    for a in ('az', 'el'):
        change = {}
        if x.get('law'):
            change['controller'] = AxisControlSpec(kind='LAB', law=LawSpec(family=x['law']))
        pick = x.get('pick')
        if pick:
            ax = pick[a]
            bus = ax.get('bus')
            if not isinstance(bus, dict):           # a pick written before RT6-01 carried an ASSUMED supply as a USER input
                raise ValueError('improved-drive pick without a bus record (written before RT6-01): rerun the codesign study')
            change.update(motor=MotorSelection(record_id=ax['motor']), gear=GearSelection(record_id=pick['gearbox']),
                          drive=DriveSpec(library_bus=True) if bus.get('mode') == LIBRARY_BUS else DriveSpec())
        if change:
            upd[a] = getattr(adv, a).model_copy(update=change)
    if x.get('wind'):
        upd['wind'] = AdvancedWindSpec(**x['wind'])
    return adv.model_copy(update=upd) if upd else adv


def _record_lab(d, user, req):
    pick = (d.get('x') or {}).get('pick')
    if d['drive'] == 'IMPR':
        from marine_sat_sim.drive_design import apply as da
        return da.design_record(pick['az']['motor'], pick['el']['motor'], pick['gearbox'], pick['design_margin'], req,
                                source='CONTROLLER LAB co-design: sizing.rank, CONSERVATIVE criteria')
    return P._record(d, user, req)


def _split(result):
    dec = result.get('decomposition') or {}
    c, s = (dec.get('command') or {}), (dec.get('servo') or {})
    return dict(command_rms_deg=c.get('rms_deg'), servo_rms_deg=s.get('rms_deg'), command_share=c.get('share'), servo_share=s.get('share'),
                dominant_on_exceeding=dec.get('dominant'))


LAB_WARNING_FLAGS = ('NOT MET', 'NOT ENFORCEABLE', 'EXCEEDS', 'WIDENED')     # = gui/advanced.LAB_WARNING_FLAGS (law design warnings shown)
NOT_IN_CACHE = 'NOT EVALUATED (not in the cached record, run made before RT6-05)'
WARNING_SEP = ' || '                 # warnings contain '; ' themselves


def lab_run_metrics(rows, controller_lab):
    """Row-derived Lab quantities stored with the result (the rows are not cached): per LAB axis the chattering metric
    {a}_lab_du_reversals_per_s (mean / max over all rows, no threshold applied, as the GUI) and, for an MPC axis, mpc.run_label."""
    out = dict(chattering={}, mpc_label={})
    for a, axis in sorted(((controller_lab or {}).get('axes') or {}).items()):
        column = f'{a}_lab_du_reversals_per_s'
        if column in (axis.get('columns') or ()):
            values = [float(r[column]) for r in rows if isinstance(r.get(column), (int, float))]
            out['chattering'][a] = dict(mean=sum(values) / len(values), max=max(values), n=len(values)) if values else None
        if axis.get('family') == 'MPC':
            from marine_sat_sim.advanced.controllers import mpc
            out['mpc_label'][a] = mpc.run_label(rows, a) or 'MPC SOLVED ON EVERY TICK'
    return out


def law_warnings(res):
    """Law design warnings of every Lab axis from the STORED metadata.advanced.controller_lab.axes.<a>.outputs_record of a result (cached runs
    included): the warnings carrying a LAB_WARNING_FLAGS flag (MIN ZETA NOT MET, REACHING CONDITION NOT ENFORCEABLE, STA LIMIT CYCLE EXCEEDS
    REQUIREMENT, BOUNDARY LAYER WIDENED), the PID zeta label / min_zeta_met False, and an ADRC b0 robustness miss. ['AZ: …', …]."""
    out = []
    for a, axis in sorted((((res or {}).get('controller_lab') or {}).get('axes') or {}).items()):
        rec = axis.get('outputs_record') if isinstance(axis.get('outputs_record'), dict) else {}
        ws = [str(w) for w in (rec.get('warnings') or []) if any(flag in str(w) for flag in LAB_WARNING_FLAGS)]
        label = rec.get('zeta_label')
        if isinstance(label, str) and 'NOT MET' in label and not any(label in w or w in label for w in ws):
            ws.append(label)
        if rec.get('min_zeta_met') is False and not any('MIN ZETA NOT MET' in w for w in ws):
            zeta = rec.get('achieved_zeta')
            ws.append('MIN ZETA NOT MET' + (f': achieved zeta {zeta:.3f}' if isinstance(zeta, (int, float)) else ''))
        robust = rec.get('b0_robustness')
        if isinstance(robust, dict) and robust.get('met') is False:
            ws.append('B0 ROBUSTNESS NOT MET')
        out += [f'{a.upper()}: {w}' for w in ws]
    return out


def lab_run_text(res):
    """(chattering text, MPC label text) of a result; NOT_IN_CACHE for a Lab axis whose result predates lab_run_metrics."""
    axes = (((res or {}).get('controller_lab') or {}).get('axes') or {})
    if not axes:
        return None, None
    stored = (res or {}).get('lab_run')
    chat, mpc_ = [], []
    for a, axis in sorted(axes.items()):
        if f'{a}_lab_du_reversals_per_s' in (axis.get('columns') or ()):
            c = (stored or {}).get('chattering', {}).get(a) if stored else None
            chat.append(f'{a.upper()} ' + (f"mean {c['mean']:.3g} max {c['max']:.3g} reversals/s (no threshold)" if c else
                                           'NOT EVALUATED (no rows)' if stored else NOT_IN_CACHE))
        if axis.get('family') == 'MPC':
            m = (stored or {}).get('mpc_label', {}).get(a) if stored else None
            mpc_.append(f'{a.upper()} ' + (m or NOT_IN_CACHE))
    return '; '.join(chat) or None, '; '.join(mpc_) or None


def summarise_run(rows, p, meta, adv, d, req, key):
    """Row of one finished run: run_verdict.evaluate on the manifest of the run, the failure class, the sealed record (partner search)."""
    from marine_sat_sim.application import failure_class as fc
    from marine_sat_sim.application import run_manifest as rm
    from marine_sat_sim.application import run_verdict as rv
    from marine_sat_sim.drive_design.demand import SETTLE_S, demand
    from marine_sat_sim.drive_design.experiment import ratio_from_rows_detail
    display = dict(p.display or {})
    display[rm.REQUIREMENT_KEY] = float(req)
    display[rm.ADVANCED_KEY] = dict(mode='ADVANCED', spec=adv.model_dump(mode='json'))
    manifest = rm.build(p.model_copy(update=dict(display=display)))
    result = rv.evaluate(rows, manifest, dict(run_state=rv.COMPLETED))
    found = result.get('failure_class')
    if found is None and result['status'] == rv.NOT_MET:
        found = fc.classify(rows, float(req), SETTLE_S, manifest=manifest.to_dict(), decomposition=result.get('decomposition'),
                            ground_truth=rv._ground_truth_run(rows))
    info = dict(run_id=f'LAB-{P.key_of(d)}', run_state='COMPLETED', configuration=meta.get('configuration'), advanced=meta.get('advanced'),
                dt_s=p.dt_s, duration_s=p.duration_s)
    try:
        final = rm.finalize(manifest, info)
    except Exception:
        final = rm.finalize(manifest, dict(run_id=info['run_id'], run_state='COMPLETED'))
    record = rm.seal_result(dict(final, result=result))
    ratio = (ratio_from_rows_detail(rows) or {}).get('ratio') or 12.25
    dem = demand(rows, ratio)
    last = rows[-1]
    return dict(status=result['status'], requirement_deg=float(req), rms_deg=result.get('rms_deg'), p95_deg=result.get('p95_deg'),
                peak_deg=result.get('max_deg'), fraction_within=result.get('fraction_within'), primary_reason=result.get('primary_reason'),
                next_step=result.get('next_step'), failure_class=found, split=_split(result), manifest_id=manifest.manifest_id,
                wind_mean_speed_mps=last.get('wind_mean_speed_mps', last.get('wind_speed_mps')), record=record,
                drive_demand={a: dem[a] for a in ('az', 'el')}, saturation_fraction=dem['tracking']['saturation_fraction'],
                controller_lab=(meta.get('advanced') or {}).get('controller_lab'), estimator_label=(meta.get('advanced') or {}).get('estimator_label'),
                controller_label=(meta.get('advanced') or {}).get('controller_label'),
                lab_run=lab_run_metrics(rows, (meta.get('advanced') or {}).get('controller_lab')))


def execute_lab(job):
    """Worker entry: one descriptor -> (key, result). Exceptions are labelled, never guessed."""
    d, user, req = job['d'], job['user'], job['req']
    t0 = time.time()
    try:
        if ((d.get('x') or {}).get('est') or {}).get('k') == 'REAL':
            import estimator_study  # noqa: F401  (patches phase3_studies.estimator_from_x for REALISTIC_AIDED_EKF in this process)
        from marine_sat_sim.drive_design import experiment as ex
        spec = P._spec(d, user)
        record = _record_lab(d, user, req)
        adv = _advanced_spec_lab(d)
        check_pick_bus(d, adv)
        rows, p, meta = ex.run_spec_advanced(spec, record, adv)
        wall_run = time.time() - t0
        res = summarise_run(rows, p, meta, adv, d, req, P.key_of(d))
        res.update(ok=True, descriptor=d, path='drive_design.experiment.run_spec_advanced', wall_s=time.time() - t0, wall_run_s=wall_run,
                   platform=P.platform.platform(), python=P.platform.python_version())
        return P.key_of(d), res
    except Exception as e:
        import traceback
        return P.key_of(d), dict(ok=False, descriptor=d, error=f'{type(e).__name__}: {e}', traceback=traceback.format_exc()[-3000:], wall_s=time.time() - t0)


class RunnerLab(P3.Runner3):
    """Runner3 with the lab worker (same sha1 cache, spawn pool, resume)."""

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
                for i, (k, res) in enumerate(pool.imap_unordered(execute_lab, jobs), 1):
                    self._store(k, res, i, len(jobs), t0)
        else:
            for i, j in enumerate(jobs, 1):
                k, res = execute_lab(j)
                self._store(k, res, i, len(jobs), t0)


# ============================================================================ rows
def status_of(res):
    return res.get('status', NOT_EVALUATED) if res and res.get('ok') else NOT_EVALUATED


def resolve_class(res, partner):
    """The failure class of a result; SERVO ERROR - CAUSE NOT SEPARATED is resolved when an IDEAL_UPPER_BOUND partner record exists."""
    found = res.get('failure_class') if res else None
    if found and partner and partner.get('ok') and partner.get('record') and res.get('record'):
        from marine_sat_sim.application import failure_class as fc
        found = fc.with_partner(found, res['record'], [partner['record']])
    return found


def row_of(d, res, partner=None):
    """Flat row of one run (CSV / MD): arm, V, seed, duration, status, errors, class + evidence, servo/command split, manifest id."""
    from marine_sat_sim.advanced import wind as W
    x = d.get('x') or {}
    w = x.get('wind') or {}
    V = eff_speed(d)
    diag = x.get('arm') == IDEAL or d['est'] == 'GT'
    row = dict(arm=x.get('arm'), V=V, seed=d.get('seed'), duration_s=d['T'], drive=d['drive'], estimator=d['est'], gust_gain=w.get('gust_gain', 0.),
               gust_seed=w.get('gust_seed') if w.get('gust_gain') else None, wind_class=W.validity_class(V),
               stress=W.STRESS_LABEL if V > NORMAL_MAX else None, label=DIAGNOSTIC if diag else None, status=status_of(res))
    row.update(design_warnings=None, chattering=None, mpc_label=None)
    if res is None:
        return dict(row, failure_class='NOT RUN', failure_evidence=None, next_step=None, rms_deg=None, peak_deg=None, fraction_within=None,
                    command_rms_deg=None, servo_rms_deg=None, manifest_id=None)
    if not res.get('ok'):
        return dict(row, failure_class='RUN ERROR', failure_evidence=res.get('error'), next_step=None, rms_deg=None, peak_deg=None, fraction_within=None,
                    command_rms_deg=None, servo_rms_deg=None, manifest_id=None)
    chattering, mpc_label = lab_run_text(res)
    row.update(design_warnings=WARNING_SEP.join(law_warnings(res)) or None, chattering=chattering, mpc_label=mpc_label)
    found = resolve_class(res, partner)
    split = res.get('split') or {}
    evidence = None
    if found:
        evidence = found.get('reason') or (found.get('evidence') or [{}])[0].get('column')
    elif row['status'] == NOT_EVALUATED:
        evidence = res.get('primary_reason')
    return dict(row, rms_deg=res.get('rms_deg'), peak_deg=res.get('peak_deg'), fraction_within=res.get('fraction_within'),
                failure_class=found.get('name') if found else None, failure_evidence=evidence, next_step=(found or {}).get('next_step') or res.get('next_step'),
                command_rms_deg=split.get('command_rms_deg'), servo_rms_deg=split.get('servo_rms_deg'), manifest_id=res.get('manifest_id'))


def collect(R, items):
    """items: [d] -> rows (cache read; the partner of a servo loss is the IDEAL_UPPER_BOUND run of the cache, when it exists)."""
    rows = []
    for d in items:
        res = R.get(d)
        partner = R.get(ideal_partner_desc(d)) if res and (res.get('failure_class') or {}).get('name', '').startswith('SERVO') else None
        rows.append(row_of(d, res, partner))
    return rows


# ============================================================================ ranking and statistics (pure)
def rank_arms(rows, diagnostic=(IDEAL,)):
    """Controller ranking: most MET rows first, then the lowest mean window RMS. DIAGNOSTIC arms (IDEAL_UPPER_BOUND) and any row with a
    ground-truth estimator are kept OUT of the ranking and named in `excluded`; an arm with a NOT_EVALUATED row is `unrankable`."""
    by = {}
    for r in rows:
        by.setdefault(r['arm'], []).append(r)
    ranked, excluded, unrankable = [], [], []
    for arm, rs in by.items():
        if arm in diagnostic or any(r.get('label') for r in rs):
            excluded.append(arm)
        elif any(r['status'] == NOT_EVALUATED or r.get('rms_deg') is None for r in rs):
            unrankable.append(arm)
        else:
            ranked.append(dict(arm=arm, n=len(rs), n_met=sum(r['status'] == MET for r in rs), mean_rms_deg=sum(r['rms_deg'] for r in rs) / len(rs)))
    ranked.sort(key=lambda e: (-e['n_met'], e['mean_rms_deg'], e['arm']))
    return dict(ranking=ranked, excluded=sorted(excluded), unrankable=sorted(unrankable))


def leading_arms(R, a, k, dry=False):
    """Names of the k best deployable Lab arms of the reference study (rank_arms) + the HISTORICAL baseline. Without reference results in a
    --dry count the registry order stands in (provisional)."""
    labs = lab_arms(a.arm_list)
    items = [lab_desc(arm, V, a.duration, a.requirement_deg) for arm in deployable(a.arm_list) for V in a.speeds]
    if dry and any(R.get(d) is None for d in items):
        return [x['name'] for x in labs[:k]] + [BASELINE], True
    R.ensure(items)
    ranked = rank_arms(collect(R, items))['ranking']
    names = [e['arm'] for e in ranked if e['arm'] != BASELINE and e['arm'] in {x['name'] for x in labs}][:k]
    return names + [BASELINE], False


EVALUATED = (MET, NOT_MET)
VCRIT_RULE = 'MET -> NOT_MET of adjacent evaluated speeds; NOT_EVALUATED / RUN ERROR neither closes nor is bisected (DESIGN §3, RT6-02)'


def _speeds(vs):
    return ', '.join(f'{v:g}' for v in vs)


def first_transition(known):
    """First MET -> NOT_MET pair of adjacent EVALUATED speeds (DESIGN §3). A NOT_EVALUATED speed (numerical / model-validity gate, RUN ERROR,
    run never made) is no tracking verdict: it neither opens nor closes a bracket."""
    vs = sorted(v for v in known if known[v] in EVALUATED)
    for lo, hi in zip(vs, vs[1:]):
        if known[lo] == MET and known[hi] == NOT_MET:
            return lo, hi
    return None


def unevaluated_inside(known, tr):
    """NOT_EVALUATED speeds strictly inside the bracket `tr` (they make it undecidable at the bisection tolerance)."""
    return [v for v in sorted(known) if known[v] not in EVALUATED and tr[0] < v < tr[1]] if tr else []


def bisectable(known, tr, tol=BISECT_TOL):
    """A bracket is bisected only while it is wider than `tol` and holds no NOT_EVALUATED speed: a NOT_EVALUATED midpoint stops it."""
    return bool(tr) and tr[1] - tr[0] > tol + 1e-9 and not unevaluated_inside(known, tr)


def vcrit_summary(known, tol=BISECT_TOL):
    """Vcrit of one (arm, seed) from {V: status}: the MET side of the first MET -> NOT_MET interval of evaluated speeds (VCRIT_RULE);
    vcrit_valid False (vcrit_mps None) when the bracket holds a NOT_EVALUATED speed. NON-MONOTONE + lowest NOT_MET V. An (arm, seed) without
    any MET / NOT_MET run reads NOT EVALUATED (never BELOW GRID)."""
    vs = sorted(known)
    met = [v for v in vs if known[v] == MET]
    failing = [v for v in vs if known[v] == NOT_MET]
    unevaluated = [v for v in vs if known[v] not in EVALUATED]
    tr = first_transition(known)
    lowest = failing[0] if failing else None
    non_mono = lowest is not None and any(v > lowest for v in met)
    out = dict(vcrit_mps=None, vcrit_valid=False, bracket=None, state=None, non_monotone=bool(non_mono), lowest_failing_V=lowest,
               not_evaluated_V=unevaluated, statuses={f'{v:g}': known[v] for v in vs}, rule=VCRIT_RULE)
    if not met and not failing:
        out.update(state=f'NOT EVALUATED (no MET / NOT_MET run at {_speeds(vs)} m/s)' if vs else 'NOT EVALUATED (no run)')
    elif tr:
        inside = unevaluated_inside(known, tr)
        out.update(bracket=list(tr))
        if inside:
            out.update(state=f'NOT DETERMINED — NOT_EVALUATED inside the bracket at {_speeds(inside)} m/s (not bisected; MET at {tr[0]:g}, NOT_MET at {tr[1]:g})')
        else:
            out.update(vcrit_mps=tr[0], vcrit_valid=True, state='BRACKETED' if tr[1] - tr[0] <= tol + 1e-9 else 'OPEN')
    elif not failing:
        above = [v for v in unevaluated if v > met[-1]]
        out.update(state=f'ABOVE GRID (MET up to {met[-1]:g} m/s)' if not above else
                   f'NOT DETERMINED above {met[-1]:g} m/s (MET up to it; NOT_EVALUATED at {_speeds(above)} m/s)')
    elif not met:
        below = [v for v in unevaluated if v < failing[0]]
        out.update(state=f'BELOW GRID (NOT MET from {failing[0]:g} m/s)' if not below else
                   f'NOT DETERMINED below {failing[0]:g} m/s (NOT_MET from it; NOT_EVALUATED at {_speeds(below)} m/s)')
    else:
        out.update(state='NO MET -> NOT MET INTERVAL (NON-MONOTONE)')
    return out


def vcrit_search(R, combos, mk, coarse=COARSE_V, tol=BISECT_TOL):
    """Coarse sweep for every (arm, seed), then bisection generation by generation through R.ensure(). Returns {combo: {V: status}}."""
    known = {c: {} for c in combos}

    def run(pairs):
        R.ensure([mk(c, V) for c, V in pairs])
        for c, V in pairs:
            known[c][V] = status_of(R.get(mk(c, V)))
    run([(c, V) for c in combos for V in coarse])
    while True:
        pairs = []
        for c in combos:
            tr = first_transition(known[c])
            if bisectable(known[c], tr, tol):
                mid = round((tr[0] + tr[1]) / 2, 3)
                if mid not in known[c]:
                    pairs.append((c, mid))
        if not pairs:
            return known
        run(pairs)


def contribution_shares(c):
    """c = dict(base, ctrl, drive, both, ideal, gt): window RMS pointing error (deg) of the cells at one V. Definitions in CONTRIBUTION_TEXT."""
    b = c.get('base')
    out = dict(cells=dict(c))
    need = lambda *k: all(c.get(x) is not None for x in k)
    if b is None:
        return dict(out, note='no baseline cell')
    d_ctrl = b - c['ctrl'] if need('ctrl') else None
    d_hw = b - c['drive'] if need('drive') else None
    d_est = b - c['gt'] if need('gt') else None
    d_both = b - c['both'] if need('both') else None
    inter = d_both - d_ctrl - d_hw if None not in (d_both, d_ctrl, d_hw) else None
    out.update(delta_controller=d_ctrl, delta_hardware=d_hw, delta_estimator=d_est, delta_both=d_both, interaction=inter,
               headroom_to_ideal=b - c['ideal'] if need('ideal') else None, gap_after_both_to_ideal=c['both'] - c['ideal'] if need('both', 'ideal') else None)
    parts = (d_ctrl, d_hw, d_est, inter)
    total = sum(parts) if None not in parts else None
    out['sum_of_contributions'] = total
    out['shares'] = (dict(controller=d_ctrl / total, hardware=d_hw / total, estimator=d_est / total, interaction=inter / total)
                     if total is not None and total > 0 else None)
    return out


CONTRIBUTION_TEXT = (
    'CONTRIBUTION DECOMPOSITION (window RMS pointing error e, deg, same scenario, V, seed and duration in every cell). Cells: base = baseline controller '
    '(HISTORICAL_PID) + baseline drive + real estimator (HISTORICAL_CF); ctrl = best controller, baseline drive; drive = improved drive, baseline controller; '
    'both = best controller + improved drive; ideal = IDEAL_UPPER_BOUND on the baseline drive (DIAGNOSTIC ONLY - NOT DEPLOYABLE, full-information bound for '
    'that inverse-dynamics law, not a proof of optimality); gt = baseline controller + baseline drive + GROUND_TRUTH_DIAGNOSTIC estimator (DIAGNOSTIC). '
    'Contributions (positive = error removed): controller = e(base) - e(ctrl); hardware = e(base) - e(drive); estimator = e(base) - e(gt); '
    'interaction (controller x hardware) = [e(base) - e(both)] - controller - hardware (positive: super-additive). Shares = each contribution divided by '
    'the sum controller + hardware + estimator + interaction, reported only when that sum is positive; they are signed shares of one chosen path from the '
    'baseline cell (no Shapley averaging, no estimator x controller or estimator x hardware interaction is measured). headroom to ideal = e(base) - e(ideal); '
    'gap after both = e(both) - e(ideal). A missing cell leaves its entries empty.')


def pick_cells(rows_by_cell):
    return {k: (r.get('rms_deg') if r else None) for k, r in rows_by_cell.items()}


# ============================================================================ outputs
def csv_text(rows, cols=None):
    cols = cols or list(dict.fromkeys(k for r in rows for k in r))
    buf = io.StringIO()
    wr = csv.writer(buf, lineterminator='\n')
    wr.writerow(cols)
    for r in rows:
        wr.writerow(['' if r.get(c) is None else r.get(c) for c in cols])
    return buf.getvalue()


def f(v, nd=3):
    return '—' if v is None else (format(v, f'.{nd}f') if isinstance(v, float) else str(v))


RUN_COLS = ['arm', 'V', 'seed', 'duration_s', 'status', 'rms_deg', 'peak_deg', 'fraction_within', 'failure_class', 'failure_evidence', 'command_rms_deg',
            'servo_rms_deg', 'manifest_id', 'drive', 'estimator', 'gust_gain', 'wind_class', 'stress', 'label', 'design_warnings', 'chattering', 'mpc_label']


def law_design_cell(r):
    """Short md cell of the law design columns: the distinct warning names (full text in the CSV / JSON), chattering, MPC label."""
    names = []
    for w in (r.get('design_warnings') or '').split(WARNING_SEP):
        head = w.split(': ', 2)[1] if w.count(': ') >= 1 else w
        head = head.split(':')[0].strip()
        if head and head not in names:
            names.append(head)
    parts = [', '.join(names)] if names else []
    if r.get('chattering'):
        parts.append('chattering ' + r['chattering'])
    if r.get('mpc_label'):
        parts.append(r['mpc_label'])
    return ' · '.join(parts).replace('|', '/') or '—'


def run_table(rows):
    head = ('| arm | V m/s | seed | T s | status | RMS ° | peak ° | within req | class | evidence | servo / command RMS ° | law design (warnings · chattering · MPC) '
            '| manifest |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|\n')
    body = ''.join(
        f"| {r['arm']}{' (' + DIAGNOSTIC + ')' if r.get('label') else ''} | {r['V']:g}{' ' + r['stress'] if r.get('stress') else ''} | {r['seed']} | {r['duration_s']:g} | {r['status']} | "
        f"{f(r['rms_deg'])} | {f(r['peak_deg'])} | {f(r['fraction_within'], 3)} | {r['failure_class'] or '—'} | {(r['failure_evidence'] or '—').replace('|', '/')[:140]} | "
        f"{f(r['servo_rms_deg'])} / {f(r['command_rms_deg'])} | {law_design_cell(r)} | {(r['manifest_id'] or '—')[:12]} |\n" for r in rows)
    return head + body


def header_md(title, a, extra=''):
    skipped = ', '.join(f"{s['name']} ({s['state']})" for s in a.skipped) or 'none'
    return (f'# {title}\n\n{LABEL}. Reference scenario: MODERATE Hs {REFERENCE["hs_m"]:g} m, Tp {REFERENCE["tp_s"]:g} s, wind FROM {REFERENCE["wind_from_deg"]:g}°, '
            f'straight, wave seed {REFERENCE_SEED} unless stated, estimator HISTORICAL_CF, drive = baseline (USER project, fixture motor), requirement '
            f'{a.requirement_deg:g}°, verdict = application/run_verdict.evaluate (MET / NOT_MET / NOT_EVALUATED), class = application/failure_class. '
            f'Arms (registry at run time): {", ".join(x["name"] for x in a.arm_list)}. Skipped: {skipped}. {extra}\n\n')


def emit(a, study, name, rows, payload, md, cols=None):
    out = Path(a.out) / study
    P3.atomic_write(out / f'{name}.csv', csv_text(rows, cols))
    P3.write3(out, name, dict(label=LABEL, requirement_deg=a.requirement_deg, arms=[x['name'] for x in a.arm_list],
                              skipped=a.skipped, **payload), md)


# ============================================================================ plans (descriptors only)
def plan_reference(a, R=None):
    out = [lab_desc(arm, V, a.duration, a.requirement_deg) for arm in a.arm_list for V in a.speeds]
    if a.gust_gain:
        out += [lab_desc(arm, V, a.duration, a.requirement_deg, gain=a.gust_gain) for arm in a.arm_list for V in a.speeds]
    return out


def seeds_n(out, n):
    """The first n wave seeds of <out>/seeds.json. The file holds P3.N_SEEDS seeds; when absent it starts as a copy of the Phase-3 draw (same wave
    seeds as the Phase-3 studies, comparable), else it is drawn once (phase3_studies.get_seeds)."""
    f = Path(out) / 'seeds.json'
    if not f.exists() and (P3.OUT / 'seeds.json').exists():
        P3.atomic_write(f, (P3.OUT / 'seeds.json').read_text(encoding='utf-8'))
    return P3.get_seeds(out, max(n, P3.N_SEEDS))[:n]


def vcrit_seeds(a):
    return [REFERENCE_SEED] if a.vcrit_seeds <= 1 else seeds_n(a.out, a.vcrit_seeds)


def plan_vcrit(a, R=None):
    return [lab_desc(arm, V, a.duration, a.requirement_deg, seed=s) for arm in a.arm_list for s in vcrit_seeds(a) for V in COARSE_V]


def _arm_by_name(a, names):
    by = {x['name']: x for x in a.arm_list}
    return [by[n] for n in names if n in by]


def plan_multiseed(a, R, dry=False):
    names, _ = leading_arms(R, a, a.leading, dry)
    seeds = seeds_n(a.out, a.seeds)
    return [lab_desc(arm, V, a.duration, a.requirement_deg, seed=s) for arm in _arm_by_name(a, names) for V in MS_SPEEDS for s in seeds]


def plan_duration(a, R, dry=False):
    names, _ = leading_arms(R, a, a.leading, dry)
    return [lab_desc(arm, V, T, a.requirement_deg) for arm in _arm_by_name(a, names) for V in a.speeds for T in a.durations]


def estimator_cases():
    """(key, label, est, x_est): the estimators of phase3_studies.CMP_EST plus the ground-truth diagnostic."""
    out = [(k, v[0], v[1]['est'], (v[2] or {}).get('est')) for k, v in P3.CMP_EST.items()]
    return out + [('GT', f'GROUND_TRUTH_DIAGNOSTIC — {P.GT_LABEL}', 'GT', None)]


def plan_estimator(a, R=None):
    arm = _arm_by_name(a, [a.controller])
    if not arm:
        raise SystemExit(f'--controller {a.controller!r} is not an executable arm: {[x["name"] for x in a.arm_list]}')
    return [lab_desc(arm[0], V, a.duration, a.requirement_deg, est=e, est_x=xe) for _, _, e, xe in estimator_cases() for V in a.speeds]


def plan_highwind(a, R, dry=False):
    names, _ = leading_arms(R, a, a.leading, dry)
    from marine_sat_sim.advanced import wind as W
    out = []
    for arm in _arm_by_name(a, names):
        for V in HIGH_SPEEDS:
            if W.validity_class(V) == W.CLASS_OUTSIDE:
                continue
            out.append(lab_desc(arm, V, a.duration, a.requirement_deg))
            out += [lab_desc(arm, V, a.duration, a.requirement_deg, gain=GUST_GAIN, gust_seed=g) for g in GUST_SEEDS]
    return out


def best_controller(R, a, dry=False):
    names, prov = leading_arms(R, a, 1, dry)
    labs = [n for n in names if n != BASELINE]
    return (labs[0] if labs else None), prov


LIBRARY_BUS = 'LIBRARY_ASSUMED'      # pick bus mode: DriveSpec(library_bus=True), the ranked library bus (ASSUMED), recorded ASSUMED
RECORD_BUS = 'RECORD'                # pick bus mode: the ADVANCED adapter's own bus of the record (maxon nominal voltage, ASSUMED) = the ranked bus


def bus_of(motor_spec):
    """The `bus` entry of a pick axis: the DC(-equivalent) bus the ranking used (drive_design.products MotorSpec.V_bus, single truth
    products.pmsm_equivalent_bus for a PMSM) and how the run receives the same value. Part of the descriptor, so the cache key carries it."""
    from marine_sat_sim.advanced import motor_models as mm
    record_bus = mm.adapt(motor_spec.id).v('V_bus')
    return dict(V_bus=float(motor_spec.V_bus), provenance=motor_spec.capability['fields']['V_bus']['provenance'],
                mode=LIBRARY_BUS if record_bus is None else RECORD_BUS)


def check_pick_bus(d, adv):
    """RT6-01 guard: the bus the run resolves equals the bus the drive was ranked with (and is never recorded USER for an assumed supply)."""
    import math
    from marine_sat_sim.advanced.mode import _resolve_motor
    pick = (d.get('x') or {}).get('pick')
    if not pick:
        return
    for a in ('az', 'el'):
        s = getattr(adv, a)
        model, _ = _resolve_motor(s.motor, s.drive)
        ran, ranked = model.values['V_bus'], pick[a]['bus']
        if not math.isclose(float(ran['value']), float(ranked['V_bus']), rel_tol=1e-12, abs_tol=0.):
            raise ValueError(f"{a}: executed bus {ran['value']!r} V differs from the ranked bus {ranked['V_bus']!r} V (RT6-01)")
        if str(ran.get('status', '')).startswith('USER') or ran.get('status') == 'DERIVED':
            raise ValueError(f"{a}: an ASSUMED library bus resolved as {ran.get('status')} (RT6-01)")


def pick_drive(R, a):
    """Improved drive = the best EXECUTABLE pair of the drive-design ranking (sizing.rank, CONSERVATIVE) for the envelope of the baseline reference
    runs. Returns the pick dict (descriptor field) and the ranking rows; None when the library has no executable PASS / MARGINAL set.
    The bus each axis was ranked with (bus_of) is the bus the run resolves (check_pick_bus): ASSUMED, never a USER input."""
    from marine_sat_sim.drive_design import sizing
    from marine_sat_sim.drive_design.demand import envelope
    from marine_sat_sim.drive_design.products import DIRECT_DRIVE, library_candidates
    base = next(x for x in a.arm_list if x['name'] == BASELINE)
    descs = [lab_desc(base, V, a.duration, a.requirement_deg) for V in a.speeds]
    R.ensure(descs)
    demands = [R.get(d)['drive_demand'] for d in descs if R.get(d) and R.get(d).get('ok')]
    if not demands:
        raise SystemExit('no baseline reference run with a drive demand: the improved drive cannot be ranked')
    motors, gearboxes = library_candidates()
    ranking = sizing.rank(motors, gearboxes, envelope(demands), a.design_margin, criteria='CONSERVATIVE')
    best = sizing.per_axis_best(ranking)
    if best['az'] is None or best['el'] is None:
        return None, ranking
    if best['az']['gearbox'] != best['el']['gearbox'] or best['az']['gearbox'] == DIRECT_DRIVE.id:
        return None, ranking
    specs = {m.id: m for m in motors}
    ax = {}
    for k in ('az', 'el'):
        ax[k] = dict(motor=best[k]['motor'], result=best[k]['result'], torque_margin=best[k].get('torque_margin'), bus=bus_of(specs[best[k]['motor']]))
    return dict(az=ax['az'], el=ax['el'], gearbox=best['az']['gearbox'], design_margin=float(a.design_margin), criteria='CONSERVATIVE',
                source='drive_design.sizing.rank + per_axis_best, envelope of the baseline reference runs (no value invented)'), ranking


CELLS = ('base', 'ctrl', 'drive', 'both', 'ideal', 'gt')


def codesign_cells(a, best, pick):
    """{cell: (arm, drive, est, pick)} of the 2x2 + diagnostics; best = name of the best Lab controller."""
    arms = {x['name']: x for x in a.arm_list}
    cells = dict(base=(arms[BASELINE], 'USER', None, None), ctrl=(arms[best], 'USER', None, None) if best else None,
                 drive=(arms[BASELINE], 'IMPR', None, pick), both=(arms[best], 'IMPR', None, pick) if best else None,
                 gt=(arms[BASELINE], 'USER', 'GT', None))
    if IDEAL in arms:
        cells['ideal'] = (arms[IDEAL], 'USER', None, None)
    return {k: v for k, v in cells.items() if v is not None and (v[1] != 'IMPR' or pick)}


def plan_codesign(a, R, dry=False):
    best, _ = best_controller(R, a, dry)
    pick = None
    if dry:
        pick = dict(pending=True, az=dict(motor='?'), el=dict(motor='?'), gearbox='?', design_margin=a.design_margin)
    else:
        pick, _ = pick_drive(R, a)
    seeds = [REFERENCE_SEED] if a.codesign_seeds <= 1 else seeds_n(a.out, a.codesign_seeds)
    return [lab_desc(arm, V, a.duration, a.requirement_deg, seed=s, est=est, drive=drive, pick=pk)
            for arm, drive, est, pk in codesign_cells(a, best, pick).values() for V in a.speeds for s in seeds]


# ============================================================================ aided study (REALISTIC_AIDED_EKF + improved drive, held identical for every arm)
AIDED_EST = 'REALISTIC_AIDED_EKF'
AIDED_STAGE1_V = (10., 15., 20., 25.)       # coarse speeds first; the rest of COARSE_V only for a combo still MET with no MET -> NOT_MET interval yet
AIDED_TEXT = ('estimator = REALISTIC_AIDED_EKF (advanced/realistic_aid.py, realistic sensor aid, no truth; default MID sensor level = the ASSUMED defaults of the '
              'estimator study, aid noise seed = wave seed); drive = the co-design improved drive (sizing.rank CONSERVATIVE pick of the codesign study, DC-equivalent bus '
              'ASSUMED), identical for every arm; the controller is the only thing that changes. IDEAL_UPPER_BOUND runs only as the DIAGNOSTIC partner with its required '
              'GROUND_TRUTH estimator on the same drive and is excluded from every ranking.')


def aided_est_x(seed=REFERENCE_SEED):
    """x['est'] of the REALISTIC_AIDED_EKF run (estimator_study.real_x of the default RealisticAidSpec, aid seed = wave seed)."""
    import estimator_study as ES
    from marine_sat_sim.advanced import realistic_aid as RA
    return ES.real_x(RA.RealisticAidSpec(seed=int(seed)))


def aided_desc(arm, V, T, req, pick, seed=REFERENCE_SEED):
    """Aided arm descriptor: improved drive + REALISTIC_AIDED_EKF (IDEAL_UPPER_BOUND: improved drive + its GROUND_TRUTH estimator, DIAGNOSTIC)."""
    if arm['name'] == IDEAL:
        return lab_desc(arm, V, T, req, seed=seed, drive='IMPR', pick=pick)
    return lab_desc(arm, V, T, req, seed=seed, est_x=aided_est_x(seed), drive='IMPR', pick=pick)


def aided_partner_desc(d):
    """IDEAL_UPPER_BOUND run sharing drive, pick, wind, seed and duration with `d` (its aided estimator is replaced by ground truth)."""
    p = copy.deepcopy(d)
    p['est'] = 'GT'
    p['x'] = {k: v for k, v in dict(p['x'], arm=IDEAL, law=IDEAL).items() if k != 'est'}
    return p


def aided_cells(a, best, pick):
    """{cell: (arm, drive, aided estimator?, pick)} of the extended decomposition."""
    arms = {x['name']: x for x in a.arm_list}
    cells = dict(base=(arms[BASELINE], 'USER', False, None), est=(arms[BASELINE], 'USER', True, None))
    if best:
        cells['est_ctrl'] = (arms[best], 'USER', True, None)
    if pick:
        cells['est_drive'] = (arms[BASELINE], 'IMPR', True, pick)
        if best:
            cells['est_both'] = (arms[best], 'IMPR', True, pick)
    return cells


def aided_cell_desc(cell, V, T, req, seed=REFERENCE_SEED):
    arm, drive, aided, pk = cell
    return lab_desc(arm, V, T, req, seed=seed, est_x=aided_est_x(seed) if aided else None, drive=drive, pick=pk)


def aided_vcrit_known(R, a, pick, arms):
    """Vcrit search per arm (seed 42): stage 1 coarse AIDED_STAGE1_V + bisection, then the rest of COARSE_V (up to the SAILOR 41.2 reference) for the
    combos still MET with no MET -> NOT_MET interval; bisection to BISECT_TOL (vcrit_search, same logic as the vcrit study)."""
    by = {x['name']: x for x in arms}
    combos = [(x['name'], REFERENCE_SEED) for x in arms]

    def mk(c, V):
        return aided_desc(by[c[0]], V, a.duration, a.requirement_deg, pick, seed=c[1])
    known = vcrit_search(R, combos, mk, coarse=AIDED_STAGE1_V)
    more = [c for c in combos if first_transition(known[c]) is None and MET in known[c].values()]
    if more:
        known.update(vcrit_search(R, more, mk, coarse=COARSE_V))
    return known, mk


def aided_score(summary):
    """Sort score of a vcrit_summary: valid Vcrit; ABOVE GRID = highest MET speed (+0.01); BELOW GRID = 0; undetermined = -1."""
    if summary['vcrit_valid']:
        return summary['vcrit_mps']
    met = [float(v) for v, s in summary['statuses'].items() if s == MET]
    if str(summary['state']).startswith('ABOVE GRID') and met:
        return max(met) + .01
    return 0. if str(summary['state']).startswith('BELOW GRID') else -1.


def aided_best(summ, rows, a, k=3):
    """The k best deployable LAB arms by Vcrit (aided), ties by mean reference RMS, then name."""
    labs = {x['name'] for x in lab_arms(a.arm_list)}
    mean = {}
    for r in rows:
        if r['rms_deg'] is not None and r['duration_s'] == a.duration and r['V'] in a.speeds:
            mean.setdefault(r['arm'], []).append(r['rms_deg'])

    def key(s):
        m = mean.get(s['arm'])
        return (-aided_score(s), sum(m) / len(m) if m else float('inf'), s['arm'])
    return [s['arm'] for s in sorted((s for s in summ if s['arm'] in labs), key=key)[:k]]


def plan_aided(a, R, dry=False, pick=None):
    """Descriptors of the aided study: reference grid, stage-1 Vcrit grid, duration grid and decomposition cells (best arms provisional in a dry count)."""
    if pick is None:
        pick = dict(pending=True, az=dict(motor='?'), el=dict(motor='?'), gearbox='?', design_margin=a.design_margin) if dry else pick_drive(R, a)[0]
    names = [x['name'] for x in lab_arms(a.arm_list)][:3]
    best = names[0] if names else None
    arms = {x['name']: x for x in a.arm_list}
    out = [aided_desc(x, V, a.duration, a.requirement_deg, pick) for x in a.arm_list for V in a.speeds]
    out += [aided_desc(x, V, a.duration, a.requirement_deg, pick) for x in a.arm_list for V in AIDED_STAGE1_V]
    out += [aided_desc(arms[n], V, T, a.requirement_deg, pick) for n in names + [BASELINE] for V in a.speeds for T in a.durations]
    out += [aided_cell_desc(c, V, a.duration, a.requirement_deg) for c in aided_cells(a, best, pick).values() for V in a.speeds]
    return list({P.key_of(d): d for d in out}.values())


def collect_aided(R, items):
    """collect() for aided descriptors: the diagnostic partner is the IDEAL run on the same drive (aided_partner_desc); the estimator column names REALISTIC_AIDED_EKF."""
    rows = []
    for d in items:
        res = R.get(d)
        partner = R.get(aided_partner_desc(d)) if res and (res.get('failure_class') or {}).get('name', '').startswith('SERVO') else None
        row = row_of(d, res, partner)
        if ((d.get('x') or {}).get('est') or {}).get('k') == 'REAL':
            row['estimator'] = AIDED_EST
        rows.append(row)
    return rows


def aided_decomposition(R, a, best, pick):
    """Extended decomposition at each speed: base -> aided estimator -> + best controller / + improved drive / both (window RMS, seed 42, same T)."""
    cells = aided_cells(a, best, pick)
    out = []
    for V in a.speeds:
        rms, status = {}, {}
        for k in ('base', 'est', 'est_ctrl', 'est_drive', 'est_both'):
            row = None
            if k in cells:
                d = aided_cell_desc(cells[k], V, a.duration, a.requirement_deg)
                row = row_of(d, R.get(d))
            rms[k], status[k] = (row or {}).get('rms_deg'), (row or {}).get('status')
        d_est = rms['base'] - rms['est'] if None not in (rms['base'], rms['est']) else None
        d_ctrl = rms['est'] - rms['est_ctrl'] if None not in (rms['est'], rms['est_ctrl']) else None
        d_hw = rms['est'] - rms['est_drive'] if None not in (rms['est'], rms['est_drive']) else None
        d_both = rms['est'] - rms['est_both'] if None not in (rms['est'], rms['est_both']) else None
        inter = d_both - d_ctrl - d_hw if None not in (d_both, d_ctrl, d_hw) else None
        parts = (d_est, d_ctrl, d_hw, inter)
        total = sum(parts) if None not in parts else None
        shares = (dict(estimator=d_est / total, controller=d_ctrl / total, hardware=d_hw / total, interaction=inter / total)
                  if total is not None and total > 0 else None)
        out.append(dict(V=V, seed=REFERENCE_SEED, rms=rms, status=status, delta_estimator=d_est, delta_controller_on_aided=d_ctrl, delta_hardware_on_aided=d_hw,
                        delta_both_on_aided=d_both, interaction=inter, total_improvement=total, shares=shares))
    return out


AIDED_DEC_TEXT = ('AIDED DECOMPOSITION (window RMS pointing error, deg, same scenario, V, seed and duration in every cell). Cells: base = HISTORICAL_PID + baseline '
                  'drive + HISTORICAL_CF; est = HISTORICAL_PID + baseline drive + REALISTIC_AIDED_EKF; est+ctrl = best controller + baseline drive + aided estimator; '
                  'est+drive = HISTORICAL_PID + improved drive + aided estimator; est+both = best controller + improved drive + aided estimator. Contributions '
                  '(positive = error removed): estimator = e(base) - e(est); controller = e(est) - e(est+ctrl); hardware = e(est) - e(est+drive); interaction = '
                  '[e(est) - e(est+both)] - controller - hardware. Shares = each contribution / (estimator + controller + hardware + interaction) = [e(base) - e(est+both)] '
                  'when that total is positive; one chosen path (estimator first), no Shapley averaging. A missing cell leaves its entries empty.')


def aided_decomposition_md(dec):
    md = '\n## Decomposition (aided estimator first)\n\n' + AIDED_DEC_TEXT + '\n\n'
    md += ('| V m/s | base | est | est+ctrl | est+drive | est+both | Δ estimator | Δ controller | Δ hardware | interaction | shares est / ctrl / hw / inter |\n'
           '|---|---|---|---|---|---|---|---|---|---|---|\n')
    for e in dec:
        sh = e['shares']
        md += (f"| {e['V']:g} | " + ' | '.join(f(e['rms'][k]) for k in ('base', 'est', 'est_ctrl', 'est_drive', 'est_both')) + ' | '
               + ' | '.join(f(e[k]) for k in ('delta_estimator', 'delta_controller_on_aided', 'delta_hardware_on_aided', 'interaction')) + ' | '
               + (' / '.join(f'{100 * sh[k]:.0f} %' for k in ('estimator', 'controller', 'hardware', 'interaction')) if sh else '—') + ' |\n')
    return md


def study_aided(a, R):
    pick, _ = pick_drive(R, a)
    if pick is None:
        md = header_md('Aided study', a) + 'NO EXECUTABLE PASS / MARGINAL pair with a shared gearbox in the drive-design ranking (CONSERVATIVE): the aided study is not run.\n'
        emit(a, 'aided', 'aided', [], dict(improved_drive=None), md)
        return None
    arms = a.arm_list
    by = {x['name']: x for x in arms}
    seen = {}

    def keep(ds):
        for d in ds:
            seen.setdefault(P.key_of(d), d)
        return ds
    ref_descs = keep([aided_desc(x, V, a.duration, a.requirement_deg, pick) for x in arms for V in a.speeds])
    R.ensure(ref_descs)
    ref_rows = collect_aided(R, ref_descs)
    rk = rank_arms(ref_rows)
    known, mk = aided_vcrit_known(R, a, pick, arms)
    summ, vc_descs = [], []
    for (arm, s), kn in known.items():
        summ.append(dict(arm=arm, seed=s, label=DIAGNOSTIC if arm == IDEAL else None, score=None, **vcrit_summary(kn)))
        summ[-1]['score'] = aided_score(summ[-1])
        vc_descs += keep([mk((arm, s), V) for V in sorted(kn)])
    vc_rows = collect_aided(R, vc_descs)
    names = aided_best(summ, ref_rows, a)
    best = names[0] if names else None
    dur_descs = keep([aided_desc(by[n], V, T, a.requirement_deg, pick) for n in names + [BASELINE] for V in a.speeds for T in a.durations])
    R.ensure(dur_descs)
    dur_rows = collect_aided(R, dur_descs)
    flips = []
    for n in names + [BASELINE]:
        for V in a.speeds:
            st = {r['duration_s']: r['status'] for r in dur_rows if r['arm'] == n and r['V'] == V}
            if len(set(st.values())) > 1:
                flips.append(dict(arm=n, V=V, statuses={f'{k:g}': v for k, v in sorted(st.items())}))
    cells = aided_cells(a, best, pick)
    cell_descs = keep([aided_cell_desc(c, V, a.duration, a.requirement_deg) for c in cells.values() for V in a.speeds])
    R.ensure(cell_descs)
    dec = aided_decomposition(R, a, best, pick)
    all_rows = collect_aided(R, list(seen.values()))
    met = [r for r in all_rows if r['status'] == MET and not r.get('label') and r['arm'] != IDEAL]
    verified = [dict(arm=r['arm'], V=r['V'], duration_s=r['duration_s'], rms_deg=r['rms_deg'], estimator=r['estimator'], drive=r['drive'])
                for r in sorted(met, key=lambda r: (-r['V'], -r['duration_s'], r['rms_deg']))]
    drive_text = (f"AZ {pick['az']['motor']} / EL {pick['el']['motor']} / {pick['gearbox']}; DC-equivalent bus AZ {pick['az']['bus']['V_bus']:.1f} V "
                  f"{pick['az']['bus']['provenance']} / EL {pick['el']['bus']['V_bus']:.1f} V {pick['el']['bus']['provenance']}")
    skipped = ', '.join('%s (%s)' % (s['name'], s['state']) for s in a.skipped) or 'none'
    head = (f'# Aided study — REALISTIC_AIDED_EKF + improved drive\n\n{LABEL}. Estimator ASSUMED sensor level (REALISTIC_AIDED_EKF defaults, MID); drive bus ASSUMED. '
            f'Reference scenario: MODERATE Hs {REFERENCE["hs_m"]:g} m, Tp {REFERENCE["tp_s"]:g} s, wind FROM {REFERENCE["wind_from_deg"]:g}°, straight, wave seed {REFERENCE_SEED}, '
            f'requirement {a.requirement_deg:g}°, verdict = application/run_verdict.evaluate, class = application/failure_class. {AIDED_TEXT} Improved drive: {drive_text}. '
            f'Arms (registry at run time): {", ".join(x["name"] for x in arms)}. Skipped: {skipped}.\n\n')
    md = head + f'## 1. Reference grid ({", ".join(f"{v:g}" for v in a.speeds)} m/s, T = {a.duration:g} s)\n\n' + run_table(ref_rows)
    md += ('\n### Ranking (deployable arms; IDEAL_UPPER_BOUND excluded)\n\n| rank | arm | MET / runs | mean RMS ° |\n|---|---|---|---|\n'
           + ''.join(f"| {i} | {e['arm']} | {e['n_met']} / {e['n']} | {e['mean_rms_deg']:.3f} |\n" for i, e in enumerate(rk['ranking'], 1))
           + f"\nExcluded (DIAGNOSTIC): {', '.join(rk['excluded']) or 'none'}. Not rankable: {', '.join(rk['unrankable']) or 'none'}.\n")
    md += (f'\n## 2. Vcrit (aided), seed {REFERENCE_SEED}, T = {a.duration:g} s\n\nCoarse {list(AIDED_STAGE1_V)} m/s, then {list(COARSE_V)} (up to the SAILOR 41.2 m/s reference) for arms still '
           f'MET without a MET -> NOT_MET interval, bisection to {BISECT_TOL:g} m/s. {VCRIT_RULE}.\n\n'
           '| arm | Vcrit m/s | bracket | state | NON-MONOTONE | lowest NOT_MET V | NOT_EVALUATED V |\n|---|---|---|---|---|---|---|\n')
    md += ''.join(f"| {s['arm']}{' (' + DIAGNOSTIC + ')' if s['label'] else ''} | {f(s['vcrit_mps'], 2)} | {s['bracket'] or '—'} | {s['state']} | "
                  f"{'NON-MONOTONE' if s['non_monotone'] else 'no'} | {f(s['lowest_failing_V'], 1)} | {_speeds(s['not_evaluated_V']) or '—'} |\n" for s in summ)
    md += f'\nBest deployable arms by Vcrit (aided): {", ".join(names) or "none"}.\n\n### Vcrit runs\n\n' + run_table(vc_rows)
    md += (f'\n## 3. Duration confirmation ({", ".join(f"{t:g}" for t in a.durations)} s)\n\nBest arms {names} + {BASELINE}, seed {REFERENCE_SEED}.\n\n' + run_table(dur_rows)
           + '\n### Verdict changes with duration\n\n' + (''.join(f"- {x['arm']} at {x['V']:g} m/s: {x['statuses']}\n" for x in flips) or 'none\n'))
    md += f'\n## 4. Decomposition\n\nBest controller (by Vcrit, aided): {best}.\n' + aided_decomposition_md(dec)
    md += '\n## Verified simulated configurations (MET, deployable arms)\n\n' + (
        '| arm | V m/s | T s | RMS ° |\n|---|---|---|---|\n' + ''.join(f"| {v['arm']} | {v['V']:g} | {v['duration_s']:g} | {f(v['rms_deg'])} |\n" for v in verified)
        if verified else 'none: no deployable arm is MET in any run.\n')
    md += f'\n## Manifest\n\nEvery manifest id is in the tables above (manifest column) and in aided.csv; cache: {Path(a.out) / "cache"}.\n'
    emit(a, 'aided', 'aided', all_rows, dict(improved_drive=pick, estimator=AIDED_EST, estimator_x=aided_est_x(), reference_rows=ref_rows, ranking=rk, vcrit=summ, vcrit_rows=vc_rows,
                                            best_arms=names, best_controller=best, duration_rows=dur_rows, duration_changes=flips, decomposition=dec,
                                            decomposition_definitions=AIDED_DEC_TEXT, verified_met=verified, rows=all_rows), md, RUN_COLS)
    return all_rows


PLANS = dict(reference=plan_reference, vcrit=plan_vcrit, multiseed=plan_multiseed, duration=plan_duration, estimator=plan_estimator,
             highwind=plan_highwind, codesign=plan_codesign, aided=plan_aided)


# ============================================================================ studies
def study_reference(a, R):
    descs = plan_reference(a)
    R.ensure(descs)
    rows = collect(R, descs)
    rk = rank_arms([r for r in rows if not r['gust_gain']])
    md = header_md('Controller comparison — reference scenario', a, f'Gust gain {a.gust_gain:g} (0 = steady wind only). ')
    md += run_table(rows)
    md += ('\n## Ranking (deployable arms; IDEAL_UPPER_BOUND and ground-truth rows excluded)\n\n| rank | arm | MET / runs | mean RMS ° |\n|---|---|---|---|\n'
           + ''.join(f"| {i} | {e['arm']} | {e['n_met']} / {e['n']} | {e['mean_rms_deg']:.3f} |\n" for i, e in enumerate(rk['ranking'], 1))
           + f"\nExcluded (DIAGNOSTIC): {', '.join(rk['excluded']) or 'none'}. Not rankable (a NOT_EVALUATED or failed run): {', '.join(rk['unrankable']) or 'none'}.\n")
    emit(a, 'reference', 'reference', rows, dict(rows=rows, ranking=rk), md, RUN_COLS)
    return rows


def _vcrit_stats(per_seed):
    """Per-arm statistics over seeds of the VALID Vcrit values only (vcrit_valid: a MET -> NOT_MET bracket without NOT_EVALUATED inside)."""
    vals = [s['vcrit_mps'] for s in per_seed if s.get('vcrit_valid') and s['vcrit_mps'] is not None]
    st = P3.robust(vals) if vals else None
    return dict(n_seeds=len(per_seed), n_with_vcrit=len(vals), vcrit_median=st['median'] if st else None, vcrit_min=st['min'] if st else None,
                stats=st, n_non_monotone=sum(s['non_monotone'] for s in per_seed),
                n_not_evaluated=sum(str(s['state']).startswith('NOT EVALUATED') for s in per_seed),
                n_with_not_evaluated_speeds=sum(bool(s['not_evaluated_V']) for s in per_seed),
                lowest_failing_V=min((s['lowest_failing_V'] for s in per_seed if s['lowest_failing_V'] is not None), default=None),
                vcrit_rule=VCRIT_RULE)


def valid_vcrit_medians(per_arm):
    """{arm: median Vcrit} for the arms of a vcrit.json `per_arm` block written under VCRIT_RULE with at least one valid Vcrit; an older file
    (NOT_EVALUATED counted as a loss) or an arm without a valid Vcrit gives no entry (tracking region NOT DETERMINED)."""
    return {k: v['vcrit_median'] for k, v in (per_arm or {}).items()
            if isinstance(v, dict) and v.get('vcrit_rule') == VCRIT_RULE and v.get('n_with_vcrit') and v.get('vcrit_median') is not None}


def study_vcrit(a, R):
    seeds = vcrit_seeds(a)
    combos = [(arm['name'], s) for arm in a.arm_list for s in seeds]
    arms = {x['name']: x for x in a.arm_list}
    known = vcrit_search(R, combos, lambda c, V: lab_desc(arms[c[0]], V, a.duration, a.requirement_deg, seed=c[1]))
    summ, runs = [], []
    for (arm, s), kn in known.items():
        vs = vcrit_summary(kn)
        summ.append(dict(arm=arm, seed=s, label=DIAGNOSTIC if arm == IDEAL else None, **vs))
        runs += collect(R, [lab_desc(arms[arm], V, a.duration, a.requirement_deg, seed=s) for V in sorted(kn)])
    per_arm = {arm: _vcrit_stats([x for x in summ if x['arm'] == arm]) for arm in arms}
    md = header_md(f'Vcrit — critical wind speed, T = {a.duration:g} s', a, f'Coarse V {list(COARSE_V)} m/s, bisection to {BISECT_TOL:g} m/s in the first MET -> NOT_MET interval '
                   f'of evaluated speeds. Vcrit = highest MET speed of that interval; a NOT_EVALUATED speed (numerical / model-validity gate, RUN ERROR) never '
                   f'closes a bracket and is never bisected; a bracket holding one reads NOT DETERMINED and is left out of the median. NON-MONOTONE = a MET at a '
                   f'higher V than the lowest NOT_MET V. Seeds: {seeds}.\n\n')
    md += '| arm | seed | Vcrit m/s | bracket | state | NON-MONOTONE | lowest NOT_MET V | NOT_EVALUATED V |\n|---|---|---|---|---|---|---|---|\n'
    md += ''.join(f"| {s['arm']}{' (' + DIAGNOSTIC + ')' if s['label'] else ''} | {s['seed']} | {f(s['vcrit_mps'], 2)} | {s['bracket'] or '—'} | {s['state']} | "
                  f"{'NON-MONOTONE' if s['non_monotone'] else 'no'} | {f(s['lowest_failing_V'], 1)} | {_speeds(s['not_evaluated_V']) or '—'} |\n" for s in summ)
    md += ('\n## Per arm over seeds (valid Vcrit only)\n\n| arm | seeds | with valid Vcrit | median | min | non-monotone seeds | seeds NOT EVALUATED | seeds with '
           'NOT_EVALUATED speeds | lowest NOT_MET V |\n|---|---|---|---|---|---|---|---|---|\n')
    md += ''.join(f"| {k} | {v['n_seeds']} | {v['n_with_vcrit']} | {f(v['vcrit_median'], 2)} | {f(v['vcrit_min'], 2)} | {v['n_non_monotone']} | {v['n_not_evaluated']} | "
                  f"{v['n_with_not_evaluated_speeds']} | {f(v['lowest_failing_V'], 1)} |\n" for k, v in per_arm.items())
    md += '\nWith 12 seeds the order-statistic interval x(3)..x(10) of the median is in the JSON (`stats.median_ci`).\n'
    emit(a, 'vcrit', 'vcrit', summ, dict(summary=summ, per_arm=per_arm, seeds=seeds), md)
    emit(a, 'vcrit', 'vcrit_runs', runs, dict(rows=runs), header_md('Vcrit runs', a) + run_table(runs), RUN_COLS)
    return summ


def study_multiseed(a, R):
    names, _ = leading_arms(R, a, a.leading)
    seeds = seeds_n(a.out, a.seeds)
    arms = _arm_by_name(a, names)
    descs = [lab_desc(arm, V, a.duration, a.requirement_deg, seed=s) for arm in arms for V in MS_SPEEDS for s in seeds]
    R.ensure(descs)
    rows = collect(R, descs)
    cells = {}
    for r in rows:
        cells.setdefault((r['arm'], r['V']), []).append(r)
    stats = []
    for (arm, V), rs in cells.items():
        ok = [r for r in rs if r['rms_deg'] is not None and r['status'] != NOT_EVALUATED]
        k = sum(r['status'] == MET for r in ok)
        lo, hi = P3.clopper_pearson(k, len(ok)) if ok else (None, None)
        stats.append(dict(arm=arm, V=V, n=len(rs), n_ok=len(ok), n_met=k, met_ci95=[lo, hi], rms=P3.robust([r['rms_deg'] for r in ok])))
    paired = []
    for arm in names:
        for V in MS_SPEEDS:
            if arm == BASELINE:
                continue
            base = {r['seed']: r for r in cells.get((BASELINE, V), []) if r['rms_deg']}
            ratios = [r['rms_deg'] / base[r['seed']]['rms_deg'] for r in cells.get((arm, V), []) if r['rms_deg'] is not None and r['seed'] in base]
            paired.append(dict(arm=arm, V=V, n=len(ratios), ratio_median=P3.robust(ratios)['median'] if ratios else None, sign_test=P3.sign_test(ratios) if ratios else None))
    md = header_md('Multi-seed', a, f'Leading arms {names[:-1]} + baseline, {len(seeds)} wave seeds ({P3.OUT / "seeds.json"} draw), speeds {list(MS_SPEEDS)} m/s, T = {a.duration:g} s. '
                   'Median / IQR / min-max, no mean; MET rate with a two-sided Clopper-Pearson 95 % interval; paired ratio arm / baseline per seed with a sign test.\n\n')
    md += '| arm | V m/s | n ok | MET | MET 95 % CI | RMS ° median [IQR] min-max | CI of median |\n|---|---|---|---|---|---|---|\n'
    for s in stats:
        r = s['rms']
        md += (f"| {s['arm']} | {s['V']:g} | {s['n_ok']}/{s['n']} | {s['n_met']} | {f(s['met_ci95'][0])}–{f(s['met_ci95'][1])} | "
               + ('—' if not r else f"{r['median']:.3f} [{r['q1']:.3f}–{r['q3']:.3f}] {r['min']:.3f}–{r['max']:.3f}") + f" | {r['median_ci'] if r else '—'} |\n")
    md += '\n## Paired ratio vs HISTORICAL_PID (< 1 = lower error)\n\n| arm | V | n | median ratio | n>1 / n<1 | p |\n|---|---|---|---|---|---|\n'
    md += ''.join(f"| {p['arm']} | {p['V']:g} | {p['n']} | {f(p['ratio_median'])} | {(p['sign_test'] or {}).get('n_gt1', '—')} / {(p['sign_test'] or {}).get('n_lt1', '—')} | "
                  f"{f((p['sign_test'] or {}).get('p_two_sided'))} |\n" for p in paired)
    emit(a, 'multiseed', 'multiseed', rows, dict(rows=rows, stats=stats, paired=paired, seeds=seeds, leading=names), md, RUN_COLS)
    return stats


def study_duration(a, R):
    names, _ = leading_arms(R, a, a.leading)
    descs = plan_duration(a, R)
    R.ensure(descs)
    rows = collect(R, descs)
    md = header_md('Duration confirmation', a, f'Leading arms {names[:-1]} + baseline at {list(a.durations)} s, seed {REFERENCE_SEED}.\n\n') + run_table(rows)
    flips = []
    for arm in names:
        for V in a.speeds:
            st = {r['duration_s']: r['status'] for r in rows if r['arm'] == arm and r['V'] == V}
            if len(set(st.values())) > 1:
                flips.append(dict(arm=arm, V=V, statuses={f'{k:g}': v for k, v in sorted(st.items())}))
    md += '\n## Verdict changes with duration\n\n' + (''.join(f"- {x['arm']} at {x['V']:g} m/s: {x['statuses']}\n" for x in flips) or 'none\n')
    emit(a, 'duration', 'duration', rows, dict(rows=rows, changes=flips), md, RUN_COLS)
    return rows


def decomposition_for(R, a, best, pick, seeds=(REFERENCE_SEED,)):
    cells = codesign_cells(a, best, pick)
    out = {}
    for V in a.speeds:
        for s in seeds:
            got = {}
            for k in CELLS:
                if k in cells:
                    arm, drive, est, pk = cells[k]
                    d = lab_desc(arm, V, a.duration, a.requirement_deg, seed=s, est=est, drive=drive, pick=pk)
                    got[k] = row_of(d, R.get(d))
                else:
                    got[k] = None
            out[(V, s)] = dict(shares=contribution_shares(pick_cells(got)), status={k: (v or {}).get('status') for k, v in got.items()})
    return out


def decomposition_md(dec):
    md = '\n## Contribution decomposition\n\n' + CONTRIBUTION_TEXT + '\n\n'
    md += ('| V m/s | seed | base | ctrl | drive | both | ideal (DIAG) | gt (DIAG) | Δ controller | Δ hardware | Δ estimator | interaction | shares ctrl / hw / est / inter |\n'
           '|---|---|---|---|---|---|---|---|---|---|---|---|---|\n')
    for (V, s), e in sorted(dec.items()):
        c, sh = e['shares'], e['shares'].get('shares')
        cells = c['cells']
        md += (f"| {V:g} | {s} | " + ' | '.join(f(cells.get(k)) for k in CELLS) + ' | ' + ' | '.join(f(c.get(k)) for k in ('delta_controller', 'delta_hardware', 'delta_estimator', 'interaction'))
               + ' | ' + (' / '.join(f'{100 * sh[k]:.0f} %' for k in ('controller', 'hardware', 'estimator', 'interaction')) if sh else '—') + ' |\n')
    return md


def _dec_payload(dec):
    return [dict(V=V, seed=s, **e) for (V, s), e in sorted(dec.items())]


def study_codesign(a, R):
    best, _ = best_controller(R, a)
    if best is None:
        raise SystemExit('no executable deployable Lab arm: the 2x2 needs a best controller')
    pick, ranking = pick_drive(R, a)
    if pick is None:
        md = header_md('Co-design 2x2', a) + 'NO EXECUTABLE PASS / MARGINAL pair with a shared gearbox in the drive-design ranking (CONSERVATIVE): the 2x2 is not run.\n'
        emit(a, 'codesign', 'codesign', [], dict(best_controller=best, improved_drive=None), md)
        return None
    seeds = [REFERENCE_SEED] if a.codesign_seeds <= 1 else seeds_n(a.out, a.codesign_seeds)
    cells = codesign_cells(a, best, pick)
    descs = [lab_desc(arm, V, a.duration, a.requirement_deg, seed=s, est=est, drive=drive, pick=pk) for arm, drive, est, pk in cells.values() for V in a.speeds for s in seeds]
    R.ensure(descs)
    rows = collect(R, descs)
    dec = decomposition_for(R, a, best, pick, seeds)
    md = header_md('Co-design 2x2: drive x controller', a, f'Best controller (reference ranking): {best}. Improved drive (sizing.rank CONSERVATIVE, design margin {a.design_margin:g} ASSUMED): '
                   f"AZ {pick['az']['motor']} / EL {pick['el']['motor']} / {pick['gearbox']}; DC-equivalent bus AZ {pick['az']['bus']['V_bus']:.1f} V "
                   f"{pick['az']['bus']['provenance']} / EL {pick['el']['bus']['V_bus']:.1f} V {pick['el']['bus']['provenance']} (library bus, PMSM: "
                   f"drive_design.products.pmsm_equivalent_bus √3·480 Vac): the same value ranks the drive and runs it.\n\n") + run_table(rows) + decomposition_md(dec)
    emit(a, 'codesign', 'codesign', rows, dict(rows=rows, best_controller=best, improved_drive=pick, decomposition=_dec_payload(dec), contribution_definitions=CONTRIBUTION_TEXT), md, RUN_COLS)
    return rows


def study_decomposition(a, R):
    """Read-only: the decomposition from the cache (a cell without a cached run stays empty)."""
    best, _ = best_controller(R, a, dry=True)
    pick = None
    pk_file = Path(a.out) / 'codesign' / 'codesign.json'
    if pk_file.exists():
        pick = json.loads(pk_file.read_text(encoding='utf-8')).get('improved_drive')
        best = json.loads(pk_file.read_text(encoding='utf-8')).get('best_controller') or best
        if pick and not all(isinstance((pick.get(k) or {}).get('bus'), dict) for k in ('az', 'el')):
            pick = None                                   # written before RT6-01 (ranked at √2·480, run at √3·480): stale, rerun codesign
    dec = decomposition_for(R, a, best, pick)
    emit(a, 'decomposition', 'decomposition', [], dict(best_controller=best, improved_drive=pick, decomposition=_dec_payload(dec), contribution_definitions=CONTRIBUTION_TEXT),
         header_md('Contribution decomposition (from the cache)', a, f'Best controller {best}; improved drive {"read from codesign.json" if pick else "not available"}.') + decomposition_md(dec))
    return dec


def study_estimator(a, R):
    descs = plan_estimator(a)
    R.ensure(descs)
    rows = collect(R, descs)
    labels = {k: lab for k, lab, _, _ in estimator_cases()}
    md = header_md(f'Estimator study — fixed controller {a.controller}', a, 'Separate from the controller comparison: only the estimator changes. '
                   'AIDED_CF ideal aid and GROUND_TRUTH_DIAGNOSTIC are DIAGNOSTIC (not a sensor). ' + '; '.join(f'{k} = {v}' for k, v in labels.items()) + '.\n\n') + run_table(rows)
    emit(a, 'estimator', 'estimator', rows, dict(rows=rows, controller=a.controller, estimators=labels), md, RUN_COLS)
    return rows


def study_highwind(a, R):
    from marine_sat_sim.advanced import wind as W
    names, _ = leading_arms(R, a, a.leading)
    descs = plan_highwind(a, R)
    R.ensure(descs)
    rows = collect(R, descs)
    for arm in _arm_by_name(a, names):                    # a speed beyond the model is refused by the wind builder: no run, NOT_EVALUATED row
        for V in HIGH_SPEEDS:
            if W.validity_class(V) == W.CLASS_OUTSIDE:
                rows.append(dict(arm=arm['name'], V=V, seed=REFERENCE_SEED, duration_s=a.duration, drive='USER', estimator='HCF', gust_gain=0., gust_seed=None,
                                 wind_class=W.CLASS_OUTSIDE, stress=W.STRESS_LABEL, label=None, status=NOT_EVALUATED, rms_deg=None, peak_deg=None, fraction_within=None,
                                 failure_class='MODEL-VALIDITY LIMITED', failure_evidence=W.CLASS_LABELS[W.CLASS_OUTSIDE], next_step=None, command_rms_deg=None,
                                 servo_rms_deg=None, manifest_id=None))
    vc = Path(a.out) / 'vcrit' / 'vcrit.json'
    vcrit = {}
    if vc.exists():                                       # valid Vcrit medians only (VCRIT_RULE); an arm without one stays NOT DETERMINED
        vcrit = valid_vcrit_medians(json.loads(vc.read_text(encoding='utf-8')).get('per_arm', {}))
    for r in rows:
        r['tracking_region'] = W.tracking_region(r['V'], vcrit.get(r['arm']))
        r['wind_class_label'] = W.validity_label(r['V'])
    md = header_md('High wind — WIND-ONLY STRESS', a, f'{W.STRESS_LABEL}. Speeds above 20 m/s through AdvancedWindSpec; steady and gust (Froya, gain {GUST_GAIN:g}, seeds {list(GUST_SEEDS)}); '
                   f'class bounds are REFERENCE ONLY (SAILOR 80 / 110 kt), SURVIVAL and OUTSIDE classes read NOT_EVALUATED. Tracking region vs the median of the VALID Vcrit values of the vcrit study '
                   f'(MET -> NOT_MET brackets only; NOT DETERMINED without one).\n\n') + run_table(rows)
    md += '\n## Class and tracking region\n\n| arm | V | gust | class | tracking region |\n|---|---|---|---|---|\n'
    md += ''.join(f"| {r['arm']} | {r['V']:g} | {r['gust_gain'] or 'steady'} | {r['wind_class_label']} | {r['tracking_region']} |\n" for r in rows)
    emit(a, 'highwind', 'highwind', rows, dict(rows=rows, stress_label=W.STRESS_LABEL), md, RUN_COLS + ['tracking_region', 'wind_class_label'])
    return rows


def write_reference_scenario(path, user_project, requirement_deg=None):
    """reference_scenario.json: the constants of REFERENCE plus the values read from the Phase-3 user project (nothing re-typed)."""
    from marine_sat_sim.advanced import controllers as C
    from marine_sat_sim.application.project import load_project
    from marine_sat_sim.drive_design.demand import SETTLE_S
    req = P.REQUIREMENT_DEG if requirement_deg is None else requirement_deg
    data = copy.deepcopy(REFERENCE)
    data.update(requirement_deg=req, settle_s=SETTLE_S, fixed_in_comparison=['hardware (USER project drive: fixture motor, i = 12.25, drive model, numerics)', 'sea preset and wave seed',
                'sensor seeds (project sensors, not overridden)', 'wind direction and gust seed', 'maneuver / target / initial state', 'duration', 'estimator', 'requirement',
                'SETTLE_S window', 'information set (Signals only)'],
                requirement_source=('USER requirement of the Phase-3 user flow (examples/phase3_user_flow.REQUIREMENT = 0.25) and the CLI default of phase2_studies '
                                    '(REQUIREMENT_DEG); the saved project file stores 2.0 as its display value (secondary requirement, reported by the phase studies). '
                                    'Override with --requirement-deg.'),
                arm_registry=C.describe(), baseline_arms=[BASELINE, 'PASSTHROUGH_PID'], diagnostic_arm=IDEAL, coarse_V=list(COARSE_V), bisect_tol_mps=BISECT_TOL,
                gust_seeds=list(GUST_SEEDS), high_speeds_m_s=list(HIGH_SPEEDS), design_margin_assumed=DESIGN_MARGIN)
    try:
        project = load_project(Path(user_project))
        ocean = next(c.parameters for c in project.graph.components if c.type == 'ocean')
        wind = next(c.parameters for c in project.graph.components if c.type == 'wind')
        sat = next(c.parameters for c in project.graph.components if c.type == 'satellite')
        data['project'] = dict(file=str(user_project), ocean=dict(ocean), wind_project_value=dict(wind), satellite=dict(sat), duration_s=project.duration_s, dt_s=project.dt_s,
                               experiment_overrides=dict(project.experiment_overrides), display_requirement_deg=(project.display or {}).get('pointing_requirement_deg'))
        data['sea_matches_reference'] = bool(abs(ocean['hs_m'] - REFERENCE['hs_m']) < 1e-12 and abs(ocean['tp_s'] - REFERENCE['tp_s']) < 1e-12 and ocean['seed'] == REFERENCE_SEED)
        from marine_sat_sim.application.service import build_scenario
        from marine_sat_sim.drive_design.experiment import project_for_spec
        spec = P._spec(lab_desc(dict(name=BASELINE, law=None, est='HCF'), REF_SPEEDS[0], 1., req), user_project)
        cfg = build_scenario(project_for_spec(spec, P._record(lab_desc(dict(name=BASELINE, law=None, est='HCF'), REF_SPEEDS[0], 1., req), user_project, req), None)).configuration()
        data['sensor_seeds'] = dict(imu=(cfg.get('imu') or {}).get('seed'), encoders=[(e or {}).get('seed') for e in cfg.get('encoders') or []],
                                    current_sensors=[(e or {}).get('seed') for e in cfg.get('current_sensors') or []], wave=ocean['seed'], source='scenario.configuration() of the baseline run')
    except Exception as e:                                # labelled, never guessed
        data['project_read_error'] = f'{type(e).__name__}: {e}'
    P3.atomic_write(path, json.dumps(data, indent=1, default=str))
    return data


def study_arms(a, R):
    data = write_reference_scenario(REFERENCE_JSON if a.out == str(OUT) else Path(a.out) / 'reference_scenario.json', a.user_project, a.requirement_deg)
    print(f'[arms] executable: {[x["name"] for x in a.arm_list]}')
    for s in a.skipped:
        print(f'[arms] skipped {s["name"]}: {s["state"]} — {s["reason"]}')
    return data


STUDIES = dict(reference=study_reference, vcrit=study_vcrit, multiseed=study_multiseed, duration=study_duration, codesign=study_codesign,
               estimator=study_estimator, highwind=study_highwind, decomposition=study_decomposition, arms=study_arms, aided=study_aided)


# ============================================================================ CLI
def _floats(s):
    return tuple(float(x) for x in s.split(',') if x.strip())


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('study', choices=list(STUDIES))
    ap.add_argument('--out', default=str(OUT))
    ap.add_argument('--user-project', default=str(P3.USER_PROJECT))
    ap.add_argument('--requirement-deg', type=float, default=P.REQUIREMENT_DEG)
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--dry', action='store_true')
    ap.add_argument('--retry-errors', action='store_true')
    ap.add_argument('--duration', type=float, default=SCREEN_T)
    ap.add_argument('--speeds', type=_floats, default=REF_SPEEDS)
    ap.add_argument('--durations', type=_floats, default=(SCREEN_T,) + CONFIRM_T)
    ap.add_argument('--seeds', type=int, default=P3.N_SEEDS, help='multiseed: number of wave seeds')
    ap.add_argument('--vcrit-seeds', type=int, default=1, help='vcrit: 1 = seed 42 only, N = N seeds of the seed file')
    ap.add_argument('--codesign-seeds', type=int, default=1)
    ap.add_argument('--leading', type=int, default=2, help='number of best Lab arms (+ baseline) for multiseed / duration / highwind')
    ap.add_argument('--controller', default=BASELINE, help='estimator study: the fixed controller')
    ap.add_argument('--design-margin', type=float, default=DESIGN_MARGIN)
    ap.add_argument('--gust-gain', type=float, default=0., help='reference: also run a gust arm with this gain')
    a = ap.parse_args(argv)
    a.arm_list, a.skipped = select_arms()
    return a


def dry_count(a, R):
    if a.study in ('arms', 'decomposition'):
        print(f'[dry] {a.study}: no runs')
        return
    descs = PLANS[a.study](a, R, True) if a.study in ('multiseed', 'duration', 'highwind', 'codesign', 'aided') else PLANS[a.study](a, R)
    todo = R.todo(descs)
    extra = ''
    if a.study == 'vcrit':
        combos = len({(d['x']['arm'], d['seed']) for d in descs})
        extra = f'; bisection adds up to {combos * 4} more ({combos} arm-seed combinations x 4)'
    print(f'[dry] {a.study}: {len(todo)} runs missing of {len(descs)} planned, {sum(d["T"] for d in todo):.0f} simulated s{extra}; '
          f'arms {[x["name"] for x in a.arm_list]}; skipped {[s["name"] for s in a.skipped]}')


def main(argv=None):
    a = parse_args(argv)
    a.out = str(Path(a.out))
    R = RunnerLab(Path(a.out), a.user_project, a.requirement_deg, a.jobs, a.retry_errors)
    if a.dry:
        dry_count(a, R)
        return
    t0 = time.time()
    STUDIES[a.study](a, R)
    print(f'[done] {a.study} {time.time() - t0:.0f} s', flush=True)


if __name__ == '__main__':
    main()

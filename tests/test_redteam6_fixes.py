"""Red Team 6 fixes (outputs/master_completion/redteam6/REPORT.md): RT6-01 one DC-equivalent bus for ranking and execution, labelled ASSUMED;
RT6-02 Vcrit brackets MET -> NOT_MET only and arms not designable at the reference level are skipped; RT6-05 study rows carry the law design
warnings from the stored record; RT6-08 eigenvalue-derived design outputs stay out of the identity inputs; RT6-09 estimator-independent budget.
No simulation (the probes' behaviour as tests)."""
import json
import math
import sys
from pathlib import Path

import pytest

EXAMPLES = Path(__file__).resolve().parents[1] / 'examples'
if str(EXAMPLES) not in sys.path:
    sys.path.insert(0, str(EXAMPLES))
import controller_lab_studies as CL  # noqa: E402
import phase2_studies as P2  # noqa: E402

from marine_sat_sim.advanced import mode as M  # noqa: E402
from marine_sat_sim.advanced import motor_models as mm  # noqa: E402
from marine_sat_sim.drive_design import products as PR  # noqa: E402
from marine_sat_sim.drive_design.capability import ASSUMED, capability  # noqa: E402

KBMS = 'reference.kollmorgen.kbms-35x01-a'
KBMS43 = 'reference.kollmorgen.kbms-43x02-a'
REQ = .25


@pytest.fixture(scope='module')
def motors():
    return {m.id: m for m in PR.library_candidates()[0]}


# ---------------------------------------------------------------- RT6-01
def test_one_conversion_gives_the_same_bus_to_sizing_and_to_advanced(motors):
    spec = motors[KBMS]
    assert spec.V_bus == PR.pmsm_equivalent_bus(PR.SUPPLY_VAC_ASSUMED) == mm.SQRT3*480.            # bit-identical float, both paths
    assert capability(spec)['fields']['V_bus']['provenance'] == ASSUMED and spec.status['V_bus'] == PR.PMSM_BUS_STATUS
    assert spec.role_override()['voltage_limit'] == spec.V_bus                                       # HISTORICAL role override: same bus
    lib, _ = M._resolve_motor(M.MotorSelection(record_id=KBMS), M.DriveSpec(library_bus=True))
    user, _ = M._resolve_motor(M.MotorSelection(record_id=KBMS), M.DriveSpec(supply_line_line_rms_V=PR.SUPPLY_VAC_ASSUMED))
    assert lib.v('V_bus') == user.v('V_bus') == spec.V_bus                                          # ranking bus = execution bus (p01 ratio 1)
    assert lib.values['V_bus']['status'] == ASSUMED and lib.values['V_bus']['inputs']['U_ll_rms_V']['status'].startswith('ASSUMED')
    assert user.values['V_bus'] == dict(value=user.v('V_bus'), status='DERIVED', formula='V_bus,eq = √3 · U_ll',
                                        inputs=dict(U_ll_rms_V=dict(value=480., status='USER INPUT')))   # a real USER entry: tag unchanged


def test_dc_equivalent_bus_lets_the_kbms_reach_its_rated_speed(motors):
    for rid in (KBMS, KBMS43):
        m = motors[rid]
        assert m.K*m.speed_max < m.V_bus                                    # no-load back-EMF at the rated-power speed fits the 480 Vac bus
    m = motors[KBMS43]
    assert m.K*m.speed_max > math.sqrt(2)*480.                              # the DC link √2·480 used as the model bus could not (before RT6-01)


def test_library_bus_is_refused_where_it_does_not_apply_and_dumps_stay_byte_identical():
    with pytest.raises(ValueError):
        M.DriveSpec(library_bus=True, supply_line_line_rms_V=480.)
    with pytest.raises(ValueError, match='fixture'):
        M._resolve_motor(M.MotorSelection(record_id='fixture'), M.DriveSpec(library_bus=True))
    with pytest.raises(ValueError, match='need a motor selection'):
        M.resolve(dict(az=dict(drive=dict(library_bus=True))), .002)
    assert 'library_bus' not in M.DriveSpec().model_dump_json() and 'library_bus' not in json.dumps(M.AdvancedSpec().model_dump(mode='json'))
    assert M.DriveSpec.model_validate_json(M.DriveSpec(library_bus=True).model_dump_json()).library_bus is True


def test_study_pick_ranks_and_runs_with_one_assumed_bus(motors):
    bus = CL.bus_of(motors[KBMS])
    assert bus == dict(V_bus=motors[KBMS].V_bus, provenance=ASSUMED, mode=CL.LIBRARY_BUS)
    pick = dict(az=dict(motor=KBMS, bus=bus), el=dict(motor=KBMS, bus=bus), gearbox='reference.neugart.ple080-i-5', design_margin=1.25)
    d = CL.lab_desc(dict(name=CL.BASELINE, law=None, est='HCF'), 14., 20., REQ, drive='IMPR', pick=pick)
    adv = CL._advanced_spec_lab(d)
    assert adv.az.drive.library_bus and adv.az.drive.supply_line_line_rms_V is None
    CL.check_pick_bus(d, adv)                                                                      # executed bus == ranked bus, ASSUMED
    stale = json.loads(json.dumps(d)); stale['x']['pick']['az']['bus']['V_bus'] = math.sqrt(2)*480.
    with pytest.raises(ValueError, match='ranked bus'):
        CL.check_pick_bus(stale, adv)
    old = json.loads(json.dumps(d))
    for a in ('az', 'el'):
        old['x']['pick'][a].pop('bus'); old['x']['pick'][a]['supply_line_line_rms_V'] = 480.
    with pytest.raises(ValueError, match='before RT6-01'):
        CL._advanced_spec_lab(old)
    assert P2.key_of(d) != P2.key_of(stale)                                                       # the bus is part of the cache key


def test_phase2_candidate_drive_is_assumed_and_keyed_by_the_bus(monkeypatch):
    cand = P2._advanced_spec(P2.desc(drive='CAND', est='AIDED'))
    assert cand.az.drive.library_bus and cand.az.drive.supply_line_line_rms_V is None
    v = M.resolve(cand, .002).axes['az'].drive['V_bus']
    assert v['status'] == ASSUMED and v['value'] == P2.kbms_bus_V()
    plain = lambda d: P2.hashlib.sha1(json.dumps(d, sort_keys=True).encode()).hexdigest()[:16]
    assert P2.kbms_bus_V() == P2.CACHE_KBMS_BUS_V                                   # the bus the Phase-2/3 caches were computed with
    for drive in P2.KBMS_DRIVES + ('USER',):
        assert P2.key_of(P2.desc(drive=drive)) == plain(P2.desc(drive=drive))       # existing entries stay valid
    monkeypatch.setattr(P2, '_KBMS_BUS', [math.sqrt(2)*480.])                       # any other bus: PREV / CAND keys change, USER keeps its key
    for drive in P2.KBMS_DRIVES:
        d = P2.desc(drive=drive)
        assert P2.key_of(d) == plain(dict(d, kbms_bus_V=round(math.sqrt(2)*480., 6))) != plain(d)
    assert P2.key_of(P2.desc(drive='USER')) == plain(P2.desc(drive='USER'))


# ---------------------------------------------------------------- RT6-02
@pytest.mark.parametrize('known,state,vcrit', [
    ({10.: 'MET', 15.: 'MET', 20.: 'MET', 25.: 'NOT_EVALUATED', 30.: 'NOT_MET'}, 'NOT DETERMINED', None),
    ({10.: 'NOT_EVALUATED', 15.: 'NOT_EVALUATED', 20.: 'NOT_EVALUATED'}, 'NOT EVALUATED', None),
    ({10.: 'MET', 15.: 'MET', 20.: 'NOT_EVALUATED'}, 'NOT DETERMINED above 15', None),
    ({10.: 'NOT_EVALUATED', 15.: 'NOT_MET'}, 'NOT DETERMINED below 15', None),
    ({10.: 'MET', 20.: 'MET', 20.5: 'NOT_MET'}, 'BRACKETED', 20.),
    ({10.: 'NOT_MET', 15.: 'NOT_MET'}, 'BELOW GRID', None),
])
def test_vcrit_brackets_met_to_not_met_only(known, state, vcrit):
    s = CL.vcrit_summary(known)
    assert s['state'].startswith(state) and s['vcrit_mps'] == vcrit and s['vcrit_valid'] is (vcrit is not None)
    assert s['not_evaluated_V'] == [v for v in sorted(known) if known[v] == CL.NOT_EVALUATED]


def test_an_arm_that_never_ran_reads_not_evaluated_and_has_no_tracking_region():
    st = CL._vcrit_stats([CL.vcrit_summary({v: CL.NOT_EVALUATED for v in CL.COARSE_V})])
    assert st['n_with_vcrit'] == 0 and st['vcrit_median'] is None and st['n_not_evaluated'] == 1 and st['lowest_failing_V'] is None
    per_arm = dict(SUPER_TWISTING=st, SMC=dict(st, n_with_vcrit=1, vcrit_median=22.), OLD=dict(vcrit_median=10., n_with_vcrit=1))
    assert CL.valid_vcrit_medians(per_arm) == dict(SMC=22.)                       # no rule marker (older file) or no valid Vcrit: none


def test_arms_not_designable_at_the_reference_level_are_skipped_with_the_law_reason():
    arms, skipped = CL.select_arms()
    names = [a['name'] for a in arms]
    assert 'SUPER_TWISTING' not in names and 'ADRC' not in names and 'SMC' in names
    why = {s['name']: s for s in skipped}
    assert why['SUPER_TWISTING']['state'] == why['ADRC']['state'] == CL.SKIPPED_AT_LEVEL
    assert 'UNAVAILABLE at LEVEL A' in why['SUPER_TWISTING']['reason'] and 'L/R = 0.02 s' in why['ADRC']['reason']
    assert CL.level_refusal('SUPER_TWISTING', 'B') is None and CL.level_refusal('ADRC', 'A-QS') is None


# ---------------------------------------------------------------- RT6-05
def _lab(axes):
    return dict(axes={a: dict(family=f, columns=[f'{a}_lab_u'] + ([f'{a}_lab_du_reversals_per_s'] if f in ('SMC', 'COMPUTED_TORQUE') else []),
                              outputs_record=o) for a, (f, o) in axes.items()})


def test_rows_carry_law_design_warnings_from_the_stored_record():
    stored = _lab(dict(az=('SMC', dict(warnings=['REACHING CONDITION NOT ENFORCEABLE: k = 50 N m >= 7 N m (DERIVED; ACTUATOR AUTHORITY)',
                                                 'LAYER COVERS ENVELOPE — EFFECTIVELY LINEAR: x'], min_zeta_met=False)),
                       el=('PID_IMPROVED', dict(min_zeta_met=False, achieved_zeta=.435, zeta_label='MIN ZETA NOT MET: achieved zeta 0.435 < target 0.5'))))
    d = CL.lab_desc(dict(name='SMC', law='SMC', est='HCF'), 14., 20., REQ)
    r = CL.row_of(d, dict(ok=True, status=CL.NOT_MET, rms_deg=1., controller_lab=stored))      # cached result: no lab_run block
    ws = r['design_warnings'].split(CL.WARNING_SEP)
    assert ws[0].startswith('AZ: REACHING CONDITION NOT ENFORCEABLE') and 'EFFECTIVELY LINEAR' not in r['design_warnings']
    assert 'AZ: MIN ZETA NOT MET' in ws and any(w.startswith('EL: MIN ZETA NOT MET: achieved zeta 0.435') for w in ws)
    assert r['chattering'] == f'AZ {CL.NOT_IN_CACHE}' and r['mpc_label'] is None
    cell = CL.law_design_cell(r)
    assert 'REACHING CONDITION NOT ENFORCEABLE' in cell and 'MIN ZETA NOT MET' in cell and '|' not in cell
    assert {'design_warnings', 'chattering', 'mpc_label'} <= set(CL.RUN_COLS) and 'law design' in CL.run_table([r])


def test_new_results_store_the_chattering_metric_and_the_mpc_label():
    lab = _lab(dict(az=('SMC', {}), el=('MPC', {})))
    rows = [dict(az_lab_du_reversals_per_s=v, el_lab_mpc_unsolved_ticks=0., t=i*.01) for i, v in enumerate((0., 2., 4.))]
    run = CL.lab_run_metrics(rows, lab)
    assert run['chattering']['az'] == dict(mean=2., max=4., n=3) and run['mpc_label']['el'] == 'MPC SOLVED ON EVERY TICK'
    chat, mpc = CL.lab_run_text(dict(controller_lab=lab, lab_run=run))
    assert chat == 'AZ mean 2 max 4 reversals/s (no threshold)' and mpc == 'EL MPC SOLVED ON EVERY TICK'
    assert CL.lab_run_text(dict(controller_lab=lab))[1] == f'EL {CL.NOT_IN_CACHE}'


# ---------------------------------------------------------------- RT6-09
def test_budget_laws_under_ground_truth_get_a_new_cache_key_only():
    smc = dict(name='SMC', law='SMC', est='HCF')
    hcf, gt = CL.lab_desc(smc, 14., 20., REQ), CL.lab_desc(smc, 14., 20., REQ, est='GT')
    assert 'budget' not in hcf['x'] and gt['x']['budget'] == CL.BUDGET_RULE
    assert 'budget' not in CL.lab_desc(dict(name=CL.IDEAL, law=CL.IDEAL, est='GT'), 14., 20., REQ)['x']     # no budget law: key unchanged
    assert CL._advanced_spec_lab(gt).az.controller == CL._advanced_spec_lab(hcf).az.controller            # the tag is no run parameter

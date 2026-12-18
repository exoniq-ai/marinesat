"""Controller Lab U0 (advanced/controllers, DESIGN §1, §6, §7): the additive schema keeps every existing identity byte-identical.

Golden values in tests/data/lab_golden.json were written by a scratch script BEFORE the change (inputs and outputs together):
spec dumps (python, json, model_dump_json) and resolved canonical digests, advanced fingerprints (incl. the sealed Phase-2 value),
run-manifest ids and TRAVEL_AWARE_PID row hashes. A PASSTHROUGH_PID law reproduces TRAVEL_AWARE_PID rows bit for bit (the Lab
columns are extra), kind LAB is refused together with gains/design, and plant truth reaches only a diagnostic family."""
import hashlib
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from marine_sat_sim.advanced import controllers as LC
from marine_sat_sim.advanced import control as C
from marine_sat_sim.advanced.controllers import base as LB
from marine_sat_sim.advanced.mode import AdvancedSpec, AdvancedWindSpec, resolve
from marine_sat_sim.control.pid import PID, PIDParameters
from marine_sat_sim.parametric.models import digest

ROOT = Path(__file__).resolve().parents[1]
GOLDEN = json.loads((ROOT/'tests'/'data'/'lab_golden.json').read_text(encoding='utf-8'))
PHASE2 = ROOT/'outputs'/'phase2_20261101'/'redteam_gui_adv_clean3'
LAB_COLUMN_SUFFIXES = ('u', 'r_dot', 'r_ddot', 'y_rate', 'freeze_integral', 'valid')
D = math.radians


def _to_lab(spec, axes=('az', 'el'), params=None, family='PASSTHROUGH_PID'):
    out = json.loads(json.dumps(spec))
    for a in axes:
        c = out[a]['controller']
        c['kind'] = 'LAB'; c['law'] = dict(family=family, params=params or {})
        c.pop('gains', None); c.pop('design', None)
    return out


def _row_hash(rows):
    keys = [k for k in rows[0] if not isinstance(rows[0][k], str)]
    return hashlib.sha256(np.array([[float(r[k]) for k in keys] for r in rows]).tobytes()).hexdigest(), keys


def _run(scenario, spec):
    from marine_sat_sim.advanced.runner import run_spec_advanced
    from marine_sat_sim.drive_design import experiment as ex
    return run_spec_advanced(ex.scenario_spec(*scenario), None, AdvancedSpec.model_validate(spec))


# ---------------------------------------------------------------------------------------- byte identity of the schema
@pytest.mark.parametrize('group,name', [('axis_control_spec', n) for n in GOLDEN['axis_control_spec']] +
                                       [('advanced_spec', n) for n in GOLDEN['advanced_spec']])
def test_existing_spec_forms_dump_byte_identically(group, name):
    case = GOLDEN[group][name]
    model = (C.AxisControlSpec if group == 'axis_control_spec' else AdvancedSpec).model_validate(case['input'])
    assert repr(model.model_dump()) == case['python_repr']
    assert json.dumps(model.model_dump(mode='json')) == case['json_mode']
    assert model.model_dump_json() == case['model_dump_json']
    again = type(model).model_validate_json(model.model_dump_json())
    assert again == model and again.model_dump_json() == case['model_dump_json']
    if group == 'advanced_spec':
        assert digest(resolve(model, .002).canonical()) == case['resolved_canonical_digest']


def test_none_law_and_none_wind_leave_no_trace_in_any_dump():
    assert C.AxisControlSpec(law=None).model_dump() == C.AxisControlSpec().model_dump()
    assert 'law' not in C.AxisControlSpec.travel_aware().model_dump_json()
    assert AdvancedSpec(wind=None).model_dump_json() == AdvancedSpec().model_dump_json()
    assert 'wind' not in AdvancedSpec().model_dump(mode='json')


def test_set_law_and_wind_round_trip():
    law = dict(family='PASSTHROUGH_PID', params={}, reference=dict(w_f_rad_s=30.))
    spec = AdvancedSpec(az=dict(controller=C.AxisControlSpec.travel_aware(kind='LAB', law=law)),
                        wind=AdvancedWindSpec(speed_m_s=30., gust_gain=1., gust_seed=3))
    data = json.loads(spec.model_dump_json())
    assert data['az']['controller']['law']['family'] == 'PASSTHROUGH_PID' and data['wind']['speed_m_s'] == 30.
    assert AdvancedSpec.model_validate(data) == spec and AdvancedSpec.model_validate_json(spec.model_dump_json()) == spec
    assert resolve(spec, .002).canonical()['axes']['az']['controller']['law']['reference']['w_f_rad_s'] == 30.


def test_advanced_fingerprints_are_unchanged():
    from marine_sat_sim.advanced.drivetrain import apply_advanced
    from marine_sat_sim.advanced.fingerprint import advanced_identity
    from marine_sat_sim.application.project import Project, new_project
    from marine_sat_sim.drive_design.apply import configure
    from marine_sat_sim.engineering.compiler import compile_scenario
    from marine_sat_sim.engineering.importer import import_project

    def identity(project, raw):
        config = configure(import_project(project), project)
        scenario = compile_scenario(config)
        resolved = resolve(raw, config.solver['dt_s'])
        apply_advanced(scenario, resolved, config.solver['dt_s'])
        return advanced_identity(config, scenario, resolved)['fingerprint']

    fps = GOLDEN['fingerprints']
    # GOLDEN CHANGE 2026-11-12 (G-074): KBMS speed_max VERIFIED→ASSUMED label; values/rows unchanged. The sealed Phase-2 record keeps its
    # historical fingerprint; the recomputed one differs only by that provenance label (the sealed payload is not stored, so the label-only
    # difference is evidenced by the unchanged row hashes in test_travel_aware_rows_and_fingerprint_are_unchanged).
    assert fps['phase2_aided_cf_sealed']['value'] == '514a3320069f01f3bff741781396692de83f2c7579454a1a75b97e97d10061ea'
    assert fps['phase2_aided_cf_recomputed']['value'] == 'e399c43329f712ecff6dca920727b61b3edcf19a354cf3b498ce477a7d32efe9'
    assert fps['phase2_aided_cf_recomputed']['value'] != fps['phase2_aided_cf_sealed']['value']
    for name, case in fps.items():
        if name.startswith('new_project_'):
            assert identity(new_project(), GOLDEN['advanced_spec'][case['spec']]['input']) == case['value'], name
    if not PHASE2.exists():
        pytest.skip('phase-2 evidence folder not present (new_project fingerprints checked)')
    stored = Project.model_validate_json((PHASE2/'config_A_225_15.json').read_text(encoding='utf-8'))
    assert identity(stored, GOLDEN['advanced_spec']['phase2_aided_cf']['input']) == fps['phase2_aided_cf_recomputed']['value']


def test_run_manifest_ids_are_unchanged():
    from marine_sat_sim.application import run_manifest as rm
    from marine_sat_sim.application.project import new_project
    for name, case in GOLDEN['manifest_ids'].items():
        p = new_project()
        if case['mode'] == 'ADVANCED':
            p.display = dict(p.display, advanced_mode=dict(mode='ADVANCED', spec=GOLDEN['advanced_spec'][case['spec']]['input']))
        assert rm.build(p).manifest_id == case['value'], name


@pytest.mark.parametrize('name', list(GOLDEN['rows']))
def test_travel_aware_rows_and_fingerprint_are_unchanged(name):
    if np.__version__ != GOLDEN['numpy']:
        pytest.skip(f"row hashes recorded with numpy {GOLDEN['numpy']}")
    case = GOLDEN['rows'][name]
    rows, _, meta = _run(case['scenario'], case['spec'])
    h, keys = _row_hash(rows)
    assert (h, keys, len(rows)) == (case['sha256'], case['columns'], case['n_rows'])
    assert meta['identity']['fingerprint'] == case['fingerprint']
    assert 'controller_lab' not in meta['advanced']


# ---------------------------------------------------------------------------------------- PASSTHROUGH_PID identity
def _assert_lab_rows_extend(ta_rows, lab_rows, lab_axes=('az', 'el')):
    assert len(ta_rows) == len(lab_rows)
    extra = [f'{a}_lab_{s}' for a in lab_axes for s in LAB_COLUMN_SUFFIXES + ('pid_integral',)]
    for r, q in zip(ta_rows, lab_rows):
        assert list(q)[:len(r)] == list(r)                         # every TRAVEL_AWARE column, same order
        assert sorted(set(q) - set(r)) == sorted(extra)            # the Lab columns only
        assert all(q[k] == r[k] and type(q[k]) is type(r[k]) for k in r)     # bit for bit
        assert all(isinstance(q[k], float) and math.isfinite(q[k]) for k in extra)


def test_passthrough_pid_run_is_bit_identical_to_travel_aware_rows():
    case = GOLDEN['rows']['travel_aware_historical_binding']
    ta, _, ta_meta = _run(case['scenario'], case['spec'])
    lab, _, meta = _run(case['scenario'], _to_lab(case['spec']))
    _assert_lab_rows_extend(ta, lab)
    assert all(r['az_lab_valid'] == 1.0 for r in lab[1:])
    block = meta['advanced']['controller_lab']['axes']['az']
    assert block['family'] == 'PASSTHROUGH_PID' and block['status'] == LC.AVAILABLE and not block['diagnostic']
    assert block['inputs_record']['parameters'] == json.loads(json.dumps(ta_meta['configuration']['pid'][0]))   # the installed PID
    pid = meta['configuration']['pid']
    assert pid[0]['controller'] == LC.LAB_LABEL and pid[0]['family'] == 'PASSTHROUGH_PID' and pid[0]['sample_time_s'] == .01
    assert meta['advanced']['hook_labels']['az_controller_lab']['family'] == 'PASSTHROUGH_PID'
    assert 'LAB PASSTHROUGH_PID' in meta['advanced']['controller_label']
    assert meta['identity']['fingerprint'] != ta_meta['identity']['fingerprint']           # another controller, another identity
    json.dumps(meta, allow_nan=False)


def test_passthrough_pid_with_gains_on_level_b_beside_a_travel_aware_axis():
    """Mixed axes: AZ keeps TRAVEL_AWARE_PID with a design request (RE40 LEVEL A), EL runs PASSTHROUGH_PID with the same gains as
    the TRAVEL_AWARE_PID run on a LEVEL B torque source; rows identical, Lab columns only for EL, u in N m."""
    spec = GOLDEN['advanced_spec']['full_mixed']['input']
    gains = spec['el']['controller']['gains']
    scenario = ['MODERATE', 10., 225., None, .6]
    ta, _, _ = _run(scenario, spec)
    lab_spec = _to_lab(spec, axes=('el',), params=dict(gains=gains))
    lab, _, meta = _run(scenario, lab_spec)
    _assert_lab_rows_extend(ta, lab, lab_axes=('el',))
    assert meta['configuration']['pid'][1]['output_unit'] == 'N m (motor shaft)'
    assert meta['configuration']['pid'][1]['upper'] == meta['advanced']['controller_lab']['axes']['el']['model']['T_peak_Nm']
    T_peak = meta['advanced']['controller_lab']['axes']['el']['model']['T_peak_Nm']
    assert [float(np.clip(r['el_lab_u'], -T_peak, T_peak)) for r in lab[1:]] == [r['el_motor_torque_command_Nm'] for r in ta[1:]]


def _fake(pid=None):
    pid = pid or dict(kp=219.56962025316454, ki=516.745100973704, kd=1.2115936689453217, sample_time_s=.01,
                      lower=-831.384387633061, upper=831.384387633061)
    axes = [SimpleNamespace(parameters=SimpleNamespace(minimum_rad=lo, maximum_rad=hi)) for lo, hi in ((-math.pi, math.pi), (0., math.pi/2))]
    return SimpleNamespace(axes=axes, controllers=[PID(PIDParameters(**pid)) for _ in range(2)])


def _sequence():
    """AZ: ROOT_CAUSE wrap at the +180 deg stop (unreachable episode); EL: joint pinned near its upper stop with the target beyond
    (stop-aware freeze); every 7th tick the satellite is not visible (hold)."""
    out = []
    for n, t in enumerate(np.round(np.arange(44., 45.2, .01), 2)):
        az_cmd = np.interp(t, [44., 44.54], [D(170.), D(179.84)]) if t < 44.55 else D(-178.1)
        az_meas = min(np.interp(t, [44., 44.54], [D(170.), D(179.84)]), math.pi) if t < 44.55 else math.pi
        el_cmd = D(88.) + .02*math.sin(7*t)
        el_meas = D(89.1) + D(.5)*math.sin(3*t)
        out.append((float(t), n % 7 != 3, (float(az_cmd), float(el_cmd)), (float(az_meas), float(el_meas))))
    return out


def test_passthrough_pid_matches_travel_aware_through_unwrap_freeze_and_hold_ticks():
    spec_ta = C.AxisControlSpec.travel_aware()
    spec_lab = C.AxisControlSpec.travel_aware(kind='LAB', law=dict(family='PASSTHROUGH_PID'))
    s1, s2 = _fake(), _fake()
    h1 = C.make_command_hooks(spec_ta, spec_ta, s1, .002)
    h2 = C.make_command_hooks(spec_lab, spec_lab, s2, .002)
    assert type(h1) is C.CommandHooks and isinstance(h2, LB.LabHooks)
    assert all(isinstance(c, LB.LabAxisController) for c in s2.controllers)
    frozen = unreachable = holds = 0
    for t, visible, target, meas in _sequence():
        u = []
        for s, h in ((s1, h1), (s2, h2)):
            s.target = np.array(target)
            s.encoder_samples = [SimpleNamespace(measured_value=m) for m in meas]
            u.append([s.controllers[k].update(h.command(k, s.target[k], s.encoder_samples[k].measured_value, t),
                                              s.encoder_samples[k].measured_value) if visible else 0 for k in range(2)])
            h.after_tick(t, s)
        assert u[0] == u[1]
        c1, c2 = h1.columns(t), h2.columns(t)
        assert list(c2)[:len(c1)] == list(c1) and {k: c2[k] for k in c1} == c1
        assert c2['az_lab_valid'] == c2['el_lab_valid'] == (1.0 if visible else 0.0)
        assert c2['el_lab_freeze_integral'] == (c1['el_integrator_frozen'] if visible else 0.0)
        frozen += c1['el_integrator_frozen']; unreachable += c1['az_kinematic_unreachable']; holds += not visible
    assert frozen > 10 and unreachable > 10 and holds > 10                  # every branch exercised
    assert s1.controllers[1].integral == h2.laws[1].pid.integral and s1.controllers[1].parameters == h2.laws[1].pid.parameters


def test_lab_output_requested_outside_the_tick_is_refused():
    s = _fake()
    h = C.make_command_hooks(C.AxisControlSpec.travel_aware(kind='LAB', law=dict(family='PASSTHROUGH_PID')), {}, s, .002)
    with pytest.raises(RuntimeError, match='before the law ran'):
        s.controllers[0].update(0., 0.)
    assert isinstance(s.controllers[1], PID)                                # the non-LAB axis keeps its PID


# ---------------------------------------------------------------------------------------- refusals and the registry
@pytest.mark.parametrize('kw,match', [
    (dict(kind='LAB'), 'needs a law'),
    (dict(kind='LAB', law=dict(family='PASSTHROUGH_PID'), gains=dict(kp=1., ki=0., kd=0., lower=-1., upper=1.)), 'refused together'),
    (dict(kind='LAB', law=dict(family='PASSTHROUGH_PID'), design={}), 'refused together'),
    (dict(kind='TRAVEL_AWARE_PID', law=dict(family='PASSTHROUGH_PID')), 'needs kind LAB'),
    (dict(law=dict(family='PASSTHROUGH_PID')), 'needs kind LAB'),
    (dict(kind='LAB', law=dict(family='NO_SUCH_LAW')), 'unknown controller family'),
    (dict(kind='LAB', law=dict(family='H_INFINITY')), 'UNAVAILABLE: no synthesis library'),
    (dict(kind='LAB', law=dict(family='TUBE_MPC')), 'FUTURE: no sourced bound'),
    (dict(kind='LAB', law=dict(family='ADAPTIVE')), 'FUTURE: no parameter-uncertainty data'),
    (dict(kind='LAB', law=dict(family='PASSTHROUGH_PID', params=dict(x=float('nan')))), 'non-finite'),
    (dict(kind='LAB', law=dict(family='PASSTHROUGH_PID', bogus=1)), 'Extra inputs'),
])
def test_lab_spec_refusals(kw, match):
    with pytest.raises(ValueError, match=match):
        C.AxisControlSpec(**kw)


def test_unknown_passthrough_params_and_uninstalled_family_are_refused(monkeypatch):
    with pytest.raises(ValueError, match='unknown params'):
        C.make_command_hooks(C.AxisControlSpec(kind='LAB', law=dict(family='PASSTHROUGH_PID', params=dict(kp=1.))), {}, _fake(), .002)
    monkeypatch.setitem(LC.FAMILIES, 'NOT_YET', LC.Family(LC.AVAILABLE, 'test', 'not_a_module:make'))
    assert not LC.installed('NOT_YET')
    with pytest.raises(ValueError, match='not installed'):
        C.AxisControlSpec(kind='LAB', law=dict(family='NOT_YET'))


def test_level_b_needs_gains_or_a_law():
    base = GOLDEN['advanced_spec']['full_mixed']['input']
    no_ctrl = json.loads(json.dumps(base)); no_ctrl['el']['controller'] = None
    with pytest.raises(ValueError, match='LEVEL B torque source'):
        resolve(no_ctrl, .002)
    assert resolve(_to_lab(base, axes=('el',)), .002).axes['el'].level == 'B'


def test_registry_statuses_and_reasons():
    rows = {r['name']: r for r in LC.describe()}
    assert rows['H_INFINITY']['status'] == LC.UNAVAILABLE and 'no synthesis library' in rows['H_INFINITY']['reason']
    assert rows['TUBE_MPC']['status'] == LC.FUTURE and 'disturbance set W' in rows['TUBE_MPC']['reason']
    assert rows['ADAPTIVE']['status'] == LC.FUTURE and 'parameter-uncertainty' in rows['ADAPTIVE']['reason']
    assert rows['PASSTHROUGH_PID']['installed'] and rows['PASSTHROUGH_PID']['status'] == LC.AVAILABLE
    assert {n for n, r in rows.items() if r['diagnostic']} == {'IDEAL_UPPER_BOUND'} == set(LC.DIAGNOSTIC_FAMILIES)
    assert set(rows) >= {'PID_IMPROVED', 'GS_PID', 'FF_PID', 'LQR', 'LQI', 'DOB', 'ADRC', 'COMPUTED_TORQUE', 'SMC',
                         'SUPER_TWISTING', 'IDEAL_UPPER_BOUND', 'MPC'}
    assert all(r['status'] in LC.STATUSES and r['reason'] for r in rows.values())
    assert all(LC.FAMILIES[n].factory is None for n, r in rows.items() if r['status'] in (LC.UNAVAILABLE, LC.FUTURE))
    # truthful registry: nothing reads AVAILABLE / EXECUTABLE unless its module is installed
    assert all(r['executable'] == (r['state'] in (LC.STATE_EXECUTABLE, LC.STATE_DIAGNOSTIC)) for r in rows.values())
    assert all(r['state'] == LC.STATE_PLANNED for r in rows.values() if r['status'] == LC.PLANNED)
    assert all(r['installed'] for r in rows.values() if r['state'] == LC.STATE_EXECUTABLE)


# ---------------------------------------------------------------------------------------- truth isolation
class _Probe(LB.LawBase):
    """PASSTHROUGH_PID that records what it was given."""
    def __init__(self, spec, ctx):
        self.inner = LB.PassthroughPID(LC.spec.LawSpec(family='PASSTHROUGH_PID'), ctx)
        self.family, self.seen = spec.family, []
        _Probe.made[spec.family] = self

    def step(self, sig):
        self.seen.append(sig)
        return self.inner.step(sig)

    def hold(self, sig):
        self.seen.append(sig)


def test_truth_reaches_only_a_diagnostic_family(monkeypatch):
    _Probe.made = {}
    monkeypatch.setitem(LC.FAMILIES, 'TEST_DIAG', LC.Family(LC.AVAILABLE, 'probe', _Probe))
    monkeypatch.setitem(LC.FAMILIES, 'TEST_DEPLOY', LC.Family(LC.AVAILABLE, 'probe', _Probe))
    monkeypatch.setattr(LC, 'DIAGNOSTIC_FAMILIES', frozenset({'IDEAL_UPPER_BOUND', 'TEST_DIAG'}))
    spec = GOLDEN['rows']['travel_aware_historical_binding']['spec']
    lab = _to_lab(_to_lab(spec, axes=('az',), family='TEST_DIAG'), axes=('el',), family='TEST_DEPLOY')
    rows, _, meta = _run(['MODERATE', 10., 225., None, .1], lab)
    diag, deploy = _Probe.made['TEST_DIAG'], _Probe.made['TEST_DEPLOY']
    assert len(diag.seen) == len(deploy.seen) >= 10
    assert all(s.truth is None for s in deploy.seen)
    for s in diag.seen:
        assert isinstance(s.truth, LB.Truth) and np.all(np.isfinite(s.truth.q)) and s.truth.wind_torque.shape == (2,)
        assert s.truth.base is not None and s.truth.state[14]/s.model.N == s.truth.q[0]
    assert all(s.attitude_hat is not None and len(s.gyro) == 3 and s.model is not None for s in deploy.seen)
    assert meta['advanced']['hook_labels']['az_controller_lab_warning'] == LC.DIAGNOSTIC_LABEL
    assert LC.DIAGNOSTIC_LABEL in meta['advanced']['controller_label']
    assert meta['advanced']['controller_lab']['axes']['az']['diagnostic'] is True


def _deployable_families():
    return [n for n, f in LC.FAMILIES.items() if f.status == LC.AVAILABLE and LC.installed(n) and not LC.is_diagnostic(n)]


@pytest.mark.parametrize('family', _deployable_families())
def test_corrupting_truth_leaves_every_deployable_law_unchanged(family, monkeypatch):
    """Rows of a run whose _advanced_tick state/rhs are corrupted before each Lab tick equal the clean rows (default params)."""
    spec = _to_lab(GOLDEN['rows']['travel_aware_historical_binding']['spec'], family=family)
    scenario = ['MODERATE', 10., 225., None, .1]
    try:
        clean, _, _ = _run(scenario, spec)
    except ValueError as exc:
        pytest.skip(f'{family}: default params do not design on the fixture ({exc})')
    original = LB.LabHooks._lab_tick

    def corrupted(self, t, visible):
        tick = getattr(self.scenario, '_advanced_tick', None)
        if isinstance(tick, dict):
            self.scenario._advanced_tick = dict(tick, state=np.full_like(np.asarray(tick['state'], float), 7.7),
                                                rhs=np.full_like(np.asarray(tick['rhs'], float), -3.3))
        return original(self, t, visible)

    monkeypatch.setattr(LB.LabHooks, '_lab_tick', corrupted)
    dirty, _, _ = _run(scenario, spec)
    assert dirty == clean


# ---------------------------------------------------------------------------------------- wind (lazy, instance-only)
def test_wind_none_leaves_the_scenario_wind_object_untouched():
    from marine_sat_sim.advanced.drivetrain import apply_advanced
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.drive_design import experiment as ex
    p = ex.project_for_spec(ex.scenario_spec('MODERATE', 10., 225., None, .1))
    sc = build_scenario(p); before = sc.wind
    apply_advanced(sc, AdvancedSpec(), p.dt_s)
    assert sc.wind is before


def test_wind_override_needs_the_module_and_a_valid_speed(monkeypatch):
    assert resolve(AdvancedSpec(wind=AdvancedWindSpec(speed_m_s=30.)), .002).spec.wind.speed_m_s == 30.
    with pytest.raises(ValueError, match='OUTSIDE REFERENCE ENVELOPE'):
        resolve(AdvancedSpec(wind=AdvancedWindSpec(speed_m_s=60.)), .002)
    monkeypatch.setitem(sys.modules, 'marine_sat_sim.advanced.wind', None)
    with pytest.raises(ValueError, match='advanced/wind.py is not available'):
        resolve(AdvancedSpec(wind=AdvancedWindSpec()), .002)
    resolve(AdvancedSpec(), .002)                                           # no wind: the module is never imported


def test_wind_override_replaces_the_wind_on_the_instance_only():
    from marine_sat_sim.advanced.drivetrain import apply_advanced
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.drive_design import experiment as ex
    p = ex.project_for_spec(ex.scenario_spec('MODERATE', 10., 225., None, .1))
    sc = build_scenario(p); before = sc.wind
    apply_advanced(sc, AdvancedSpec(wind=AdvancedWindSpec(speed_m_s=25., gust_gain=1., gust_seed=4)), p.dt_s)
    assert sc.wind is not before and sc.wind.speed_mps == 25.
    assert build_scenario(p).wind.speed_mps == before.speed_mps == 10.
    assert sc.configuration()['wind']['gust_seed'] == 4
    rows, _, meta = _run(['MODERATE', 10., 225., None, .1], dict(wind=dict(speed_m_s=25., gust_gain=1., gust_seed=4)))
    assert {'wind_mean_speed_mps', 'wind_gust_mps', 'wind_instant_speed_mps'} <= set(rows[-1])
    assert all(r['wind_speed_mps'] == 25. for r in rows) and meta['configuration']['wind']['speed_mps'] == 25.
    plain, _, _ = _run(['MODERATE', 10., 225., None, .1], {})
    assert not {'wind_mean_speed_mps', 'wind_gust_mps'} & set(plain[-1])

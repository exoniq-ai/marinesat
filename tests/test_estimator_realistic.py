"""REALISTIC_AIDED_EKF (advanced/realistic_aid.py) and the truth-use labels of every estimator (MASTER COMPLETION G-007 / G-015).

Measurement-model statistics (noise sigma, bias = constant + random walk, latency shift, dropout hold), truth isolation, EKF behaviour
(gyro-bias state, heading bias passes 1:1, latency compensation), determinism, labels / provenance, and the guards that nothing moved
for the existing kinds (dumps byte-identical, rows bit-identical, Phase-2 fingerprint reproduces)."""
import ast
import hashlib
import inspect
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from marine_sat_sim.advanced import estimator as E
from marine_sat_sim.advanced import realistic_aid as RA
from marine_sat_sim.advanced import sensor_aid as A
from marine_sat_sim.advanced.mode import AdvancedSpec
from marine_sat_sim.advanced.runner import run_spec_advanced
from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.drive_design import experiment as ex

G = RA.STANDARD_GRAVITY_M_S2
TICK = .01
PHASE2 = Path(__file__).resolve().parents[1]/'outputs'/'phase2_20261101'/'redteam_gui_adv_clean3'
PHASE2_AIDED_FINGERPRINT = 'e399c43329f712ecff6dca920727b61b3edcf19a354cf3b498ce477a7d32efe9'     # GOLDEN CHANGE 2026-11-12 (G-074): KBMS speed_max VERIFIED→ASSUMED label; values/rows unchanged (sealed record keeps 514a3320…61ea)
ROWS_BEFORE_AID = dict(HISTORICAL_CF='2fe955d2978ff265526119c8a97b3a16997d63db35c2569ebc47c96909355294',      # = tests/test_sensor_aid.py
                       AIDED_CF='59e56092d00edcb37a09cb9f14fc556a4492d659e9b7b1b56e2a8b2c7bda4295')
DUMP_BEFORE = {
    'HISTORICAL_CF': '{"kind": "HISTORICAL_CF", "tau_s": 5.0, "ki": null, "accel_aid": "SIMULATED_SHIP_KINEMATICS", "accel_aid_error_fraction": 0.1, '
                     '"init": "AIDED_ALIGNMENT", "ideal_command_columns": true}',
    'AIDED_CF': '{"kind": "AIDED_CF", "tau_s": 5.0, "ki": null, "accel_aid": "SIMULATED_SHIP_KINEMATICS", "accel_aid_error_fraction": 0.1, '
                '"init": "AIDED_ALIGNMENT", "ideal_command_columns": true}',
    'GROUND_TRUTH_DIAGNOSTIC': '{"kind": "GROUND_TRUTH_DIAGNOSTIC", "tau_s": 5.0, "ki": null, "accel_aid": "SIMULATED_SHIP_KINEMATICS", '
                               '"accel_aid_error_fraction": 0.1, "init": "AIDED_ALIGNMENT", "ideal_command_columns": true}'}
QUIET = dict(noise_std=0., bias_const=0., bias_rw=0., latency_s=0., dropout=0.)


def _channel(**kw):
    return RA.VelocityChannelSpec(**dict(QUIET, **kw))


def _heading(**kw):
    return RA.HeadingChannelSpec(**dict(QUIET, **kw))


def _realistic(velocity=None, heading=None, seed=5, **kw):
    return RA.RealisticAidSpec(velocity=velocity or _channel(), heading=heading or _heading(), seed=seed, **kw)


def _drive(channel, n, truth=lambda t: np.zeros(1), tick=TICK):
    out = []
    for k in range(n):
        t = k*tick
        out.append((t, channel.step(t, lambda: truth(t))))
    return out


# ------------------------------------------------------------------------------------------------ measurement model statistics
def test_white_noise_and_constant_bias_statistics():
    ch = RA.AidChannel(_channel(rate_hz=100., noise_std=.3, bias_const=.7), 1, seed=11, channel=1)
    z = np.array([o.value[0] for _, o in _drive(ch, 20000)])
    assert z.mean() == pytest.approx(.7, abs=.012)                     # 4 x sigma/sqrt(n)
    assert z.std() == pytest.approx(.3, rel=.03)                       # sigma of the sample std ~ 0.5 %


def test_bias_random_walk_increments_and_growth():
    q, n = .01, 20000
    ch = RA.AidChannel(_channel(rate_hz=100., bias_rw=q), 1, seed=12, channel=1)
    z = np.array([o.value[0] for _, o in _drive(ch, n)])
    assert z[0] == 0.                                                  # w_0 = 0
    assert np.diff(z).std() == pytest.approx(q*math.sqrt(TICK), rel=.03)
    finals = [RA.AidChannel(_channel(rate_hz=100., bias_rw=q), 1, seed=s, channel=1) for s in range(400)]
    ends = np.array([[o.value[0] for _, o in _drive(c, 101)][-1] for c in finals])
    assert ends.std() == pytest.approx(q*math.sqrt(100*TICK), rel=.12)  # var = q^2 N Ts after N = 100 samples (400 seeds)


def test_latency_shifts_every_sample_by_exactly_the_latency():
    ch = RA.AidChannel(_channel(rate_hz=10., latency_s=.05), 1, seed=1, channel=1)
    fresh = [(t, o) for t, o in _drive(ch, 101, truth=lambda t: np.array([t])) if o.fresh]
    assert fresh[0][0] == 0. and fresh[0][1].stamp_s == 0.               # PRESTART: first sample at t0
    for t, o in fresh[1:]:
        assert o.value[0] == pytest.approx(o.stamp_s, abs=1e-12)        # the value is the truth at the sample time
        assert t == pytest.approx(o.stamp_s+.05, abs=1e-9)              # released exactly one latency later
    assert len(fresh) == 10                                            # 0.1 .. 0.9 released, 1.0 still in the FIFO at t = 1.0


def test_dropout_holds_the_last_value_and_has_its_own_stream():
    spec = _channel(rate_hz=100., noise_std=.2, dropout=.3)
    out = _drive(RA.AidChannel(spec, 1, seed=3, channel=1), 5000)
    dropped = np.array([o.dropped for _, o in out])
    assert not dropped[0] and abs(dropped.mean()-.3) < .03
    for (_, prev), (_, o) in zip(out, out[1:]):
        if o.dropped:
            assert not o.fresh and o.value is prev.value and o.stamp_s == prev.stamp_s
        else:
            assert o.fresh
    clean = _drive(RA.AidChannel(spec.model_copy(update=dict(dropout=0.)), 1, seed=3, channel=1), 5000)
    kept = [(o, c) for (_, o), (_, c) in zip(out, clean) if not o.dropped]
    assert all(o.value[0] == c.value[0] for o, c in kept)              # dropout never shifts the noise stream


def test_heading_channel_is_in_degrees_and_wraps():
    rx = RA.RealisticAidReceiver(_realistic(heading=_heading(bias_const=1.)))
    s = np.zeros(18); s[5] = math.pi-math.radians(.5)
    h = rx.sample(0., s).heading.value[0]
    assert h == pytest.approx(-math.pi+math.radians(.5), abs=1e-12)


def test_receiver_streams_are_seeded_and_separate_from_the_scientific_rngs():
    st = np.random.get_state()
    spec = _realistic(velocity=_channel(noise_std=.1), heading=_heading(noise_std=.1), seed=9)
    a, b = RA.RealisticAidReceiver(spec), RA.RealisticAidReceiver(spec)
    c = RA.RealisticAidReceiver(spec.model_copy(update=dict(seed=10)))
    s = np.zeros(18)
    va = [a.sample(k*.1, s).velocity.value for k in range(5)]
    vb = [b.sample(k*.1, s).velocity.value for k in range(5)]
    vc = [c.sample(k*.1, s).velocity.value for k in range(5)]
    assert all(np.array_equal(x, y) for x, y in zip(va, vb)) and not np.array_equal(va[-1], vc[-1])
    assert all(np.array_equal(x, y) for x, y in zip(st, np.random.get_state()) if isinstance(x, np.ndarray))


# ------------------------------------------------------------------------------------------------ truth isolation
@pytest.mark.parametrize('call', [RA.AidedInsEkf.__init__, RA.AidedInsEkf.step, RA.AidedInsEkf.propagate, RA.AidedInsEkf.update_velocity,
                                  RA.AidedInsEkf.update_heading, RA.AidChannel.step])
def test_filter_signatures_carry_no_state_or_rhs(call):
    assert not set(inspect.signature(call).parameters) & {'state', 'rhs', 'scenario', 'truth_state', 'motion'}


def test_only_the_receiver_touches_state():
    tree = ast.parse(Path(RA.__file__).read_text(encoding='utf-8'))
    readers = set()

    def walk(node, owner):
        for child in ast.iter_child_nodes(node):
            inner = child.name if isinstance(child, (ast.ClassDef, ast.FunctionDef)) else owner
            if isinstance(child, ast.Name) and child.id in ('state', 'rhs'):
                readers.add(owner)
            if isinstance(child, ast.arg) and child.arg in ('state', 'rhs'):
                readers.add(owner)
            walk(child, inner)

    for top in tree.body:
        if isinstance(top, (ast.ClassDef, ast.FunctionDef)):
            walk(top, top.name)
    methods = {f.name for f in next(c for c in tree.body if isinstance(c, ast.ClassDef) and c.name == 'RealisticAidReceiver').body
               if isinstance(f, ast.FunctionDef)}
    assert readers and readers <= methods


# ------------------------------------------------------------------------------------------------ EKF behaviour (synthetic motion)
def _run_hook(spec, seconds, yaw_rate=0., gyro_bias=(0., 0., 0.), yaw0=.3):
    """Level vessel at rest turning at yaw_rate; returns (hook, [(t, roll, pitch, yaw, true yaw)])."""
    hook = E.make_attitude_hook(E.realistic_aided_spec(spec, ideal_command_columns=False), SimpleNamespace(), .002)
    out = []
    for k in range(int(round(seconds/TICK))+1):
        t = k*TICK
        s = np.zeros(18); s[5] = A.wrap_angle(yaw0+yaw_rate*t); s[11] = yaw_rate
        m = SimpleNamespace(time_s=t, measured_gyro=(gyro_bias[0], gyro_bias[1], yaw_rate+gyro_bias[2]), measured_specific_force=(0., 0., -G))
        out.append((t, *hook.attitude(t, s, None, m), s[5]))
    return hook, out


def test_gyro_bias_state_is_estimated_from_the_aids():
    """The plant gyro has no bias (G-015); the EKF bias state is exercised here with a synthetic biased gyro."""
    bias = (2e-4, -1.5e-4, 3e-4)
    hook, out = _run_hook(_realistic(), 120., gyro_bias=bias)
    assert np.allclose(hook.ekf.b, bias, atol=2e-5)
    t, roll, pitch, yaw, true = out[-1]
    assert abs(math.degrees(roll)) < .01 and abs(math.degrees(pitch)) < .01 and abs(math.degrees(A.wrap_angle(yaw-true))) < .01


def test_constant_heading_bias_passes_one_to_one_into_the_yaw():
    _, out = _run_hook(_realistic(heading=_heading(bias_const=.3)), 10.)
    t, roll, pitch, yaw, true = out[-1]
    assert math.degrees(A.wrap_angle(yaw-true)) == pytest.approx(.3, abs=.005)


@pytest.mark.parametrize('comp, lag_deg', [('NONE', -.57), ('STAMPED', 0.)])
def test_latency_compensation(comp, lag_deg):
    """Yaw rate 0.05 rad/s, heading latency 0.2 s: uncompensated the yaw lags by rate x latency; STAMPED removes it."""
    _, out = _run_hook(_realistic(heading=_heading(latency_s=.2), latency_compensation=comp), 20., yaw_rate=.05)
    err = np.degrees([A.wrap_angle(r[3]-r[4]) for r in out if r[0] >= 10.])
    assert err.mean() == pytest.approx(lag_deg, abs=.06)


def test_hook_is_deterministic_and_seeded():
    spec = RA.RealisticAidSpec(seed=4)
    a = _run_hook(spec, 5., yaw_rate=.02)[1]
    b = _run_hook(spec, 5., yaw_rate=.02)[1]
    c = _run_hook(spec.model_copy(update=dict(seed=5)), 5., yaw_rate=.02)[1]
    assert a == b and a != c


# ------------------------------------------------------------------------------------------------ spec, labels, provenance
def test_spec_validation_and_round_trip():
    spec = E.realistic_aided_spec()
    assert spec.kind == 'REALISTIC_AIDED_EKF' and spec.accel_aid == 'NONE' and spec.init == 'ACCELEROMETER'
    data = json.loads(json.dumps(spec.model_dump(mode='json')))
    assert E.EstimatorSpec.model_validate(data) == spec
    assert AdvancedSpec.model_validate(AdvancedSpec(estimator=spec).model_dump(mode='json')).estimator == spec
    for bad in (dict(kind='REALISTIC_AIDED_EKF', accel_aid='NONE', init='ACCELEROMETER'),
                dict(kind='REALISTIC_AIDED_EKF', realistic={}),
                dict(kind='REALISTIC_AIDED_EKF', accel_aid='NONE', init='ACCELEROMETER', realistic={}, tau_s=10.),
                dict(kind='AIDED_CF', realistic={}),
                dict(kind='REALISTIC_AIDED_EKF', accel_aid='NONE', init='ACCELEROMETER', realistic=dict(velocity=dict(dropout=1.)))):
        with pytest.raises(Exception):
            E.EstimatorSpec.model_validate(bad)


@pytest.mark.parametrize('kind', sorted(DUMP_BEFORE))
def test_existing_spec_dumps_are_byte_identical(kind):
    assert json.dumps(E.EstimatorSpec(kind=kind).model_dump(mode='json')) == DUMP_BEFORE[kind]
    assert 'realistic' not in E.sensor_aided_spec(A.aid_corner('MID')).model_dump(mode='json')


def test_provenance_tags_every_parameter():
    prov = E.realistic_aided_spec().provenance()
    for ch, cls in (('velocity', RA.VelocityChannelSpec), ('heading', RA.HeadingChannelSpec)):
        for name in ('rate_hz', 'noise_std', 'bias_const', 'bias_rw', 'latency_s', 'dropout'):
            tag, reason = prov[f'{ch}_{name}']
            assert tag == 'ASSUMED' and reason.startswith('ASSUMED') and reason == cls.REASONS[name]
    assert prov['ekf_gyro_noise_std_rad_s'] == ('DERIVED', RA.IMU_NOISE_LABEL)
    assert prov['ekf_latency_compensation'][0] == 'ASSUMED' and prov['ekf_measurement_model'][0] == 'MODEL LIMIT'
    user = E.realistic_aided_spec(RA.RealisticAidSpec(heading=RA.HeadingChannelSpec(bias_const=.02), gyro_noise_std_rad_s=1e-4)).provenance()
    assert user['heading_bias_const'][0] == 'USER' and user['heading_noise_std'][0] == 'ASSUMED' and user['ekf_gyro_noise_std_rad_s'][0] == 'USER'
    text = json.dumps(prov)
    assert 'datasheet' not in text.lower() and 'manufacturer' not in text.lower()


def test_imu_noise_is_derived_from_the_project_imu_or_labelled_fallback():
    from marine_sat_sim.sensors.imu import IMU, IMUParameters
    spec = RA.RealisticAidSpec()
    imu = IMU(IMUParameters(gyro_noise_std=3e-4, accelerometer_noise_std=4e-3, sample_rate_hz=200.))
    g, a, ts, source = RA.imu_noise(SimpleNamespace(imu=imu), spec)
    assert (g, a, ts, source) == (3e-4, 4e-3, 1/200., RA.IMU_NOISE_LABEL)
    g, a, ts, source = RA.imu_noise(SimpleNamespace(), spec)
    assert (g, a, source) == (RA.IMU_FALLBACK_GYRO, RA.IMU_FALLBACK_ACCEL, RA.IMU_FALLBACK_LABEL)
    g, *_ = RA.imu_noise(SimpleNamespace(imu=IMU(IMUParameters())), spec)
    assert g == RA.IMU_FLOOR_GYRO


def test_truth_use_labels_of_every_kind():
    tu = {k: E.EstimatorSpec(kind=k).truth_use() for k in ('HISTORICAL_CF', 'AIDED_CF', 'GROUND_TRUTH_DIAGNOSTIC')}
    assert tu['HISTORICAL_CF']['yaw'] == 'YAW FROM TRUTH state[5] (no heading sensor model)' == E.YAW_FROM_TRUTH
    assert 'YAW FROM TRUTH' in tu['HISTORICAL_CF']['status'] and tu['HISTORICAL_CF']['tilt'] == E.TILT_IMU_FILTER
    assert E.IDEAL_AID_LABEL in tu['AIDED_CF']['tilt'] and tu['AIDED_CF']['status'] == 'DIAGNOSTIC / NOT A SENSOR'
    assert 'DIAGNOSTIC ONLY — NOT A SENSOR' in tu['GROUND_TRUTH_DIAGNOSTIC']['tilt'] and tu['GROUND_TRUTH_DIAGNOSTIC']['status'] == 'DIAGNOSTIC / NOT A SENSOR'
    m0 = E.EstimatorSpec(kind='AIDED_CF', accel_aid='NONE', init='ACCELEROMETER').truth_use()
    assert m0['tilt'] == E.TILT_IMU_ONLY and m0['status'] == 'project sensors + YAW FROM TRUTH'
    exact = E.sensor_aided_spec(A.aid_corner('MID')).truth_use()
    heading = E.sensor_aided_spec(A.aid_corner('MID', heading=A.HeadingAidSpec(rate_hz=10., bias_deg=.5, noise_std_deg=.05, tau_s=5.))).truth_use()
    assert exact['yaw'] == E.YAW_FROM_TRUTH and exact['status'] == 'RESEARCH / SYNTHETIC AID + YAW FROM TRUTH'
    assert heading['yaw'] == E.YAW_SIM_HEADING_CF and heading['status'] == 'RESEARCH / SYNTHETIC AID'
    real = E.realistic_aided_spec().truth_use()
    assert 'TRUTH' not in real['tilt'] and 'TRUTH' not in real['yaw'] and real['status'] == 'RESEARCH / SYNTHETIC AID'
    for t in [*tu.values(), m0, exact, heading, real]:
        assert t['los'] == E.LOS_FROM_TRUTH and t['sensors'] == E.SENSORS_AS_PROJECT


def test_new_labels_stay_out_of_the_existing_identities():
    """truth_use() is presentation text: labels() / label() of the existing kinds carry no new key (stored fingerprints, golden manifests)."""
    for spec in (E.EstimatorSpec(), E.EstimatorSpec(kind='AIDED_CF'), E.EstimatorSpec(kind='GROUND_TRUTH_DIAGNOSTIC'),
                 E.sensor_aided_spec(A.aid_corner('MID'))):
        labels = E.make_attitude_hook(spec, SimpleNamespace(), .002).labels()
        assert not {'estimator_truth_use', 'estimator_measurement_model', 'estimator_imu_noise'} & set(labels)
    hook = E.make_attitude_hook(E.realistic_aided_spec(), SimpleNamespace(), .002)
    lab = hook.labels()
    assert lab['estimator_warning'] == RA.RESEARCH_LABEL and lab['estimator_warning'].startswith(rm.RESEARCH_AID_LABEL)
    assert lab['estimator_truth_use'] == hook.spec.truth_use() and lab['estimator_los_source'] == A.LOS_LABEL
    assert lab['estimator_yaw_source'] == RA.YAW_LABEL and lab['estimator_imu_noise']['source'] == RA.IMU_FALLBACK_LABEL
    assert 'GROUND_TRUTH' not in hook.spec.label() and 'GROUND_TRUTH' not in json.dumps(lab)     # run_context reads that word as the GT diagnostic


def test_manifest_and_export_carry_the_research_label():
    manifest = dict(model_mode=rm.ADVANCED, advanced_spec=dict(estimator=E.realistic_aided_spec().model_dump(mode='json')))
    assert rm.research_aid_label(manifest) == rm.RESEARCH_AID_LABEL and rm.diagnostic_label(manifest) is None
    hist = dict(model_mode=rm.ADVANCED, advanced_spec=dict(estimator=E.EstimatorSpec().model_dump(mode='json')))
    assert rm.research_aid_label(hist) is None


def test_aid_rate_above_the_control_tick_is_refused():
    with pytest.raises(ValueError):
        E.make_attitude_hook(E.realistic_aided_spec(_realistic(velocity=_channel(rate_hz=200.))), SimpleNamespace(sensor_ticks=5), .002)


# ------------------------------------------------------------------------------------------------ closed loop + guards
@pytest.fixture(scope='module')
def closed():
    spec = E.realistic_aided_spec(RA.RealisticAidSpec(seed=3))
    return [run_spec_advanced(ex.scenario_spec('HIGHEST', 20., 225., None, 1.), None, AdvancedSpec(estimator=spec)) for _ in range(2)]


def test_closed_loop_is_deterministic_labelled_and_numeric(closed):
    (rows, _, meta), (rows2, _, meta2) = closed
    keys = [k for k in rows[0] if not isinstance(rows[0][k], str)]
    assert np.array_equal(np.array([[float(r[k]) for k in keys] for r in rows]), np.array([[float(r[k]) for k in keys] for r in rows2]))
    last = rows[-1]
    assert last['estimator_columns_valid'] == 1. and last['estimator_is_ground_truth_diagnostic'] == 0.
    assert all(math.isfinite(float(last[k])) for k in keys)
    assert {'est_yaw_rad', 'attitude_error_yaw_rad', 'ekf_tilt_std_rad', 'aid_velocity_fresh', 'est_gyro_bias_z_rad_s'} <= set(last)
    adv = meta['advanced']
    assert RA.RESEARCH_LABEL in adv['estimator_label'] and adv['hook_labels']['estimator_warning'] == RA.RESEARCH_LABEL
    assert adv['hook_labels']['estimator_imu_noise']['source'] == RA.IMU_NOISE_LABEL         # the project IMU was found
    assert adv['resolved']['estimator']['kind'] == 'REALISTIC_AIDED_EKF'
    assert meta['identity']['fingerprint'] == meta2['identity']['fingerprint']


@pytest.mark.parametrize('kind', ['HISTORICAL_CF', 'AIDED_CF'])
def test_existing_rows_are_bit_identical(kind):
    if np.__version__ != '2.3.5':
        pytest.skip('hash recorded with numpy 2.3.5')
    rows, *_ = run_spec_advanced(ex.scenario_spec('HIGHEST', 20., 225., None, 2.), None, AdvancedSpec(estimator=E.EstimatorSpec(kind=kind)))
    keys = [k for k in rows[0] if not isinstance(rows[0][k], str)]
    table = np.array([[float(r[k]) for k in keys] for r in rows])
    assert hashlib.sha256(table.tobytes()).hexdigest() == ROWS_BEFORE_AID[kind]


def test_phase2_fingerprint_reproduces():
    from marine_sat_sim.advanced.drivetrain import apply_advanced
    from marine_sat_sim.advanced.fingerprint import advanced_identity
    from marine_sat_sim.advanced.mode import resolve
    from marine_sat_sim.application.project import Project
    from marine_sat_sim.drive_design.apply import configure
    from marine_sat_sim.engineering.compiler import compile_scenario
    from marine_sat_sim.engineering.importer import import_project
    if not (PHASE2/'redteam_gui.json').exists():
        pytest.skip('phase-2 evidence folder not present')
    spec = json.loads((PHASE2/'redteam_gui.json').read_text(encoding='utf-8'))['parity']['A_225_15']['headless']['advanced_spec']
    project = Project.model_validate_json((PHASE2/'config_A_225_15.json').read_text(encoding='utf-8'))
    config = configure(import_project(project), project)
    scenario = compile_scenario(config)
    resolved = resolve(spec, config.solver['dt_s'])
    apply_advanced(scenario, resolved, config.solver['dt_s'])
    assert advanced_identity(config, scenario, resolved)['fingerprint'] == PHASE2_AIDED_FINGERPRINT

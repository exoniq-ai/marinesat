"""SENSOR_AIDED_CF and advanced/sensor_aid.py: the simulated receiver is the only truth reader, a recorded sensor stream reproduces the
closed-loop estimate exactly, the offline replay reproduces the closed-loop command error, and nothing moves for the existing kinds
(rows bit-identical to the pre-aid code, EstimatorSpec dumps byte-identical)."""
import ast
import hashlib
import inspect
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from marine_sat_sim.advanced import estimator as E
from marine_sat_sim.advanced import sensor_aid as A
from marine_sat_sim.advanced.mode import AdvancedSpec
from marine_sat_sim.advanced.runner import run_spec_advanced
from marine_sat_sim.drive_design import experiment as ex
from marine_sat_sim.math.rotations import euler_rotation
from marine_sat_sim.satellite.geo import az_el

EXAMPLES = Path(__file__).resolve().parents[1]/'examples'
G = E.STANDARD_GRAVITY_M_S2
TICK = .01
SEA = dict(sea='HIGHEST', wind=20., wind_from=225., maneuver=None, duration_s=3., user_project=False)
# sha256 of the numeric rows of a 2 s HIGHEST run, recorded with the code before SENSOR_AIDED_CF existed (numpy 2.3.5, this machine's float path)
ROWS_BEFORE_AID = dict(HISTORICAL_CF='2fe955d2978ff265526119c8a97b3a16997d63db35c2569ebc47c96909355294',
                       AIDED_CF='59e56092d00edcb37a09cb9f14fc556a4492d659e9b7b1b56e2a8b2c7bda4295')
PHASE2 = Path(__file__).resolve().parents[1]/'outputs'/'phase2_20261101'/'redteam_gui_adv_clean3'
PHASE2_AIDED_FINGERPRINT = 'e399c43329f712ecff6dca920727b61b3edcf19a354cf3b498ce477a7d32efe9'     # GOLDEN CHANGE 2026-11-12 (G-074): KBMS speed_max VERIFIED→ASSUMED label; values/rows unchanged (sealed record keeps 514a3320…61ea)
PHASE2_AIDED_SEALED_FINGERPRINT = '514a3320069f01f3bff741781396692de83f2c7579454a1a75b97e97d10061ea'     # sealed in RUN-20261102-012544-bbf31754, historical
DUMP_BEFORE_AID = {
    'HISTORICAL_CF': '{"kind": "HISTORICAL_CF", "tau_s": 5.0, "ki": null, "accel_aid": "SIMULATED_SHIP_KINEMATICS", "accel_aid_error_fraction": 0.1, '
                     '"init": "AIDED_ALIGNMENT", "ideal_command_columns": true}',
    'AIDED_CF': '{"kind": "AIDED_CF", "tau_s": 5.0, "ki": null, "accel_aid": "SIMULATED_SHIP_KINEMATICS", "accel_aid_error_fraction": 0.1, '
                '"init": "AIDED_ALIGNMENT", "ideal_command_columns": true}'}


def _sweep():
    if str(EXAMPLES) not in sys.path:
        sys.path.insert(0, str(EXAMPLES))
    import aid_replay_sweep
    return aid_replay_sweep


def _quiet_velocity(**kw):
    return A.VelocityAidSpec(**dict(dict(rate_hz=10., noise_std_m_s=0., delay_s=0., omega_a_rad_s=2.), **kw))


def _aid(velocity=None, heading=None, seed=7):
    return A.SensorAidSpec(corner='SWEEP', velocity=velocity or _quiet_velocity(), heading=heading, seed=seed)


def _heading(**kw):
    return A.HeadingAidSpec(**dict(dict(rate_hz=10., bias_deg=0., noise_std_deg=0., tau_s=5.), **kw))


def _state(north=0., east=0., down=0., yaw=0.):
    """Level attitude at the given yaw: body velocity = R^T v_ned."""
    s = np.zeros(18); s[5] = yaw
    s[6:9] = euler_rotation(0., 0., yaw).T@np.array([north, east, down])
    return s


# ---------------------------------------------------------------------------------------- truth isolation
@pytest.mark.parametrize('call', [A.AlphaBetaFilter.update, A.AlphaBetaFilter.__init__, A.HeadingComplementaryFilter.update,
                                  A.HeadingComplementaryFilter.__init__, A.SensorAidedEstimator.step, A.SensorAidedEstimator.__init__])
def test_filter_signatures_carry_no_state_or_rhs(call):
    assert not set(inspect.signature(call).parameters) & {'state', 'rhs', 'scenario', 'truth', 'motion'}


def test_only_the_receiver_touches_state():
    tree = ast.parse(Path(A.__file__).read_text(encoding='utf-8'))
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
    methods = {f.name for f in next(c for c in tree.body if isinstance(c, ast.ClassDef) and c.name == 'SimulatedGnssReceiver').body
               if isinstance(f, ast.FunctionDef)}
    assert readers and readers <= methods


def test_rhs_is_never_read_by_the_sensor_arm():
    hook = E.make_attitude_hook(E.sensor_aided_spec(_aid(), ideal_command_columns=False), SimpleNamespace(), .002)
    m = SimpleNamespace(time_s=0., measured_gyro=(0., 0., 0.), measured_specific_force=(0., 0., -G))
    roll, pitch, yaw = hook.attitude(0., _state(), None, m)
    assert (roll, pitch, yaw) == (0., 0., 0.)


def test_m0_tilt_reads_no_truth():
    """AIDED_CF accel_aid NONE, init ACCELEROMETER: wrong truth state, same tilt (only the unused internal yaw changes, to rounding)."""
    spec = dict(kind='AIDED_CF', accel_aid='NONE', init='ACCELEROMETER', ideal_command_columns=False)
    a, b = E.make_attitude_hook(spec, SimpleNamespace(), .002), E.make_attitude_hook(spec, SimpleNamespace(), .002)
    rng = np.random.default_rng(3)
    for k in range(300):
        m = SimpleNamespace(time_s=k*TICK, measured_gyro=tuple(rng.normal(0, .02, 3)), measured_specific_force=tuple(rng.normal(0, .3, 3)+[.4, -.2, -G]))
        wrong = np.full(18, .7); wrong[5] = 2.1
        ra = a.attitude(k*TICK, np.zeros(18), None, m); rb = b.attitude(k*TICK, wrong, None, m)
        assert abs(ra[0]-rb[0]) < 1e-11 and abs(ra[1]-rb[1]) < 1e-11
    assert E.make_attitude_hook(spec, SimpleNamespace(), .002).spec.label() == (
        'AIDED_CF (quaternion Mahony, tau=5 s, ki=0.004 1/s^2, no acceleration aid, init ACCELEROMETER)')


# ---------------------------------------------------------------------------------------- receiver
def test_delay_fifo_releases_each_sample_after_exactly_the_delay():
    rx = A.SimulatedGnssReceiver(_aid(_quiet_velocity(rate_hz=10., delay_s=.05)))
    got = []
    for k in range(101):
        t = k*TICK
        s = rx.sample(t, _state(north=t))
        if s.velocity_ned is not None:
            got.append((round(t/TICK), s.velocity_ned[0]))
    # first sample at once (receiver locked before the run), then one every 10 ticks, 5 ticks late, carrying the value from 5 ticks ago
    assert got[0] == (0, 0.)
    assert [k for k, _ in got[1:]] == list(range(15, 101, 10))
    assert np.allclose([v-(k-5)*TICK for k, v in got[1:]], 0., atol=1e-12)


def test_zero_delay_sample_is_released_on_its_own_tick():
    rx = A.SimulatedGnssReceiver(_aid(_quiet_velocity(rate_hz=20.)))
    ticks = [k for k in range(41) if rx.sample(k*TICK, _state()).velocity_ned is not None]
    assert ticks == list(range(0, 41, 5))


def test_velocity_is_rotated_and_includes_the_lever_arm():
    s = np.zeros(18); s[3:6] = .1, -.2, 1.3; s[6:9] = 3., -1., .5; s[9:12] = .02, -.03, .05
    arm = np.array([1., 2., -5.])
    got = A.SimulatedGnssReceiver(_aid(), arm).sample(0., s).velocity_ned
    assert np.allclose(got, euler_rotation(*s[3:6])@(s[6:9]+np.cross(s[9:12], arm)), atol=1e-13)


def test_rotation_helpers_equal_euler_rotation():
    rng = np.random.default_rng(1)
    for _ in range(50):
        r, p, y = rng.uniform(-1.5, 1.5, 3); v = rng.normal(0, 5, 3)
        assert np.allclose(A.body_to_ned(r, p, y, v), euler_rotation(r, p, y)@v, atol=1e-13)
        assert np.allclose(A.ned_to_body(r, p, y, v), euler_rotation(r, p, y).T@v, atol=1e-13)


def test_own_rng_streams_leave_the_scientific_rngs_alone():
    from marine_sat_sim.sensors.imu import IMU, IMUParameters
    imu = IMU(IMUParameters(sample_rate_hz=100., seed=101, gyro_noise_std=2e-4))
    before = imu.rng.bit_generator.state
    np.random.seed(5); legacy = np.random.get_state()[1].copy()
    aid = A.aid_corner('PESS', seed=2, heading=_heading(noise_std_deg=.2))
    rx = A.SimulatedGnssReceiver(aid)
    for k in range(100):
        rx.sample(k*TICK, _state())
    assert imu.rng.bit_generator.state == before and np.array_equal(np.random.get_state()[1], legacy)


def _velocities(aid, n=4000):
    rx = A.SimulatedGnssReceiver(aid)
    out = [rx.sample(k*TICK, _state()).velocity_ned for k in range(n)]
    return np.array([v for v in out if v is not None])


def test_noise_is_seeded_and_gauss_markov_uses_its_own_stream():
    white = _velocities(_aid(_quiet_velocity(noise_std_m_s=.05)))
    assert np.array_equal(white, _velocities(_aid(_quiet_velocity(noise_std_m_s=.05))))
    assert not np.array_equal(white, _velocities(_aid(_quiet_velocity(noise_std_m_s=.05), seed=8)))
    assert np.abs(white.std(axis=0)-.05).max() < .006
    both = _velocities(_aid(_quiet_velocity(noise_std_m_s=.05, gm_std_m_s=.02, gm_tau_s=60.)))
    gm = both-white                                   # the white draws did not move: what is left is the Gauss-Markov part alone
    lag = np.mean(gm[1:]*gm[:-1])/np.mean(gm*gm)
    assert lag == pytest.approx(math.exp(-.1/60.), abs=.02)
    assert not np.allclose(gm, 0.)


def test_gauss_markov_is_stationary():
    aid = _aid(_quiet_velocity(rate_hz=100., gm_std_m_s=.02, gm_tau_s=.5))
    v = _velocities(aid, 40000)
    assert v.std() == pytest.approx(.02, rel=.06)


def test_band_is_first_order_and_off_by_default():
    assert _quiet_velocity().band_hz is None
    bw = 2*math.pi*.5
    rx = A.SimulatedGnssReceiver(_aid(_quiet_velocity(rate_hz=100., band_hz=.5)))
    rx.sample(0., _state())
    for k in range(1, 51):
        s = rx.sample(k*TICK, _state(north=1.))
    assert s.velocity_ned[0] == pytest.approx(1.-math.exp(-bw*.5), abs=1e-3)


def test_time_reversal_is_refused():
    rx = A.SimulatedGnssReceiver(_aid())
    rx.sample(1., _state())
    with pytest.raises(ValueError):
        rx.sample(.5, _state())


# ---------------------------------------------------------------------------------------- filters
@pytest.mark.parametrize('omega,ts', [(1., .05), (2., .1), (4., 1.)])
def test_alpha_beta_is_a_double_pole_at_exp_minus_omega_ts(omega, ts):
    p = math.exp(-omega*ts); alpha, beta = 1-p*p, (1-p)**2
    error_matrix = np.array([[(1-alpha), ts*(1-alpha)], [-beta/ts, 1-beta]])      # (v_err, a_err) after a correction
    assert np.allclose(np.linalg.eigvals(error_matrix).real, p, atol=2e-6)


def test_alpha_beta_tracks_a_constant_acceleration():
    f = A.AlphaBetaFilter(2.); a = np.array([.3, -.2, .1])
    for k in range(200):
        out = f.update(k*.1, a*k*.1)
    assert np.allclose(out, a, atol=1e-9)


def test_alpha_beta_has_the_designed_low_frequency_response():
    w, ts, omega = .6, .01, 2.
    f = A.AlphaBetaFilter(omega); t = np.arange(0, 40., ts); out = np.empty(t.size)
    for k, x in enumerate(t):
        out[k] = f.update(float(x), [math.sin(w*x), 0., 0.])[0]
    h = 1j*w*omega**2/(1j*w+omega)**2                                           # continuous equivalent: s w^2/(s+w)^2
    tail = t > 20.
    want = np.abs(h)*np.sin(w*t+np.angle(h))
    assert np.abs(out[tail]-want[tail]).max() < .01*w


def test_alpha_beta_holds_on_a_repeated_time_and_refuses_reversal():
    f = A.AlphaBetaFilter(2.)
    f.update(0., [0, 0, 0]); first = f.update(.1, [.1, 0, 0]).copy()
    assert np.array_equal(f.update(.1, [9., 0, 0]), first)
    with pytest.raises(ValueError):
        f.update(.05, [0, 0, 0])


def test_heading_filter_propagates_with_the_gyro_between_measurements():
    f = A.HeadingComplementaryFilter(5.)
    f.update(0., [0, 0, .1], 0., 0., 1.)
    for k in range(1, 101):
        yaw = f.update(k*TICK, [0, 0, .1], 0., 0., None)
    assert yaw == pytest.approx(1.+.1, abs=1e-12)


def test_heading_filter_converges_to_a_measurement_with_tau_and_wraps():
    tau, h = 5., .1
    f = A.HeadingComplementaryFilter(tau)
    f.update(0., [0, 0, 0], 0., 0., math.pi-.01)
    for k in range(1, 51):                                                     # 5 s of 0.1 s measurements across +/-180
        yaw = f.update(k*h, [0, 0, 0], 0., 0., -math.pi+.03)
    assert yaw-(math.pi-.01) == pytest.approx(.04*(1.-math.exp(-1.)), abs=1e-6)


def test_heading_filter_needs_a_first_measurement():
    with pytest.raises(ValueError):
        A.HeadingComplementaryFilter(5.).update(0., [0, 0, 0], None, None, None)


def test_compensation_uses_the_estimate_not_truth():
    """With a known a_n, f_comp must equal f - R_hat^T a_n for the estimator's own roll, pitch and yaw."""
    aid = _aid(_quiet_velocity(rate_hz=100.))
    seen = {}

    class Tilt:
        def update(self, t, gyro, f_raw, f_comp, yaw):
            seen.update(f_comp=np.array(f_comp), yaw=yaw)
            return .1, -.05

    est = A.SensorAidedEstimator(aid, Tilt())
    f = np.array([.2, .1, -G])
    est.step(0., np.zeros(3), f, A.AidSample(0., np.zeros(3), None, .4))
    assert np.array_equal(seen['f_comp'], f)                                    # first sample: no attitude and a_n is zero
    est.alpha_beta.accel = np.array([1., 2., 3.])
    est.step(.01, np.zeros(3), f, A.AidSample(.01, None, None, .9))
    assert np.allclose(seen['f_comp'], f-euler_rotation(.1, -.05, .9).T@[1., 2., 3.], atol=1e-13)


# ---------------------------------------------------------------------------------------- specification
def test_no_sensor_default_exists():
    with pytest.raises(Exception):
        E.EstimatorSpec(kind='SENSOR_AIDED_CF')
    with pytest.raises(Exception):
        A.VelocityAidSpec()
    with pytest.raises(Exception):
        A.HeadingAidSpec()
    with pytest.raises(Exception):
        A.SensorAidSpec(corner='MID', velocity=_quiet_velocity())               # seed is explicit too
    assert E.EstimatorSpec().kind == 'HISTORICAL_CF' and E.EstimatorSpec().aid is None


def test_truth_derived_aid_cannot_ride_along():
    aid = A.aid_corner('MID')
    with pytest.raises(Exception):
        E.EstimatorSpec(kind='SENSOR_AIDED_CF', aid=aid)                        # default accel_aid is the truth-derived one
    with pytest.raises(Exception):
        E.EstimatorSpec(kind='SENSOR_AIDED_CF', accel_aid='NONE', aid=aid)      # default init uses the aided alignment
    for kind in ('HISTORICAL_CF', 'AIDED_CF', 'GROUND_TRUTH_DIAGNOSTIC'):
        with pytest.raises(Exception):
            E.EstimatorSpec(kind=kind, aid=aid)
    with pytest.raises(Exception):
        A.VelocityAidSpec(rate_hz=1., noise_std_m_s=0., delay_s=0., omega_a_rad_s=1., gm_std_m_s=.02)   # GM sigma without a time constant


def test_aid_rate_above_the_control_tick_is_refused():
    aid = _aid(_quiet_velocity(rate_hz=200.))
    with pytest.raises(ValueError):
        E.make_attitude_hook(E.sensor_aided_spec(aid), SimpleNamespace(sensor_ticks=5), .002)
    E.make_attitude_hook(E.sensor_aided_spec(_aid(_quiet_velocity(rate_hz=100.))), SimpleNamespace(sensor_ticks=5), .002)


def test_corners_are_the_stated_values():
    c = {k: A.aid_corner(k).velocity for k in A.AID_CORNERS}
    assert (c['OPT'].rate_hz, c['OPT'].noise_std_m_s, c['OPT'].delay_s, c['OPT'].gm_std_m_s) == (20., .01, 0., 0.)
    assert (c['MID'].rate_hz, c['MID'].noise_std_m_s, c['MID'].delay_s, c['MID'].gm_std_m_s) == (10., .05, .05, 0.)
    assert (c['PESS'].rate_hz, c['PESS'].noise_std_m_s, c['PESS'].delay_s, c['PESS'].gm_std_m_s, c['PESS'].gm_tau_s) == (5., .2, .2, .02, 60.)
    assert all(v.omega_a_rad_s == 2. and v.band_hz is None for v in c.values()) and A.CORNER_TAU_S == 5.


@pytest.mark.parametrize('kind', ['HISTORICAL_CF', 'AIDED_CF'])
def test_old_spec_dump_is_byte_identical(kind):
    spec = E.EstimatorSpec(kind=kind)
    assert json.dumps(spec.model_dump(mode='json')) == DUMP_BEFORE_AID[kind]
    assert json.dumps(json.loads(spec.model_dump_json())) == DUMP_BEFORE_AID[kind]
    nested = AdvancedSpec(estimator=spec).model_dump(mode='json')['estimator']
    assert json.dumps(nested) == DUMP_BEFORE_AID[kind]


def test_new_spec_round_trips():
    spec = E.sensor_aided_spec(A.aid_corner('PESS', seed=4, heading=_heading(bias_deg=.25)))
    data = json.loads(json.dumps(spec.model_dump(mode='json')))
    assert data['aid']['velocity']['gm_tau_s'] == 60. and E.EstimatorSpec.model_validate(data) == spec
    assert AdvancedSpec.model_validate(AdvancedSpec(estimator=spec).model_dump(mode='json')).estimator == spec


def test_labels_and_provenance():
    hook = E.make_attitude_hook(E.sensor_aided_spec(A.aid_corner('MID')), SimpleNamespace(), .002)
    lab = hook.labels()
    assert A.RESEARCH_LABEL in hook.label and A.RESEARCH_LABEL in lab['estimator_kind'] and lab['estimator_warning'] == A.RESEARCH_LABEL
    assert lab['estimator_yaw_source'] == A.EXACT_YAW_LABEL and 'EXACT YAW' in lab['estimator_yaw_source']
    assert lab['estimator_los_source'] == A.LOS_LABEL and 'TRUTH' in lab['estimator_los_source'] and 'GEO' in lab['estimator_los_source']
    prov = hook.spec.provenance()
    assert prov['aid_noise_std_m_s'][1] == 'MTi-680G record value, unverified; 1σ white ASSUMED'
    assert prov['aid_rate_hz'] == prov['aid_delay_s'] == prov['aid_omega_a_rad_s'] == ('ASSUMED', A.NO_DATA_LABEL)
    assert prov['aid_band_hz'][0] == 'NOT MODELLED'
    assert E.sensor_aided_spec(A.aid_corner('OPT')).provenance()['aid_noise_std_m_s'][1] == A.NO_DATA_LABEL
    heading = E.make_attitude_hook(E.sensor_aided_spec(A.aid_corner('MID', heading=_heading(bias_deg=.5))), SimpleNamespace(), .002)
    assert heading.labels()['estimator_yaw_source'] == A.HEADING_YAW_LABEL
    assert 'VERIFY AGAINST PDF' in heading.spec.provenance()['heading_bias_deg'][1]
    ideal = E.EstimatorSpec(kind='AIDED_CF')
    shown = E.make_attitude_hook(ideal, SimpleNamespace(), .002).labels()
    assert 'IDEAL TRUTH-DERIVED AID — DIAGNOSTIC / NOT A SENSOR' in ideal.display_label() and shown['estimator_display_label'] == ideal.display_label()
    assert E.IDEAL_AID_LABEL not in ideal.label() and E.IDEAL_AID_LABEL not in ideal.aid_error_label()    # both are inside the run identity
    assert 'estimator_warning' not in shown and E.EstimatorSpec().display_label() == E.EstimatorSpec().label()
    assert 'GROUND_TRUTH' not in ideal.display_label()                          # run_context reads that word as the GT diagnostic


def test_columns_numeric_stable_and_finite():
    hook = E.make_attitude_hook(E.sensor_aided_spec(_aid(heading=_heading()), ideal_command_columns=False), SimpleNamespace(), .002)
    before = hook.columns(0.)
    assert before['estimator_columns_valid'] == 0. and {'est_yaw_rad', 'attitude_error_yaw_rad', 'aid_accel_n_m_s2'} <= set(before)
    m = SimpleNamespace(time_s=0., measured_gyro=(0., 0., 0.), measured_specific_force=(0., 0., -G))
    hook.attitude(0., _state(yaw=1.), None, m)
    after = hook.columns(0.)
    assert set(after) == set(before) and after['estimator_columns_valid'] == 1.
    assert all(type(v) is float and math.isfinite(v) for v in after.values())
    assert hook.columns(0.)['attitude_error_yaw_rad'] == pytest.approx(0., abs=1e-12)


# ---------------------------------------------------------------------------------------- closed loop
def _closed(estimator, seconds=SEA['duration_s']):
    """Closed-loop run; returns rows, metadata and the sensor stream the estimator core received."""
    log = []
    original = A.SensorAidedEstimator.step

    def recording(self, imu_time_s, gyro, f_raw, sample):
        log.append((imu_time_s, np.array(gyro), np.array(f_raw), sample))
        return original(self, imu_time_s, gyro, f_raw, sample)

    A.SensorAidedEstimator.step = recording
    try:
        rows, p, meta = run_spec_advanced(ex.scenario_spec(SEA['sea'], SEA['wind'], SEA['wind_from'], None, seconds), None, AdvancedSpec(estimator=estimator))
    finally:
        A.SensorAidedEstimator.step = original
    return rows, p, meta, log


@pytest.fixture(scope='module')
def stream():
    sweep = _sweep()
    s, p = sweep.build_scenario_for(SEA)
    return sweep.stream_from_scenario(s, SEA['duration_s'], p.dt_s)


@pytest.fixture(scope='module')
def m1_run():
    spec = E.sensor_aided_spec(A.aid_corner('MID', seed=3))
    return (spec, *_closed(spec))


@pytest.fixture(scope='module')
def m2_run():
    spec = E.sensor_aided_spec(A.aid_corner('PESS', seed=4, heading=_heading(bias_deg=.5, noise_std_deg=.05)))
    return (spec, *_closed(spec))


def _control_rows(rows):
    return rows[::5]                                                            # 2 ms rows, 100 Hz control tick


@pytest.mark.parametrize('name', ['m1_run', 'm2_run'])
def test_recorded_sensor_stream_reproduces_the_closed_loop_estimate(name, request):
    spec, rows, _, _, log = request.getfixturevalue(name)
    core = A.SensorAidedEstimator(spec.aid, E.AidedComplementaryFilter(spec.kp, spec.ki_effective, spec.init))
    replayed = np.array([core.step(*entry) for entry in log])
    ctl = _control_rows(rows)
    assert len(log) == len(ctl)
    assert np.abs(replayed[:, 0]-[r['est_roll_rad'] for r in ctl]).max() == 0.0
    assert np.abs(replayed[:, 1]-[r['est_pitch_rad'] for r in ctl]).max() == 0.0
    assert np.abs(replayed[:, 2]-[r['est_yaw_rad'] for r in ctl]).max() == 0.0


@pytest.mark.parametrize('name', ['m1_run', 'm2_run'])
def test_replay_command_error_matches_the_closed_loop(name, request, stream):
    sweep = _sweep()
    spec, rows, *_ = request.getfixturevalue(name)
    rpy = sweep.replay(stream, spec)
    ctl = _control_rows(rows)
    assert np.abs(sweep.command_error_deg(stream, rpy)-[r['attitude_command_error_deg'] for r in ctl]).max() <= 1e-9
    assert np.abs(rpy[:, 0]-[r['est_roll_rad'] for r in ctl]).max() < 1e-11


def test_replay_of_the_existing_kinds_matches_their_filters(stream):
    sweep = _sweep()
    historical = sweep.replay(stream, E.EstimatorSpec())
    assert np.array_equal(historical[:, 0], stream['hist_roll']) and np.array_equal(historical[:, 2], stream['state'][:, 5])


def test_estimated_yaw_enters_the_command(m2_run, stream):
    """drivetrain.py forms the target from the hook's (roll, pitch, yaw): the estimated yaw reaches the command, and the error column sees it."""
    spec, rows, *_ = m2_run
    ctl = _control_rows(rows)
    P = stream['pedestal']
    with_estimate, with_truth_yaw = [], []
    for k, r in enumerate(ctl):
        target = np.array([r['command_target_azimuth_rad'], r['command_target_elevation_rad']])
        est = az_el(P.T@euler_rotation(r['est_roll_rad'], r['est_pitch_rad'], r['est_yaw_rad']).T@stream['los'][k])
        truth_yaw = az_el(P.T@euler_rotation(r['est_roll_rad'], r['est_pitch_rad'], stream['state'][k, 5]).T@stream['los'][k])
        with_estimate.append(np.abs(target-est).max()); with_truth_yaw.append(np.abs(target-truth_yaw).max())
    assert max(with_estimate) < 1e-11
    assert np.degrees(with_truth_yaw[-1]) > .05
    assert math.degrees(ctl[-1]['attitude_error_yaw_rad']) == pytest.approx(.5, abs=.05)     # the first measurement already carries the bias


def test_exact_yaw_arm_keeps_truth_yaw_and_says_so(m1_run):
    spec, rows, _, meta, _ = m1_run
    assert all(abs(r['attitude_error_yaw_rad']) == 0. for r in _control_rows(rows))
    labels = meta['advanced']['hook_labels']
    assert labels['estimator_yaw_source'] == A.EXACT_YAW_LABEL


def test_metadata_carries_the_research_label_and_a_distinct_identity(m1_run, m2_run):
    for _, _, _, meta, _ in (m1_run, m2_run):
        adv = meta['advanced']
        assert A.RESEARCH_LABEL in adv['estimator_label'] and adv['hook_labels']['estimator_warning'] == A.RESEARCH_LABEL
        assert adv['resolved']['estimator']['kind'] == 'SENSOR_AIDED_CF'
        assert adv['hook_labels']['estimator_los_source'] == A.LOS_LABEL
    assert m1_run[3]['identity']['fingerprint'] != m2_run[3]['identity']['fingerprint']


def test_phase2_aided_cf_record_reproduces_its_fingerprint():
    """Stored project + stored spec through the path of examples/redteam_phase2.py::headless_run give the fingerprint sealed in that run;
    the ideal-aid wording stays in the metadata and out of the identity."""
    from marine_sat_sim.advanced.drivetrain import apply_advanced
    from marine_sat_sim.advanced.fingerprint import advanced_identity, payload
    from marine_sat_sim.advanced.mode import resolve
    from marine_sat_sim.application.project import Project
    from marine_sat_sim.drive_design.apply import configure
    from marine_sat_sim.engineering.compiler import compile_scenario
    from marine_sat_sim.engineering.importer import import_project
    run = PHASE2/'headless_runs'/'RUN-20261102-012544-bbf31754'
    if not run.exists():
        pytest.skip('phase-2 evidence folder not present')
    meta = json.loads((run/'metadata.json').read_text(encoding='utf-8'))
    assert meta['identities']['advanced']['fingerprint'] == PHASE2_AIDED_SEALED_FINGERPRINT
    assert meta['advanced']['resolved']['estimator']['kind'] == 'AIDED_CF'
    spec = json.loads((PHASE2/'redteam_gui.json').read_text(encoding='utf-8'))['parity']['A_225_15']['headless']['advanced_spec']
    project = Project.model_validate_json((PHASE2/'config_A_225_15.json').read_text(encoding='utf-8'))
    config = configure(import_project(project), project)
    scenario = compile_scenario(config)
    resolved = resolve(spec, config.solver['dt_s'])
    apply_advanced(scenario, resolved, config.solver['dt_s'])
    assert advanced_identity(config, scenario, resolved)['fingerprint'] == PHASE2_AIDED_FINGERPRINT
    assert scenario._advanced_hooks.labels['estimator_display_label'].endswith(E.IDEAL_AID_LABEL)
    assert 'estimator_display_label' not in payload(config, scenario, resolved)['effective']['advanced_mode']['hook_labels']


@pytest.mark.parametrize('kind', ['HISTORICAL_CF', 'AIDED_CF'])
def test_existing_rows_are_bit_identical_to_the_code_before_the_aid(kind):
    if np.__version__ != '2.3.5':
        pytest.skip('hash recorded with numpy 2.3.5')
    rows, *_ = run_spec_advanced(ex.scenario_spec('HIGHEST', 20., 225., None, 2.), None, AdvancedSpec(estimator=E.EstimatorSpec(kind=kind)))
    keys = [k for k in rows[0] if not isinstance(rows[0][k], str)]
    table = np.array([[float(r[k]) for k in keys] for r in rows])
    assert hashlib.sha256(table.tobytes()).hexdigest() == ROWS_BEFORE_AID[kind]

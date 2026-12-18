"""ADVANCED ENGINEERING MODE — attitude estimator (advanced/estimator.py).

HISTORICAL_CF is a delegation to the existing IMU (bit-identical, offline and closed loop); AIDED_CF beats it on a
recorded HIGHEST-sea motion segment; with eps = 0 and noise-free inputs AIDED_CF converges to truth; the ground-truth
diagnostic is labelled and never default; quaternion stays normalised; a 359 -> 0 deg yaw wrap causes no tilt jump."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from marine_sat_sim.advanced import estimator as E
from marine_sat_sim.math.rotations import euler_rotation
from marine_sat_sim.sensors.imu import IMU, IMUParameters, IMUMeasurement

G = E.STANDARD_GRAVITY_M_S2


def _scenario(sea, T, record=None):
    from marine_sat_sim.drive_design import experiment as ex, apply as da
    from marine_sat_sim.application.service import build_scenario
    p = ex.project_for_spec(ex.scenario_spec(sea, 20., 225., None, T), record)
    s = build_scenario(p)
    if record is not None:
        da.apply_to_scenario(s, record)
    return p, s


@pytest.fixture(scope='module')
def highest():
    """HIGHEST sea (Hs 4 m, Tp 10 s), wind 20 m/s FROM 225 deg; trajectory long enough for a large-motion window."""
    return _scenario('HIGHEST', 48.)


def _replay(s, hook, t0, t1, nonoise=False, imu=None):
    """Exact 100 Hz replay of what the control tick feeds the IMU (scenario.py::sample_and_control)."""
    prm = s.imu.parameters.model_dump()
    if nonoise:
        prm.update(gyro_noise_std=0., accelerometer_noise_std=0.)
    imu = imu or IMU(IMUParameters(**prm))
    out = []
    for k in range(int(round(t0/.01)), int(round(t1/.01))+1):
        t = k*.01
        st, dv = s.motion.sample(t)
        state = s.initial_state.copy(); state[:12] = st
        m = imu.sample(t, st[3:6], st[9:12], dv[6:9]+np.cross(st[9:12], st[6:9]))
        roll, pitch, yaw = hook.attitude(t, state, dv, m)
        out.append((t, m, state, roll, pitch, yaw))
    return out


def _assert_numeric(cols):
    """Telemetry rows must be numeric only and finite (core engine rejects non-finite values)."""
    for k, v in cols.items():
        assert type(v) is float and math.isfinite(v), (k, v)


def _err_rms(rows):
    e = np.array([[r[3]-r[2][3], r[4]-r[2][4]] for r in rows])
    return np.degrees(np.sqrt(np.mean(e**2, axis=0)))


def test_historical_cf_is_a_bit_identical_delegation(highest):
    _, s = highest
    hook = E.make_attitude_hook({}, s, .002)
    assert hook.spec.kind == 'HISTORICAL_CF'
    for t, m, state, roll, pitch, yaw in _replay(s, hook, 0., 2.):
        assert roll == m.roll and pitch == m.pitch and yaw == state[5]


def test_historical_cf_closed_loop_rows_bit_identical():
    """A faithful hooked copy of the control tick with the HISTORICAL_CF hook reproduces the stock rows exactly."""
    from marine_sat_sim.satellite.geo import az_el
    from marine_sat_sim.core.simulation_engine import SimulationEngine
    keys = ('pointing_error_deg', 'antenna_azimuth_rad', 'antenna_elevation_rad', 'command_target_azimuth_rad', 'az_motor_voltage_V', 'el_motor_current_A')

    def run(hooked):
        p, s = _scenario('HIGHEST', .4)
        if hooked:
            hook = E.make_attitude_hook(E.EstimatorSpec(kind='HISTORICAL_CF'), s, p.dt_s)

            def tick(tick, t, state):
                s._accepted_time = t
                if tick % s.sensor_ticks:
                    return
                rhs = s.vessel_rhs(t, state)
                s.imu_sample = s.imu.sample(t, state[3:6], state[9:12], rhs[6:9]+np.cross(state[9:12], state[6:9]))
                s.encoder_samples = [e.sample(t, state[14+3*k]/s.axes[k].gearbox.ratio) for k, e in enumerate(s.encoders)]
                s.current_samples = [c.sample(t, state[12+3*k]) for k, c in enumerate(s.current_sensors)]
                los, _, visible = s.geometry(state, t)
                r = euler_rotation(*hook.attitude(t, state, rhs, s.imu_sample))
                s.target = az_el(s.pedestal.rotation.T@r.T@los)
                s.commands = np.array([pid.update(s.target[k], s.encoder_samples[k].measured_value) if visible else 0
                                       for k, pid in enumerate(s.controllers)])
            s.sample_and_control = tick
        res = SimulationEngine(p.dt_s, p.duration_s).run(s)
        rows = res.rows if hasattr(res, 'rows') else res
        return np.array([[float(r[k]) for k in keys] for r in rows])
    a, b = run(False), run(True)
    assert a.shape == b.shape and np.array_equal(a, b)


def test_aided_cf_error_much_smaller_than_historical_on_highest_segment(highest):
    _, s = highest
    # scored: 10 s large-motion window 38-48 s of the HIGHEST sea; both filters start at 28 s (warm-up = 2 tau of
    # AIDED_CF, so the eps-scaled initial-alignment transient is not scored; HISTORICAL tau 0.5 s is warm long before)
    warm, t0, t1 = 28., 38., 48.
    hist = _replay(s, E.make_attitude_hook({}, s, .002), warm, t1)
    aided = _replay(s, E.make_attitude_hook(dict(kind='AIDED_CF', ideal_command_columns=False), s, .002), warm, t1)
    for a, b in zip(hist, aided):                                      # same IMU samples (same seed, same draws)
        assert a[1].measured_gyro == b[1].measured_gyro and a[1].measured_specific_force == b[1].measured_specific_force
    hist = [r for r in hist if r[0] >= t0-1e-9]; aided = [r for r in aided if r[0] >= t0-1e-9]
    rh, ra = _err_rms(hist), _err_rms(aided)
    assert rh.max() > 1.0                                              # the historical filter is acceleration-biased here
    assert np.all(ra < 0.2*rh) and ra.max() < 0.5


def test_aided_cf_eps0_noise_free_converges_to_truth(highest):
    _, s = highest
    hook = E.make_attitude_hook(dict(kind='AIDED_CF', accel_aid_error_fraction=0., ideal_command_columns=False), s, .002)
    rows = _replay(s, hook, 0., 20., nonoise=True)
    e = np.degrees([[r[3]-r[2][3], r[4]-r[2][4]] for r in rows])
    assert np.abs(e).max() < 0.05
    assert np.allclose(hook.filter.bias, 0., atol=1e-4)


def test_aid_is_the_accelerometer_model_input(highest):
    """a_trans used by the aid equals what the scenario passes to imu.sample (rhs[6:9] + omega x v)."""
    _, s = highest
    hook = E.make_attitude_hook(dict(kind='AIDED_CF'), s, .002)
    for t, m, state, *_ in _replay(s, E.make_attitude_hook({}, s, .002), 10., 10.5, nonoise=True):
        _, dv = s.motion.sample(t)
        a = hook.translational_acceleration_body(state, dv)
        expected = np.array(m.true_specific_force)+euler_rotation(*state[3:6]).T@np.array([0., 0., G])
        assert np.allclose(a, expected, atol=1e-12)


def test_ground_truth_is_labelled_diagnostic_and_never_default(highest):
    _, s = highest
    assert E.EstimatorSpec().kind == 'HISTORICAL_CF'
    hook = E.make_attitude_hook(dict(kind='GROUND_TRUTH_DIAGNOSTIC'), s, .002)
    rows = _replay(s, hook, 5., 5.2)
    assert all(r[3] == r[2][3] and r[4] == r[2][4] for r in rows)
    cols, labels = hook.columns(5.2), hook.labels()
    _assert_numeric(cols)
    assert cols['estimator_is_ground_truth_diagnostic'] == 1.0
    assert 'DIAGNOSTIC ONLY — NOT A SENSOR' in labels['estimator_kind'] and labels['estimator_warning'] == 'DIAGNOSTIC ONLY — NOT A SENSOR'
    assert hook.spec.provenance()['kind'][1] == 'DIAGNOSTIC ONLY — NOT A SENSOR'
    assert labels['model_mode'] == 'ADVANCED ENGINEERING MODE'


def test_columns_and_labels(highest):
    _, s = highest
    hook = E.make_attitude_hook(dict(kind='AIDED_CF'), s, .002)
    before = hook.columns(0.)                                          # before the first tick: finite sentinels, invalid
    _assert_numeric(before)
    assert before['estimator_columns_valid'] == 0.0
    _replay(s, hook, 0., .1)
    c = hook.columns(.1)
    _assert_numeric(c)
    assert set(c) == set(before) and c['estimator_columns_valid'] == 1.0
    for k in ('est_roll_rad', 'est_pitch_rad', 'attitude_error_roll_rad', 'attitude_error_pitch_rad',
              'truth_command_azimuth_rad', 'attitude_command_error_deg'):
        assert k in c
    lab = hook.labels()
    assert 'ASSUMED AID ERROR' in lab['estimator_aid_error_label'] and 'not a product spec' in lab['estimator_aid_error_label']
    assert 'AIDED_CF' in lab['estimator_kind']
    for kind in ('HISTORICAL_CF', 'GROUND_TRUTH_DIAGNOSTIC'):
        _assert_numeric(E.make_attitude_hook(dict(kind=kind), s, .002).columns(0.))
    prov = hook.spec.provenance()
    assert prov['tau_s'][0] == 'ASSUMED' and prov['ki'][0] == 'DERIVED' and prov['accel_aid_error_fraction'][0] == 'ASSUMED'
    assert hook.spec.ki_effective == pytest.approx((1/5.)**2*.1)


def test_spec_validation():
    with pytest.raises(Exception):
        E.EstimatorSpec(kind='AIDED_CF', unknown_field=1)
    with pytest.raises(Exception):
        E.EstimatorSpec(kind='AIDED_CF', accel_aid='NONE', init='AIDED_ALIGNMENT')
    with pytest.raises(Exception):
        E.EstimatorSpec(kind='KALMAN')
    E.EstimatorSpec(kind='AIDED_CF', accel_aid='NONE', init='ACCELEROMETER')


def test_quaternion_convention_and_normalisation():
    for r, p, y in [(.1, -.2, .3), (.5, .4, -2.9), (-.3, .1, 6.2)]:
        q = E.quat_from_euler(r, p, y)
        assert np.allclose(E.quat_to_matrix(q), euler_rotation(r, p, y), atol=1e-14)
        assert np.allclose(E.tilt_from_down(E.down_in_body(q)), (r, p), atol=1e-14)
        f = -G*euler_rotation(r, p, y).T@np.array([0, 0, 1.])
        assert np.allclose(E.tilt_from_specific_force(f), (r, p), atol=1e-14)
    filt = E.AidedComplementaryFilter(kp=.2, ki=.004)
    rng = np.random.default_rng(0)
    filt.update(0., np.zeros(3), [0, 0, -G], [0, 0, -G], 0.)
    for k in range(1, 2000):
        filt.update(k*.01, rng.normal(0, .5, 3), rng.normal(0, 2, 3)+[0, 0, -G], rng.normal(0, 2, 3)+[0, 0, -G], 0.)
        assert abs(np.linalg.norm(filt.q)-1.) < 1e-12


def _synthetic_measurement(t, roll, pitch, yaw_rate):
    """Constant tilt, pure heading rotation: body rates E^-1 [0, 0, yaw_rate]; specific force = -g R^T e3."""
    w = np.array([-math.sin(pitch), math.sin(roll)*math.cos(pitch), math.cos(roll)*math.cos(pitch)])*yaw_rate
    f = -G*euler_rotation(roll, pitch, 0.).T@np.array([0., 0., 1.])
    return IMUMeasurement(t, tuple(w), tuple(w), tuple(f), tuple(f), roll, pitch, 0., 0.)


def test_yaw_wrap_359_to_0_causes_no_tilt_discontinuity():
    roll, pitch, rate = math.radians(8.), math.radians(-5.), math.radians(10.)
    hook = E.make_attitude_hook(dict(kind='AIDED_CF', accel_aid='NONE', init='ACCELEROMETER', ideal_command_columns=False),
                                SimpleNamespace(), .002)
    yaw0 = math.radians(355.)
    prev = None
    for k in range(200):                                              # 2 s at 10 deg/s: 355 -> 375 (wraps through 0)
        t = k*.01; yaw = (yaw0+rate*t) % (2*math.pi)
        state = np.zeros(18); state[3:6] = roll, pitch, yaw
        out = hook.attitude(t, state, np.zeros(12), _synthetic_measurement(t, roll, pitch, rate))
        assert out[2] == yaw                                          # exact yaw aid passes through
        assert abs(out[0]-roll) < 1e-9 and abs(out[1]-pitch) < 1e-9
        if prev is not None:
            assert abs(out[0]-prev[0]) < 1e-9 and abs(out[1]-prev[1]) < 1e-9
        prev = out

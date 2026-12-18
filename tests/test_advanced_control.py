"""ADVANCED ENGINEERING MODE — per-axis command shaping, stop-aware anti-windup, linear design (advanced/control.py).

Unwrap picks the in-travel equivalent and never commands outside the usable travel; keep-out hysteresis; the
ROOT_CAUSE HIGHEST+20 AZ wrap at 44.55 s (estimated command 179.84 deg -> -178.1 deg while the joint sits at the +180 deg
stop) on a synthetic sequence: historical gives a ~ -2*pi error step and -831 V, travel-aware does not; integrator
freezes at a stop; design_axis poles agree with the roots of the independently derived characteristic polynomial."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from marine_sat_sim.advanced import control as C
from marine_sat_sim.control.pid import PID, PIDParameters

D = math.radians
PI = math.pi
# candidate drive of p2/root/ROOT_CAUSE.md (design_record KBMS-35X01-A / PLE080 i=5) — gains as logged there
CANDIDATE_PID = dict(kp=219.56962025316454, ki=516.745100973704, kd=1.2115936689453217, sample_time_s=.01,
                     lower=-831.384387633061, upper=831.384387633061)


def _fake_scenario(travel=((-PI, PI), (0., PI/2)), pid=CANDIDATE_PID):
    axes = [SimpleNamespace(parameters=SimpleNamespace(minimum_rad=lo, maximum_rad=hi)) for lo, hi in travel]
    return SimpleNamespace(axes=axes, controllers=[PID(PIDParameters(**pid)) for _ in travel])


def test_historical_pid_is_identity_and_touches_nothing():
    s = _fake_scenario(); params = [c.parameters for c in s.controllers]
    h = C.make_command_hooks({}, {}, s, .002)
    for target, meas in [(3.1, 3.0), (-3.12, 3.13), (.2, .1)]:
        for k in range(2):
            assert h.command(k, target, meas, 0.) == target
        h.after_tick(0., s)
    assert all(c.parameters is p for c, p in zip(s.controllers, params))
    cols = h.columns(0.)
    _assert_numeric(cols)
    assert cols['az_kinematic_unreachable'] == 0.0 and 'HISTORICAL_PID' in h.labels()['az_controller_kind']
    with pytest.raises(Exception):
        C.AxisControlSpec(kind='HISTORICAL_PID', az_unwrap='TRAVEL_AWARE')
    with pytest.raises(Exception):
        C.AxisControlSpec(kind='TRAVEL_AWARE_PID', bogus=1)


def test_unwrap_never_commands_outside_usable_travel_and_keeps_equivalence():
    rng = np.random.default_rng(1)
    for lo, hi in [(-PI, PI), (D(-270), D(270)), (D(-200), D(100))]:
        b = C.DEFAULT_KEEP_OUT_RAD
        sel = C.TravelAwareCommand(lo, hi, b, C.DEFAULT_HYSTERESIS_RAD, periodic=True)
        meas = 0.
        for _ in range(3000):
            target = rng.uniform(-PI, PI)
            meas = float(np.clip(meas+rng.normal(0, .3), lo, hi))
            cmd = sel(target, meas)
            assert lo+b-1e-12 <= cmd <= hi-b+1e-12
            if not sel.unreachable and lo+b+C.DEFAULT_HYSTERESIS_RAD <= cmd <= hi-b-C.DEFAULT_HYSTERESIS_RAD:
                assert abs(math.remainder(cmd-target, 2*PI)) < 1e-9


def test_unwrap_selects_equivalent_closest_to_joint_with_switching_hysteresis():
    sel = C.TravelAwareCommand(D(-270), D(270), D(2), D(1), periodic=True)    # cable-wrap travel: two equivalents
    assert sel(D(170), D(150)) == pytest.approx(D(170))
    assert sel(D(-170), D(170)) == pytest.approx(D(190))                         # crosses +-180 without a 2*pi jump
    sel = C.TravelAwareCommand(D(-270), D(270), D(2), D(1), periodic=True)
    assert sel(D(0), D(-180.2)) == pytest.approx(D(-360+360))                    # candidates 0 / -360(out) / +360(out)
    sel = C.TravelAwareCommand(D(-270), D(270), D(2), D(1), periodic=True)
    sel(D(90), D(-90.))                                                          # equidistant start picks one branch
    first = sel.branch
    for m in (-90.3, -89.7, -90.4, -89.6):                                       # dithering joint: no branch chatter
        sel(D(90), D(m)); assert sel.branch == first


def test_keep_out_hysteresis_and_unreachable_flag():
    sel = C.TravelAwareCommand(-PI, PI, D(2), D(1), periodic=True)
    seq = list(np.arange(170., 179.5, .25))+list(np.arange(179.5, 170., -.25))
    flags, cmds = [], []
    meas = D(170.)
    for a in seq:
        cmds.append(math.degrees(sel(D(a), meas))); flags.append(sel.unreachable)
        meas = D(cmds[-1])
    up = [a for a, f in zip(seq, flags) if f]
    first_on = seq[flags.index(True)]
    last_on = max(i for i, f in enumerate(flags) if f)
    assert first_on > 178. - 1e-9 and min(up) >= 177. - 1e-9                     # sets beyond 178, clears below 177
    assert seq[last_on+1] < 177.+1e-9
    assert max(cmds) <= 178.+1e-9


def _wrap_sequence():
    """Synthetic replica of ROOT_CAUSE §3: estimated AZ command 170 -> 179.84 deg (44.0-44.54 s) then wraps to
    -178.1 deg (44.55 s, joint at the +180 deg stop) and stays across the wrap until 45 s."""
    t = np.round(np.arange(44., 45., .01), 2)
    cmd = np.where(t < 44.55, np.interp(t, [44., 44.54], [D(170.), D(179.84)]), D(-178.1))
    return t, cmd


@pytest.mark.parametrize('travel_aware', [False, True])
def test_root_cause_az_wrap_at_44p5s_is_avoided_by_unwrap(travel_aware):
    s = _fake_scenario()
    spec = C.AxisControlSpec.travel_aware() if travel_aware else C.AxisControlSpec()
    h = C.make_command_hooks(spec, spec, s, .002)
    pid = s.controllers[0]
    t, cmd = _wrap_sequence()
    meas = D(170.)
    errors, volts = [], []
    for ti, c in zip(t, cmd):
        meas_k = min(meas, PI) if ti < 44.55 else PI                           # joint pinned at the +180 deg stop
        target = h.command(0, float(c), meas_k, float(ti))
        volts.append(pid.update(target, meas_k)); errors.append(target-meas_k)
        h.after_tick(float(ti), s)
        meas = target if ti < 44.55 else meas
    errors = np.degrees(errors)
    if not travel_aware:
        assert errors.min() < -350.                                              # the ~ -2*pi error step
        assert min(volts) == pytest.approx(CANDIDATE_PID['lower'])               # PID slams to -831 V
    else:
        assert np.abs(errors).max() < 5.                                          # no error step at the wrap
        assert min(volts) > .5*CANDIDATE_PID['lower']                             # never the full reverse rail
        assert h.columns(45.)['az_kinematic_unreachable'] == 1.0                  # honestly flagged
        assert 'KINEMATICALLY UNREACHABLE' in h.labels()['kinematic_unreachable_flag_meaning']
        assert h.columns(45.)['az_commanded_joint_rad'] == pytest.approx(PI-C.DEFAULT_KEEP_OUT_RAD)


def test_stop_aware_anti_windup_freezes_integrator_and_restores_parameters():
    s = _fake_scenario()
    spec = C.AxisControlSpec(kind='TRAVEL_AWARE_PID', stop_aware_anti_windup=True)  # EL: no unwrap, only anti-windup
    h = C.make_command_hooks(C.AxisControlSpec(), spec, s, .002)
    pid = s.controllers[1]; original = pid.parameters
    pid.integral = 3.0
    # joint 89.5 deg inside the 2 deg keep-out of the 90 deg stop; target 89.9 deg pushes further in -> frozen
    target = h.command(1, D(89.9), D(89.5), 0.)
    assert pid.parameters.ki == 0. and h.columns(0.)['el_integrator_frozen'] == 1.0
    pid.update(target, D(89.5)); h.after_tick(0., s)
    assert pid.integral == 3.0 and pid.parameters is original
    # pushing AWAY from the stop -> integrates normally
    target = h.command(1, D(85.), D(89.5), .01)
    assert h.columns(.01)['el_integrator_frozen'] == 0.0
    pid.update(target, D(89.5)); h.after_tick(.01, s)
    assert pid.integral < 3.0
    # far from any stop -> never frozen
    assert not C.should_freeze_integrator(D(45.), D(60.), 0., PI/2, D(2))
    assert C.should_freeze_integrator(D(1.), D(-3.), 0., PI/2, D(2))


def _assert_numeric(cols):
    for k, v in cols.items():
        assert type(v) is float and math.isfinite(v), (k, v)


def test_columns_numeric_finite_with_validity_flag_when_satellite_not_visible():
    s = _fake_scenario(); ta = C.AxisControlSpec.travel_aware()
    h = C.make_command_hooks(ta, ta, s, .002)
    c = h.columns(0.); _assert_numeric(c)                                     # before any tick: sentinels, invalid
    assert c['az_command_valid'] == 0.0 and c['el_command_valid'] == 0.0
    h.command(0, D(160.), D(159.), 0.); h.command(1, D(40.), D(41.), 0.); h.after_tick(0., s)
    c = h.columns(0.); _assert_numeric(c); assert c['az_command_valid'] == 1.0 and c['el_command_valid'] == 1.0
    h.after_tick(.01, s)                                                      # not visible: tick without command() calls
    c = h.columns(.01); _assert_numeric(c); assert c['az_command_valid'] == 0.0 and c['el_command_valid'] == 0.0
    assert all(isinstance(v, (str, dict)) for v in h.labels().values())


def test_travel_margin_is_instantaneous_distance_to_nearest_stop():
    s = _fake_scenario(); h = C.make_command_hooks(C.AxisControlSpec.travel_aware(), C.AxisControlSpec.travel_aware(), s, .002)
    h.command(0, D(160.), D(160.), 0.); h.command(1, D(10.), D(10.), 0.)
    c = h.columns(0.)
    assert c['az_travel_margin_rad'] == pytest.approx(D(20.)) and c['el_travel_margin_rad'] == pytest.approx(D(10.))


def _char_poly_roots(kp, ki, kd, K, N, R, L, J, tf):
    """Independent derivation: plant theta/V = KN / (s[(Ls+R)Js + (KN)^2]); controller with derivative on measurement
    through 1/(tf s + 1):  V = -(kp + ki/s) theta - kd s/(tf s + 1) theta.  Characteristic polynomial
      s^2 (tf s + 1)(L J s^2 + R J s + (KN)^2) + KN[(kp s + ki)(tf s + 1) + kd s^2] = 0."""
    KN = K*N
    lhs = np.polymul(np.polymul([1., 0., 0.], [tf, 1.]), [L*J, R*J, KN*KN])
    rhs = KN*np.polyadd(np.polymul([kp, ki], [tf, 1.]), [kd, 0., 0.])
    return np.roots(np.polyadd(lhs, rhs))


@pytest.mark.parametrize('J_load,J_rotor,K,R,L,N,V', [
    (.8, 1.7e-4, 2.37, 1.5*4.13, 1.5*.032, 5., 831.4),       # KBMS-35X01-A DC-equivalent, PLE080 i=5 (az-like load)
    (.6, 1.7e-4, 2.37, 1.5*4.13, 1.5*.032, 5., 831.4),       # el-like load
    (.8, 2e-3, .2, 2., .04, 10., 24.)])                       # protected fixture motor
def test_design_axis_poles_match_independent_characteristic_polynomial(J_load, J_rotor, K, R, L, N, V):
    d = C.design_axis(J_load, J_rotor, K, R, L, N, V)
    J = J_load+J_rotor*N*N
    assert d['effective_inertia_kg_m2'] == pytest.approx(J)                  # reflected rotor inertia INCLUDED
    assert d['effective_inertia_terms']['reflected'] == pytest.approx(J_rotor*N*N)
    ref = _char_poly_roots(d['kp'], d['ki'], d['kd'], K, N, R, L, J, d['derivative_filter_s'])
    got = np.array(d['poles_complex'])
    key = lambda z: (round(z.real, 6), round(z.imag, 6))
    a, b = sorted(got, key=key), sorted(ref, key=key)
    assert np.allclose(a, b, rtol=1e-6, atol=1e-6*max(abs(z) for z in b))
    assert d['stable'] and d['lower'] == -V and d['upper'] == V
    assert d['labels']['targets'][0] == 'ASSUMED'


def test_design_axis_az_el_independent_and_rotor_changes_gains():
    az = C.design_axis(.8, 1.7e-4, 2.37, 6.195, .048, 5., 831.4, axis='az')
    el = C.design_axis(.6, 1.7e-4, 2.37, 6.195, .048, 5., 831.4, axis='el')
    heavy = C.design_axis(.8, 1.7e-2, 2.37, 6.195, .048, 5., 831.4, axis='az')
    assert az['kd'] != el['kd'] and heavy['effective_inertia_kg_m2'] > az['effective_inertia_kg_m2'] and heavy['kd'] != az['kd']


def test_controller_factory():
    s = _fake_scenario(); pid = s.controllers[0]
    assert C.controller_factory(C.AxisControlSpec(), pid) is pid
    g = C.AxisControlSpec(kind='TRAVEL_AWARE_PID', gains=dict(kp=10., ki=1., kd=.1, lower=-48., upper=48.))
    new = C.controller_factory(g, pid)
    assert new is not pid and new.parameters.kp == 10. and new.parameters.upper == 48. and new.parameters.angular is False
    d = C.design_axis(.8, 1.7e-4, 2.37, 6.195, .048, 5., 831.4)
    new = C.controller_factory(C.AxisControlSpec(), pid, gains=d)
    assert new.parameters.kp == pytest.approx(d['kp'])

"""Controller Lab U1 (advanced/controllers/model.py, reference.py; DESIGN §1).

The analytic per-axis design model (forms A, A-QS, B) against a central-difference Jacobian of the executable plant.solve
(fixed base, gravity and wind off, at rest), the ZOH against scipy, the actuator map and window against the executable drive,
and a cross-check of the historical binding against control_study.linearize.design_lqr (differences are reported with
record_property: gravity / wind stiffness, Coulomb slope and inter-axis coupling are outside the per-axis model).
Command filter and rate estimator: exact step response, ramp / parabola convergence, wrap handling, PID derivative identity."""
import json
import math

import numpy as np
import pytest
from scipy.signal import cont2discrete

from marine_sat_sim.advanced.controllers import model as LM
from marine_sat_sim.advanced.controllers import reference as LR
from marine_sat_sim.advanced.controllers.spec import ReferenceSpec
from marine_sat_sim.advanced.drivetrain import apply_advanced
from marine_sat_sim.advanced.mode import AXES, resolve
from marine_sat_sim.antenna.moving_base import BaseMotion
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.control.pid import PID, PIDParameters
from marine_sat_sim.drive_design import experiment as ex

KBMS = 'reference.kollmorgen.kbms-35x01-a'
RE40 = 'manufacturer.maxon.148877'
TORQUE_GAINS = dict(kind='TRAVEL_AWARE_PID', stop_aware_anti_windup=True, gains=dict(kp=600., ki=60., kd=20., lower=-10., upper=10.))
FORMS = {   # name -> (advanced spec per axis, numerics)
    'historical_A': ({}, {}),
    'RE40_A_substep': (dict(motor=dict(record_id=RE40, fidelity='A'), drive=dict(bus_voltage_V=48.)), dict(integrator='SUBSTEP')),
    'RE40_A-QS': (dict(motor=dict(record_id=RE40, fidelity='A-QS'), drive=dict(bus_voltage_V=48.)), {}),
    'KBMS_B': (dict(motor=dict(record_id=KBMS, fidelity='B'), controller=TORQUE_GAINS), {}),
}
EPS = dict(theta=1e-6, w=1e-6, i=1e-3, u=1e-3)


def _scenario(name):
    axis, numerics = FORMS[name]
    p = ex.project_for_spec(ex.scenario_spec('MODERATE', 10., 225., None, .1))
    sc = build_scenario(p)
    resolved = resolve(dict(az=axis, el=axis, numerics=numerics), p.dt_s)
    apply_advanced(sc, resolved, p.dt_s)
    return sc, resolved


def _models(sc, resolved):
    return [LM.axis_model(sc, k, resolved.axes[a], .01) for k, a in enumerate(AXES)]


def _plant_rates(sc, theta, w, i, u):
    """(qdd, di/dt) of the executable plant at joint coordinates, fixed base, gravity and wind off."""
    N = sc.plant.ratios
    x = np.zeros(6)
    for j in range(2):
        x[3*j], x[3*j+1], x[3*j+2] = i[j], w[j]*N[j], theta[j]*N[j]
    out = sc.plant.solve(x, np.asarray(u, float), BaseMotion.fixed((0., 0., 0.)), None)
    return np.array(out['qdd']), np.array(out['derivative'])[[0, 3]]


def _jacobian(sc, q0):
    """Central differences at rest (theta = q0, w = i = u = 0): {var: (dqdd/dvar_j (2x2 cols j), ddi/dvar_j)}."""
    base = dict(theta=np.array(q0, float), w=np.zeros(2), i=np.zeros(2), u=np.zeros(2))
    out = {}
    for var, eps in EPS.items():
        dq, di = np.zeros((2, 2)), np.zeros((2, 2))
        for j in range(2):
            plus = {k: v.copy() for k, v in base.items()}; minus = {k: v.copy() for k, v in base.items()}
            plus[var][j] += eps; minus[var][j] -= eps
            qp, ip = _plant_rates(sc, **plus); qm, im = _plant_rates(sc, **minus)
            dq[:, j] = (qp-qm)/(2*eps); di[:, j] = (ip-im)/(2*eps)
        out[var] = (dq, di)
    return out


@pytest.mark.parametrize('name', list(FORMS))
def test_analytic_model_matches_the_plant_jacobian(name, record_property):
    sc, resolved = _scenario(name)
    models = _models(sc, resolved)
    form = models[0].form
    assert form == {'historical_A': 'A', 'RE40_A_substep': 'A', 'RE40_A-QS': 'A-QS', 'KBMS_B': 'B'}[name]
    q0 = models[0].q0
    J = _jacobian(sc, q0)
    M = models[0].mass_matrix(q0)
    torque = {var: M@J[var][0] for var in J}             # M dqdd/dvar: torque coefficients, own axis only
    report = {}
    for k, m in enumerate(models):
        A, B, E, C = m.continuous(q0, w0=0.)
        Jk = M[k, k]
        assert Jk == pytest.approx(m.J(q0), rel=0, abs=0) and m.J_load(q0) == pytest.approx(Jk - m.J_axial*m.N**2)
        own = dict(theta=A[1, 0]*Jk, w=A[1, 1]*Jk, i=(A[1, 2]*Jk if form == 'A' else 0.), u=B[1, 0]*Jk)
        for var, coeff in own.items():
            assert torque[var][k, k] == pytest.approx(coeff, rel=1e-6, abs=1e-9), (k, var)
            assert abs(torque[var][1-k, k]) <= 1e-6*max(1., abs(coeff)), (k, var)        # torque enters only its own axis
        assert E[1, 0] == pytest.approx(1/Jk) and C[0, 0] == 1.
        if form == 'A':
            di = {var: J[var][1][k, k] for var in J}
            assert di['i'] == pytest.approx(A[2, 2], rel=1e-6) and di['w'] == pytest.approx(A[2, 1], rel=1e-6)
            assert di['u'] == pytest.approx(B[2, 0], rel=1e-6) and abs(di['theta']) < 1e-6
            assert A[2, 2] == -m.R/m.L and A[2, 1] == -m.K*m.N/m.L
        # per-axis approximation: the executable plant's direct gain is (M^-1)_kk, the model uses 1/M_kk
        direct = np.linalg.inv(M)[k, k]
        c = m.coupling(q0)
        assert 1/(Jk*direct) == pytest.approx(1-c*c, rel=1e-12)
        report[m.axis] = dict(form=form, J=Jk, coupling=c, per_axis_gain_error=1-1/(Jk*direct))
    record_property('lab_model_jacobian', json.dumps(report))


@pytest.mark.parametrize('name', list(FORMS))
def test_zoh_matches_scipy(name):
    sc, resolved = _scenario(name)
    for m in _models(sc, resolved):
        A, B, E, C = m.continuous()
        Ad, Bd, Ed, _ = m.discrete()
        ref = cont2discrete((A, np.hstack([B, E]), C, np.zeros((1, 2))), .01, method='zoh')
        assert np.allclose(Ad, ref[0], rtol=1e-12, atol=1e-14) and np.allclose(np.hstack([Bd, Ed]), ref[1], rtol=1e-10, atol=1e-16)
        assert max(abs(np.linalg.eigvals(Ad))) <= 1+1e-12
        json.dumps(m.summary(), allow_nan=False)


@pytest.mark.parametrize('name', ['RE40_A-QS', 'KBMS_B'])
def test_actuator_map_produces_the_demanded_joint_torque(name):
    sc, resolved = _scenario(name)
    models = _models(sc, resolved)
    rng = np.random.default_rng(5)
    for _ in range(20):
        w = rng.uniform(-.3, .3, 2)
        tau = rng.uniform(-.2, .2, 2)*np.array([abs(m.window(0.)[1])*(m.K*m.N/m.R if m.form == 'A-QS' else m.N) for m in models])
        u = np.array([m.actuator(tau[k], w[k]) for k, m in enumerate(models)])
        assert all(m.window(w[k])[0] <= u[k] <= m.window(w[k])[1] for k, m in enumerate(models))
        qdd, _ = _plant_rates(sc, models[0].q0, w, np.zeros(2), u)
        mass, bias = models[0].terms(models[0].q0, w, BaseMotion.fixed((0., 0., 0.)))      # Coriolis/centripetal at w
        applied = mass@qdd + bias + np.array([m.friction(w[k]) for k, m in enumerate(models)])
        assert np.allclose(applied, tau, rtol=1e-9, atol=1e-9)


def test_current_window_is_the_executable_current_limit():
    sc, resolved = _scenario('RE40_A-QS')
    for k, m in enumerate(_models(sc, resolved)):
        motor = sc.plant.motors[k]
        assert m.I_lim == motor.limiter.parameters.current_limit_A and m.V_bus == motor.parameters.voltage_limit_V
        for w in (0., .5, -.5):
            lo, hi = m.window(w)
            if abs(hi) < m.V_bus:
                assert motor.current(hi, w*m.N) == pytest.approx(m.I_lim, rel=1e-12)
                assert motor.current(hi+1., w*m.N) == pytest.approx(m.I_lim, rel=1e-12)        # beyond the window: clamped
            if abs(lo) < m.V_bus:
                assert motor.current(lo, w*m.N) == pytest.approx(-m.I_lim, rel=1e-12)
        emf_beyond = (m.V_bus + 2*m.R*m.I_lim)/(m.K*m.N)
        assert m.window(emf_beyond) == (m.V_bus, m.V_bus) and m.window(-emf_beyond) == (-m.V_bus, -m.V_bus)


def test_model_is_read_only_and_level_b_has_no_electrical_values():
    sc, resolved = _scenario('KBMS_B')
    m = _models(sc, resolved)[0]
    assert (m.K, m.R, m.L, m.V_bus, m.I_lim) == (None, None, None, None, None) and m.output_unit == 'N m (motor shaft)'
    assert m.u_limit == (-m.T_peak, m.T_peak) and m.window(3.) == m.u_limit and m.actuator(2*m.N, 9.) == 2.
    with pytest.raises(AttributeError):
        m.mechanism.foo = 1
    with pytest.raises(Exception):
        m.N = 3.
    assert not hasattr(m.mechanism, 'bodies')


def test_historical_binding_against_design_lqr(record_property):
    """design_lqr linearizes the full coupled plant (gravity, steady wind, tanh slope at rest) in motor coordinates. The electrical
    rows and the angle kinematics agree exactly; the current-to-acceleration gain differs by the coupling factor 1 - c^2 exactly;
    the rest is reported (not part of the per-axis model by design)."""
    from marine_sat_sim.control_study.benchmark import CASES, case_project
    from marine_sat_sim.control_study.linearize import design_lqr
    sc = build_scenario(case_project(CASES[1], 0.02))
    design = design_lqr(sc)
    report = {}
    for k in range(2):
        m = LM.axis_model(sc, k, None, design.sample_time_s)
        N = m.N; s = slice(3*k, 3*k+3)
        A, B, _, _ = m.continuous(w0=0.)
        Ablk, Bblk = design.A[s, s], design.B[s, k]
        assert Ablk[0, 0] == pytest.approx(A[2, 2], rel=1e-6) and Ablk[0, 1]*N == pytest.approx(A[2, 1], rel=1e-6)
        assert Bblk[0] == pytest.approx(B[2, 0], rel=1e-6) and Ablk[2, 1] == pytest.approx(A[0, 1], abs=1e-9)
        c = m.coupling()
        ratio = A[1, 2]*N/Ablk[1, 0]
        assert ratio == pytest.approx(1-c*c, abs=1e-5)
        Ad, Bd, _, _ = m.discrete(w0=0.)
        report[m.axis] = dict(coupling=c, current_gain_ratio_model_over_lqr=ratio,
                              damping_joint_model=-A[1, 1]*m.J(), damping_joint_lqr_equiv=-Ablk[1, 1]*m.J()*(1-c*c),
                              stiffness_lqr_dqdd_dtheta=Ablk[1, 2]*N, stiffness_model=A[1, 0],
                              cross_axis_block_norm=float(np.linalg.norm(design.A[s, slice(3*(1-k), 3*(1-k)+3)])),
                              zoh_Ad_max_abs_diff_joint=float(np.max(np.abs(np.diag([1/N, 1/N, 1.]) @ design.Ad[s, s][[2, 1, 0]][:, [2, 1, 0]]
                                                                         @ np.diag([N, N, 1.]) - Ad))))
    record_property('lab_model_vs_design_lqr', json.dumps(report))
    print('lab_model_vs_design_lqr', json.dumps(report))


# ---------------------------------------------------------------------------------------- reference.py
def test_command_filter_is_the_exact_solution_for_a_piecewise_linear_command():
    from scipy.signal import lsim
    w, z, Ts = 20., .7, .01
    rng = np.random.default_rng(4)
    r = np.cumsum(rng.normal(0, .02, 80)) + .3
    t = np.arange(len(r))*Ts
    A = np.array([[0., 1.], [-w*w, -2*z*w]]); B = np.array([[0.], [w*w]])
    _, _, x = lsim((A, B, np.eye(2), np.zeros((2, 1))), r, t, X0=[r[0], 0.], interp=True)
    f = LR.CommandFilter(Ts, w, z)
    for n, rn in enumerate(r):
        r_dot, r_ddot = f.update(rn)
        assert f.filtered == pytest.approx(x[n, 0], abs=1e-10) and r_dot == pytest.approx(x[n, 1], abs=1e-8)
        assert r_ddot == pytest.approx(w*w*(rn-x[n, 0]) - 2*z*w*x[n, 1], abs=1e-6)


def test_command_filter_derivatives_on_ramp_and_parabola():
    """Ramp: r_dot = slope, r_ddot = 0 exactly; parabola: r_ddot = a within the chord bias w^2 a Ts^2/12, r_dot lags 2 zeta a / w."""
    Ts, a = .01, .2
    for w in (10., 60., math.pi/Ts/4):
        f = LR.CommandFilter(Ts, w)
        for n in range(3000):
            r_dot, r_ddot = f.update(.3*n*Ts)
        assert r_dot == pytest.approx(.3, abs=1e-9) and abs(r_ddot) < 1e-8
        f = LR.CommandFilter(Ts, w)
        for n in range(3000):
            t = n*Ts; r_dot, r_ddot = f.update(.5*a*t*t)
        bias = w*w*a*Ts*Ts/12
        assert abs(r_ddot - a) <= 1.1*bias and r_dot == pytest.approx(a*(t - 2/w), rel=1e-3)


def test_periodic_filter_ignores_two_pi_wraps_but_not_genuine_steps():
    Ts = .01
    unwrapped = [math.pi - .2 + .5*n*Ts for n in range(200)]
    wrapped = [math.remainder(x, 2*math.pi) for x in unwrapped]
    assert max(abs(a-b) for a, b in zip(unwrapped, wrapped)) > 6.
    plain, periodic = LR.CommandFilter(Ts, 30.), LR.CommandFilter(Ts, 30., periodic=True)
    for a, b in zip(unwrapped, wrapped):
        x = plain.update(a); y = periodic.update(b)
        assert y == pytest.approx(x, abs=1e-9)
    assert periodic.wraps == 1
    el = LR.CommandFilter(Ts, 30.)
    el.reset(0.); assert el.update(4.)[0] > 1.                          # non-periodic: a large step is a step


def test_rate_estimator_is_the_pid_derivative_filter():
    pid = PID(PIDParameters(kp=0., ki=0., kd=1., sample_time_s=.01, lower=-1e9, upper=1e9, derivative_filter_s=.02))
    est = LR.RateEstimator(.01, .02)
    rng = np.random.default_rng(2)
    y = 0.
    for _ in range(500):
        y += rng.normal(0, .01)
        pid.update(0., y); r = est.update(y)
        assert r == pid.derivative
    assert LR.RateEstimator(.01, 0.).alpha == 1.


def test_derived_reference_settings_and_labels():
    sc, resolved = _scenario('historical_A')
    m = _models(sc, resolved)[0]
    ref = LR.derive_reference(ReferenceSpec(), m, .01, sc.controllers[0])
    w_c = math.sqrt(600./m.J())
    assert ref['w_f_rad_s'] == min(LR.REF_BANDWIDTH_FACTOR*w_c, math.pi/.01/4) and ref['w_f_label'].startswith('DERIVED')
    assert ref['rate_filter_s'] == sc.controllers[0].parameters.derivative_filter_s and ref['zeta_f_label'].startswith('ASSUMED')
    user = LR.derive_reference(ReferenceSpec(w_f_rad_s=12., zeta_f=.8, rate_filter_s=.05), m, .01, None)
    assert (user['w_f_rad_s'], user['zeta_f'], user['rate_filter_s']) == (12., .8, .05)
    assert {user['w_f_label'], user['zeta_f_label'], user['rate_filter_label']} == {'USER INPUT'}
    assert LR.derive_reference(ReferenceSpec(), None, .01, None)['w_f_rad_s'] == math.pi/.01/4

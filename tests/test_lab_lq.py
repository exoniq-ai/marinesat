"""Controller Lab U3 (advanced/controllers/lq.py; DESIGN §2): LQR and LQI with a steady-state Kalman estimator.

Checked against independent references, not by name: the locked control_study/linearize.design_lqr (same DARE on its full coupled
model; per-axis gains vs its diagonal blocks, coupling reported), the Riccati recursions whose limits the DARE solutions must be,
the continuous ARE (the Bryson stiffness rule), and closed-loop simulations of the ZOH design model (disturbance rejection, windup,
estimator convergence). One short real ADVANCED run per family goes through the Lab path (LabHooks)."""
import dataclasses
import functools
import json
import math

import numpy as np
import pytest
from scipy.linalg import solve_continuous_are

from marine_sat_sim.advanced import controllers as LC
from marine_sat_sim.advanced.controllers import base as LB
from marine_sat_sim.advanced.controllers import budget as BG
from marine_sat_sim.advanced.controllers import lq as LQ
from marine_sat_sim.advanced.controllers import model as LM
from marine_sat_sim.advanced.controllers import reference as LR
from marine_sat_sim.advanced.controllers.spec import LawSpec, ReferenceSpec
from marine_sat_sim.advanced.drivetrain import apply_advanced
from marine_sat_sim.advanced.mode import AXES, AdvancedSpec, resolve
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.drive_design import experiment as ex

KBMS = 'reference.kollmorgen.kbms-35x01-a'
RE40 = 'manufacturer.maxon.148877'
TS = .01
FORMS = {
    'A': {},                                                                     # historical binding (form A)
    'A-RE40': dict(motor=dict(record_id=RE40, fidelity='A'), drive=dict(bus_voltage_V=48.)),
    'A-QS': dict(motor=dict(record_id=RE40, fidelity='A-QS'), drive=dict(bus_voltage_V=48.)),
    'B': dict(motor=dict(record_id=KBMS, fidelity='B'), controller=dict(kind='TRAVEL_AWARE_PID', stop_aware_anti_windup=True,
                                                                         gains=dict(kp=600., ki=60., kd=20., lower=-10., upper=10.))),
}
FAMILY_NAMES = ('LQR', 'LQI')
RES_TOL = 1e-9


@pytest.fixture(autouse=True)
def _enable_families(monkeypatch):
    for name in FAMILY_NAMES:
        monkeypatch.setitem(LC.FAMILIES, name, LC.FAMILIES[name]._replace(status=LC.AVAILABLE))


_RUN = {}


@functools.lru_cache(maxsize=None)
def _world(form):
    p = ex.project_for_spec(ex.scenario_spec('MODERATE', 10., 225., None, .1))
    sc = build_scenario(p)
    resolved = resolve(dict(az=FORMS[form], el=FORMS[form]), p.dt_s)
    apply_advanced(sc, resolved, p.dt_s)
    models = [LM.axis_model(sc, k, resolved.axes[a], TS) for k, a in enumerate(AXES)]
    _RUN[id(sc)] = BG.run_context(sc, resolved)                 # what LabHooks passes as LawContext.run
    return sc, models


def _ctx(sc, model, k=1):
    existing = sc.controllers[k]
    ref = LR.derive_reference(ReferenceSpec(), model, TS, existing)
    return LB.LawContext(axis=AXES[k], k=k, Ts=TS, level=(model.level if model is not None else 'A'), model=model, axis_spec=None,
                         reference=ref, existing_pid=existing, diagnostic=False, run=_RUN.get(id(sc)))


def _law(family, form='A-QS', k=1, model=None, **params):
    sc, models = _world(form)
    m = models[k] if model is None else model
    return LC.factory(family)(LawSpec(family=family, params=params), _ctx(sc, m, k))


def _sig(model, r=0., y=0., r_dot=0., r_ddot=0., i_meas=None, freeze=False, visible=True):
    k = model.k
    return LB.Signals(t=0., k=k, axis=AXES[k], r=r, r_dot=r_dot, r_ddot=r_ddot, y=y, y_rate=0., y_all=(y, y), y_rate_all=(0., 0.),
                      i_meas=i_meas, gyro=None, specific_force=None, attitude_hat=(0., 0., 0.), freeze_integral=freeze, visible=visible,
                      model=model)


def _weights(law):
    w = law.weights
    return np.diag(w['Q_diag']), np.array([[w['R']]])


def _riccati_residual(A, B, Q, R, P):
    res = A.T@P@A-P-A.T@P@B@np.linalg.inv(R+B.T@P@B)@B.T@P@A+Q
    return np.linalg.norm(res)/np.linalg.norm(P)


# ------------------------------------------------------------------------------------------------ cross-check with design_lqr
@functools.lru_cache(maxsize=None)
def _design_lqr_fixture():
    from marine_sat_sim.control_study.benchmark import CASES, case_project
    from marine_sat_sim.control_study.linearize import design_lqr
    sc = build_scenario(case_project(CASES[1], 0.02))
    return sc, design_lqr(sc)


def test_dare_and_kalman_reproduce_the_locked_design_lqr_on_its_full_model():
    """The same DARE code path on design_lqr's own 6-state coupled model returns its K and its Kalman gain L."""
    sc, d = _design_lqr_fixture()
    K, P, res = LQ.dlqr(d.Ad, d.Bd, d.Q, d.R_control)
    assert res <= RES_TOL and _riccati_residual(d.Ad, d.Bd, d.Q, d.R_control, P) <= RES_TOL
    assert np.linalg.norm(K-d.K) <= 1e-9*np.linalg.norm(d.K)
    L, Pe, res_e, F = LQ.kalman(d.Ad, d.C, d.Q_process, d.R_measurement)
    assert res_e <= RES_TOL
    assert np.linalg.norm(L-d.L) <= 1e-8*np.linalg.norm(d.L)
    assert LQ.spectral_radius(F) == pytest.approx(d.observer_spectral_radius, abs=1e-9)


def test_per_axis_lqr_against_the_design_lqr_diagonal_blocks(record_property):
    """Per-axis model (historical binding) with design_lqr's Bryson weights in joint coordinates vs the diagonal block of its
    coupled gain. Differences come from the inter-axis coupling, gravity/wind stiffness and the Coulomb slope at rest (outside
    the per-axis model by design); they are reported and bounded loosely."""
    from marine_sat_sim.control_study.linearize import POINTING_BRYSON_RAD
    sc, d = _design_lqr_fixture()
    lim = sc.limit_parameters
    report = {}
    for k in range(2):
        m = LM.axis_model(sc, k, None, d.sample_time_s); N = m.N; No = float(sc.plant.ratios[1-k])
        Ad, Bd, _, _ = m.discrete()
        Q = np.diag([1/POINTING_BRYSON_RAD**2, 1/(lim.speed_limit_rad_s/N)**2, 1/lim.current_limit_A**2])
        K, P, res = LQ.dlqr(Ad, Bd, Q, d.R_control[k:k+1, k:k+1])
        assert res <= RES_TOL
        Km = d.K[k]                                         # motor coordinates [i, w_m, theta_m] per axis -> joint [theta, w, i]
        own = np.array([Km[3*k+2]*N, Km[3*k+1]*N, Km[3*k]])
        cross = np.array([Km[3*(1-k)+2]*No, Km[3*(1-k)+1]*No, Km[3*(1-k)]])
        rel = np.abs(K.ravel()-own)/np.abs(own)
        norm_rel = float(np.linalg.norm(K.ravel()-own)/np.linalg.norm(own))
        coupling_norm = float(np.linalg.norm(cross)/np.linalg.norm(own))
        assert np.all(np.sign(K.ravel()) == np.sign(own))
        assert norm_rel <= .02 and rel.max() <= .1
        assert LQ.spectral_radius(Ad-Bd@K) < 1.
        report[m.axis] = dict(K_per_axis=K.ravel().tolist(), K_design_lqr_block=own.tolist(), elementwise_rel_diff=rel.tolist(),
                              norm_rel_diff=norm_rel, cross_block_over_own_block=coupling_norm, inertia_coupling_q0=m.coupling(),
                              riccati_residual_rel=res)
    record_property('lq_vs_design_lqr', json.dumps(report))
    print('lq_vs_design_lqr', json.dumps(report))


# ------------------------------------------------------------------------------------------------ design checks
@pytest.mark.parametrize('form', list(FORMS))
@pytest.mark.parametrize('family', FAMILY_NAMES)
@pytest.mark.parametrize('k', [0, 1])
def test_riccati_residuals_and_spectral_radii(form, family, k, record_property):
    law = _law(family, form, k=k)
    m = law.model
    Ad, Bd, Ed, C = m.discrete()
    Q, Rw = _weights(law)
    n = Ad.shape[0]
    if family == 'LQI':
        A, B = LQ.augment_integral(Ad, Bd, C, TS)
        assert np.array_equal(A[n, :n], -TS*C.ravel()) and A[n, n] == 1. and B[n, 0] == 0.
        Kfull = np.append(law.K, law.K_I)
    else:
        A, B, Q = Ad, Bd, Q[:n, :n]
        Kfull = law.K
    K, P, res = LQ.dlqr(A, B, Q, Rw)
    assert _riccati_residual(A, B, Q, Rw, P) <= RES_TOL                       # independent residual: <= 1e-9 ||P||
    assert np.array_equal(K.ravel(), Kfull)
    assert np.allclose(K, np.linalg.solve(Rw+B.T@P@B, B.T@P@A), rtol=1e-12, atol=0)
    rho_c = LQ.spectral_radius(A-B@K.reshape(1, -1))
    assert rho_c < 1.
    # estimator: steady-state Kalman, prediction-error transition Ad - Ad L C
    rho_o = LQ.spectral_radius(Ad-np.outer(Ad@law.L_enc, C.ravel()))
    assert rho_o < 1.
    rec = law.outputs_record()
    assert rec['kalman_residual_rel_encoder'] <= RES_TOL and rec['riccati_residual_rel'] <= RES_TOL
    if m.form == 'A':
        Cm = np.array([[1., 0., 0.], [0., 0., 1.]])
        assert law.L_full is not None and law.L_full.shape == (3, 2)
        assert LQ.spectral_radius(Ad-Ad@law.L_full@Cm) < 1. and rec['kalman_residual_rel_encoder_current'] <= RES_TOL
    else:
        assert law.L_full is None and 'i_hat' not in law.columns()
    record_property('rho_controller', rho_c); record_property('rho_observer', rho_o); record_property('residual', _riccati_residual(A, B, Q, Rw, P))


@pytest.mark.parametrize('form', ['A', 'A-QS', 'B'])
@pytest.mark.parametrize('family', FAMILY_NAMES)
def test_gains_are_the_limits_of_the_riccati_recursions(form, family):
    """LQR: backward value iteration from P = Q converges to the DARE P and its gain K.  Kalman: the time-varying covariance
    recursion from P = Q_process converges to the steady-state filter gain L (both computed here without scipy)."""
    law = _law(family, form)
    m = law.model
    Ad, Bd, Ed, C = m.discrete()
    Q, Rw = _weights(law)
    n = Ad.shape[0]
    A, B = (LQ.augment_integral(Ad, Bd, C, TS) if family == 'LQI' else (Ad, Bd))
    Q = Q if family == 'LQI' else Q[:n, :n]
    P = Q.copy()
    for _ in range(6000):
        K = np.linalg.solve(Rw+B.T@P@B, B.T@P@A)
        P = A.T@P@A-A.T@P@B@K+Q
    target = np.append(law.K, law.K_I) if family == 'LQI' else law.K
    assert np.allclose(K.ravel(), target, rtol=1e-7, atol=0)
    Pe = law.Qp.copy(); Rm = np.array([[law.var_enc]]); c = C.reshape(1, -1)
    for _ in range(6000):
        L = Pe@c.T@np.linalg.inv(c@Pe@c.T+Rm)
        Pe = Ad@(Pe-L@c@Pe)@Ad.T+law.Qp
    assert np.allclose(L.ravel(), law.L_enc, rtol=1e-6, atol=1e-12)


@pytest.mark.parametrize('form', ['A', 'A-RE40', 'A-QS', 'B'])
def test_bryson_weights_follow_the_resolved_limits_and_give_the_stiffness_target(form):
    law = _law('LQI', form, k=0)
    m, w, t = law.model, law.weights, law.targets
    S = t.stiffness_Nm_rad
    tpv, u_max = (m.N, m.T_peak) if m.form == 'B' else (m.K*m.N/m.R, m.V_bus)
    assert w['u_max'] == u_max and w['R'] == 1/u_max**2
    assert w['theta_max_rad'] == pytest.approx(tpv*u_max/S, rel=1e-15)
    w_max = m.w_max/m.N if m.w_max is not None else (m.V_bus/(m.K*m.N) if m.form != 'B' else None)
    expect = [1/w['theta_max_rad']**2, 0. if w_max is None else 1/w_max**2]
    if m.form == 'A':
        expect.append((m.R/m.V_bus)**2)
    w_c = math.sqrt(S/m.J()); expect.append(1/(w['theta_max_rad']*10./w_c)**2)
    assert w['Q_diag'] == pytest.approx(expect, rel=1e-14)
    # the rule: continuous ARE with these weights has K_theta = u_max/theta_max, i.e. static torque per rad tpv K_theta = S_target
    A, B, _, _ = m.continuous()
    n = A.shape[0]
    Pc = solve_continuous_are(A, B, np.diag(w['Q_diag'][:n]), np.array([[w['R']]]))
    Kc = (B.T@Pc/w['R']).ravel()
    assert Kc[0]*tpv == pytest.approx(S, rel=1e-8)
    if n == 2:                                              # 2-state model: zeta >= 1/sqrt(2) by construction
        p = np.linalg.eigvals(A-B@Kc.reshape(1, -1))
        cplx = [x for x in p if abs(x.imag) > 1e-9]
        assert all(-x.real/abs(x) >= 1/math.sqrt(2)-1e-9 for x in cplx)
    rec = law.inputs_record()['parameters']['weights']
    assert rec['Q_diag'] == w['Q_diag'] and rec['R'] == w['R'] and rec['states'][-1] == 'x_I'


# ------------------------------------------------------------------------------------------------ closed loop on the design model
def _closed_loop(law, steps, r, d=lambda n: 0., est_offset=None, unprotected=False):
    """ZOH design model x+ = Ad x + Bd clip(u, window(true w)) + Ed d, exact encoder (and current at form A).
    unprotected=True undoes every freeze after the step (x_I += Ts e anyway): a plain integrator for comparison."""
    m = law.model
    Ad, Bd, Ed, _ = m.discrete()
    n = Ad.shape[0]
    x = np.zeros(n); x[0] = m.q0[m.k]
    law.reset(_sig(m, r=r(0), y=x[0], i_meas=(x[2] if n == 3 else None)))
    if est_offset is not None:
        law.x_pred = law.x_pred+np.asarray(est_offset, float)[:n]
    out = dict(y=[], x_I=[], u=[], v=[], clipped=[], frozen=[], x_hat=[], x=[])
    for j in range(steps):
        s = _sig(m, r=r(j), y=float(x[0]), i_meas=(float(x[2]) if n == 3 else None))
        u = law.step(s)
        if unprotected and law.frozen:
            law.x_I += TS*(s.r-s.y)
        lo, hi = m.window(x[1])
        out['u'].append(u); out['v'].append(law.v); out['clipped'].append(law.clipped); out['frozen'].append(law.frozen)
        out['x_I'].append(law.x_I); out['x_hat'].append(law.x_hat.copy()); out['x'].append(x.copy())
        x = Ad@x+Bd.ravel()*min(max(u, lo), hi)+Ed.ravel()*d(j)
        out['y'].append(x[0])
    return {k: np.array(v) for k, v in out.items()}


def _torque_capacity(m, w=0.):
    lo, hi = m.window(w)
    return m.N*hi if m.form == 'B' else m.K*m.N*(hi-m.K*m.N*w)/m.R


@pytest.mark.parametrize('form', ['A', 'A-RE40', 'A-QS', 'B'])
def test_lqi_removes_a_constant_disturbance_and_lqr_keeps_the_static_error(form, record_property):
    sc, models = _world(form); m = models[1]
    d = .2*_torque_capacity(m)                             # inside the actuator window: a linear-regime question
    q0 = m.q0[1]; r = q0+.002
    steps = 800
    lqr = _law('LQR', form); lqi = _law('LQI', form)
    a = _closed_loop(lqr, steps, lambda j: r, lambda j: d)
    b = _closed_loop(lqi, steps, lambda j: r, lambda j: d)
    assert not a['clipped'][-200:].any() and not b['clipped'][-200:].any()
    e_lqr = r-a['y'][-1]; e_lqi = r-b['y'][-1]
    S = lqr.outputs_record()['static_stiffness_with_estimator_Nm_rad']
    assert e_lqr == pytest.approx(-d/S, rel=1e-4)          # LQR: the static error d/S of its design loop (no integrator)
    assert lqi.outputs_record()['closed_loop_with_estimator_spectral_radius'] < 1.
    assert abs(e_lqi) <= 1e-6*abs(e_lqr)                   # LQI: e -> 0
    assert np.abs(r-b['y'][-100:]).max() <= 1e-6*abs(e_lqr)
    assert abs(b['x_I'][-1]) > 0.                          # the integrator holds the disturbance
    record_property('static_error_lqr_rad', e_lqr); record_property('final_error_lqi_rad', e_lqi)


@pytest.mark.parametrize('form,step', [('A-QS', 1.5), ('A-RE40', 1.5), ('B', 25.)])
def test_lqi_integrator_bounded_over_two_seconds_of_saturation(form, step, record_property):
    sc, models = _world(form); m = models[1]
    if form == 'B':                                         # a weak motor-shaft torque so that the clip holds for > 2 s
        m = dataclasses.replace(m, T_peak=1.)
    law = _law('LQI', form, model=m)
    q0 = m.q0[1]; r = q0+step
    out = _closed_loop(law, 1500, lambda j: r)
    clipped = out['clipped'].astype(bool)
    first = int(np.argmax(clipped))
    run = int(np.argmin(clipped[first:])) if not clipped[first:].all() else len(clipped)-first
    assert run >= 200                                       # one uninterrupted saturation of at least 2 s
    e = r-out['x'][:, 0]                                    # error seen by the law at each tick
    frozen = out['frozen'].astype(bool)
    push = -law.K_I*TS*e                                    # effect of this tick's integrator step on v
    same = clipped & (push*(out['v']-out['u']) > 0.)
    assert np.array_equal(frozen, same)                     # the rule: clip + same sign (freeze_integral is off here)
    dI = np.diff(np.concatenate([[0.], out['x_I']]))
    assert np.all(dI[frozen] == 0.) and np.allclose(dI[~frozen], TS*e[~frozen], rtol=0, atol=1e-15)
    assert frozen[first:first+run].sum() >= 150             # most of the 2 s saturation is frozen (the rest is the braking clip)
    unprotected = TS*np.abs(e[first:first+run]).sum()       # what a plain integrator collects over the saturated interval
    assert np.abs(out['x_I']).max() <= .05*unprotected
    assert abs(r-out['y'][-1]) <= 1e-3*step                 # recovers
    # overshoot: the clipped linear state feedback itself overshoots a large step (LQR, no integrator, same window); the frozen
    # integrator adds little to it, a plain integrator much more
    overshoot = (out['y'].max()-r)/step
    lqr = _closed_loop(_law('LQR', form, model=m), 1500, lambda j: r)
    plain = _closed_loop(_law('LQI', form, model=m), 1500, lambda j: r, unprotected=True)
    over_lqr, over_plain = (lqr['y'].max()-r)/step, (plain['y'].max()-r)/step
    assert overshoot <= over_lqr+.05
    assert over_plain >= overshoot+.1 and np.abs(plain['x_I']).max() >= 10*np.abs(out['x_I']).max()
    stats = dict(saturated_ticks=run, frozen_ticks=int(frozen.sum()), max_abs_x_I=float(np.abs(out['x_I']).max()),
                 unprotected_integral=float(unprotected), overshoot=float(overshoot), overshoot_lqr=float(over_lqr),
                 overshoot_plain_integrator=float(over_plain), max_abs_x_I_plain=float(np.abs(plain['x_I']).max()))
    record_property('windup', json.dumps(stats)); print(form, 'windup', json.dumps(stats))


def test_freeze_integral_signal_holds_x_I():
    law = _law('LQI', 'A-QS')
    m = law.model; y = m.q0[1]
    law.reset(_sig(m, r=y, y=y))
    law.step(_sig(m, r=y+1e-4, y=y))
    x1 = law.x_I
    assert x1 == pytest.approx(TS*1e-4, rel=1e-15) and law.frozen == 0.
    law.step(_sig(m, r=y+1e-4, y=y, freeze=True))
    assert law.x_I == x1 and law.frozen == 1.


@pytest.mark.parametrize('form', ['A', 'A-QS', 'B'])
def test_estimator_converges_and_advances_with_the_clipped_command(form):
    law = _law('LQR', form)
    m = law.model; Ad, Bd, _, _ = m.discrete()
    q0 = m.q0[1]
    offset = [3e-4, 2e-3, 1e-2]                                                    # estimator starts wrong in every state
    out = _closed_loop(law, 400, lambda j: q0+.001*math.sin(.02*j), est_offset=offset)
    err = np.abs(out['x_hat']-out['x']).max(axis=1)
    assert err[0] > 1e-4 and err[-1] <= 1e-12
    # a saturated tick: x_pred = Ad x_hat + Bd u with the CLIPPED u
    law.reset(_sig(m, r=q0, y=q0))
    u = law.step(_sig(m, r=q0+5., y=q0))
    assert u != law.v and law.clipped == 1. and u in m.window(law.x_hat[1])
    assert np.allclose(law.x_pred, Ad@law.x_hat+Bd.ravel()*u, rtol=0, atol=1e-15)


def test_current_sensor_is_used_at_form_a_and_skipped_at_its_range():
    law = _law('LQR', 'A')
    m = law.model; y = m.q0[1]
    law.reset(_sig(m, r=y, y=y, i_meas=0.))
    law.step(_sig(m, r=y, y=y, i_meas=.5))
    assert law.columns()['current_used'] == 1.
    law.step(_sig(m, r=y, y=y, i_meas=m.current_sensor[2]))            # at the sensor range: not trusted this tick
    assert law.columns()['current_used'] == 0.
    rec = law.inputs_record()['parameters']['measurement']
    noise, step = m.encoder
    assert rec['encoder_var_rad2'] == noise**2+step**2/12 and rec['current_used'] is True
    assert rec['current_var_A2'] == m.current_sensor[0]**2+m.current_sensor[1]**2


def test_hold_predicts_with_zero_input_and_keeps_x_I():
    law = _law('LQI', 'B')
    m = law.model; Ad, _, _, _ = m.discrete(); y = m.q0[1]
    law.reset(_sig(m, r=y, y=y))
    for _ in range(5):
        law.step(_sig(m, r=y+.01, y=y))
    keys = tuple(law.columns()); xI = law.x_I
    law.hold(_sig(m, r=y+.01, y=y+.001, visible=False))
    assert np.allclose(law.x_pred, Ad@law.x_hat, rtol=0, atol=1e-15) and law.x_I == xI and tuple(law.columns()) == keys


# ------------------------------------------------------------------------------------------------ process noise from the shared budget
@pytest.mark.parametrize('form', ['A', 'A-RE40', 'A-QS', 'B'])
def test_process_noise_from_the_shared_budget_and_unbiased_static_stiffness(form, record_property):
    """sigma_d = D/3 of controllers/budget.disturbance_budget (DECLARED DESIGN POINT, the same for every law); the estimator then no
    longer softens the loop under a constant disturbance (with the Coulomb amplitude, 0.01 N m, it fell to about 1/4 of nominal)."""
    sc, models = _world(form); m = models[1]
    lqr, lqi = _law('LQR', form), _law('LQI', form)
    D = BG.disturbance_budget(m, _ctx(sc, m), {})['D_Nm']
    assert D > 1. and lqr.sigma_d == pytest.approx(D/LQ.BUDGET_SIGMAS, rel=1e-15) and lqi.sigma_d == lqr.sigma_d
    assert lqr.sigma_label.startswith('DERIVED shared disturbance budget')
    rec = lqr.inputs_record()['parameters']
    assert rec['disturbance_budget']['D_Nm'] == D and rec['process']['disturbance_std_Nm'] == lqr.sigma_d
    out, outi = lqr.outputs_record(), lqi.outputs_record()
    S_nom, S_est = out['static_stiffness_Nm_rad'], out['static_stiffness_with_estimator_Nm_rad']
    assert S_nom > 0 and S_est >= .95*S_nom
    assert outi['static_stiffness_Nm_rad'] is None and outi['static_stiffness_with_estimator_Nm_rad'] is None
    assert outi['frozen_integrator_static_stiffness_with_estimator_Nm_rad'] >= .95*outi['frozen_integrator_static_stiffness_Nm_rad']
    old = _law('LQR', form, disturbance_std_Nm=m.coulomb).outputs_record()          # the former Coulomb-amplitude choice
    assert old['static_stiffness_with_estimator_Nm_rad'] < .5*S_nom
    # overrides: USER sigma_d directly, or the shared budget override params.disturbance (same key as every family)
    assert _law('LQR', form, disturbance_std_Nm=.5).sigma_d == .5
    assert _law('LQR', form, disturbance=dict(D_Nm=6.)).sigma_d == pytest.approx(2., rel=1e-15)
    assert _law('LQR', form, disturbance=dict(D_Nm=6.)).inputs_record() != lqr.inputs_record()
    record_property('stiffness', json.dumps(dict(D_Nm=D, sigma_d=lqr.sigma_d, nominal=S_nom, with_estimator=S_est,
                                                 coulomb_sigma_with_estimator=old['static_stiffness_with_estimator_Nm_rad'])))
    print(form, 'stiffness', D, S_nom, S_est, old['static_stiffness_with_estimator_Nm_rad'])


# ------------------------------------------------------------------------------------------------ refusals and protocol
def test_refusals_with_a_reason():
    sc, models = _world('A-QS'); m = models[1]
    with pytest.raises(ValueError, match='unknown params'):
        _law('LQR', bogus=1)
    with pytest.raises(ValueError, match='needs the per-axis design model'):
        LC.factory('LQR')(LawSpec(family='LQR'), dataclasses.replace(_ctx(sc, m), model=None))
    with pytest.raises(ValueError, match='encoder noise and resolution are unknown'):
        _law('LQI', model=dataclasses.replace(m, encoder=None))
    with pytest.raises(ValueError, match='process disturbance std'):
        _law('LQR', disturbance_std_Nm=0.)
    with pytest.raises(ValueError, match='process disturbance std'):
        _law('LQI', disturbance=dict(D_Nm=0.))
    with pytest.raises(ValueError, match='params.disturbance'):
        _law('LQR', disturbance=dict(bogus=1.))
    with pytest.raises(ValueError, match='lacks'):
        _law('LQR', model=dataclasses.replace(m, V_bus=None))
    sb, mb = _world('B')
    with pytest.raises(ValueError, match='lacks'):
        _law('LQI', 'B', model=dataclasses.replace(mb[1], T_peak=None))


def test_planned_status_still_refuses_without_the_architect_flip(monkeypatch):
    monkeypatch.setitem(LC.FAMILIES, 'LQI', LC.FAMILIES['LQI']._replace(status=LC.PLANNED))
    with pytest.raises(ValueError, match='PLANNED'):
        LC.factory('LQI')


@pytest.mark.parametrize('family', FAMILY_NAMES)
@pytest.mark.parametrize('form', ['A', 'B'])
def test_protocol_columns_and_records(family, form):
    law = _law(family, form)
    m = law.model; y = m.q0[1]
    keys = tuple(law.columns())
    assert {'theta_hat', 'w_hat', 'innovation', 'u_eq', 'v', 'clipped'} <= set(keys)
    assert ({'x_I', 'x_I_frozen'} <= set(keys)) == (family == 'LQI') and ('i_hat' in keys) == (m.form == 'A')
    law.reset(_sig(m, r=y, y=y))
    for j in range(5):
        law.step(_sig(m, r=y+.01, y=y, r_dot=.1, r_ddot=.2, i_meas=(0. if m.form == 'A' else None)))
        assert tuple(law.columns()) == keys and all(isinstance(v, float) and math.isfinite(v) for v in law.columns().values())
    inputs, outputs = law.inputs_record(), law.outputs_record()
    assert inputs['family'] == family and inputs['method_id'] and inputs['parameters']['weights']['rule'].startswith('Bryson')
    json.dumps(inputs, allow_nan=False); json.dumps(LB.jsonable(outputs), allow_nan=False)
    assert _law(family, form).inputs_record() == inputs                                  # deterministic identity input
    assert _law(family, form, design=dict(stiffness_Nm_rad=300.)).inputs_record() != inputs
    assert outputs['riccati_residual_rel'] <= RES_TOL and outputs['closed_loop_spectral_radius'] < 1.
    assert 'K' not in inputs['parameters'] and np.array_equal(outputs['K'], law.K)
    # u_eq is the design-model input of the reference: J r_ddot + b r_dot through the actuator map
    assert law.u_eq == pytest.approx(m.actuator(m.J()*.2+m.b*.1, .1), rel=1e-14)


# ------------------------------------------------------------------------------------------------ real ADVANCED runs (Lab path)
def _run(spec, seconds=1.0):
    from marine_sat_sim.advanced.runner import run_spec_advanced
    return run_spec_advanced(ex.scenario_spec('MODERATE', 10., 225., None, seconds), None, AdvancedSpec.model_validate(spec))


def _lab_spec(family, form):
    axis = FORMS[form] if form != 'B' else dict(motor=FORMS['B']['motor'])
    c = dict(kind='LAB', stop_aware_anti_windup=True, az_unwrap='TRAVEL_AWARE', law=dict(family=family, params={}))
    return dict(az=dict(axis, controller=c), el=dict(axis, controller=dict(c, az_unwrap='OFF')))


@pytest.mark.parametrize('family,form', [('LQR', 'A'), ('LQI', 'B')])
def test_short_advanced_run_through_the_lab_path(family, form):
    rows, _, meta = _run(_lab_spec(family, form))
    assert len(rows) >= 500 and rows[-1]['time_s'] >= 0.99
    lab = [k for k in rows[0] if '_lab_' in k]
    for a in AXES:
        own = {k for k in lab if k.startswith(f'{a}_lab_')}
        assert {f'{a}_lab_{s}' for s in ('u', 'valid', 'theta_hat', 'w_hat', 'innovation', 'u_eq', 'v', 'clipped')} <= own
        assert ({f'{a}_lab_x_I', f'{a}_lab_x_I_frozen'} <= own) == (family == 'LQI')
        assert (f'{a}_lab_i_hat' in own) == (form == 'A')
    assert all(isinstance(r[k], float) and math.isfinite(r[k]) for r in rows for k in lab)
    assert any(r['az_lab_u'] != 0. for r in rows[1:])
    # the estimate follows the encoder
    valid = [r for r in rows if r['el_lab_valid'] == 1.]
    assert valid and max(abs(r['el_lab_innovation']) for r in valid[50:]) < .01
    labm = meta['advanced']['controller_lab']['axes']
    for a in AXES:
        rec = labm[a]['outputs_record']
        assert labm[a]['family'] == family and labm[a]['status'] == LC.AVAILABLE
        assert rec['riccati_residual_rel'] <= RES_TOL and rec['closed_loop_spectral_radius'] < 1.
        assert rec['observer_spectral_radius_encoder'] < 1.
        assert meta['advanced']['hook_labels'][f'{a}_controller_lab']['family'] == family
        assert meta['advanced']['hook_labels'][f'{a}_controller_lab']['parameters']['weights']['Q_diag']
    pid = meta['configuration']['pid']
    assert pid[0]['controller'] == LC.LAB_LABEL and pid[0]['family'] == family
    json.dumps(meta, allow_nan=False)

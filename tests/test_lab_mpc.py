"""Controller Lab U6 (advanced/controllers/mpc.py; DESIGN §2): linear constrained MPC per axis with the own ADMM QP solver.

Checked against independent constructions: the prediction against a simulation of the ZOH design model, the pre-stabilised cost
identity against the simulated tracking cost, the first move against the unconstrained OPEN-LOOP condensed problem solved here
with numpy and against the lq.LQR law, constraint enforcement on the predicted plan (re-simulated), the DOB observer against the
observers.DisturbanceObserverLaw gains, and short real ADVANCED runs through the Lab path (LabHooks)."""
import dataclasses
import functools
import json
import math

import numpy as np
import pytest

from marine_sat_sim.advanced import controllers as LC
from marine_sat_sim.advanced.controllers import base as LB
from marine_sat_sim.advanced.controllers import model as LM
from marine_sat_sim.advanced.controllers import mpc as MP
from marine_sat_sim.advanced.controllers import qp as QP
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
    'A': {},                                                                     # historical binding (form A, L/R = 2 Ts)
    'A-RE40': dict(motor=dict(record_id=RE40, fidelity='A'), drive=dict(bus_voltage_V=48.)),       # form A, L/R = 0.29 ms
    'A-QS': dict(motor=dict(record_id=RE40, fidelity='A-QS'), drive=dict(bus_voltage_V=48.)),
    'B': dict(motor=dict(record_id=KBMS, fidelity='B'), controller=dict(kind='TRAVEL_AWARE_PID', stop_aware_anti_windup=True,
                                                                         gains=dict(kp=600., ki=60., kd=20., lower=-10., upper=10.))),
}
ENABLED = ('MPC', 'LQR', 'DOB')
U_TOL = 1e-5                                                                     # first-move agreement (fraction of u_max)
PLAN_TOL = 1e-4                                                                  # plan constraint check (fraction of the scale; eps 1e-6 x row norms)


@pytest.fixture(autouse=True)
def _enable_families(monkeypatch):
    for name in ENABLED:
        monkeypatch.setitem(LC.FAMILIES, name, LC.FAMILIES[name]._replace(status=LC.AVAILABLE))


@functools.lru_cache(maxsize=None)
def _world(form):
    p = ex.project_for_spec(ex.scenario_spec('MODERATE', 10., 225., None, .1))
    sc = build_scenario(p)
    resolved = resolve(dict(az=FORMS[form], el=FORMS[form]), p.dt_s)
    apply_advanced(sc, resolved, p.dt_s)
    models = [LM.axis_model(sc, k, resolved.axes[a], TS) for k, a in enumerate(AXES)]
    return sc, models


def _ctx(sc, model, k=1):
    existing = sc.controllers[k]
    ref = LR.derive_reference(ReferenceSpec(), model, TS, existing)
    return LB.LawContext(axis=AXES[k], k=k, Ts=TS, level=(model.level if model is not None else 'A'), model=model, axis_spec=None,
                         reference=ref, existing_pid=existing, diagnostic=False)


def _law(form='A-QS', k=1, model=None, family='MPC', **params):
    sc, models = _world(form)
    m = models[k] if model is None else model
    return LC.factory(family)(LawSpec(family=family, params=params), _ctx(sc, m, k))


def _sig(model, r=0., y=0., r_dot=0., r_ddot=0., visible=True):
    k = model.k
    return LB.Signals(t=0., k=k, axis=AXES[k], r=r, r_dot=r_dot, r_ddot=r_ddot, y=y, y_rate=0., y_all=(y, y), y_rate_all=(0., 0.),
                      i_meas=None, gyro=None, specific_force=None, attitude_hat=(0., 0., 0.), freeze_integral=False, visible=visible,
                      model=model)


def _place(law, x, d=0.):
    """Put the observer prior at (x, d): a step with y = x[0] then has zero innovation and x_hat = (x, d)."""
    law.xbar = np.append(np.asarray(x, float), d)


def _step_at(law, x, r, r_dot=0., r_ddot=0., d=0.):
    _place(law, x, d)
    u = law.step(_sig(law.model, r=r, y=float(x[0]), r_dot=r_dot, r_ddot=r_ddot))
    assert law.innovation == 0. and np.array_equal(law.xhat, np.append(x, d))
    return u


def _plan(law, x, r, r_dot=0., r_ddot=0., d=0.):
    """(U, X) of the last solve, re-simulated on the design model from x (independent of law.predict)."""
    U = law.u_max*law.last.x[:law.Np]
    return U, _simulate(law, x, U, d)


def _lqr_plan(law, x, r, r_dot=0., r_ddot=0., d=0.):
    """(U, X) of the unconstrained optimum (the LQR sequence), re-simulated."""
    U = law.u_max*law.unconstrained(x, *law.reference(r, r_dot, r_ddot, d))
    return U, _simulate(law, x, U, d)


def _simulate(law, x0, U, d=0.):
    x = np.asarray(x0, float).copy(); out = []
    for u in U:
        x = law.Ad@x+law.Bd*u+law.Ed*d
        out.append(x.copy())
    return np.array(out)


def _steady_current(m, w, d=0.):
    return (m.b*w-d)/(m.K*m.N)


# ------------------------------------------------------------------------------------------------ prediction and cost
@pytest.mark.parametrize('form', ['A', 'A-QS', 'B'])
def test_condensed_prediction_matches_the_design_model(form):
    law = _law(form)
    rng = np.random.default_rng(1)
    x0, U, d = rng.standard_normal(law.n), rng.standard_normal(law.Np), .3
    X = (law.Phi_c@x0+law.Gam_c@U+law.Psi_c*d).reshape(law.Np, law.n)
    assert np.allclose(X, _simulate(law, x0, U, d), rtol=1e-12, atol=1e-12)
    Up, Xp = law.predict(x0, d, U/law.u_max)
    assert np.allclose(Up, U, rtol=1e-15) and np.allclose(Xp, X, rtol=1e-12, atol=1e-12)


@pytest.mark.parametrize('form', ['A', 'A-QS', 'B'])
def test_qp_objective_is_half_the_simulated_tracking_cost(form):
    """1/2 ub'H ub + q'ub = 1/2 (sum e'Qe + d'Rd + e_N'P e_N) + const (simulated): differences between random plans agree, the
    preview is a model trajectory, and the slack-free objective's minimiser is law.unconstrained."""
    law = _law(form)
    m, rng = law.model, np.random.default_rng(2)
    for _ in range(4):
        r, r_dot, r_ddot, d = m.q0[1]+.01*rng.standard_normal(), .05*rng.standard_normal(), .2*rng.standard_normal(), .05*rng.standard_normal()
        x_ref0, u_ref, u_c = law.reference(r, r_dot, r_ddot, d)
        x0 = x_ref0+np.r_[1e-3, 1e-2, .1][:law.n]*rng.standard_normal(law.n)
        Xref, Uref = law.preview(x_ref0, u_ref, u_c, d)
        assert np.allclose(Xref, _simulate(law, x_ref0, Uref, d), rtol=1e-12, atol=1e-12)        # the preview is a model trajectory
        q = law.qp_data(x0, d, x_ref0, u_ref, u_c)[0][:law.Np]

        def J(ub):
            U = law.u_max*ub; X = _simulate(law, x0, U, d)
            E = np.vstack([x0-x_ref0, X-Xref])
            return sum(e@law.Q@e for e in E[:-1])+sum(law.Rw*(u-ur)**2 for u, ur in zip(U, Uref))+E[-1]@law.P@E[-1]

        def obj(ub):
            return .5*ub@law.H_u@ub+q@ub

        a, b = .05*rng.standard_normal(law.Np), .05*rng.standard_normal(law.Np)
        assert obj(a)-obj(b) == pytest.approx(.5*(J(a)-J(b)), rel=1e-8, abs=1e-10*abs(J(a)))
        ub = law.unconstrained(x0, x_ref0, u_ref, u_c)
        assert np.allclose(law.H_u@ub+q, 0., atol=1e-9*np.abs(q).max())


def test_preview_is_the_design_preview_when_r_ddot_is_zero():
    law = _law('A')
    m = law.model; r, r_dot = m.q0[1], .04
    x_ref0, u_ref, u_c = law.reference(r, r_dot, 0., .01)
    Xref, Uref = law.preview(x_ref0, u_ref, u_c, .01)
    k = np.arange(1, law.Np+1)
    assert np.allclose(Xref[:, 0], r+k*TS*r_dot, rtol=0, atol=1e-12) and np.allclose(Xref[:, 1], r_dot, rtol=0, atol=1e-12)
    assert np.allclose(Xref[:, 2], (m.b*r_dot-.01)/(m.K*m.N), rtol=1e-10) and u_c == pytest.approx(u_ref, rel=1e-12)


# ------------------------------------------------------------------------------------------------ DESIGN: first move = LQR
@pytest.mark.parametrize('form', ['A', 'A-RE40', 'A-QS', 'B'])
def test_first_move_equals_lqr_when_unconstrained(form, record_property):
    """Independent: the unconstrained OPEN-LOOP condensed problem (Gam'Qbar Gam + R) solved with numpy gives the LQR first move
    u_ref - K e0; the law (ADMM) returns it, and K, u_ref are those of the lq.LQR law (same weights, d_hat = 0)."""
    law = _law(form); lqr = _law(form, family='LQR')
    m = law.model; Np, n = law.Np, law.n
    assert np.array_equal(law.K, lqr.K) and law.weights == lqr.weights
    Qbar = np.zeros((Np*n, Np*n))
    for k in range(Np):
        Qbar[k*n:(k+1)*n, k*n:(k+1)*n] = law.P if k == Np-1 else law.Q
    H = law.Gam_c.T@Qbar@law.Gam_c+law.Rw*np.eye(Np)
    rng = np.random.default_rng(3); worst = 0.
    for trial in range(5):
        r, r_dot, r_ddot = m.q0[1]+2e-4*rng.standard_normal(), .01*rng.standard_normal(), (.1*rng.standard_normal() if trial else 0.)
        x_ref0, u_ref, u_c = law.reference(r, r_dot, r_ddot, 0.)
        assert law.ref_limited == 0.
        x = x_ref0+np.r_[2e-5, 2e-4, 1e-3][:n]*rng.standard_normal(n)
        Xref, Uref = law.preview(x_ref0, u_ref, u_c, 0.)
        g = law.Gam_c.T@Qbar@(law.Phi_c@x-Xref.ravel())-law.Rw*Uref
        U = np.linalg.solve(H, -g)
        u_lqr = u_ref-law.K@(x-x_ref0)
        assert U[0] == pytest.approx(u_lqr, rel=1e-8, abs=1e-10*law.u_max)
        assert np.allclose(law.u_max*law.unconstrained(x, x_ref0, u_ref, u_c), U, rtol=1e-8, atol=1e-10*law.u_max)
        lqr.x_pred = x.copy()                                                    # the LQR law on the same estimate
        lqr._correct(_sig(m, r=r, y=float(x[0]), r_dot=r_dot, r_ddot=r_ddot))
        x_ref, u_eq = lqr._reference(_sig(m, r=r, y=float(x[0]), r_dot=r_dot, r_ddot=r_ddot))
        assert np.allclose(lqr.x_hat, x, rtol=0, atol=1e-15) and np.allclose(x_ref, x_ref0, rtol=1e-14) and u_eq == pytest.approx(u_ref, rel=1e-13)
        law.reset(None)
        u = _step_at(law, x, r, r_dot, r_ddot)
        assert law.last.solved and law.unsolved == 0.
        assert abs(u-u_lqr) <= U_TOL*law.u_max and law.u_lqr == pytest.approx(u_lqr, rel=1e-12)
        worst = max(worst, abs(u-u_lqr)/law.u_max)
    record_property('worst_first_move_vs_lqr_over_u_max', worst)


# ------------------------------------------------------------------------------------------------ constraints change the move
@pytest.mark.parametrize('form', ['A', 'B'])
def test_travel_constraint_brakes_before_the_stop(form, record_property):
    law = _law(form, k=1)                                                        # EL travel (0, pi/2)
    m = law.model; upper = m.travel[1]
    w0 = .5
    x = np.array([upper-.04, w0]+([_steady_current(m, w0)] if law.n == 3 else []))
    r, r_dot = upper-.02, w0                                                     # the preview runs 0.08 rad past the stop
    u = _step_at(law, x, r, r_dot)
    assert law.last.solved
    U, X = _plan(law, x, r, r_dot)
    lo, hi = m.window(x[1])
    assert u < min(max(law.u_lqr, lo), hi)-1e-3*law.u_max                         # brakes harder than the (clipped) LQR
    assert X[:, 0].max() <= upper+PLAN_TOL*law.weights["theta_max_rad"] and np.abs(U).max() <= law.u_max*(1+PLAN_TOL)
    assert law.columns()["slack_travel"] <= PLAN_TOL*law.weights["theta_max_rad"]
    assert _lqr_plan(law, x, r, r_dot)[1][:, 0].max() > upper+.01               # the LQR plan (unconstrained optimum) crosses the stop
    record_property('mpc_u', u); record_property('lqr_u', law.u_lqr)


def test_speed_constraint_limits_the_acceleration():
    law = _law('A', k=1)                                                         # w_max/N = 3 rad/s
    m = law.model; wj = m.w_max/m.N
    w0 = .9*wj
    x = np.array([m.q0[1], w0, _steady_current(m, w0)])
    r, r_dot = m.q0[1]+.05, w0
    u = _step_at(law, x, r, r_dot)
    assert law.last.solved
    U, X = _plan(law, x, r, r_dot)
    assert np.abs(X[:, 1]).max() <= wj*(1+PLAN_TOL) and np.abs(X[:, 2]).max() <= m.I_lim*(1+PLAN_TOL)
    assert np.abs(_lqr_plan(law, x, r, r_dot)[1][:, 1]).max() > 1.05*wj          # the LQR plan exceeds the speed limit
    assert u < law.u_lqr and law.columns()["slack_speed"] <= PLAN_TOL*wj


@pytest.mark.parametrize('form', ['A-QS', 'A-RE40'])
def test_current_constraint_holds_on_the_whole_plan(form):
    law = _law(form, k=1)
    m = law.model
    x = np.array([m.q0[1], 0.]+([0.] if law.n == 3 else []))
    r = m.q0[1]+.05
    u = _step_at(law, x, r)
    assert law.last.solved and law.u_lqr > 5*m.R*m.I_lim                          # the LQR move is far outside the current window
    U, X = _plan(law, x, r)
    if law.n == 3:
        i = X[:, 2]
    else:
        W = np.concatenate([[x[1]], X[:-1, 1]])
        i = (U-m.K*m.N*W)/m.R
        assert u == pytest.approx(m.window(x[1])[1], abs=U_TOL*law.u_max)          # first move on the window edge
    assert np.abs(i).max() <= m.I_lim*(1+PLAN_TOL) and np.abs(U).max() <= law.u_max*(1+PLAN_TOL)
    assert law.columns()["slack_current"] <= PLAN_TOL*m.I_lim


def test_solved_move_is_clipped_to_the_actuator_window_and_fed_to_the_observer():
    """Form A (L/R = 2 Ts): the QP move exploits the electrical lag (current constraint on the predicted states) and leaves the
    steady-electrical window every Lab law clips to; the law applies the window edge and the observer is fed that applied u."""
    law = _law('A', k=1)
    m = law.model
    x = np.array([m.q0[1], 0., 0.])
    u = _step_at(law, x, m.q0[1]+.05)
    lo, hi = m.window(x[1])
    assert law.last.solved and law.u_mpc > hi+.1 and u == hi and law.clipped == 1.
    assert np.allclose(law.xbar, law.Phi_o@law.xhat+law.Gam_o*hi, rtol=0, atol=1e-15)


def test_observer_sanity_guard_is_applied(monkeypatch):
    from marine_sat_sim.advanced.controllers import observers as OB
    law = _law('A-QS')
    rec = law.outputs_record()['observer']['gain_check']
    assert rec['normalized_gain'] <= rec['limit'] and rec['error_radius'] < 1.
    monkeypatch.setattr(OB, 'GAIN_SANITY_MAX', 1e-9)
    with pytest.raises(ValueError, match='not sane'):
        _law('A-QS')


def test_input_box_is_hard_on_every_step():
    law = _law('B', k=0)                                                         # AZ, travel +-pi
    m = law.model
    x = np.array([m.q0[0], 0.]); r = m.q0[0]-2.
    u = _step_at(law, x, r)
    U, _ = _plan(law, x, r)
    assert law.u_lqr < -2*law.u_max and u == pytest.approx(-law.u_max, abs=U_TOL*law.u_max)
    assert np.abs(U).max() <= law.u_max*(1+PLAN_TOL) and (np.abs(U) >= law.u_max*(1-PLAN_TOL)).sum() >= 2


# ------------------------------------------------------------------------------------------------ infeasibility, fallback
@pytest.mark.parametrize('form', ['A', 'B'])
def test_infeasible_travel_is_absorbed_by_the_slack_and_recorded(form):
    """Beyond the stop and moving outward: no input sequence keeps theta_1 within travel (hard version infeasible). The soft QP is
    solved, the slack equals the largest predicted violation and is recorded; the tick is not a fallback."""
    law = _law(form, k=1)
    m = law.model; upper = m.travel[1]
    w0 = .5 if form == 'A' else 2.                       # A: 7.4 rad/s^2 authority stops within the horizon; B: 500 rad/s^2
    x = np.array([upper+.05, w0]+([_steady_current(m, w0)] if law.n == 3 else []))
    law.reset(None)
    _step_at(law, x, upper)
    assert law.last.solved and law.unsolved == 0.
    U, X = _plan(law, x, upper)
    violation = float(X[:, 0].max()-upper)
    s = law.columns()['slack_travel']
    assert violation > .04 and s == pytest.approx(violation, rel=1e-3)
    assert law.stats['ticks_with_slack']['travel'] == 1 and law.stats['max_slack']['travel'] == s
    hard = QP.solve_qp(law.P_qp[:law.Np, :law.Np], np.zeros(law.Np), law.A_qp[:law.Np+2*law.Np*law.ns, :law.Np],
                       *[b[:law.Np+2*law.Np*law.ns] for b in law.qp_data(x, 0., *law.reference(upper, 0., 0., 0.))[1:]])
    assert hard.status == QP.PRIMAL_INFEASIBLE                                    # the same rows without slack: certificate


@pytest.mark.parametrize('form', ['A-QS', 'B'])
def test_iteration_cap_one_falls_back_to_clipped_lqr_and_labels(form):
    law = _law(form, k=0, max_iter=1)                                            # AZ, travel +-pi
    m = law.model; y = m.q0[0]
    law.reset(_sig(m, r=y, y=y))
    for j in range(3):
        x = np.array([y, .0])
        u = _step_at(law, x, y-(j+1))                                            # the input or current constraint is active
        lo, hi = m.window(law.xhat[1])
        assert law.unsolved == 1. and law.last.status == QP.MAX_ITER
        assert u == min(max(law.u_lqr, lo), hi) == law.u_mpc
        cols = law.columns()
        assert cols['mpc_unsolved'] == 1. and cols['mpc_status'] == QP.STATUS_CODE[QP.MAX_ITER] and cols['mpc_iter'] == 1.
        assert cols['mpc_unsolved_ticks'] == j+1 and cols['mpc_residual'] > 1.
        assert np.allclose(law.xbar, law.Phi_o@law.xhat+law.Gam_o*u, rtol=0, atol=1e-15)       # observer fed the applied u
    early = ' (3 BEFORE SETTLE_S = 0.3 s, OUTSIDE THE CLASSIFICATION WINDOW)'
    assert MP.SETTLE_S == .3 and law.stats['unsolved_before_settle'] == 3                    # Signals.t = 0 here
    assert law.run_label() == 'MPC NOT CONVERGED ON 3 TICKS'+early
    rows = [dict(time_s=t, az_lab_mpc_unsolved_ticks=n) for t, n in ((0., 0.), (.1, 1.), (.29, 3.), (.3, 3.), (1., 5.))]
    assert MP.unsolved_ticks(rows, 'az') == 5 and MP.unsolved_ticks_before_settle(rows, 'az') == 3
    assert MP.run_label(rows, 'az') == 'MPC NOT CONVERGED ON 5 TICKS'+early
    assert MP.run_label(rows[:1]+rows[3:4], 'az') == 'MPC NOT CONVERGED ON 3 TICKS'                 # none before 0.3 s in these rows
    assert MP.run_label([dict(time_s=.5, az_lab_mpc_unsolved_ticks=2.)], 'az') == 'MPC NOT CONVERGED ON 2 TICKS'
    assert MP.run_label([dict(time_s=0., az_lab_mpc_unsolved_ticks=0.)], 'az') is None and MP.run_label([], 'el') is None


# ------------------------------------------------------------------------------------------------ observer
@pytest.mark.parametrize('form', ['A', 'A-QS', 'B'])
@pytest.mark.parametrize('k', [0, 1])
def test_observer_is_the_dob_observer(form, k):
    law, dob = _law(form, k=k), _law(form, k=k, family='DOB')
    assert law.w_o == dob.w_o and np.array_equal(law.requested, dob.requested) and law.electrical_pole_kept is None
    assert np.allclose(law.L_o, dob.L, rtol=1e-12, atol=0) and np.allclose(law.M_o, dob.M, rtol=1e-12, atol=0)
    assert np.allclose(law.Phi_o, dob.Phi, rtol=0, atol=0) and law.pole_err <= 1e-8


def test_fast_electrical_pole_is_kept_and_the_estimate_stays_bounded(record_property):
    """RE40 at form A (L/R = 0.29 ms << Ts): the DOB pole rule would need |M| ~ 1e19; the kept electrical pole gives a bounded gain
    and the estimate converges although the plant receives a different (window-clipped) command than the observer."""
    law = _law('A-RE40', k=1)
    m = law.model
    a_e = math.exp(-TS*m.R/m.L)
    assert law.electrical_pole_kept == a_e and a_e in law.requested and np.abs(law.M_o).max() < 1e4
    assert law.inputs_record()['parameters']['observer']['electrical_pole_kept'] == a_e
    x = np.array([m.q0[1], 0., 0.]); law.reset(_sig(m, r=x[0], y=x[0]))
    err = []
    for j in range(150):
        r = m.q0[1]+(.02 if j >= 5 else 0.)
        u = law.step(_sig(m, r=r, y=float(x[0])))
        err.append(float(np.abs(law.xhat[:3]-x).max()))
        lo, hi = m.window(x[1])
        x = law.Ad@x+law.Bd*(.98*min(max(u, lo), hi))                            # 2 % actuator gain error, unknown to the law
    assert max(err) < 1. and abs(x[0]-m.q0[1]-.02) < 1e-3
    record_property('max_estimate_error', max(err))


# ------------------------------------------------------------------------------------------------ closed loop on the design model
@pytest.mark.parametrize('form', ['A-QS', 'B'])
def test_unconstrained_closed_loop_matches_lqr_on_a_filtered_sine(form):
    lqr, mpc = _law(form, family='LQR'), _law(form)
    m = mpc.model
    cf = LR.CommandFilter(TS, LR.derive_reference(ReferenceSpec(), m, TS, None)['w_f_rad_s'])
    cf.reset(m.q0[1])
    cmds = []
    for j in range(300):
        r = m.q0[1]+.01*math.sin(2*math.pi*.5*j*TS)
        cmds.append((r,)+tuple(cf.update(r)))
    out = {}
    for name, law in (('lqr', lqr), ('mpc', mpc)):
        x = np.array([m.q0[1], 0.]); law.reset(_sig(m, r=x[0], y=x[0])); ys, us = [], []
        for r, rd, rdd in cmds:
            u = law.step(_sig(m, r=r, y=float(x[0]), r_dot=rd, r_ddot=rdd))
            x = law.Ad@x+law.Bd*u if name == 'mpc' else mpc.Ad@x+mpc.Bd*u
            ys.append(x[0]); us.append(u)
        out[name] = (np.array(ys), np.array(us))
    assert mpc.stats['unsolved'] == 0 and mpc.stats['max_iterations'] <= 100
    assert np.abs(out['mpc'][1]-out['lqr'][1]).max() <= 1e-4*mpc.u_max
    assert np.abs(out['mpc'][0]-out['lqr'][0]).max() <= 1e-6


def test_large_step_at_level_b_converges_every_tick(record_property):
    law = _law('B')
    m = law.model
    cf = LR.CommandFilter(TS, LR.derive_reference(ReferenceSpec(), m, TS, None)['w_f_rad_s']); cf.reset(m.q0[1])
    x = np.array([m.q0[1], 0.]); law.reset(_sig(m, r=x[0], y=x[0]))
    target = m.q0[1]+.5
    for j in range(250):
        r = target if j >= 5 else m.q0[1]
        rd, rdd = cf.update(r)
        u = law.step(_sig(m, r=r, y=float(x[0]), r_dot=rd, r_ddot=rdd))
        x = law.Ad@x+law.Bd*u
    assert law.stats['unsolved'] == 0 and abs(x[0]-target) < 1e-6
    assert law.stats['ticks_with_slack'] == {'speed': 0, 'travel': 0}
    record_property('max_iterations', law.stats['max_iterations'])


# ------------------------------------------------------------------------------------------------ protocol, records, refusals
@pytest.mark.parametrize('form', ['A', 'A-QS', 'B'])
def test_protocol_columns_records_and_one_factorisation(form):
    law = _law(form)
    m = law.model; y = m.q0[1]
    keys = tuple(law.columns())
    assert {'theta_hat', 'w_hat', 'd_hat', 'innovation', 'u_ref', 'u_lqr', 'u_mpc', 'clipped', 'ref_limited', 'mpc_iter',
            'mpc_residual', 'mpc_unsolved', 'mpc_unsolved_ticks', 'mpc_status', 'mpc_start'} <= set(keys)
    assert ('i_hat' in keys) == (m.form == 'A')
    assert {k for k in keys if k.startswith('slack_')} == {f'slack_{s[0]}' for s in law.soft}
    assert ('slack_current' in keys) == (m.form != 'B')
    n_fact = law.solver.factorizations
    assert n_fact == law.solver.ladder_size
    law.reset(_sig(m, r=y, y=y))
    for j in range(6):
        law.step(_sig(m, r=y+.001*j, y=y, r_dot=.05, r_ddot=.1))
        assert tuple(law.columns()) == keys and all(isinstance(v, float) and math.isfinite(v) for v in law.columns().values())
    xh = law.xhat.copy()
    law.hold(_sig(m, r=y, y=y+1e-4, visible=False))
    assert tuple(law.columns()) == keys and law.columns()['mpc_iter'] == 0. and law.stats['hold'] == 1
    assert np.allclose(law.xbar, law.Phi_o@law.xhat, rtol=0, atol=1e-15) and not np.array_equal(law.xhat, xh)
    assert law.solver.factorizations == n_fact                                    # no factorisation per tick
    inputs, outputs = law.inputs_record(), law.outputs_record()
    json.dumps(inputs, allow_nan=False); json.dumps(LB.jsonable(outputs), allow_nan=False)
    p = inputs['parameters']
    assert p['horizon_Np'] == MP.HORIZON == 20 and p['solver']['max_iter'] == 4000 and p['solver']['eps_abs'] == 1e-6
    assert p['weights']['Q_diag'] and {c['name'] for c in p['constraints']} == {'input'} | {s[0] for s in law.soft}
    assert all(c['kind'] == ('HARD' if c['name'] == 'input' else 'SOFT') for c in p['constraints'])
    assert np.array_equal(outputs['P'], law.P) and outputs['factorisation']['factorizations'] == n_fact
    assert 'solve_time' in outputs and 'solve_time' not in json.dumps(inputs) and 'run' not in outputs
    assert _law(form).inputs_record() == inputs                                   # deterministic identity input
    assert _law(form, horizon=10).inputs_record() != inputs


def test_runs_are_deterministic():
    outs = []
    for _ in range(2):
        law = _law('A-QS'); m = law.model; y = m.q0[1]; law.reset(_sig(m, r=y, y=y)); x = np.array([y, 0.]); seq = []
        for j in range(60):
            u = law.step(_sig(m, r=y+.05, y=float(x[0]))); seq.append((u, law.iter, law.columns()['mpc_residual']))
            x = law.Ad@x+law.Bd*u
        outs.append(seq)
    assert outs[0] == outs[1]


def test_refusals_with_a_reason():
    sc, models = _world('A-QS'); m = models[1]
    with pytest.raises(ValueError, match='unknown params'):
        _law(bogus=1)
    for bad in (dict(horizon=0), dict(horizon=2.5), dict(horizon=True), dict(max_iter=0), dict(eps_abs=-1.), dict(rho=0.)):
        with pytest.raises(ValueError, match='MPC'):
            _law(**bad)
    with pytest.raises(ValueError, match='needs the per-axis design model'):
        LC.factory('MPC')(LawSpec(family='MPC'), dataclasses.replace(_ctx(sc, m), model=None))
    with pytest.raises(ValueError, match='lacks'):
        _law(model=dataclasses.replace(m, V_bus=None))
    with pytest.raises(ValueError, match='too high'):
        _law(w_o_rad_s=1e4)


def test_planned_status_still_refuses_without_the_architect_flip(monkeypatch):
    monkeypatch.setitem(LC.FAMILIES, 'MPC', LC.FAMILIES['MPC']._replace(status=LC.PLANNED))
    with pytest.raises(ValueError, match='PLANNED'):
        LC.factory('MPC')


# ------------------------------------------------------------------------------------------------ real ADVANCED runs (Lab path)
def _run(spec, seconds=1.0):
    from marine_sat_sim.advanced.runner import run_spec_advanced
    return run_spec_advanced(ex.scenario_spec('MODERATE', 10., 225., None, seconds), None, AdvancedSpec.model_validate(spec))


def _lab_spec(form, **params):
    axis = FORMS[form] if form != 'B' else dict(motor=FORMS['B']['motor'])
    c = dict(kind='LAB', stop_aware_anti_windup=True, az_unwrap='TRAVEL_AWARE', law=dict(family='MPC', params=params))
    return dict(az=dict(axis, controller=c), el=dict(axis, controller=dict(c, az_unwrap='OFF')))


@pytest.mark.parametrize('form', ['A', 'B'])
def test_short_advanced_run_through_the_lab_path(form):
    rows, _, meta = _run(_lab_spec(form))
    assert len(rows) >= 500 and rows[-1]['time_s'] >= 0.99
    lab = [k for k in rows[0] if '_lab_' in k]
    assert all(isinstance(r[k], float) and math.isfinite(r[k]) for r in rows for k in lab)
    for a in AXES:
        own = {k for k in lab if k.startswith(f'{a}_lab_')}
        assert {f'{a}_lab_{s}' for s in ('u', 'valid', 'theta_hat', 'd_hat', 'u_lqr', 'mpc_iter', 'mpc_residual', 'mpc_unsolved',
                                          'mpc_unsolved_ticks', 'slack_travel')} <= own
        valid = [r for r in rows if r[f'{a}_lab_valid'] == 1.]
        assert valid and all(r[f'{a}_lab_mpc_unsolved'] == 0. and r[f'{a}_lab_mpc_iter'] >= 1. for r in valid)
        assert MP.run_label(rows, a) is None
        rec = meta['advanced']['controller_lab']['axes'][a]
        assert rec['family'] == 'MPC' and rec['status'] == LC.AVAILABLE
        assert rec['outputs_record']['riccati_residual_rel'] <= 1e-9 and rec['outputs_record']['factorisation']['factorizations'] >= 1
        assert meta['advanced']['hook_labels'][f'{a}_controller_lab']['parameters']['horizon_Np'] == 20
    assert any(r['az_lab_u'] != 0. for r in rows[1:])
    assert meta['configuration']['pid'][0]['family'] == 'MPC'
    json.dumps(meta, allow_nan=False)


def test_forced_iteration_cap_in_a_real_run_is_numeric_and_labelled():
    from marine_sat_sim.application import failure_class as FC
    rows, _, meta = _run(_lab_spec('B', max_iter=1, eps_abs=1e-30, eps_rel=0.))     # one iteration cannot meet this tolerance
    n = {a: MP.unsolved_ticks(rows, a) for a in AXES}
    assert sum(n.values()) > 0
    for a in AXES:
        m = MP.unsolved_ticks_before_settle(rows, a)
        assert 0 <= m <= n[a] and n[a]-m > 0                                    # ticks inside the classification window too
        assert MP.run_label(rows, a) == (f'MPC NOT CONVERGED ON {n[a]} TICKS'
                                         +(f' ({m} BEFORE SETTLE_S = 0.3 s, OUTSIDE THE CLASSIFICATION WINDOW)' if m else ''))
        fell = [r for r in rows if r[f'{a}_lab_mpc_unsolved'] == 1.]
        assert all(r[f'{a}_lab_u'] == r[f'{a}_lab_u_mpc'] for r in fell)
    g = FC.gate(rows, 0.)
    assert g is not None and g['name'] == FC.NUMERIC and any('_mpc_unsolved' in e['column'] for e in g['evidence'])

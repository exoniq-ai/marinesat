"""Controller Lab U2 (advanced/controllers/pid_family.py; DESIGN §2): PID_IMPROVED, GS_PID, FF_PID.

Each equation is checked against an independent reference: control/pid.PID (unsaturated identity), a closed-loop simulation of the
ZOH design model with the actuator window (windup), advanced/control.design_axis (schedule nodes), and the executable plant.solve
(feedforward). One short real ADVANCED run per family goes through the Lab path (LabHooks)."""
import dataclasses
import functools
import json
import math

import numpy as np
import pytest

from marine_sat_sim.advanced import controllers as LC
from marine_sat_sim.advanced import control as C
from marine_sat_sim.advanced.controllers import base as LB
from marine_sat_sim.advanced.controllers import model as LM
from marine_sat_sim.advanced.controllers import pid_family as PF
from marine_sat_sim.advanced.controllers import reference as LR
from marine_sat_sim.advanced.controllers.spec import LawSpec, ReferenceSpec
from marine_sat_sim.advanced.drivetrain import apply_advanced
from marine_sat_sim.advanced.mode import AXES, AdvancedSpec, resolve
from marine_sat_sim.antenna.moving_base import BaseMotion
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.control.pid import PID, PIDParameters
from marine_sat_sim.drive_design import experiment as ex
from marine_sat_sim.math.rotations import euler_rotation

KBMS = 'reference.kollmorgen.kbms-35x01-a'
RE40 = 'manufacturer.maxon.148877'
TS = .01
FORMS = {
    'A': {},
    'A-QS': dict(motor=dict(record_id=RE40, fidelity='A-QS'), drive=dict(bus_voltage_V=48.)),
    'B': dict(motor=dict(record_id=KBMS, fidelity='B'), controller=dict(kind='TRAVEL_AWARE_PID', stop_aware_anti_windup=True,
                                                                         gains=dict(kp=600., ki=60., kd=20., lower=-10., upper=10.))),
}
FAMILY_NAMES = ('PID_IMPROVED', 'GS_PID', 'FF_PID')


@pytest.fixture(autouse=True)
def _enable_families(monkeypatch):
    for name in FAMILY_NAMES:
        monkeypatch.setitem(LC.FAMILIES, name, LC.FAMILIES[name]._replace(status=LC.AVAILABLE))


@functools.lru_cache(maxsize=None)
def _world(form):
    p = ex.project_for_spec(ex.scenario_spec('MODERATE', 10., 225., None, .1))
    sc = build_scenario(p)
    resolved = resolve(dict(az=FORMS[form], el=FORMS[form]), p.dt_s)
    apply_advanced(sc, resolved, p.dt_s)
    models = [LM.axis_model(sc, k, resolved.axes[a], TS) for k, a in enumerate(AXES)]
    return sc, models


def _ctx(sc, model, k=1, existing=None):
    existing = existing if existing is not None else sc.controllers[k]
    ref = LR.derive_reference(ReferenceSpec(), model, TS, existing)
    return LB.LawContext(axis=AXES[k], k=k, Ts=TS, level=(model.level if model is not None else 'A'), model=model, axis_spec=None, reference=ref,
                         existing_pid=existing, diagnostic=False)


def _law(family, form='A-QS', k=1, model=None, **params):
    sc, models = _world(form)
    m = models[k] if model is None else model
    return LC.factory(family)(LawSpec(family=family, params=params), _ctx(sc, m, k))


def _sig(model, r=0., y=0., r_dot=0., r_ddot=0., y_rate=0., y_all=None, att=(0., 0., 0.), freeze=False, k=None):
    k = model.k if k is None else k
    y_all = tuple(y_all) if y_all is not None else (y, y)
    return LB.Signals(t=0., k=k, axis=AXES[k], r=r, r_dot=r_dot, r_ddot=r_ddot, y=y, y_rate=y_rate, y_all=y_all, y_rate_all=(0., y_rate),
                      i_meas=None, gyro=None, specific_force=None, attitude_hat=att, freeze_integral=freeze, visible=True, model=model)


# ------------------------------------------------------------------------------------------------ PID_IMPROVED
@pytest.mark.parametrize('form', ['A', 'A-QS', 'B'])
def test_pid_improved_equals_control_pid_when_unsaturated(form):
    sc, models = _world(form); m = models[1]
    gains = dict(kp=3.0, ki=2.0, kd=.4)
    law = _law('PID_IMPROVED', form, beta=1.0, gains=gains)
    tau = law.tau
    pid = PID(PIDParameters(sample_time_s=TS, lower=-1e6, upper=1e6, derivative_filter_s=tau, **gains))
    rng = np.random.default_rng(7)
    y = 0.; worst = 0.
    for n in range(400):
        r = .02*math.sin(.05*n)+.005*rng.standard_normal()
        y += .004*rng.standard_normal()
        u = law.step(_sig(m, r=r, y=y))
        lo, hi = m.window(0.)
        assert lo < u < hi
        worst = max(worst, abs(u-pid.update(r, y)), abs(law.I-pid.integral))
    assert worst <= 1e-12


def test_set_point_weight_enters_the_proportional_term_only():
    law = _law('PID_IMPROVED', beta=.4, gains=dict(kp=3., ki=2., kd=.4))
    ref = _law('PID_IMPROVED', beta=1., gains=dict(kp=3., ki=2., kd=.4))
    m = law.model
    for n in range(50):
        r, y = .01*math.sin(.2*n), .003*n % .02
        a, b = law.step(_sig(m, r=r, y=y)), ref.step(_sig(m, r=r, y=y))
        assert abs(a-(b-3.*(1-.4)*r)) <= 1e-12 and abs(law.I-ref.I) <= 1e-12


def test_back_calculation_equation_and_freeze():
    law = _law('PID_IMPROVED', beta=1., gains=dict(kp=3., ki=2., kd=.4))
    m = law.model; lo, hi = m.window(0.)
    I0 = law.I = .7
    u = law.step(_sig(m, r=5., y=0.))                       # kp e = 15 V >> window
    v = 3.*5.+(I0+2.*5.*TS)
    assert u == hi and law.saturated == 1.0
    Tt = math.sqrt(.4/2.)
    assert abs(law.I-((I0+2.*5.*TS)+TS*(u-v)/Tt)) <= 1e-15
    free = _law('PID_IMPROVED', beta=1., gains=dict(kp=3., ki=2., kd=.4))
    free.step(_sig(m, r=.001, y=0., freeze=True))
    assert free.I == 0.0                                     # frozen: no ki e accumulation, unsaturated: no back-calculation term
    free.step(_sig(m, r=.001, y=0.))
    assert free.I == pytest.approx(2.*.001*TS, abs=1e-15)


def test_window_sees_the_current_clamp():
    """A-QS: the clamp I_lim limits the command around the back-EMF, tighter than the bus rails (G-016)."""
    sc, models = _world('A-QS'); m = models[1]
    law = _law('PID_IMPROVED', 'A-QS', beta=1.)
    w = 20.
    lo, hi = m.window(w)
    assert hi < m.V_bus and lo > -m.V_bus and hi == pytest.approx(m.K*m.N*w+m.R*m.I_lim)
    assert law.step(_sig(m, r=3., y=0., y_rate=w)) == hi
    assert _law('PID_IMPROVED', 'A-QS', beta=1.).step(_sig(m, r=-3., y=0., y_rate=w)) == lo


def _simulate(model, law, pid, r, steps):
    """Closed loop with the ZOH design model and the actuator window of the true rate (the plant side clamp)."""
    Ad, Bd, _, _ = model.discrete(TS, model.q0)
    x = np.array([model.q0[1], 0., 0.][:Ad.shape[0]]); y_hist, I_hist, sat = [], [], 0
    for n in range(steps):
        y, w = x[0], x[1]
        if law is not None:
            u = law.step(_sig(model, r=r, y=y, y_rate=w)); I_hist.append(law.I); sat += int(law.saturated)
        else:
            u = pid.update(r, y); I_hist.append(pid.integral)
        lo, hi = model.window(w)
        x = Ad@x+(Bd*min(max(u, lo), hi)).ravel(); y_hist.append(x[0])
    return np.array(y_hist), np.array(I_hist), sat


@pytest.mark.parametrize('form,step', [('A-QS', 2.5), ('B', 8.), ('A', 2.5)])
def test_integrator_bounded_in_saturation_and_recovery_overshoot_smaller_than_conditional(form, step):
    sc, models = _world(form); m = models[1]
    law = _law('PID_IMPROVED', form, beta=1.)
    lo, hi = m.u_limit
    cond = PID(PIDParameters(kp=law.kp, ki=law.ki, kd=law.kd, sample_time_s=TS, lower=lo, upper=hi, derivative_filter_s=law.tau))
    q0 = m.q0[1]
    y_a, I_a, sat = _simulate(m, law, None, q0+step, 800)
    y_c, I_c, _ = _simulate(m, None, cond, q0+step, 800)
    n_sat = 100                                              # the actuator window is active for more than 1 s
    assert sat >= n_sat or form == 'B'
    # |I| bound of the back-calculated state: I = u_sat - (kp - ki Tt) e + kd D at equilibrium of the saturated phase
    e_max = step; Tt = law._tt(law.kp, law.ki, law.kd)
    bound = max(abs(lo), abs(hi))+(law.kp+law.ki*Tt)*e_max+law.kd*np.abs(np.diff(y_a)).max()/TS
    assert np.abs(I_a).max() <= bound
    plain = law.ki*step*TS*np.arange(1, n_sat+1)[-1]         # what an unprotected integrator collects over 1 s at the full error
    over_a, over_c = (y_a.max()-(q0+step))/step, (y_c.max()-(q0+step))/step
    assert over_a < over_c
    assert over_a < .5*over_c or over_c < .05
    if form != 'B':
        assert np.abs(I_a).max() < 4*plain+bound


# ------------------------------------------------------------------------------------------------ design and refusals
@pytest.mark.parametrize('form', ['A', 'A-QS', 'B'])
@pytest.mark.parametrize('k', [0, 1])
def test_design_meets_targets_and_the_sampled_loop_is_stable(form, k):
    law = _law('PID_IMPROVED', form, k=k)
    rec = law.design_record; t = law.targets
    assert rec['sampled_spectral_radius'] < 1.
    assert rec['achieved_zeta'] >= t.min_zeta or rec['stiffness_Nm_rad'] <= t.stiffness_floor_Nm_rad+1e-9
    if form == 'A':                                          # = advanced/control.design_axis on the same plant
        sc, models = _world(form); m = models[k]
        d = C.design_axis(m.J_load(m.q0), m.J_axial, m.K, m.R, m.L, m.N, m.V_bus, sample_time_s=TS, derivative_filter_s=law.tau,
                          targets=t, axis=m.axis)
        assert (law.kp, law.ki, law.kd) == (d['kp'], d['ki'], d['kd'])
    else:                                                    # torque domain: the same kp = S/tpv, ki = kp w_n/10
        sc, models = _world(form); m = models[k]
        S = rec['stiffness_Nm_rad']
        assert law.kp == pytest.approx(S/m.torque_gain(), rel=1e-12)
        assert law.ki == pytest.approx(law.kp*math.sqrt(S/m.J(m.q0))/10., rel=1e-12)


def test_unstable_sampled_design_is_refused():
    with pytest.raises(ValueError, match='unstable in the sampled loop'):
        _law('PID_IMPROVED', 'A-QS', gains=dict(kp=1e5, ki=1., kd=0.))


def test_refusals_with_a_reason():
    sc, models = _world('A-QS')
    with pytest.raises(ValueError, match='unknown params'):
        _law('PID_IMPROVED', bogus=1)
    with pytest.raises(ValueError, match='beta must be in'):
        _law('PID_IMPROVED', beta=1.5)
    with pytest.raises(ValueError, match='needs params.gains'):
        LC.factory('PID_IMPROVED')(LawSpec(family='PID_IMPROVED'), _ctx(sc, None, 1))
    with pytest.raises(ValueError, match='needs the plant model with the EL travel'):
        LC.factory('GS_PID')(LawSpec(family='GS_PID', params=dict(nodes=3)), dataclasses.replace(_ctx(sc, models[1]), model=None))
    with pytest.raises(ValueError, match='needs the plant model with the mount rotation'):
        LC.factory('FF_PID')(LawSpec(family='FF_PID'), dataclasses.replace(_ctx(sc, models[1]), model=None))
    with pytest.raises(ValueError, match='attitude_hat'):
        _law('FF_PID').step(_sig(models[1], att=None))


def test_planned_status_still_refuses_without_the_architect_flip(monkeypatch):
    monkeypatch.setitem(LC.FAMILIES, 'GS_PID', LC.FAMILIES['GS_PID']._replace(status=LC.PLANNED))
    with pytest.raises(ValueError, match='PLANNED'):
        LC.factory('GS_PID')


# ------------------------------------------------------------------------------------------------ GS_PID
@pytest.mark.parametrize('form', ['A', 'A-QS', 'B'])
def test_gs_pid_nodes_continuity_and_design_rule(form):
    law = _law('GS_PID', form, k=0, nodes=9)
    sc, models = _world(form); m = models[0]
    assert law.active and law.variation > .05
    rec = law.outputs_record()
    assert rec['schedule_status'] == 'ACTIVE' and len(rec['node_gains']) == 9
    t = law.targets
    for qe, J, z, S, rho, g in zip(law.nodes_q, law.J_nodes, rec['node_zeta'], rec['node_stiffness_Nm_rad'],
                                   rec['node_spectral_radius'], law.node_gains):
        assert z >= t.min_zeta or S <= t.stiffness_floor_Nm_rad+1e-9           # zeta at every node
        assert rho < 1.
        assert J == pytest.approx(m.J_load((m.q0[0], qe)), rel=1e-14)
        assert tuple(law.gains_at(qe)) == pytest.approx(tuple(g), rel=1e-14)       # exact at the nodes
        if form == 'A':                                                              # node gains = design_axis(J_load(node))
            d = C.design_axis(J, m.J_axial, m.K, m.R, m.L, m.N, m.V_bus, sample_time_s=TS, derivative_filter_s=law.tau,
                              targets=t, axis=m.axis)
            assert tuple(g) == (d['kp'], d['ki'], d['kd'])
    assert not np.allclose(law.node_gains[0], law.node_gains[-1])                    # a real schedule
    # linear between nodes, no jump anywhere
    grid = np.linspace(law.nodes_q[0], law.nodes_q[-1], 4001)
    G = np.array([law.gains_at(q) for q in grid])
    dq = grid[1]-grid[0]
    slope = np.abs(np.diff(law.node_gains, axis=0)).max(axis=0)/np.diff(law.nodes_q).min()
    assert (np.abs(np.diff(G, axis=0)).max(axis=0) <= slope*dq*(1+1e-9)+1e-12).all()
    mid = .5*(law.nodes_q[3]+law.nodes_q[4])
    assert tuple(law.gains_at(mid)) == pytest.approx(tuple(.5*(law.node_gains[3]+law.node_gains[4])), rel=1e-12)
    assert tuple(law.gains_at(law.nodes_q[0]-1.)) == tuple(law.node_gains[0])        # clamped at the ends


def test_gs_pid_schedules_on_the_measured_el_encoder():
    law = _law('GS_PID', 'A-QS', k=0, nodes=9)
    m = law.model
    for q_el in (.2, .7, 1.2):
        law.step(_sig(m, r=.01, y=0., y_all=(0., q_el), k=0))
        c = law.columns()
        assert (c['kp'], c['ki'], c['kd']) == tuple(law.gains_at(q_el)) and c['sched_el_rad'] == q_el and c['schedule_active'] == 1.0


def test_gs_pid_with_no_inertia_variation_is_bit_equal_to_pid_improved_and_records_inactive():
    gs = _law('GS_PID', 'A-QS', k=1)                    # EL load inertia does not depend on the EL angle
    base = _law('PID_IMPROVED', 'A-QS', k=1)
    assert not gs.active and gs.variation < 1e-12
    assert gs.outputs_record()['schedule_status'] == 'SCHEDULE INACTIVE'
    m = gs.model; rng = np.random.default_rng(3)
    for n in range(300):
        s = _sig(m, r=.3*math.sin(.03*n), y=.3*math.sin(.03*n-.2)+.01*rng.standard_normal(), y_rate=.1*rng.standard_normal(),
                 y_all=(0., 1.5*rng.random()), freeze=(n % 37 == 0))
        assert gs.step(s) == base.step(s) and gs.I == base.I and gs.D == base.D


def test_gs_pid_below_one_percent_variation_is_inactive_and_bit_equal():
    sc, models = _world('A-QS'); m = models[0]

    class Mech:                                         # AZ load inertia varying by about 0.6 % over the EL travel
        def mass_matrix(self, q):
            M = np.array(m.mass_matrix(m.q0), float)
            M[0, 0] *= 1.+.004*float(q[1])
            return M

        def terms(self, q, qd, base):
            return self.mass_matrix(q), np.zeros(2)

    flat = dataclasses.replace(m, mechanism=Mech())
    gs = _law('GS_PID', 'A-QS', k=0, model=flat); base = _law('PID_IMPROVED', 'A-QS', k=0, model=flat)
    assert 0. < gs.variation < .01 and not gs.active
    assert gs.outputs_record()['schedule_status'] == 'SCHEDULE INACTIVE'
    for n in range(100):
        s = _sig(flat, r=.2*math.sin(.05*n), y=.1*math.cos(.05*n), y_all=(0., .01*n), k=0)
        assert gs.step(s) == base.step(s)


# ------------------------------------------------------------------------------------------------ FF_PID
def _gravity(sc, att):
    return sc.pedestal.rotation.T@euler_rotation(*att).T@np.array([0., 0., 9.80665])


@pytest.mark.parametrize('form', ['A-QS', 'B'])
@pytest.mark.parametrize('k', [0, 1])
def test_feedforward_reproduces_the_plant_acceleration_on_a_fixed_base(form, k, record_property):
    sc, models = _world(form); m, mo = models[k], models[1-k]
    law = _law('FF_PID', form, k=k)
    rng = np.random.default_rng(11 + k)
    lo, hi = np.array(models[0].travel_all).T
    worst = worst_viscous = 0.; used = 0; J_min = 1e9
    for _ in range(80):
        q = lo+(hi-lo)*(.1+.8*rng.random(2))
        r_dot, r_ddot = rng.uniform(-1., 1.), rng.uniform(-.5, .5)
        att = tuple(.2*rng.standard_normal(3))
        tau, u_ff = law.feedforward(_sig(m, r_dot=r_dot, r_ddot=r_ddot, y_all=tuple(q), att=att, k=k))
        base = BaseMotion.fixed(_gravity(sc, att))
        qd = np.zeros(2); qd[k] = r_dot
        x = np.zeros(6)
        for j, ratio in enumerate(sc.plant.ratios):
            x[3*j+1], x[3*j+2] = qd[j]*ratio, q[j]*ratio
        out = sc.plant.solve(x, np.zeros(2), base)                                     # M and h do not depend on the commands
        M, h = out['mass'], out['bias']
        r_eff = r_ddot-m.coulomb*math.tanh(r_dot/m.transition)/M[k, k]                 # the Coulomb term is outside the DESIGN equation
        u_o = mo.actuator(M[1-k, k]*r_eff+h[1-k], 0.)                                  # holds the other axis at qdd = 0
        if not (m.window(r_dot)[0] < u_ff < m.window(r_dot)[1] and mo.window(0.)[0] < u_o < mo.window(0.)[1]):
            continue                                                                   # outside the current window: not an FF question
        cmd = np.zeros(2); cmd[k], cmd[1-k] = u_ff, u_o
        qdd = sc.plant.solve(x, cmd, base)['qdd']
        used += 1; J_min = min(J_min, M[k, k])
        assert abs(qdd[1-k]) < 1e-9
        worst = max(worst, abs(qdd[k]-r_eff))
        worst_viscous = max(worst_viscous, abs(qdd[k]-r_ddot))
    assert used >= 30
    record_property('worst_abs_error_rad_s2', worst); record_property('worst_abs_error_vs_r_ddot_rad_s2', worst_viscous)
    assert worst < 1e-6                                   # exact up to the Coulomb term that is outside the DESIGN equation
    assert worst_viscous <= 1.01*m.coulomb/J_min+1e-6   # ... which is the whole remaining difference (<= coulomb/J)


def test_feedforward_term_enters_before_the_clip_and_adds_to_the_pid_command():
    sc, models = _world('B'); m = models[1]
    gains = dict(kp=3., ki=2., kd=.4)
    ff, pid = _law('FF_PID', 'B', beta=1., gains=gains), _law('PID_IMPROVED', 'B', beta=1., gains=gains)
    s = _sig(m, r=.01, y=.002, r_dot=.5, r_ddot=2., y_all=(.1, .6), att=(.05, -.02, .3))
    tau, u_ff = ff.feedforward(s)
    assert u_ff == pytest.approx(tau/m.N, rel=1e-14)
    a, b = ff.step(s), pid.step(s)
    assert a-b == pytest.approx(u_ff, abs=1e-12) and ff.columns()['ff_u'] == u_ff and ff.columns()['ff_tau_Nm'] == tau
    big = _sig(m, r=.01, y=.002, r_dot=0., r_ddot=1e4)                          # FF alone beyond T_peak: clipped, back-calculated
    u = ff.step(big)
    assert abs(u) == m.T_peak and ff.saturated == 1.0


def test_feedforward_actuator_map_at_level_a():
    sc, models = _world('A'); m = models[1]
    ff = _law('FF_PID', 'A')
    s = _sig(m, r_dot=.4, r_ddot=1.2, y_all=(0., .5))
    tau, u_ff = ff.feedforward(s)
    assert u_ff == pytest.approx(m.R*tau/(m.K*m.N)+m.K*m.N*.4, rel=1e-14)
    _, h = m.terms(np.array([0., .5]), np.zeros(2), BaseMotion.fixed(_gravity(sc, (0., 0., 0.))))
    assert tau == pytest.approx(m.J((0., .5))*1.2+m.b*.4+h[1], rel=1e-12)


# ------------------------------------------------------------------------------------------------ protocol
@pytest.mark.parametrize('family', FAMILY_NAMES)
def test_protocol_columns_records_hold_and_reset(family):
    law = _law(family)
    m = law.model
    keys = tuple(law.columns())
    assert all(isinstance(v, float) and math.isfinite(v) for v in law.columns().values())
    s = _sig(m, r=.05, y=.01, r_dot=.1, r_ddot=.2, y_rate=.1, y_all=(0., .3))
    for _ in range(5):
        law.step(s)
        assert tuple(law.columns()) == keys and all(math.isfinite(v) for v in law.columns().values())
    state = (law.I, law.D)
    law.hold(dataclasses.replace(s, y=.5))
    assert (law.I, law.D) == state and law.prev == .5
    law.reset(s)
    assert (law.I, law.D, law.prev) == (0., 0., None)
    inputs, outputs = law.inputs_record(), law.outputs_record()
    assert inputs['family'] == family and inputs['method_id'] and inputs['parameters']['beta'] == PF.DEFAULT_BETA
    json.dumps(inputs, allow_nan=False); json.dumps(LB.jsonable(outputs), allow_nan=False)
    assert outputs['kp'] == law.kp and outputs['design']['sampled_spectral_radius'] < 1.
    assert _law(family).inputs_record() == inputs                                   # deterministic identity input
    assert _law(family, beta=.5).inputs_record() != inputs


# ------------------------------------------------------------------------------------------------ real ADVANCED runs (Lab path)
def _run(spec, seconds=1.0):
    from marine_sat_sim.advanced.runner import run_spec_advanced
    return run_spec_advanced(ex.scenario_spec('MODERATE', 10., 225., None, seconds), None, AdvancedSpec.model_validate(spec))


def _lab_spec(family, form='A'):
    axis = FORMS[form] if form != 'B' else dict(motor=FORMS['B']['motor'])
    c = dict(kind='LAB', stop_aware_anti_windup=True, az_unwrap='TRAVEL_AWARE', law=dict(family=family, params={}))
    return dict(az=dict(axis, controller=c), el=dict(axis, controller=dict(c, az_unwrap='OFF')))


@pytest.mark.parametrize('family,form', [('PID_IMPROVED', 'A'), ('GS_PID', 'A'), ('FF_PID', 'A'), ('FF_PID', 'B'), ('GS_PID', 'A-QS')])
def test_short_advanced_run_through_the_lab_path(family, form):
    rows, _, meta = _run(_lab_spec(family, form))
    assert len(rows) >= 500 and rows[-1]['time_s'] >= 0.99
    lab = [k for k in rows[0] if '_lab_' in k]
    for a in AXES:
        own = {k for k in lab if k.startswith(f'{a}_lab_')}
        assert {f'{a}_lab_{s}' for s in ('u', 'valid', 'integral', 'saturated', 'kp', 'ki', 'kd')} <= own
    assert all(isinstance(r[k], float) and math.isfinite(r[k]) for r in rows for k in lab)
    assert {'az_lab_ff_u', 'az_lab_ff_tau_Nm'} <= set(lab) if family == 'FF_PID' else True
    assert {'az_lab_sched_el_rad'} <= set(lab) if family == 'GS_PID' else True
    assert any(r['az_lab_u'] != 0. for r in rows[1:])
    labm = meta['advanced']['controller_lab']['axes']
    for a in AXES:
        assert labm[a]['family'] == family and labm[a]['status'] == LC.AVAILABLE and labm[a]['level'] == ('A' if form == 'A' else form) or \
            labm[a]['level'] == 'HISTORICAL BINDING'
        assert labm[a]['outputs_record']['kp'] > 0 and labm[a]['outputs_record']['design']['sampled_spectral_radius'] < 1.
        assert meta['advanced']['hook_labels'][f'{a}_controller_lab']['family'] == family
    pid = meta['configuration']['pid']
    assert pid[0]['controller'] == LC.LAB_LABEL and pid[0]['family'] == family
    if family == 'GS_PID':
        assert labm['az']['outputs_record']['schedule_status'] == 'ACTIVE'
        assert labm['el']['outputs_record']['schedule_status'] == 'SCHEDULE INACTIVE'
    json.dumps(meta, allow_nan=False)


def test_hold_follows_the_measurement_so_no_derivative_kick_after_a_gap():
    law = _law('PID_IMPROVED', gains=dict(kp=3., ki=.5, kd=.4)); m = law.model
    law.step(_sig(m, r=0., y=0.))
    for n in range(50):
        law.hold(_sig(m, y=.01*(n+1)))                      # satellite not visible: y drifts by 0.5 rad
    law.step(_sig(m, r=0., y=.5))
    assert law.D == 0.0                                     # no accumulated 0.5 rad difference in one tick


def test_min_zeta_not_met_is_recorded():
    law = _law('PID_IMPROVED', 'A')                         # historical binding: backoff ends at S = 100 with zeta about 0.44
    rec = law.outputs_record()
    assert rec['min_zeta_met'] is False and rec['achieved_zeta'] < law.targets.min_zeta and 'MIN ZETA NOT MET' in rec['zeta_label']
    # RT6-08 (DESIGN §6): the eigenvalue-derived zeta is a design output, outside the identity inputs (hook labels)
    assert 'min_zeta_met' not in law.inputs_record() and 'achieved_zeta' not in law.inputs_record()
    assert 'achieved_zeta' not in json.dumps(law.inputs_record()) and 'min_zeta' in json.dumps(law.inputs_record())   # the target stays an input
    ok = _law('PID_IMPROVED', 'A-QS')
    assert ok.outputs_record()['min_zeta_met'] is True and ok.outputs_record()['zeta_label'] == 'min zeta met'
    gs = _law('GS_PID', 'A', k=0)
    assert gs.outputs_record()['min_zeta_met'] is False

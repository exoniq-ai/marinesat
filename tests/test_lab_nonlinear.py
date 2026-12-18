"""Controller Lab U5 (advanced/controllers/nonlinear.py; DESIGN §2, §3, §4): COMPUTED_TORQUE, SMC, SUPER_TWISTING and the diagnostic
IDEAL_UPPER_BOUND.

The registry keeps these families PLANNED (controllers/__init__.py is not edited by U5); every test enables them with monkeypatch.
Acceptance tests of DESIGN §2 run the law object itself on the bound mechanism with the other joint locked ("full-state fixed-base
model": exact q and q' in the signals, fixed base with gravity, the executable motor torque map and plant friction):
  COMPUTED_TORQUE  e'' + 2 zeta w_c e' + w_c^2 e = 0 within 1e-3 relative (continuous evaluation of the law)
  SMC              |s| <= phi reached within J |s0| / eta while |d| <= D, kept afterwards, |e| <= phi / lambda; switching acts at
                   LEVEL B on a budget disturbance step (sampled law with the rate estimator)
  SUPER_TWISTING   steady RMS |s| drops about 4x when Ts halves (sampled law, ZOH, exact plant between samples, EXACT rate); refused
                   at LEVEL A; the sampled nonlinear acceptance check refuses a non-settling design
Plus the shared disturbance budget (controllers/budget.py), truth isolation (corrupting the plant truth leaves the deployable laws'
rows unchanged; IDEAL fails closed without truth or with another estimator), design-rule flags (min_zeta_met, layer widening) and
parameter refusals, frames of base_hat, and one short real ADVANCED run per family through the Lab path."""
import dataclasses
import json
import math

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from marine_sat_sim.advanced import controllers as LC
from marine_sat_sim.advanced.controllers import base as LB
from marine_sat_sim.advanced.controllers import budget as BG
from marine_sat_sim.advanced.controllers import model as LM
from marine_sat_sim.advanced.controllers import nonlinear as NL
from marine_sat_sim.advanced.controllers.reference import derive_reference
from marine_sat_sim.advanced.controllers.spec import LawSpec, ReferenceSpec
from marine_sat_sim.advanced.drivetrain import apply_advanced
from marine_sat_sim.advanced.mode import AXES, AdvancedSpec, resolve
from marine_sat_sim.antenna.moving_base import BaseMotion, mount_motion
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.drive_design import experiment as ex
from marine_sat_sim.math.rotations import euler_rotation

U5 = ('COMPUTED_TORQUE', 'SMC', 'SUPER_TWISTING', 'IDEAL_UPPER_BOUND')
DEPLOYABLE = ('COMPUTED_TORQUE', 'SMC', 'SUPER_TWISTING')
KBMS = 'reference.kollmorgen.kbms-35x01-a'
RE40 = 'manufacturer.maxon.148877'
TORQUE_GAINS = dict(kind='TRAVEL_AWARE_PID', stop_aware_anti_windup=True, gains=dict(kp=600., ki=60., kd=20., lower=-10., upper=10.))
AXIS_FORMS = {
    'historical_A': {},
    'RE40_A': dict(motor=dict(record_id=RE40, fidelity='A'), drive=dict(bus_voltage_V=48.)),
    'RE40_A-QS_N50': dict(motor=dict(record_id=RE40, fidelity='A-QS'), drive=dict(bus_voltage_V=48.), gear=dict(ratio=50., ratio_reason='U5 test: authority')),
    'KBMS_B': dict(motor=dict(record_id=KBMS, fidelity='B')),
}
NUMERICS = {'RE40_A': dict(integrator='SUBSTEP')}                     # as tests/test_lab_model.py
SCENARIO = ['MODERATE', 10., 225., None, .1]


@pytest.fixture
def enabled(monkeypatch):
    for name in U5:
        monkeypatch.setitem(LC.FAMILIES, name, LC.FAMILIES[name]._replace(status=LC.AVAILABLE))


def _scenario(form, wind_speed=SCENARIO[1], wind_override=None):
    axis = dict(AXIS_FORMS[form])
    if form == 'KBMS_B':
        axis['controller'] = TORQUE_GAINS
    p = ex.project_for_spec(ex.scenario_spec(SCENARIO[0], wind_speed, *SCENARIO[2:]))
    sc = build_scenario(p)
    adv = dict(az=axis, el=axis, numerics=NUMERICS.get(form, {}))
    if wind_override is not None:
        adv['wind'] = dict(speed_m_s=wind_override)
    resolved = resolve(adv, p.dt_s)
    apply_advanced(sc, resolved, p.dt_s)
    return sc, resolved


def _ctx(sc, resolved, k, family, Ts=.01, diagnostic=None, run='auto'):
    m = LM.axis_model(sc, k, resolved.axes[AXES[k]], Ts)
    return LB.LawContext(axis=AXES[k], k=k, Ts=Ts, level=m.level, model=m, axis_spec=None,
                         reference=derive_reference(ReferenceSpec(), m, Ts, None), existing_pid=None,
                         diagnostic=LC.is_diagnostic(family) if diagnostic is None else diagnostic,
                         run=BG.run_context(sc, resolved) if run == 'auto' else run)


def _law(sc, resolved, k, family, params=None, Ts=.01, diagnostic=None, run='auto'):
    ctx = _ctx(sc, resolved, k, family, Ts, diagnostic, run)
    return LC.factory(family)(LawSpec(family=family, params=params or {}), ctx)


def _sig(k, t, ref, q, qd, m, truth=None, freeze=False, attitude=(0., 0., 0.), gyro=(0., 0., 0.)):
    r, rd, rdd = ref(t)
    return LB.Signals(t=float(t), k=k, axis=AXES[k], r=r, r_dot=rd, r_ddot=rdd, y=float(q[k]), y_rate=float(qd[k]),
                      y_all=tuple(float(x) for x in q), y_rate_all=tuple(float(x) for x in qd), i_meas=None, gyro=gyro,
                      specific_force=None, attitude_hat=attitude, freeze_integral=freeze, visible=True, model=m, truth=truth)


def _locked_rhs(sc, m, k, q_other, command, disturbance=lambda t: 0.):
    """Axis k of the bound mechanism with the other joint locked, fixed base with gravity: M_kk qdd = N tau_motor(u) + d - h_k - f_k
    (executable motor torque map: AlgebraicMotor.torque; plant friction CoupledAntennaPlant.friction)."""
    motor, N, base = sc.plant.motors[k], m.N, BaseMotion.fixed()

    def rhs(t, x):
        q, qd = np.zeros(2), np.zeros(2)
        q[k], q[1-k], qd[k] = x[0], q_other, x[1]
        u = command(t, q, qd)
        M, h = m.terms(q, qd, base)
        return [x[1], (N*motor.torque(u, x[1]*N) + disturbance(t) - h[k] - sc.plant.friction(qd)[k])/M[k, k]]
    return rhs


def _sinus(q0, a, w, offset=0.):
    return lambda t: (q0 + offset + a*math.sin(w*t), a*w*math.cos(w*t), -a*w*w*math.sin(w*t))


# ---------------------------------------------------------------------------------------- COMPUTED_TORQUE
@pytest.mark.parametrize('form', ['KBMS_B', 'RE40_A-QS_N50'])
def test_computed_torque_error_follows_the_designed_second_order_dynamics(form, enabled, record_property):
    sc, resolved = _scenario(form)
    k = 1                                                              # EL: gravity and the nonlinear h(q) act
    law = _law(sc, resolved, k, 'COMPUTED_TORQUE')
    m, q0 = law.m, law.m.q0
    ref = _sinus(q0[1], .03, 1.3, offset=.01)                          # inside the actuator window at both levels (checked)
    lost = []

    def command(t, q, qd):
        u = law.step(_sig(k, t, ref, q, qd, m))
        lost.append(law.cols['authority_lost'])
        return u
    T = np.linspace(0., 1.5, 3001)
    sol = solve_ivp(_locked_rhs(sc, m, k, q0[0], command), (0., 1.5), [q0[1], 0.], method='DOP853', rtol=1e-11, atol=1e-13, t_eval=T)
    assert sol.success and max(lost) == 0.
    e = np.array([ref(t)[0] for t in T]) - sol.y[0]
    z, w = law.zeta, law.w_c
    e0, ed0 = ref(0.)[0] - q0[1], ref(0.)[1]
    wd = w*math.sqrt(1-z*z)
    analytic = np.exp(-z*w*T)*(e0*np.cos(wd*T) + (ed0 + z*w*e0)/wd*np.sin(wd*T))
    rel = np.max(np.abs(e - analytic))/np.max(np.abs(analytic))
    record_property('ct_relative_error', rel)
    assert rel <= 1e-3, rel
    assert law.outputs_record()['sampled_spectral_radius'] < 1. and law.outputs_record()['stiffness_Nm_rad'] <= 600.
    # model_scale acts: a 30 % heavier believed mechanism no longer produces the designed error dynamics
    wrong = _law(sc, resolved, k, 'COMPUTED_TORQUE', dict(model_scale=1.3))
    sol2 = solve_ivp(_locked_rhs(sc, m, k, q0[0], lambda t, q, qd: wrong.step(_sig(k, t, ref, q, qd, m))), (0., 1.5), [q0[1], 0.],
                     method='DOP853', rtol=1e-11, atol=1e-13, t_eval=T)
    e2 = np.array([ref(t)[0] for t in T]) - sol2.y[0]
    z2, w2 = wrong.zeta, wrong.w_c
    wd2 = w2*math.sqrt(1-z2*z2)
    analytic2 = np.exp(-z2*w2*T)*(e0*np.cos(wd2*T) + (ed0 + z2*w2*e0)/wd2*np.sin(wd2*T))
    assert np.max(np.abs(e2 - analytic2))/np.max(np.abs(analytic2)) > 1e-2
    assert wrong.par.record['model_scale'] == dict(value=1.3, label='USER INPUT')


# ---------------------------------------------------------------------------------------- SMC
def test_smc_reaches_the_boundary_layer_in_time_and_stays(enabled, record_property):
    sc, resolved = _scenario('KBMS_B')
    k = 1
    D, eta = 2., 3.
    law = _law(sc, resolved, k, 'SMC', dict(disturbance=dict(D_Nm=D), eta_Nm=eta))
    m, q0 = law.m, law.m.q0
    assert law.budget['provenance']['D_Nm'] == 'USER INPUT' and law.D == D
    assert law.par.record['phi_rad_s']['label'].startswith('DERIVED')
    lam, phi, J = law.lam, law.phi, law.J0
    ref = _sinus(q0[1], .05, 1.3, offset=.2)                           # e0 = 0.2 rad: |s0| = lambda e0 + r_dot(0) >> phi
    d = lambda t: .95*D*math.sin(5.*t + .3)                            # |d| <= D
    lost = []

    def command(t, q, qd):
        u = law.step(_sig(k, t, ref, q, qd, m))
        lost.append(law.cols['authority_lost'])
        return u
    T = np.linspace(0., 3., 30001)
    sol = solve_ivp(_locked_rhs(sc, m, k, q0[0], command, d), (0., 3.), [q0[1], 0.], method='DOP853', rtol=1e-10, atol=1e-12, t_eval=T)
    assert sol.success and max(lost) == 0.
    r = np.array([ref(t) for t in T])
    e, ed = r[:, 0] - sol.y[0], r[:, 1] - sol.y[1]
    s = ed + lam*e
    s0 = s[0]
    assert abs(s0) > 5*phi
    inside = np.flatnonzero(np.abs(s) <= phi)
    t_reach = T[inside[0]]
    bound = J*abs(s0)/eta
    record_property('smc_reach', json.dumps(dict(t_reach=t_reach, bound=bound, phi=phi, lam=lam)))
    assert t_reach <= bound + (T[1]-T[0])
    after = T >= t_reach
    assert np.max(np.abs(s[after])) <= phi*(1 + 1e-6)                  # the layer is invariant
    i_r = inside[0]
    envelope = phi/lam + abs(e[i_r])*np.exp(-lam*(T[after]-t_reach))
    assert np.all(np.abs(e[after]) <= envelope + 1e-9)
    assert abs(e[-1]) <= phi/lam


def test_shared_disturbance_budget(enabled):
    sc, resolved = _scenario('KBMS_B')
    ctx = _ctx(sc, resolved, 1, 'SMC')
    b = BG.disturbance_budget(ctx.model, ctx)
    assert set(b['parts']) == {'wind', 'gravity_mismatch', 'base_motion', 'friction', 'coupling'}
    wind = b['parts']['wind']
    assert BG.DESIGN_WIND_MPS == 20. and b['design_point']['label'] == 'DECLARED DESIGN POINT' and b['design_point']['sea'] == 'MODERATE'
    assert wind['value_Nm'] == pytest.approx(.5*1.225*.6*1.*BG.DESIGN_WIND_MPS**2*math.hypot(.1, .2)) and 'SYNTHETIC' in wind['label']
    assert wind['speed_m_s'] == BG.DESIGN_WIND_MPS != ctx.run['wind_speed_m_s']          # the run wind (10 m/s) is not read
    assert b['D_Nm'] == pytest.approx(sum(p['value_Nm'] for p in b['parts'].values())) and b['provenance']['D_Nm'].startswith('DERIVED')
    assert b['Ld'] == pytest.approx(b['D_Nm']*math.pi/ctx.model.J()) and b['assumptions']['omega_dist_rad_s']['label'].startswith('ASSUMED')
    assert b['parts']['friction']['value_Nm'] == 2*ctx.model.coulomb
    # the SAME budget reaches SMC (D) and SUPER_TWISTING (Ld); USER overrides are labelled
    smc, sta = _law(sc, resolved, 1, 'SMC'), _law(sc, resolved, 1, 'SUPER_TWISTING')
    assert smc.D == sta.budget['D_Nm'] == b['D_Nm'] and sta.Ld == b['Ld']
    assert smc.inputs_record()['disturbance_budget']['D_Nm'] == b['D_Nm']
    user = BG.disturbance_budget(ctx.model, ctx, dict(attitude_error_rad=0., base_accel_m_s2=0., base_alpha_rad_s2=0.))
    assert user['assumptions']['base_accel_m_s2']['label'] == 'USER INPUT' and user['D_Nm'] < b['D_Nm']
    gt = BG.disturbance_budget(ctx.model, dataclasses.replace(ctx, run=dict(ctx.run, estimator_kind=BG.GROUND_TRUTH)))
    assert gt == b and gt['parts']['gravity_mismatch']['value_Nm'] > 0.     # RT6-09: estimator-independent (no retuning under ground truth)
    blind = BG.disturbance_budget(ctx.model, dataclasses.replace(ctx, run=None))       # radome not visible: fixture defaults
    assert blind['parts']['wind']['value_Nm'] == pytest.approx(wind['value_Nm']) and 'not visible' in blind['parts']['wind']['label']
    assert smc.inputs_record()['disturbance_budget']['design_point'] == b['design_point']
    with pytest.raises(ValueError, match='finite number'):
        BG.disturbance_budget(ctx.model, ctx, dict(D_Nm=True))
    with pytest.raises(ValueError, match='keys from'):
        BG.disturbance_budget(ctx.model, ctx, dict(bogus=1.))


def test_budget_is_identical_for_every_run_wind(enabled):
    """DESIGN §3 (no retuning per wind speed): the budget, and the SMC / STA designs built on it, are the same for runs at 10, 14,
    20 m/s (project wind) and 30 m/s (ADVANCED wind override): evaluated at the DECLARED DESIGN POINT only."""
    budgets, seen, laws = [], [], []
    for speed, override in ((10., None), (14., None), (20., None), (10., 30.)):
        sc, resolved = _scenario('KBMS_B', wind_speed=speed, wind_override=override)
        ctx = _ctx(sc, resolved, 1, 'SMC')
        seen.append(ctx.run['wind_speed_m_s'])
        budgets.append(BG.disturbance_budget(ctx.model, ctx))
        laws.append((_law(sc, resolved, 1, 'SMC'), _law(sc, resolved, 1, 'SUPER_TWISTING')))
    assert seen == [10., 14., 20., 30.]                                # the runs really differ
    assert all(b == budgets[0] for b in budgets[1:])
    assert all(s.inputs_record() == laws[0][0].inputs_record() and t.inputs_record() == laws[0][1].inputs_record() for s, t in laws[1:])
    assert all((s.phi, s.k_sw, t.k1, t.k2) == (laws[0][0].phi, laws[0][0].k_sw, laws[0][1].k1, laws[0][1].k2) for s, t in laws[1:])
    user = _law(sc, resolved, 1, 'SMC', dict(disturbance=dict(D_Nm=5.)))
    assert user.D == 5. and user.budget['provenance']['D_Nm'] == 'USER INPUT'


def test_smc_layer_from_the_requirement_and_its_labels(enabled):
    sc, resolved = _scenario('KBMS_B')
    law = _law(sc, resolved, 1, 'SMC')
    out = law.outputs_record()
    assert law.eta == pytest.approx(NL.ETA_OVER_D*law.D) and law.k_sw == pytest.approx(law.D + law.eta)
    assert law.e_req == pytest.approx(math.radians(NL.E_REQ_DEG))
    # the rule of every law on the layer loop: continuous zeta >= min_zeta and sampled rho < 1
    assert law.phi >= law.lam*law.e_req*(1-1e-12) and law.layer_rho < 1. and law.layer_zeta >= law.targets.min_zeta
    assert out['layer_min_zeta_met'] is True and out['layer_continuous_zeta'] == law.layer_zeta
    widened = law.phi > law.lam*law.e_req*(1+1e-9)
    assert out['layer_widened'] is widened and any(w.startswith(NL.WIDENED) for w in law.warnings) is widened
    if widened:                                                        # the smallest layer meeting the rule: slightly narrower fails it
        assert not law._layer_eval(law.phi*(1-1e-3))['accept']
    covers = out['layer_half_width_rad'] >= out['operating_error_envelope_rad']
    assert any(w.startswith(NL.EFFECTIVELY_LINEAR) for w in law.warnings) is covers
    wide = _law(sc, resolved, 1, 'SMC', dict(e_req_deg=20.))
    assert any(w.startswith(NL.EFFECTIVELY_LINEAR) for w in wide.warnings)
    with pytest.raises(ValueError, match='spectral radius'):
        _law(sc, resolved, 1, 'SMC', dict(phi_rad_s=1e-4))
    hist, hres = _scenario('historical_A')
    weak = _law(hist, hres, 1, 'SMC')
    assert any(w.startswith(NL.NOT_ENFORCEABLE) for w in weak.warnings)        # budget D above the drive authority: labelled
    # lambda at the stiffness floor: even the reference layer misses min_zeta -> used, MIN ZETA NOT MET (boundary layer) recorded
    assert weak.outputs_record()['layer_min_zeta_met'] is False and weak.phi == pytest.approx(weak.k_sw/(weak.J_b*weak.lam))
    assert any(w.startswith(f'{NL.MIN_ZETA_NOT_MET} (boundary layer)') for w in weak.warnings)
    with pytest.raises(ValueError, match='unknown params'):
        _law(sc, resolved, 1, 'SMC', dict(D_Nm=3.))
    with pytest.raises(ValueError, match='must be > 0'):
        _law(sc, resolved, 1, 'COMPUTED_TORQUE', dict(model_scale=0.))
    with pytest.raises(ValueError):
        _law(sc, resolved, 1, 'COMPUTED_TORQUE', dict(design=dict(stiffness_Nm_rad=-1.)))


def _smc_sampled(sc, resolved, Ts, rate_filter_s, ref, d, duration=1.2):
    """Sampled SMC (law at Ts, RateEstimator on the encoder value) on the locked EL axis; returns (law, [(t, s)], lost ticks)."""
    from marine_sat_sim.advanced.controllers.reference import RateEstimator
    k = 1
    ctx = _ctx(sc, resolved, k, 'SMC', Ts=Ts)
    if rate_filter_s is not None:
        ctx = dataclasses.replace(ctx, reference=derive_reference(ReferenceSpec(rate_filter_s=rate_filter_s), ctx.model, Ts, None))
    law = LC.factory('SMC')(LawSpec(family='SMC'), ctx)
    m, q0 = law.m, law.m.q0
    est = RateEstimator(Ts, law.tau_f)
    x, q, qd, s, lost = np.array([q0[1], 0.]), np.array(q0, float), np.zeros(2), [], 0.
    for n in range(int(round(duration/Ts))):
        t = n*Ts
        q[k] = x[0]; qd[k] = est.update(x[0])
        u = law.step(_sig(k, t, ref(q0), q, qd, m))
        s.append((t, law.cols['s'])); lost += law.cols['authority_lost']
        sol = solve_ivp(_locked_rhs(sc, m, k, q0[0], lambda tt, qq, qqd: u, lambda tt: d(tt, law)), (t, t+Ts), x, method='DOP853',
                        rtol=1e-10, atol=1e-12)
        x = sol.y[:, -1]
    return law, np.array(s), lost


def test_smc_switching_and_the_effectively_linear_label_at_level_b(enabled, record_property):
    """LEVEL B, locked EL axis, sampled law with the rate estimator.
    Default Ts = 10 ms, rate filter 20 ms: the layer meeting zeta >= min_zeta covers the operating envelope -> labelled
    EFFECTIVELY LINEAR, and a budget disturbance step (|d| = D < k) stays inside the layer (the layer is invariant).
    Ts = 2 ms, rate filter 2 ms: the layer stays narrow (no envelope label) and the switching term acts while |s| > phi during the
    reaching phase after a reference offset; the budget step is then recorded."""
    sc, resolved = _scenario('KBMS_B')
    hold = lambda q0: _sinus(q0[1], 0., 1.)
    step = lambda t, law: law.D if t >= .3 else 0.
    law, s, lost = _smc_sampled(sc, resolved, .01, None, hold, step)
    assert lost == 0. and any(w.startswith(NL.EFFECTIVELY_LINEAR) for w in law.warnings)
    assert np.all(np.abs(s[:, 1]) <= law.phi)
    fast, s2, lost2 = _smc_sampled(sc, resolved, .002, .002, lambda q0: _sinus(q0[1], 0., 1., offset=.05), lambda t, law: 0., duration=.6)
    assert lost2 == 0. and not any(w.startswith(NL.EFFECTIVELY_LINEAR) for w in fast.warnings)
    assert fast.layer_zeta >= fast.targets.min_zeta and fast.layer_rho < 1.
    frac = float(np.mean(np.abs(s2[:, 1]) > fast.phi))
    assert frac > 0. and np.all(np.abs(s2[s2[:, 0] >= .5, 1]) <= fast.phi)          # switching acts, then inside the layer
    _, s3, _ = _smc_sampled(sc, resolved, .002, .002, hold, step, duration=.6)
    frac_step = float(np.mean(np.abs(s3[s3[:, 0] >= .3, 1]) > fast.phi))
    record_property('smc_switching', json.dumps(dict(default_phi_over_lambda=law.phi/law.lam, fast_phi_over_lambda=fast.phi/fast.lam,
                                                     reaching_fraction_outside=frac, budget_step_fraction_outside=frac_step)))


# ---------------------------------------------------------------------------------------- SUPER_TWISTING
def _sta_steady_rms(sc, resolved, Ts, duration=3., window=(1.5, 3.)):
    k = 1
    law = _law(sc, resolved, k, 'SUPER_TWISTING', dict(lambda_rad_s=15., disturbance=dict(D_Nm=2., Ld_rad_s3=20.)), Ts=Ts)
    m, q0, J = law.m, law.m.q0, law.J0
    ref = _sinus(q0[1], .05, 1.3)
    d = lambda t: J*2.*math.sin(2.*t)                                  # |d'/J| = 4 <= Ld
    x, s, lost = np.array([q0[1], 0.]), [], 0.
    q, qd = np.array(q0, float), np.zeros(2)
    for n in range(int(round(duration/Ts))):
        t = n*Ts
        q[k], qd[k] = x
        u = law.step(_sig(k, t, ref, q, qd, m))
        s.append((t, law.cols['s'])); lost += law.cols['authority_lost']
        sol = solve_ivp(_locked_rhs(sc, m, k, q0[0], lambda tt, qq, qqd: u, d), (t, t+Ts), x, method='DOP853', rtol=1e-11, atol=1e-13)
        x = sol.y[:, -1]
    s = np.array(s)
    late = s[(s[:, 0] >= window[0]) & (s[:, 0] <= window[1]), 1]
    return float(np.sqrt(np.mean(late**2))), lost, law


def test_super_twisting_sampled_accuracy_scales_with_ts_squared(enabled, record_property):
    sc, resolved = _scenario('KBMS_B')
    coarse, lost1, law = _sta_steady_rms(sc, resolved, .01)
    fine, lost2, _ = _sta_steady_rms(sc, resolved, .005)
    record_property('sta_rms_s', json.dumps(dict(Ts_01=coarse, Ts_005=fine, ratio=coarse/fine)))
    assert lost1 == lost2 == 0.
    assert (law.k1, law.k2) == (pytest.approx(1.5*math.sqrt(20.)), pytest.approx(1.1*20.))
    assert 3. <= coarse/fine <= 5.5, coarse/fine                       # O(Ts^2) with an EXACT rate: about 4x per halving
    assert fine < 1e-3


def test_super_twisting_sampled_acceptance_check_and_measured_order(enabled):
    sc, resolved = _scenario('KBMS_B')
    law = _law(sc, resolved, 1, 'SUPER_TWISTING')
    out = law.outputs_record()
    check = out['sta_check']
    assert check['accept'] and check['finite'] and check['band_late_s'] <= NL.STA_BAND_FRACTION*check['peak_s']
    assert check['d_step_Nm'] == law.budget['D_Nm'] and check['rate_filter_s'] == law.tau_f and check['clipped_to_window'] is True
    assert check['clipped_late_ticks'] == 0                             # the settled set lies inside the actuator window
    # absolute criterion: late |s| band / lambda against the requirement, labelled when exceeded
    exceeds = check['band_late_over_lambda_rad'] > law.e_req
    assert out['requirement_met_on_design_model'] is (not exceeds)
    assert any(w.startswith(NL.STA_LIMIT_CYCLE) for w in law.warnings) is exceeds
    loose = _law(sc, resolved, 1, 'SUPER_TWISTING', dict(e_req_deg=5.))
    assert not any(w.startswith(NL.STA_LIMIT_CYCLE) for w in loose.warnings)
    # the check is clipped to model.window: on the A-QS drive (authority below the budget D, check step = half the authority) the
    # EL budget gains (Ld 165) saturate into a limit cycle at the transient peak for every S -> refused (fail closed)
    qs, qres = _scenario('RE40_A-QS_N50')
    with pytest.raises(ValueError, match='does not settle.*D = 4.779 N m'):
        _law(qs, qres, 1, 'SUPER_TWISTING')
    ok = _law(qs, qres, 1, 'SUPER_TWISTING', dict(disturbance=dict(D_Nm=4.)))
    assert ok.outputs_record()['sta_check']['d_step_Nm'] == 4. and ok.budget['provenance']['D_Nm'] == 'USER INPUT'
    assert not any(w.startswith(NL.NOT_ENFORCEABLE) for w in ok.warnings)
    assert out['sampled_order_exact_rate'] > 1.8                        # about Ts^2 on the design model with an exact rate
    assert out['sampled_order_with_rate_filter'] < out['sampled_order_exact_rate']   # the filter delay lowers the order: recorded
    assert 'EXACT rate' in out['sampled_accuracy'] and str(law.tau_f) in out['sampled_accuracy']
    assert law.k1 == pytest.approx(1.5*math.sqrt(law.budget['Ld'])) and law.k2 == pytest.approx(1.1*law.budget['Ld'])
    with pytest.raises(ValueError, match='does not settle'):
        _law(sc, resolved, 1, 'SUPER_TWISTING', dict(lambda_rad_s=200.))
    with pytest.raises(ValueError, match='does not settle'):
        _law(sc, resolved, 1, 'SUPER_TWISTING', dict(disturbance=dict(Ld_rad_s3=3000.)))


@pytest.mark.parametrize('form', ['historical_A', 'RE40_A'])
def test_super_twisting_is_refused_at_level_a_with_the_reason(form, enabled):
    sc, resolved = _scenario(form)
    with pytest.raises(ValueError, match='UNAVAILABLE at LEVEL A.*relative degree'):
        _law(sc, resolved, 0, 'SUPER_TWISTING')
    if form == 'historical_A':                                         # the same refusal through the installation (LabHooks)
        with pytest.raises(ValueError, match='UNAVAILABLE at LEVEL A.*relative degree'):
            _run(_lab_spec('SUPER_TWISTING'))


def test_super_twisting_integral_freezes_on_hold_freeze_and_clip(enabled):
    sc, resolved = _scenario('KBMS_B')
    law = _law(sc, resolved, 1, 'SUPER_TWISTING', dict(lambda_rad_s=15., disturbance=dict(D_Nm=2., Ld_rad_s3=20.)))
    m, q0 = law.m, law.m.q0
    ref = _sinus(q0[1], 0., 1., offset=.01)                            # s > 0
    q, qd = np.array(q0), np.zeros(2)
    law.step(_sig(1, 0., ref, q, qd, m))
    v1 = law.v
    assert v1 == pytest.approx(.01*law.k2)
    law.hold(_sig(1, .01, ref, q, qd, m))
    law.step(_sig(1, .02, ref, q, qd, m, freeze=True))
    assert law.v == v1
    far = lambda t: (q0[1] + 1.5, 1000., 0.)                           # demand far beyond T_peak, s > 0: clip pushing further
    law.step(_sig(1, .03, far, q, qd, m))
    assert law.cols['authority_lost'] == 1. and law.v == v1


# ---------------------------------------------------------------------------------------- design rule, frames, metric
@pytest.mark.parametrize('form', ['historical_A', 'RE40_A-QS_N50', 'KBMS_B'])
def test_design_rule_and_plant_matrices(form, enabled):
    sc, resolved = _scenario(form)
    for k in range(2):
        m = LM.axis_model(sc, k, resolved.axes[AXES[k]], .01)
        A, B, _, _ = m.continuous()
        A2, B2 = NL.plant_matrices(m, m.J(), m.b)
        assert np.array_equal(A, A2) and np.array_equal(B, B2)          # the believed model is model.continuous at s_m = s_f = 1
        ct = _law(sc, resolved, k, 'COMPUTED_TORQUE')
        out = ct.outputs_record()
        its = out['iterations']
        assert its[0]['stiffness_Nm_rad'] == 600. and out['sampled_spectral_radius'] < 1.
        last = its[-1]
        assert (last['continuous_zeta'] >= .5 and last['sampled_spectral_radius'] < 1.) or last['stiffness_Nm_rad'] == 100.
        assert all(not (i['continuous_zeta'] >= .5 and i['sampled_spectral_radius'] < 1.) for i in its[:-1])
        assert ct.w_c == pytest.approx(math.sqrt(out['stiffness_Nm_rad']/m.J()))
        met = last['continuous_zeta'] >= .5
        assert out['min_zeta_met'] is met and out['achieved_continuous_zeta'] == last['continuous_zeta']
        assert any(w.startswith(NL.MIN_ZETA_NOT_MET) for w in ct.outputs_record()['warnings']) is (not met)
        assert 'warnings' not in ct.inputs_record()                    # RT6-08: eigenvalue-derived text is a design output, not an identity input
        json.dumps(LB.jsonable(dict(ct.inputs_record(), out=out)), allow_nan=False)
    if form == 'historical_A':                                         # S = 600 is unstable in the sampled loop at this level
        assert its[0]['sampled_spectral_radius'] > 1. and out['stiffness_Nm_rad'] == 100. and out['min_zeta_met'] is False
        assert f"{out['achieved_continuous_zeta']:.3f}" in ' '.join(ct.outputs_record()['warnings'])
        with pytest.raises(ValueError, match='unstable in the sampled loop'):
            _law(sc, resolved, 1, 'SMC', dict(lambda_rad_s=math.sqrt(600./m.J())))


def test_base_hat_places_gravity_and_rate_in_the_mount_frame(enabled):
    sc, resolved = _scenario('KBMS_B')
    law = _law(sc, resolved, 1, 'COMPUTED_TORQUE')
    P = euler_rotation(.1, -.2, .3); R_imu = euler_rotation(-.05, .02, .4)
    law.m = dataclasses.replace(law.m, mount_rotation=tuple(map(tuple, P)), imu_to_body=tuple(map(tuple, R_imu)))
    law.P, law.R_imu = P, R_imu
    att, w_body = (.07, -.04, 1.1), np.array([.02, -.03, .05])
    ref = mount_motion(np.zeros(3), w_body, np.zeros(3), np.zeros(3), np.zeros(3), euler_rotation(*att), P)
    q0 = law.m.q0
    est = law.base_hat(_sig(1, 0., _sinus(q0[1], 0., 1.), np.array(q0), np.zeros(2), law.m, attitude=att, gyro=tuple(R_imu.T@w_body)))
    assert np.allclose(est.gravity, ref.gravity, atol=1e-14) and np.allclose(est.omega, ref.omega, atol=1e-15)
    assert not np.any(est.acceleration) and not np.any(est.alpha)    # NOT ESTIMATED
    with pytest.raises(RuntimeError, match='attitude_hat'):
        law.base_hat(_sig(1, 0., _sinus(q0[1], 0., 1.), np.array(q0), np.zeros(2), law.m, attitude=None))


def test_chattering_metric_counts_increment_reversals():
    r = NL._Reversals(.01)
    assert [r.update(float(n)) for n in range(5)][-1] == 0.            # ramp: no reversal
    r = NL._Reversals(.01)
    rates = [r.update((-1.)**n) for n in range(300)]
    assert rates[-1] == pytest.approx(100.)                            # two-tick limit cycle: 1/Ts
    r.gap(); assert r.prev_u is None


# ---------------------------------------------------------------------------------------- IDEAL_UPPER_BOUND and truth
def test_ideal_upper_bound_fails_closed_without_truth(enabled):
    sc, resolved = _scenario('KBMS_B')
    with pytest.raises(ValueError, match='DIAGNOSTIC_FAMILIES'):
        _law(sc, resolved, 1, 'IDEAL_UPPER_BOUND', diagnostic=False)
    # the run's estimator is visible (resolved spec: HISTORICAL_CF default) and is not GROUND_TRUTH_DIAGNOSTIC: refused
    with pytest.raises(ValueError, match='GROUND_TRUTH_DIAGNOSTIC estimator; this run uses HISTORICAL_CF'):
        _law(sc, resolved, 1, 'IDEAL_UPPER_BOUND')
    with pytest.raises(ValueError, match='GROUND_TRUTH_DIAGNOSTIC estimator'):
        _run(_lab_spec('IDEAL_UPPER_BOUND'))
    gt = _law(sc, resolved, 1, 'IDEAL_UPPER_BOUND', run=dict(BG.run_context(sc, resolved), estimator_kind=BG.GROUND_TRUTH))
    assert 'checked' in gt.inputs_record()['estimator_check']
    law = _law(sc, resolved, 1, 'IDEAL_UPPER_BOUND', run=None)        # not visible: recorded, per-tick column
    assert law.inputs_record()['estimator_check'].startswith('NOT VISIBLE')
    q0 = law.m.q0
    sig = _sig(1, 0., _sinus(q0[1], 0., 1.), np.array(q0), np.zeros(2), law.m, truth=None)
    with pytest.raises(RuntimeError, match='refusing to run on estimates'):
        law.reset(sig)
    with pytest.raises(RuntimeError, match='refusing to run on estimates'):
        law.step(sig)
    rec = law.inputs_record()
    assert rec['warning'] == LC.DIAGNOSTIC_LABEL and rec['deployable'] is False and 'not an optimality proof' in rec['role']
    assert law.outputs_record()['warning'] == LC.DIAGNOSTIC_LABEL and law.columns()['diagnostic_only'] == 1.


def _lab_spec(family, az_form='historical_A', el_form='historical_A', params=None, estimator=None, az_params=None):
    out = {}
    for a, form in (('az', az_form), ('el', el_form)):
        p = az_params if (a == 'az' and az_params is not None) else params
        c = dict(kind='LAB', stop_aware_anti_windup=True, law=dict(family=family, params=p or {}))
        if a == 'az':
            c['az_unwrap'] = 'TRAVEL_AWARE'
        out[a] = dict(AXIS_FORMS[form], controller=c)
    if estimator:
        out['estimator'] = dict(kind=estimator)
    return out


def _run(spec, scenario=SCENARIO):
    from marine_sat_sim.advanced.runner import run_spec_advanced
    return run_spec_advanced(ex.scenario_spec(*scenario), None, AdvancedSpec.model_validate(spec))


TRUTH_SPECS = {'COMPUTED_TORQUE': ('historical_A', 'historical_A'), 'SMC': ('historical_A', 'historical_A'),
               'SUPER_TWISTING': ('KBMS_B', 'KBMS_B')}


@pytest.mark.parametrize('family', DEPLOYABLE)
def test_corrupting_truth_leaves_the_deployable_nonlinear_laws_unchanged(family, enabled, monkeypatch):
    """test_lab_identity.test_corrupting_truth_leaves_every_deployable_law_unchanged for the U5 deployable laws (PLANNED in the
    registry, so not collected there): rows with _advanced_tick state/rhs corrupted before each Lab tick equal the clean rows."""
    spec = _lab_spec(family, *TRUTH_SPECS[family])
    clean, _, _ = _run(spec)
    original = LB.LabHooks._lab_tick

    def corrupted(self, t, visible):
        tick = getattr(self.scenario, '_advanced_tick', None)
        if isinstance(tick, dict):
            self.scenario._advanced_tick = dict(tick, state=np.full_like(np.asarray(tick['state'], float), 7.7),
                                                rhs=np.full_like(np.asarray(tick['rhs'], float), -3.3))
        return original(self, t, visible)

    monkeypatch.setattr(LB.LabHooks, '_lab_tick', corrupted)
    dirty, _, _ = _run(spec)
    assert dirty == clean and any(r[f'el_lab_valid'] == 1. for r in clean)


# ---------------------------------------------------------------------------------------- real ADVANCED runs (Lab path)
REAL_RUNS = {   # family -> (az form, el form, estimator, az params); 1 s each, every level the family accepts
    'COMPUTED_TORQUE': ('RE40_A-QS_N50', 'historical_A', None, None),
    'SMC': ('KBMS_B', 'historical_A', None, None),
    # A-QS: the budget D (20 m/s design wind) exceeds this drive's authority (labelled, tested above); a USER D within it here
    'SUPER_TWISTING': ('RE40_A-QS_N50', 'KBMS_B', None, dict(disturbance=dict(D_Nm=4.))),
    'IDEAL_UPPER_BOUND': ('KBMS_B', 'historical_A', 'GROUND_TRUTH_DIAGNOSTIC', None),
}
LAW_KEYS = {'COMPUTED_TORQUE': (), 'SMC': ('s',), 'SUPER_TWISTING': ('s', 'v_int'),
            'IDEAL_UPPER_BOUND': ('wind_torque', 'diagnostic_only', 'estimator_ground_truth')}


@pytest.mark.parametrize('family', U5)
def test_short_real_run_through_the_lab_path(family, enabled, monkeypatch):
    seen = []
    original = LB.LabHooks._signals

    def spy(self, *args, **kw):
        sig = original(self, *args, **kw)
        seen.append(sig)
        return sig
    monkeypatch.setattr(LB.LabHooks, '_signals', spy)
    az, el, est, az_params = REAL_RUNS[family]
    rows, _, meta = _run(_lab_spec(family, az, el, estimator=est, az_params=az_params), ['MODERATE', 10., 225., None, 1.])
    assert len(rows) == 501
    keys = ('tau_star', 'h_hat', 'e', 'e_dot', 'authority_lost', 'du_reversals_per_s') + LAW_KEYS[family]
    for a in AXES:
        cols = [f'{a}_lab_{key}' for key in ('u', 'r_dot', 'r_ddot', 'y_rate', 'freeze_integral', 'valid') + keys]
        assert all(isinstance(r[c], float) and math.isfinite(r[c]) for r in rows for c in cols)
        assert all(r[f'{a}_lab_valid'] == 1. for r in rows[1:])
        assert set(r[f'{a}_lab_authority_lost'] for r in rows) <= {0., 1.}
        block = meta['advanced']['controller_lab']['axes'][a]
        assert block['family'] == family and block['columns'] == cols
        if family == 'SUPER_TWISTING':
            assert block['outputs_record']['sta_check']['accept'] is True       # nonlinear sampled acceptance
        else:
            assert block['outputs_record']['sampled_spectral_radius'] < 1.
        assert block['inputs_record']['method_id'] and block['inputs_record']['parameters']['design']['label'].startswith('ASSUMED')
        if family in ('SMC', 'SUPER_TWISTING'):                        # the shared budget, with its provenance, in the identity
            budget = block['inputs_record']['disturbance_budget']
            assert budget['D_Nm'] > 0. and budget['design_point']['label'] == 'DECLARED DESIGN POINT'
            assert budget['provenance']['D_Nm'] == ('USER INPUT' if (a == 'az' and az_params) else
                                                    'DERIVED sum of the parts (each labelled; ASSUMED bounds where no data exist)')
        assert meta['advanced']['hook_labels'][f'{a}_controller_lab']['family'] == family
    tracking = [abs(r['pointing_error_deg']) for r in rows[250:]]
    assert max(tracking) < 5.                                          # bounded on the fixture (not a performance claim)
    json.dumps(meta, allow_nan=False)
    if family == 'IDEAL_UPPER_BOUND':
        assert all(s.truth is not None for s in seen)
        for k, a in enumerate(AXES):
            assert meta['advanced']['hook_labels'][f'{a}_controller_lab_warning'] == LC.DIAGNOSTIC_LABEL
            block = meta['advanced']['controller_lab']['axes'][a]
            assert block['diagnostic'] is True and block['warning'] == LC.DIAGNOSTIC_LABEL
            assert block['inputs_record']['warning'] == block['outputs_record']['warning'] == LC.DIAGNOSTIC_LABEL
            assert meta['configuration']['pid'][k]['diagnostic'] is True
            assert all(r[f'{a}_lab_diagnostic_only'] == 1. and r[f'{a}_lab_estimator_ground_truth'] == 1. for r in rows[1:])
        assert LC.DIAGNOSTIC_LABEL in meta['advanced']['controller_label']
        assert 'beta' in json.dumps(meta['advanced']['controller_lab']['axes']['el']['outputs_record'])     # LEVEL A mean-current inverse
    else:
        assert seen and all(s.truth is None for s in seen)
        assert LC.DIAGNOSTIC_LABEL not in meta['advanced']['controller_label']
        assert all(not meta['advanced']['controller_lab']['axes'][a]['diagnostic'] for a in AXES)

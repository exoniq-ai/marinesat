"""Controller Lab U4 (advanced/controllers/observers.py; DESIGN §2): DOB and ADRC.

The observer mathematics is checked against independent constructions: the ZOH of the augmented / extended model by expm, pole
placement (eigenvalues, characteristic polynomial, Ackermann), the designed error dynamics against a simulation of the exact design
model driven through law.step, and the closed-loop matrix identified by probing law.step (not the module's own loop builder).
One short real ADVANCED run per family goes through the Lab path (LabHooks)."""
import dataclasses
import functools
import json
import math

import numpy as np
import pytest
from scipy.linalg import expm

from marine_sat_sim.advanced import controllers as LC
from marine_sat_sim.advanced.controllers import base as LB
from marine_sat_sim.advanced.controllers import model as LM
from marine_sat_sim.advanced.controllers import observers as OB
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
    'A-RE40': dict(motor=dict(record_id=RE40, fidelity='A'), drive=dict(bus_voltage_V=48.)),       # form A, L/R = 0.29 ms << Ts
    'A-QS': dict(motor=dict(record_id=RE40, fidelity='A-QS'), drive=dict(bus_voltage_V=48.)),
    'B': dict(motor=dict(record_id=KBMS, fidelity='B'), controller=dict(kind='TRAVEL_AWARE_PID', stop_aware_anti_windup=True,
                                                                         gains=dict(kp=600., ki=60., kd=20., lower=-10., upper=10.))),
}
FAMILY_NAMES = ('DOB', 'ADRC')
TRIPLE_POLE_BOUND_5 = math.exp(-5.)*(1.+5.+12.5)          # step residual of w_o^3/(s + w_o)^3 at t = 5/w_o (continuous LESO)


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


def _ctx(sc, model, k=1):
    existing = sc.controllers[k]
    ref = LR.derive_reference(ReferenceSpec(), model, TS, existing)
    return LB.LawContext(axis=AXES[k], k=k, Ts=TS, level=(model.level if model is not None else 'A'), model=model, axis_spec=None,
                         reference=ref, existing_pid=existing, diagnostic=False)


def _law(family, form='A-QS', k=1, model=None, **params):
    sc, models = _world(form)
    m = models[k] if model is None else model
    return LC.factory(family)(LawSpec(family=family, params=params), _ctx(sc, m, k))


def _sig(model, r=0., y=0., r_dot=0., r_ddot=0., y_rate=0., visible=True):
    k = model.k
    return LB.Signals(t=0., k=k, axis=AXES[k], r=r, r_dot=r_dot, r_ddot=r_ddot, y=y, y_rate=y_rate, y_all=(y, y), y_rate_all=(y_rate, y_rate),
                      i_meas=None, gyro=None, specific_force=None, attitude_hat=(0., 0., 0.), freeze_integral=False, visible=visible,
                      model=model)


def _authority(m):
    """Joint torque authority (N m): K N I_lim at A / A-QS, N T_peak at B."""
    return m.N*m.T_peak if m.form == 'B' else m.K*m.N*m.I_lim


def _augmented(m):
    A, B, E, C = m.continuous()
    n = A.shape[0]
    Aa = np.zeros((n+1, n+1)); Aa[:n, :n] = A; Aa[:n, n:] = E
    return Aa, np.vstack([B, [[0.]]]), np.hstack([C, [[0.]]]).ravel()


def _zoh_expm(A, B, Ts):
    n = A.shape[0]
    aug = np.zeros((n+1, n+1)); aug[:n, :n] = A; aug[:n, n:] = B
    e = expm(aug*Ts)
    return e[:n, :n], e[:n, n:].ravel()


def _probe_closed_loop(law, m, prior):
    """Closed-loop matrix of (design model + law) identified column by column through law.step (regulation r = 0, unsaturated)."""
    Ad, Bd, _, C = m.discrete(TS)
    n = Ad.shape[0]; na = len(getattr(law, 'Ca', [0, 0, 0]))
    eps = 1e-6; cols = []
    for j in range(n+na):
        v = np.zeros(n+na); v[j] = eps
        x = v[:n].copy()
        law.reset(None); setattr(law, prior, v[n:].copy())
        u = law.step(_sig(m, r=0., y=float((C@x)[0])))
        assert law.clipped == 0.0
        cols.append(np.concatenate([Ad@x+Bd.ravel()*u, getattr(law, prior)])/eps)
    return np.array(cols).T


# ------------------------------------------------------------------------------------------------ DOB: observer mathematics
@pytest.mark.parametrize('form', ['A', 'A-RE40', 'A-QS', 'B'])
@pytest.mark.parametrize('k', [0, 1])
def test_dob_observer_poles_within_1e_8_of_the_request(form, k, record_property):
    law = _law('DOB', form, k)
    m = law.model
    Aa, Ba, Ca = _augmented(m)
    Phi, Gam = _zoh_expm(Aa, Ba, TS)                                      # independent ZOH of [x, d], d' = 0
    assert np.allclose(law.Phi, Phi, rtol=1e-12, atol=1e-15) and np.allclose(law.Gam, Gam, rtol=1e-12, atol=1e-18)
    assert Phi[-1, -1] == pytest.approx(1.0, abs=1e-15) and np.abs(Phi[-1, :-1]).max() == 0.   # d' = 0 row
    w_c = math.sqrt(600./m.J())
    assert law.w_o == pytest.approx(OB.OBSERVER_FACTOR*w_c, rel=1e-14) and law.w_o*TS <= OB.W_O_TS_MAX
    requested = np.exp(-law.w_o*(1.+OB.DOB_POLE_STEP*np.arange(len(Ca)))*TS)
    a_e = math.exp(-TS*m.R/m.L) if m.form == 'A' else None
    if a_e is not None and a_e < requested.min():                       # fast winding: the open-loop electrical pole is kept
        requested[-1] = a_e
    assert law.electrical_pole_kept == (a_e if form == 'A-RE40' else None)
    assert np.array_equal(law.requested, requested)
    prior = np.linalg.eigvals(Phi-np.outer(law.L, Ca))
    posterior = np.linalg.eigvals((np.eye(len(Ca))-np.outer(law.M, Ca))@Phi)
    err = max(OB.pole_error(requested, prior), OB.pole_error(requested, posterior))
    record_property('max_pole_error', err)
    assert err <= 1e-8
    assert np.allclose(Phi@law.M, law.L, rtol=1e-12, atol=1e-12)
    rec = law.outputs_record()['observer']
    assert rec['max_pole_error'] <= 1e-8 and rec['stable'] and rec['spectral_radius'] < 1.
    san = rec['sanity']
    record_property('normalized_gain', san['normalized_gain']); record_property('max_abs_gain', san['max_abs_gain'])
    assert math.isfinite(san['max_abs_gain']) and san['normalized_gain'] <= 100. and san['error_radius'] < 1.


@pytest.mark.parametrize('form', ['A', 'A-RE40', 'A-QS', 'B'])
def test_dob_d_hat_converges_to_a_step_disturbance_within_5_over_w_o(form, record_property):
    """Exact design model (ZOH, disturbance column Ed) in closed loop with law.step; step of the joint disturbance torque."""
    sc, models = _world(form); m = models[1]
    law = _law('DOB', form, 1)
    Ad, Bd, Ed, C = m.discrete(TS)
    D = .25*_authority(m); k0 = 50; k5 = math.ceil(5./(law.w_o*TS)); steps = k0+400
    x = np.zeros(Ad.shape[0]); x[0] = m.q0[1]; r = x[0]
    d_hat, ys = [], []
    for kk in range(steps):
        u = law.step(_sig(m, r=r, y=float((C@x)[0])))
        assert law.clipped == 0.0
        d_hat.append(law.columns()['d_hat']); ys.append(float((C@x)[0]))
        x = Ad@x+Bd.ravel()*u+Ed.ravel()*(D if kk >= k0 else 0.)
    d_hat = np.array(d_hat)
    assert np.abs(d_hat[:k0]).max() <= 1e-9*D                            # no disturbance, exact initial state: d_hat = 0
    # the designed error dynamics: posterior error = (I - M C_a)(Phi - L C_a)^(k - k0) [0, .., 0, D]
    Ca = law.Ca; F = law.Phi-np.outer(law.L, Ca); IMC = np.eye(len(Ca))-np.outer(law.M, Ca)
    e = np.zeros(len(Ca)); e[-1] = D; pred = []
    for kk in range(k0, steps):
        pred.append(D-(IMC@e)[-1]); e = F@e
    assert np.abs(d_hat[k0:]-np.array(pred)).max() <= 1e-9*D
    resid = np.abs(d_hat[k0+k5:]-D).max()/D
    record_property('residual_from_5_over_w_o', resid); record_property('k5_ticks', k5)
    assert resid <= .05                                                  # within 5 % of d from t0 + 5/w_o on
    assert abs(d_hat[-1]-D) <= 1e-9*D
    # the estimate enters the law: the constant disturbance is rejected (the nominal PD alone would leave D/S)
    assert abs(ys[-1]-r) <= 1e-6*D/law.S


@pytest.mark.parametrize('form', ['A', 'A-RE40', 'A-QS', 'B'])
def test_dob_estimate_enters_the_law_in_the_actuator_domain(form):
    law = _law('DOB', form, 1); m = law.model
    slope = (m.R/(m.K*m.N)/(1.-law.a_e) if m.form == 'A' else m.R/(m.K*m.N) if form == 'A-QS' else 1./m.N)
    rng = np.random.default_rng(5)
    for _ in range(20):
        law.reset(None)
        prior = np.zeros(law.na); prior[0] = m.q0[1]; prior[1] = .01*rng.standard_normal(); prior[-1] = .05*_authority(m)*rng.standard_normal()
        law.xbar = prior.copy()
        s = _sig(m, r=m.q0[1]+1e-4*rng.standard_normal(), y=m.q0[1]+1e-4*rng.standard_normal(), r_dot=.01*rng.standard_normal())
        u = law.step(s)
        d_hat = law.columns()['d_hat']
        assert law.u_dob == pytest.approx(-slope*d_hat, rel=1e-12, abs=1e-15)
        assert u == pytest.approx(law.u_nom+law.u_dob, rel=1e-12, abs=1e-15) and law.clipped == 0.0
        law.reset(None); bumped = prior.copy(); bumped[-1] += 1e-3; law.xbar = bumped
        assert law.step(s)-u == pytest.approx(-slope*1e-3, rel=1e-9)        # d_hat + delta -> u - slope delta


@pytest.mark.parametrize('form', ['A', 'A-RE40', 'A-QS', 'B'])
@pytest.mark.parametrize('k', [0, 1])
def test_dob_closed_loop_separation_and_radius_identified_through_the_law(form, k, record_property):
    law = _law('DOB', form, k); m = law.model
    rec = law.outputs_record()
    assert rec['closed_loop']['spectral_radius'] < 1. and rec['closed_loop']['separation_error'] <= 1e-8
    assert rec['nominal_loop']['sampled_zeta'] >= law.targets.min_zeta and rec['stiffness_Nm_rad'] == 600.
    F = _probe_closed_loop(law, m, 'xbar')
    ev = np.linalg.eigvals(F)
    rho = float(np.max(np.abs(ev)))
    record_property('rho', rho)
    assert rho < 1. and rho == pytest.approx(law.rho, abs=1e-7)
    Ad, Bd, _, _ = m.discrete(TS)
    nominal = np.linalg.eigvals(Ad+np.outer(Bd.ravel(), law.K[:law.n]))
    assert OB.pole_error(ev, np.concatenate([nominal, law.requested])) <= 1e-6     # = nominal PD poles + observer poles


# ------------------------------------------------------------------------------------------------ ADRC: ESO mathematics
@pytest.mark.parametrize('form', ['A-QS', 'B'])
@pytest.mark.parametrize('k', [0, 1])
def test_adrc_eso_poles_and_gains(form, k, record_property):
    law = _law('ADRC', form, k); m = law.model
    J0 = m.J()
    assert law.w_c == pytest.approx(math.sqrt(600./J0), rel=1e-14)
    assert law.b0 == pytest.approx(m.torque_gain()/J0, rel=1e-14) and law.b0 == law.b0_model
    assert law.w_o == pytest.approx(3*law.w_c, rel=1e-14)
    A_e = np.array([[0., 1., 0.], [0., 0., 1.], [0., 0., 0.]]); B_e = np.array([[0.], [law.b0], [0.]])
    Phi, Gam = _zoh_expm(A_e, B_e, TS)                                    # independent ZOH of the extended model
    assert np.allclose(law.Phi, Phi, rtol=1e-12, atol=1e-15) and np.allclose(law.Gam, Gam, rtol=1e-12, atol=1e-18)
    beta = math.exp(-law.w_o*TS)
    C = np.array([1., 0., 0.])
    O = np.vstack([C, C@Phi, C@Phi@Phi]); P = Phi-beta*np.eye(3)
    L_ack = P@P@P@np.linalg.solve(O, np.array([0., 0., 1.]))             # Ackermann (observer form)
    assert np.allclose(law.L, L_ack, rtol=1e-10, atol=0.) and np.allclose(law.M, np.linalg.solve(Phi, L_ack), rtol=1e-10, atol=0.)
    for Fo in (Phi-np.outer(law.L, C), (np.eye(3)-np.outer(law.M, C))@Phi):
        coef_err = float(np.abs(np.poly(Fo)-np.poly([beta]*3)).max())
        assert coef_err <= 1e-8                                           # (z - beta)^3: the poles of the request
        eig_err = OB.pole_error([beta]*3, np.linalg.eigvals(Fo))
        assert eig_err <= 1e-4                                            # triple pole: eigenvalues only to ~eps^(1/3)
    record_property('charpoly_error', law.charpoly_err); record_property('eig_error_triple', eig_err)
    rec = law.outputs_record()
    assert rec['observer']['charpoly_error'] <= 1e-8 and rec['continuous_leso_gains'] == [3*law.w_o, 3*law.w_o**2, law.w_o**3]


def test_adrc_discrete_gains_tend_to_the_continuous_leso_gains():
    """ZOH counterpart of [3 w_o, 3 w_o^2, w_o^3]: L_e / Ts -> the continuous bandwidth gains as Ts -> 0."""
    w_o = 90.; ref = np.array([3*w_o, 3*w_o**2, w_o**3]); errs = []
    for Ts in (1e-3, 1e-4, 1e-5):
        _, L, beta = OB.eso_gains(w_o, Ts)
        errs.append(float(np.max(np.abs(L/Ts-ref)/ref)))
        assert beta == math.exp(-w_o*Ts)
    assert errs[-1] <= 2e-3 and errs[0] > errs[1] > errs[2]


@pytest.mark.parametrize('form', ['A-QS', 'B'])
def test_adrc_z3_converges_to_f_on_a_step_within_5_over_w_o(form, record_property):
    """The ADRC design model y'' = f + b0 u (ZOH, f constant over the tick) in closed loop with law.step; step of f."""
    law = _law('ADRC', form, 1); m = law.model
    Phi2 = np.array([[1., TS], [0., 1.]]); G2 = np.array([TS*TS/2, TS])
    f0 = .25*_authority(m)/m.J(); k0 = 50; k5 = math.ceil(5./(law.w_o*TS)); steps = k0+400
    x = np.array([m.q0[1], 0.]); r = x[0]; z3, ys = [], []
    for kk in range(steps):
        u = law.step(_sig(m, r=r, y=x[0]))
        assert law.clipped == 0.0
        z3.append(law.columns()['z3']); ys.append(x[0])
        x = Phi2@x+G2*(law.b0*u+(f0 if kk >= k0 else 0.))
    z3 = np.array(z3)
    assert np.abs(z3[:k0]).max() <= 1e-9*f0
    C = law.C; F = law.Phi-np.outer(law.L, C); IMC = np.eye(3)-np.outer(law.M, C)
    e = np.array([0., 0., f0]); pred = []
    for kk in range(k0, steps):
        pred.append(f0-(IMC@e)[2]); e = F@e
    assert np.abs(z3[k0:]-np.array(pred)).max() <= 1e-9*f0                # = the designed triple-pole error dynamics
    resid = np.abs(z3[k0+k5:]-f0).max()/f0
    record_property('residual_from_5_over_w_o', resid)
    assert resid <= TRIPLE_POLE_BOUND_5                                   # <= e^-5 (1 + 5 + 12.5) = 12.5 % (triple-pole bound)
    assert abs(z3[-1]-f0) <= 1e-9*f0 and abs(ys[-1]-r) <= 1e-9*abs(f0)/law.w_c**2


@pytest.mark.parametrize('form', ['A-QS', 'B'])
@pytest.mark.parametrize('scale', [.7, 1., 1.3])
def test_adrc_rejects_a_joint_disturbance_on_the_axis_design_model(form, scale):
    """Axis design model (back-EMF, viscous damping, true torque gain): z3 is the total disturbance f; at steady state
    f = d/J0 + (b0_model - b0) u, so J0 z3 -> d with the exact b0, and y -> r for a b0 error of +-30 %."""
    sc, models = _world(form); m = models[1]
    law0 = _law('ADRC', form, 1)
    law = _law('ADRC', form, 1, b0=scale*law0.b0_model)
    Ad, Bd, Ed, C = m.discrete(TS)
    D = .25*_authority(m)
    x = np.array([m.q0[1], 0.]); r = x[0]
    for kk in range(600):
        u = law.step(_sig(m, r=r, y=float((C@x)[0])))
        assert law.clipped == 0.0
        x = Ad@x+Bd.ravel()*u+Ed.ravel()*D
    z3 = law.columns()['z3']
    assert abs(x[0]-r) <= 1e-9 and abs(x[1]) <= 1e-8
    assert z3 == pytest.approx(D/m.J()+(law.b0_model-law.b0)*u, rel=1e-6)
    if scale == 1.:
        assert m.J()*z3 == pytest.approx(D, rel=1e-6)


@pytest.mark.parametrize('form', ['A-QS', 'B'])
@pytest.mark.parametrize('k', [0, 1])
def test_adrc_closed_loop_radius_below_one_for_b0_error_30_percent(form, k, record_property):
    law = _law('ADRC', form, k); m = law.model
    rob = law.outputs_record()['b0_robustness']
    assert rob['met'] and rob['flag'] is None and set(rob['spectral_radius_by_b0_scale']) == {'0.70', '1.00', '1.30'}
    for s in (.7, 1., 1.3):
        ls = law if s == 1. else _law('ADRC', form, k, b0=s*law.b0_model)
        rho = float(np.max(np.abs(np.linalg.eigvals(_probe_closed_loop(ls, m, 'zbar')))))
        record_property(f'rho_b0x{s}', rho)
        assert rho < 1.
        assert rho == pytest.approx(ls.rho, abs=1e-7) and rho == pytest.approx(rob['spectral_radius_by_b0_scale'][f'{s:.2f}'], abs=1e-7)


# ------------------------------------------------------------------------------------------------ both: clipped command, guard
@pytest.mark.parametrize('family,form', [('DOB', 'A'), ('DOB', 'A-QS'), ('DOB', 'B'), ('ADRC', 'A-QS'), ('ADRC', 'B')])
def test_observer_is_fed_the_clipped_command(family, form):
    law = _law(family, form, 1); m = law.model
    y = m.q0[1]
    law.step(_sig(m, r=y, y=y))                                          # initialise
    u = law.step(_sig(m, r=y+3., y=y))                                   # far beyond the actuator window
    lo, hi = m.window(law.columns()['w_hat' if family == 'DOB' else 'z2'])
    assert law.clipped == 1.0 and u == hi
    if family == 'DOB':
        raw = law.u_nom+law.u_dob
        assert raw > hi and np.array_equal(law.xbar, law.Phi@law.xhat+law.Gam*u)
    else:
        raw = law.u0
        assert raw > hi and np.array_equal(law.zbar, law.Phi@law.zhat+law.Gam*u)
        assert law.columns()['u_unclipped'] == raw


@pytest.mark.parametrize('family', FAMILY_NAMES)
def test_observer_instability_guard(family):
    m = _world('A-QS')[1][1]
    with pytest.raises(ValueError, match='too high for Ts'):
        _law(family, 'A-QS', 1, w_o_rad_s=1.01/TS)
    at_cap = _law(family, 'A-QS', 1, w_o_rad_s=1./TS)
    base = _law(family, 'A-QS', 1)
    slow = _law(family, 'A-QS', 1, w_o_rad_s=base.w_o/2)
    assert at_cap.inputs_record()['parameters']['w_o_rule'] == 'USER INPUT'
    g = [law.outputs_record()['noise_gain_u_rms_per_rad_rms'] for law in (slow, base, at_cap)]
    assert g[0] < g[1] < g[2] and all(math.isfinite(v) for v in g)       # the recorded noise gain flags a fast observer
    stiff = _law(family, 'A-QS', 1, design=dict(stiffness_Nm_rad=4*600.))  # 3 w_c > 1/Ts: the default is capped
    assert stiff.w_o == pytest.approx(OB.W_O_TS_MAX/TS) and 'cap' in stiff.inputs_record()['parameters']['w_o_rule']
    with pytest.raises(ValueError, match='finite number > 0'):
        _law(family, 'A-QS', 1, w_o_rad_s=-5.)


def test_observer_gain_sanity_guard_refuses_the_moved_fast_electrical_pole():
    """RE40 at form A: moving the electrical pole (exp(-Ts R/L) ~ 1e-15) to the DOB rule needs |M| ~ 1e19; the guard refuses it,
    the kept pole gives a bounded gain. ADRC's closed-form gains are sane on every fixture (normalized <= 3)."""
    from scipy.signal import place_poles
    law = _law('DOB', 'A-RE40', 1); m = law.model
    rule = np.exp(-law.w_o*(1.+OB.DOB_POLE_STEP*np.arange(law.na))*TS)
    L = place_poles(law.Phi.T, law.Ca.reshape(1, -1).T, rule).gain_matrix.T.ravel()
    M = np.linalg.solve(law.Phi, L)
    assert np.abs(M).max() > 1e12
    scales = law.outputs_record()['observer']['sanity']['scales']
    with pytest.raises(ValueError, match='not sane'):
        OB.observer_sanity('DOB', 'el', law.Phi, law.Ca, M, scales)
    with pytest.raises(ValueError, match='not sane'):
        OB.observer_sanity('DOB', 'el', law.Phi, law.Ca, law.M*np.nan, scales)
    assert np.abs(law.M).max() < 1e4 and law.rho < 1.
    for form in ('A-QS', 'B'):
        for k in (0, 1):
            assert _law('ADRC', form, k).outputs_record()['observer']['sanity']['normalized_gain'] <= 3.


def test_adrc_unstable_closed_loop_is_refused():
    with pytest.raises(ValueError, match='unstable in the sampled design model'):
        _law('ADRC', 'B', 1, w_c_rad_s=150.)


def test_refusals_with_a_reason():
    sc, models = _world('A')
    for form in ('A', 'A-RE40'):
        with pytest.raises(ValueError, match='UNAVAILABLE at LEVEL A'):
            _law('ADRC', form, 1)
    for fam in FAMILY_NAMES:
        with pytest.raises(ValueError, match='needs the plant design model'):
            LC.factory(fam)(LawSpec(family=fam), dataclasses.replace(_ctx(sc, models[1]), model=None))
        with pytest.raises(ValueError, match='unknown params'):
            _law(fam, bogus=1)
    with pytest.raises(ValueError, match='unknown params'):
        _law('DOB', b0=1.)
    with pytest.raises(ValueError, match='design.zeta is not used'):
        _law('ADRC', design=dict(zeta=.9))
    with pytest.raises(ValueError, match='finite number > 0'):
        _law('ADRC', b0=0.)


def test_planned_status_still_refuses_without_the_architect_flip(monkeypatch):
    monkeypatch.setitem(LC.FAMILIES, 'DOB', LC.FAMILIES['DOB']._replace(status=LC.PLANNED))
    with pytest.raises(ValueError, match='PLANNED'):
        LC.factory('DOB')


# ------------------------------------------------------------------------------------------------ protocol
@pytest.mark.parametrize('family,form', [('DOB', 'A'), ('DOB', 'B'), ('ADRC', 'A-QS'), ('ADRC', 'B')])
def test_protocol_columns_records_hold_and_reset(family, form):
    law = _law(family, form, 1); m = law.model
    keys = tuple(law.columns())
    must = {'d_hat', 'clipped'} if family == 'DOB' else {'z1', 'z2', 'z3', 'clipped'}
    assert must <= set(keys) and (('i_hat' in keys) == (form == 'A'))
    assert all(isinstance(v, float) and math.isfinite(v) for v in law.columns().values())
    y = m.q0[1]
    for n in range(5):
        law.step(_sig(m, r=y+.01, y=y+.001*n, r_dot=.1))
        assert tuple(law.columns()) == keys and all(math.isfinite(v) for v in law.columns().values())
    law.hold(_sig(m, r=y+.01, y=y+.006, visible=False))                  # hold: corrected with y, predicted with u = 0
    post, prior = (law.xhat, law.xbar) if family == 'DOB' else (law.zhat, law.zbar)
    assert np.array_equal(prior, law.Phi@post) and law.columns()['clipped'] == 0.0
    law.reset(None)
    assert (law.xbar if family == 'DOB' else law.zbar) is None
    inputs, outputs = law.inputs_record(), law.outputs_record()
    p = inputs['parameters']
    assert inputs['family'] == family and inputs['method_id'] and p['w_o_rad_s'] == law.w_o and p['w_o_rule'] and p['w_c_rule']
    if family == 'ADRC':
        assert p['b0'] == law.b0 and p['b0_rule'].startswith('DERIVED')
    json.dumps(inputs, allow_nan=False); json.dumps(LB.jsonable(outputs), allow_nan=False)
    assert _law(family, form, 1).inputs_record() == inputs                       # deterministic identity input
    assert _law(family, form, 1, w_o_rad_s=50.).inputs_record() != inputs


# ------------------------------------------------------------------------------------------------ real ADVANCED runs (Lab path)
def _run(spec, seconds=1.0):
    from marine_sat_sim.advanced.runner import run_spec_advanced
    return run_spec_advanced(ex.scenario_spec('MODERATE', 10., 225., None, seconds), None, AdvancedSpec.model_validate(spec))


def _lab_spec(family, form):
    axis = FORMS[form] if form != 'B' else dict(motor=FORMS['B']['motor'])
    c = dict(kind='LAB', stop_aware_anti_windup=True, az_unwrap='TRAVEL_AWARE', law=dict(family=family, params={}))
    return dict(az=dict(axis, controller=c), el=dict(axis, controller=dict(c, az_unwrap='OFF')))


@pytest.mark.parametrize('family,form', [('DOB', 'A'), ('DOB', 'A-RE40'), ('ADRC', 'B')])
def test_short_advanced_run_through_the_lab_path(family, form):
    rows, _, meta = _run(_lab_spec(family, form))
    assert len(rows) >= 500 and rows[-1]['time_s'] >= 0.99
    lab = [k for k in rows[0] if '_lab_' in k]
    own = ('d_hat', 'clipped') if family == 'DOB' else ('z1', 'z2', 'z3', 'clipped')
    for a in AXES:
        assert {f'{a}_lab_{s}' for s in ('u', 'valid')+own} <= set(lab)
    assert all(isinstance(r[k], float) and math.isfinite(r[k]) for r in rows for k in lab)
    assert any(r['az_lab_u'] != 0. for r in rows[1:])
    key = 'd_hat' if family == 'DOB' else 'z3'
    assert any(r[f'el_lab_{key}'] != 0. for r in rows[1:])                # the disturbance estimate is live
    labm = meta['advanced']['controller_lab']['axes']
    for a in AXES:
        assert labm[a]['family'] == family and labm[a]['status'] == LC.AVAILABLE
        out = labm[a]['outputs_record']
        assert out['closed_loop']['spectral_radius'] < 1.
        assert meta['advanced']['hook_labels'][f'{a}_controller_lab']['family'] == family
    pid = meta['configuration']['pid']
    assert pid[0]['controller'] == LC.LAB_LABEL and pid[0]['family'] == family
    json.dumps(meta, allow_nan=False)

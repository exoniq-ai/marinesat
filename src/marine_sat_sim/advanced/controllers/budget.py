"""Controller Lab — the ONE per-axis disturbance budget shared by every law that declares a disturbance bound (SMC: D; SUPER_TWISTING:
Ld; LQR / observers: process-noise scale). Fair comparison (DESIGN §3): no law sizes its own bound.

  disturbance_budget(model, ctx, override=None) -> dict(D_Nm, Ld, provenance, parts, assumptions, omega_dist_rad_s)

Fairness (DESIGN §3, no retuning per wind speed): the budget is evaluated at ONE DECLARED DESIGN POINT, DESIGN_WIND_MPS = 20 m/s
(top of the 14 / 15 / 20 reference set) and the design sea MODERATE, identical for every run whatever the run's actual wind; the
run's wind speed is never read.
D (joint N m) bounds |d|, the joint torque the model-based inverse does not hold (triangle inequality over the parts):
  wind              wind_torque_bound(DESIGN_WIND_MPS) of drive_design/demand.py with the scenario's radome drag (Cd, area,
                    application point: SYNTHETIC, G-023) and air density (fixture defaults of wind_torque_bound when not visible):
                    steady still-dish bound at the design wind (relative velocity excluded)
  gravity_mismatch  G_max eps_att: G_max = max over the EL travel and every gravity direction of |h_k| per unit gravity, times g0
                    (DERIVED from the mechanism); eps_att = attitude error bound, ASSUMED and ESTIMATOR-INDEPENDENT (RT6-09: the same
                    under GROUND_TRUTH_DIAGNOSTIC, so an estimator study does not retune the controller; it was 0 there before)
  base_motion       (G_max/g0) a_base + B_max alpha_base: base accelerations are NOT ESTIMATED by the laws; sensitivities DERIVED
                    from the mechanism, |a_base| and |alpha_base| ASSUMED for the design sea MODERATE
  friction          2 c: f_hat is evaluated at the filtered rate; the Coulomb tanh term spans 2 c (DERIVED)
  coupling          |M_kj(q0)| qdd_other: the per-axis inverse leaves M_kj qdd_j (|M_kj| DERIVED, qdd_other ASSUMED)
Ld (rad/s^3) bounds |d'/J|: Ld = D omega_dist / J(q0), omega_dist ASSUMED = pi rad/s (upper edge of the modelled gust band,
0.5 Hz, DESIGN §5; wave encounter frequencies lie below).
Override (law params['disturbance'], the same key for every family): D_Nm, Ld_rad_s3 (USER totals) or any assumption below (USER).

run_context(scenario, resolved): what the Lab installation can see of the run (radome drag, air density, estimator kind; the mean
wind speed is recorded for reference but the budget never reads it) -> LawContext.run.

CONSTANTS (ASSUMED unless stated)
  | DESIGN_WIND_MPS    | 20 m/s     | DECLARED DESIGN POINT (top of the 14 / 15 / 20 reference set)                                 |
  | DESIGN_SEA         | MODERATE   | DECLARED DESIGN POINT (sea of the base-motion bounds)                                          |
  | EPS_ATT_RAD        | 2 deg      | attitude error bound (estimator note: AIDED_CF 0.22 deg RMS command error, historical CF degrees) |
  | A_BASE_M_S2        | 2.0 m/s^2  | mount linear acceleration bound (estimator note: horizontal a_h about 1.2 m/s^2)               |
  | ALPHA_BASE_RAD_S2  | 0.5 rad/s^2| mount angular acceleration bound                                                              |
  | QDD_OTHER_RAD_S2   | 10 rad/s^2 | other-axis joint acceleration bound                                                           |
  | OMEGA_DIST_RAD_S   | pi rad/s   | disturbance frequency for Ld (gust band edge 0.5 Hz)                                          |
  | G0                 | 9.80665    | standard gravity (antenna.moving_base.mount_motion)                                            |
  | EL_GRID            | 13         | EL travel samples for G_max, B_max (DERIVED maxima over the grid)                               |
"""
from __future__ import annotations

import math

import numpy as np

from marine_sat_sim.antenna.moving_base import BaseMotion

G0 = 9.80665
DESIGN_WIND_MPS = 20.0
DESIGN_SEA = 'MODERATE'
DESIGN_POINT = dict(wind_m_s=DESIGN_WIND_MPS, sea=DESIGN_SEA, label='DECLARED DESIGN POINT',
                    note='identical for every run (DESIGN §3: no retuning per wind speed); the run wind speed is not read')
EPS_ATT_RAD = math.radians(2.)
A_BASE_M_S2 = 2.0
ALPHA_BASE_RAD_S2 = 0.5
QDD_OTHER_RAD_S2 = 10.
OMEGA_DIST_RAD_S = math.pi
EL_GRID = 13
GROUND_TRUTH = 'GROUND_TRUTH_DIAGNOSTIC'
OVERRIDE_KEYS = ('D_Nm', 'Ld_rad_s3', 'attitude_error_rad', 'base_accel_m_s2', 'base_alpha_rad_s2', 'other_axis_accel_rad_s2',
                 'omega_dist_rad_s')


def run_context(scenario, resolved=None) -> dict:
    """JSON-safe view of the run for the laws (no truth): mean wind speed, air density, radome drag, estimator kind."""
    out = dict(wind_speed_m_s=None, rho_air=None, gust=False, radome=None, estimator_kind=None, estimator_visible=False)
    wind = getattr(scenario, 'wind', None)
    try:
        out.update(wind_speed_m_s=float(wind.speed_mps), rho_air=float(wind.rho_air), gust=bool(getattr(wind, 'gain', 0.)))
    except (AttributeError, TypeError, ValueError):
        pass
    drag = getattr(scenario, 'radome_drag', None)
    if drag is not None:
        out['radome'] = dict(cd=float(drag.cd), area_m2=float(drag.area_m2), application_point_m=[float(x) for x in drag.application_point_m])
    if resolved is not None:
        est = getattr(resolved, 'estimator', None)
        out.update(estimator_kind=('HISTORICAL_CF' if est is None else str(est.kind)), estimator_visible=True)
    return out


def _number(family, name, v):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) or float(v) < 0:
        raise ValueError(f'{family}: params.disturbance.{name} must be a finite number >= 0, got {v!r}')
    return float(v)


def mechanism_sensitivities(model):
    """(G_max N m, B_max N m per rad/s^2): max over the EL travel grid of |h_k| per unit gravity direction (times g0) and per unit
    angular base acceleration (q' = 0; both maxima are invariant under AZ rotation)."""
    k = model.k
    q0 = np.array(model.q0, float)
    travel = getattr(model, 'travel_all', None)
    els = np.linspace(travel[1][0], travel[1][1], EL_GRID) if travel is not None else np.array([q0[1]])
    z = np.zeros(3); eye = np.eye(3)
    G = B = 0.
    for el in els:
        q = np.array([q0[0], el])
        g = np.array([model.terms(q, np.zeros(2), BaseMotion(z, z, z, z, G0*eye[i]))[1][k] for i in range(3)])
        b = np.array([model.terms(q, np.zeros(2), BaseMotion(z, z, z, eye[i], z))[1][k] for i in range(3)])
        G, B = max(G, float(np.linalg.norm(g))), max(B, float(np.linalg.norm(b)))
    return G, B, ('EL travel grid' if travel is not None else 'q0 only (no travel_all on the model)')


def disturbance_budget(model, ctx, override=None) -> dict:
    """The per-axis disturbance budget (module docstring). override: law params['disturbance'] (None: read from ctx.axis_spec)."""
    if override is None:
        law = getattr(getattr(ctx, 'axis_spec', None), 'law', None)
        override = dict(getattr(law, 'params', {}) or {}).get('disturbance')
    family = getattr(getattr(getattr(ctx, 'axis_spec', None), 'law', None), 'family', 'Controller Lab')
    override = {} if override is None else override
    if not isinstance(override, dict) or set(override) - set(OVERRIDE_KEYS):
        raise ValueError(f'{family}: params.disturbance must be a dict with keys from {list(OVERRIDE_KEYS)}')
    user = {name: _number(family, name, v) for name, v in override.items()}
    run = dict(getattr(ctx, 'run', None) or {})

    def assumption(name, default, label):
        return (user[name], 'USER INPUT') if name in user else (default, label)
    # RT6-09: the attitude-error bound is a design assumption of the controller, NOT of the run's estimator: the same under every estimator
    # (GROUND_TRUTH_DIAGNOSTIC included), so an estimator comparison keeps the controller fixed (DESIGN §3: everything constant but the estimator).
    eps = assumption('attitude_error_rad', EPS_ATT_RAD,
                     'ASSUMED 2 deg (no sourced attitude-error bound; estimator note: AIDED_CF 0.22 deg RMS, historical CF degrees)')
    a_base = assumption('base_accel_m_s2', A_BASE_M_S2, f'ASSUMED 2 m/s^2 for the design sea {DESIGN_SEA} (order of the fixture mount motion)')
    alpha = assumption('base_alpha_rad_s2', ALPHA_BASE_RAD_S2, f'ASSUMED 0.5 rad/s^2 for the design sea {DESIGN_SEA}')
    qdd = assumption('other_axis_accel_rad_s2', QDD_OTHER_RAD_S2, 'ASSUMED 10 rad/s^2 other-axis acceleration bound')
    w_d = assumption('omega_dist_rad_s', OMEGA_DIST_RAD_S, 'ASSUMED pi rad/s (gust band edge 0.5 Hz, DESIGN §5)')
    G, B, grid = mechanism_sensitivities(model)
    M = model.mass_matrix()
    parts = {}
    from marine_sat_sim.drive_design.demand import wind_torque_bound
    radome = run.get('radome')
    if radome is not None:
        wb = wind_torque_bound(DESIGN_WIND_MPS, cd=radome['cd'], area_m2=radome['area_m2'], rho=run.get('rho_air') or 1.225,
                               lever_m=float(np.linalg.norm(radome['application_point_m'])))
        source = 'the scenario radome drag and air density'
    else:
        wb = wind_torque_bound(DESIGN_WIND_MPS)
        source = 'the fixture defaults of wind_torque_bound (radome not visible)'
    parts['wind'] = dict(value_Nm=float(wb['torque_bound_Nm']), formula=wb['formula'], speed_m_s=DESIGN_WIND_MPS,
                         label=(f'DERIVED drive_design/demand.wind_torque_bound at the DECLARED DESIGN POINT {DESIGN_WIND_MPS:g} m/s '
                                f'(not the run wind) with {source}; radome Cd, area, application point SYNTHETIC (G-023); steady '
                                'still-dish bound (relative velocity excluded)'))
    parts['gravity_mismatch'] = dict(value_Nm=G*eps[0], label=f'DERIVED G_max = {G:.4g} N m ({grid}) x attitude error ({eps[1]})',
                                     formula='G_max eps_att')
    parts['base_motion'] = dict(value_Nm=G/G0*a_base[0] + B*alpha[0],
                                label=f'DERIVED sensitivities (G_max/g0 = {G/G0:.4g} N m s^2/m, B_max = {B:.4g} N m s^2) x '
                                      f'|a_base| ({a_base[1]}), |alpha_base| ({alpha[1]}); base accelerations NOT ESTIMATED',
                                formula='(G_max/g0) a_base + B_max alpha_base')
    parts['friction'] = dict(value_Nm=2*model.coulomb, label='DERIVED 2 c (Coulomb tanh span; f_hat at the filtered rate)', formula='2 c')
    parts['coupling'] = dict(value_Nm=abs(float(M[model.k, 1-model.k]))*qdd[0],
                             label=f'DERIVED |M_kj(q0)| x other-axis acceleration ({qdd[1]})', formula='|M_kj| qdd_other')
    D_parts = float(sum(p['value_Nm'] for p in parts.values()))
    if 'D_Nm' in user:
        D, D_label = user['D_Nm'], 'USER INPUT'
    else:
        D, D_label = D_parts, 'DERIVED sum of the parts (each labelled; ASSUMED bounds where no data exist)'
    J0 = float(model.J())
    if 'Ld_rad_s3' in user:
        Ld, Ld_label = user['Ld_rad_s3'], 'USER INPUT'
    else:
        Ld, Ld_label = D*w_d[0]/J0, f'DERIVED D omega_dist / J(q0), omega_dist {w_d[1]}'
    return dict(D_Nm=D, Ld=Ld, provenance=dict(D_Nm=D_label, Ld=Ld_label, Ld_unit='rad/s^3 (bound on |d/dt d / J|)'),
                design_point=dict(DESIGN_POINT), parts=parts, parts_sum_Nm=D_parts, omega_dist_rad_s=w_d[0], J_q0_kg_m2=J0,
                assumptions=dict(attitude_error_rad=dict(value=eps[0], label=eps[1]), base_accel_m_s2=dict(value=a_base[0], label=a_base[1]),
                                 base_alpha_rad_s2=dict(value=alpha[0], label=alpha[1]),
                                 other_axis_accel_rad_s2=dict(value=qdd[0], label=qdd[1]), omega_dist_rad_s=dict(value=w_d[0], label=w_d[1])))

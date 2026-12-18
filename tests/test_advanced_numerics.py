"""ADVANCED ENGINEERING MODE numerics (DESIGN §2, test plan T4/T5/T11) and the drive_design historical-solver guard.

T4 single geared axis (promoted p2/arch/motor_numerics.py) for EVERY LEVEL A real motor of the library, against a fine-step RK4
reference (h <= τe/REF_RESOLUTION; scipy is not assumed). Each scheme runs its own core PID (closed loop).
  * AUTO selects RK4 iff dt <= τe;
  * the AUTO scheme (RK4 or ETD1, motor_models.etd1_current inside the RK4 stages, exactly as AdvancedPlant) has a closed-loop
    current error RMS < 1e-2 of the reference current RMS and a joint-angle error below one fixture encoder quantum;
  * RK4 sub-stepped with n = ceil(dt/τe) has a relative current error < 1e-3.
T5 real coupled scenario: ETD1 at dt vs ETD1 at dt/20, RK4/n vs RK4/4n -> pointing RMS difference < 1e-3 deg and joint-angle max
difference < 2 encoder quanta.
T11 CURRENT_CLAMP never exceeds I_lim at the step end when the bus allows it; CORE_BARRIER is never combined with ETD1.

Test inputs (ASSUMED, labelled, as in the prototype): joint load J_L = 0.7 kg m² (order of the fixture mass matrix),
sea-like joint disturbance 50 % of the continuous joint torque, step + 0.3 Hz target, 1 s.
"""
import math
import numpy as np
import pytest

from marine_sat_sim.control.pid import PID, PIDParameters
from marine_sat_sim.advanced import motor_models as mm

DT = 0.002            # the executable solver step (application/project.Project.dt_s)
CTRL = 0.01           # 100 Hz control (scenario.sensor_ticks)
T_END = 1.0
J_LOAD = 0.7          # ASSUMED test load
DISTURBANCE_FRACTION = .5
REF_RESOLUTION = 20   # reference step h <= τe/20
FIXTURE_QUANTUM = 2*math.pi/65536


def _level_a_motors():
    motors, gears = mm.library()
    ids = [mid for mid in motors if mid != 'synthetic.baseline.motor' and mm.classify(mid)[0] == 'A']
    return ids, motors, gears


LEVEL_A, MOTORS, GEARS = _level_a_motors()
GEAR = GEARS['reference.neugart.ple080-i-10']


class Axis:
    def __init__(self, m, N):
        self.R, self.L, self.K, self.N = m.R, m.L, m.K, N
        self.J = m.J + J_LOAD/N**2; self.tau_e = m.L/m.R
        self.amp = DISTURBANCE_FRACTION*m.K*m.I_cont*N

    def tau_d(self, t):
        return self.amp*(math.sin(2*math.pi*.5*t) + .4*math.sin(2*math.pi*1.5*t+.7))

    def f(self, t, x, V):
        i, w, _ = x
        return np.array([(V - self.R*i - self.K*w)/self.L, (self.K*i - self.tau_d(t)/self.N)/self.J, w])


def rk4(f, t, x, h):
    k1 = f(t, x); k2 = f(t+h/2, x+h*k1/2); k3 = f(t+h/2, x+h*k2/2); k4 = f(t+h, x+h*k3)
    return x + h*(k1+2*k2+2*k3+k4)/6


def step(p, scheme, t, x, V):
    if scheme in ('RK4', 'RK4/n', 'REF'):
        n = 1 if scheme == 'RK4' else (mm.substeps_for(DT, p.tau_e) if scheme == 'RK4/n' else math.ceil(REF_RESOLUTION*DT/p.tau_e))
        h = DT/n
        for k in range(n):
            x = rk4(lambda tt, xx: p.f(tt, xx, V), t+k*h, x, h)
        return x
    i0, w0 = x[0], x[1]                     # ETD1: current from the module's closed form in every RK4 stage
    cur = lambda tt, w: mm.etd1_current(i0, w0, w, V, p.R, p.L, p.K, tt - t)
    g = lambda tt, y: np.array([(p.K*cur(tt, y[0]) - p.tau_d(tt)/p.N)/p.J, y[0]])
    y = rk4(g, t, x[1:], DT)
    return np.r_[cur(t+DT, y[0]), y]


def simulate(p, gains, scheme):
    pid = PID(PIDParameters(kp=gains['kp'], ki=gains['ki'], kd=gains['kd'], sample_time_s=CTRL, lower=gains['lower'], upper=gains['upper']))
    x = np.zeros(3); out = []; V = 0.; every = round(CTRL/DT)
    for k in range(round(T_END/DT)):
        t = k*DT
        if k % every == 0:
            V = pid.update(.01*(t >= .1) + .02*math.sin(2*math.pi*.3*t), x[2]/p.N)
        x = step(p, scheme, t, x, V)
        if not np.all(np.isfinite(x)) or abs(x[0]) > 1e6:
            return None
        out.append(x.copy())
    return np.array(out)


def _gains(m):
    from marine_sat_sim.drive_design.sizing import controller_design
    return controller_design(m, m, GEAR)


def _errors(x, ref):
    ei = x[:, 0]-ref[:, 0]
    return float(np.sqrt(np.mean(ei**2))/np.sqrt(np.mean(ref[:, 0]**2))), float(np.abs(x[:, 2]-ref[:, 2]).max()/GEAR.ratio)


def test_level_a_motor_set_is_the_documented_one():
    assert set(LEVEL_A) >= {'manufacturer.maxon.148866', 'manufacturer.maxon.148867', 'manufacturer.maxon.148877', 'reference.maxon.608148',
                            'reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-43x02-a'}
    assert mm.classify('reference.maxon.ec-45-flat-43-5-mm-brushless-70-w-24-v-w')[0] == 'A-QS'
    assert mm.classify('reference.kollmorgen.akm2g-32e')[0] == 'B'


@pytest.mark.parametrize('mid', LEVEL_A)
def test_T4_auto_scheme_and_substepped_rk4_against_fine_reference(mid):
    m = MOTORS[mid]; p = Axis(m, GEAR.ratio); g = _gains(m)
    auto = mm.select_integrator(DT, p.tau_e)
    assert auto == ('RK4' if DT <= p.tau_e else 'ETD1')
    ref = simulate(p, g, 'REF'); assert ref is not None
    x = simulate(p, g, auto); assert x is not None
    rel, th = _errors(x, ref)
    assert rel < 1e-2 and th < FIXTURE_QUANTUM, (mid, auto, rel, th)
    if auto == 'ETD1':
        assert simulate(p, g, 'RK4') is None or _errors(simulate(p, g, 'RK4'), ref)[0] > 1e-2   # explicit RK4 at dt fails here
        rel_n, _ = _errors(simulate(p, g, 'RK4/n'), ref)
        assert rel_n < 1e-3, (mid, rel_n)


def test_T11_clamp_never_exceeds_the_limit_at_step_end_when_bus_feasible():
    rng = np.random.default_rng(0)
    for mid in LEVEL_A:
        m = MOTORS[mid]; h = DT
        for _ in range(200):
            i0 = rng.uniform(-1, 1)*m.I_cont; w0 = rng.uniform(-.5, .5)*m.V_bus/m.K; w = w0 + rng.uniform(-.05, .05)*m.V_bus/m.K
            u = rng.uniform(-2, 2)*m.V_bus
            V, active = mm.clamp_voltage(u, i0, w, m.R, m.L, m.K, m.V_bus, m.I_cont, h, w0)
            i_end = mm.etd1_current(i0, w0, w, V, m.R, m.L, m.K, h)
            if abs(V) < m.V_bus:                               # bus not binding -> the clamp is exact
                assert abs(i_end) <= m.I_cont*(1+1e-9), (mid, i_end)
            if not active:
                assert V == float(np.clip(u, -m.V_bus, m.V_bus))


def test_T11_core_barrier_is_never_combined_with_etd1():
    from marine_sat_sim.advanced.mode import resolve
    spec = dict(az=dict(motor=dict(record_id='manufacturer.maxon.148877'), drive=dict(model='CORE_BARRIER')))
    with pytest.raises(ValueError):
        resolve(spec, DT)
    with pytest.raises(ValueError):                              # explicit RK4 with dt/τe > 1 is refused, not run
        resolve(dict(az=dict(motor=dict(record_id='manufacturer.maxon.148877')), numerics=dict(integrator='RK4')), DT)
    r = resolve(dict(az=dict(motor=dict(record_id='manufacturer.maxon.148877')), numerics=dict(integrator='SUBSTEP')), DT)
    assert r.engine == 'substep' and r.substeps == mm.substeps_for(DT, MOTORS['manufacturer.maxon.148877'].L/MOTORS['manufacturer.maxon.148877'].R)
    assert r.axes['az'].integrator == 'RK4' and r.axes['az'].drive_model == 'CORE_BARRIER'


# ------------------------------------------------------------------------------------------- T5 real coupled scenario
T5_RECORD = ('manufacturer.maxon.148877', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-10')


def _real(integrator, substeps=None, duration=.3, wind=6.):
    """AZ maxon RE40 148877 (dt/τe 6.8 -> ETD1), EL KBMS-35 (RK4), Neugart PLE080 i=10, shared record PID; MODERATE sea."""
    from marine_sat_sim.drive_design import experiment as ex, apply as da
    from marine_sat_sim.advanced.runner import run_spec_advanced
    rec = da.design_record(*T5_RECORD, 1.0, None)
    gear = dict(record_id=T5_RECORD[2])
    spec = dict(az=dict(motor=dict(record_id=T5_RECORD[0]), gear=gear),
                el=dict(motor=dict(record_id=T5_RECORD[1]), drive=dict(supply_line_line_rms_V=480.), gear=gear),
                numerics=dict(integrator=integrator) | ({} if substeps is None else dict(substeps=substeps)))
    rows, _, meta = run_spec_advanced(ex.scenario_spec('MODERATE', wind, 315., None, duration), rec, spec)
    return rows, meta


def _pointing_rms(rows):
    return float(np.sqrt(np.mean([r['pointing_error_deg']**2 for r in rows])))


def _angle_diff(a, b):
    return max(max(abs(x['antenna_azimuth_rad']-y['antenna_azimuth_rad']), abs(x['antenna_elevation_rad']-y['antenna_elevation_rad'])) for x, y in zip(a, b))


def test_T5_real_scenario_convergence_etd1_and_substepped_rk4():
    etd, meta = _real('AUTO')
    assert meta['advanced']['per_axis']['az']['integrator'] == 'ETD1'
    fine, meta_f = _real('AUTO', substeps=20)
    assert meta_f['advanced']['resolved']['engine'] == 'substep' and meta_f['advanced']['resolved']['substeps'] == 20
    assert abs(_pointing_rms(etd) - _pointing_rms(fine)) < 1e-3
    assert _angle_diff(etd, fine) < 2*FIXTURE_QUANTUM
    n = mm.substeps_for(DT, MOTORS['manufacturer.maxon.148877'].L/MOTORS['manufacturer.maxon.148877'].R)
    sub, _ = _real('SUBSTEP'); sub4, _ = _real('SUBSTEP', substeps=4*n)
    assert abs(_pointing_rms(sub) - _pointing_rms(sub4)) < 1e-3
    assert _angle_diff(sub, sub4) < 2*FIXTURE_QUANTUM


def test_T3_substepped_engine_n1_is_the_core_engine_bit_exactly():
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.core.simulation_engine import SimulationEngine
    from marine_sat_sim.drive_design import experiment as ex
    from marine_sat_sim.advanced.drivetrain import apply_advanced
    from marine_sat_sim.advanced.engine import SubsteppedEngine
    axis = dict(motor=dict(record_id='manufacturer.maxon.148877'), gear=dict(record_id='manufacturer.maxon.203115'))
    out = []
    for engine in ('core', 'sub1'):
        p = ex.project_for_spec(ex.scenario_spec('MODERATE', 20., 315., None, .2)); sc = build_scenario(p)
        apply_advanced(sc, dict(az=axis, el=dict(motor=dict(record_id='reference.kollmorgen.kbms-35x01-a'), drive=dict(supply_line_line_rms_V=480.))), p.dt_s)
        out.append((SimulationEngine(p.dt_s, p.duration_s) if engine == 'core' else SubsteppedEngine(p.dt_s, p.duration_s, 1)).run(sc))
    assert out[0] == out[1]


# ------------------------------------------------------------------------------------------- drive_design guard
def test_drive_design_guard_labels_stiff_motors_and_never_passes_them_historically():
    from marine_sat_sim.drive_design import sizing, apply as da
    tiny = dict(wind_peak_Nm=.1, inertial_peak_Nm=.1, base_disturbance_peak_Nm=0., gravity_peak_Nm=0., other_peak_Nm=0., required_peak_Nm=.5,
                required_rms_Nm=.3, joint_speed_peak_rad_s=.05, current_peak_A=.1, effective_inertia_kg_m2=.6)
    stiff = MOTORS['manufacturer.maxon.148877']
    e = sizing.evaluate(stiff, GEARS['reference.neugart.ple080-i-10'], tiny, 1.0, 'el')
    assert e['numerically_valid_historical'] is False and e['dt_over_tau_e'] > 1
    assert 'NUMERICALLY INVALID UNDER HISTORICAL SOLVER' in e['numerical_validity'] and e['result'] != 'PASS' and e['result'] == 'UNVERIFIED'
    # demotion logic: a KBMS copy whose inductance is lowered so that dt/τe > 1 (test-only motor, not a product)
    import dataclasses
    kbms = MOTORS['reference.kollmorgen.kbms-35x01-a']
    fast = dataclasses.replace(kbms, id='test.kbms-low-L', L=kbms.R*DT/2)
    ok = sizing.evaluate(kbms, GEARS['reference.neugart.ple080-i-5'], tiny, 1.0, 'el')
    assert ok['numerically_valid_historical'] is True and ok['result'] == 'PASS'
    bad = sizing.evaluate(fast, GEARS['reference.neugart.ple080-i-5'], tiny, 1.0, 'el')
    assert bad['result'] == 'UNVERIFIED' and bad['dt_over_tau_e'] == pytest.approx(2.)
    assert any('NUMERICALLY INVALID UNDER HISTORICAL SOLVER' in r for r in bad['reasons'])
    adv = sizing.evaluate(fast, GEARS['reference.neugart.ple080-i-5'], tiny, 1.0, 'el', solver='ADVANCED')
    assert adv['result'] == 'PASS' and 'ADVANCED ENGINEERING MODE' in adv['numerical_validity']
    env = {'az': tiny, 'el': tiny}
    ranking = sizing.rank(list(MOTORS.values()), list(GEARS.values()), env, 1.0)
    for axis in ('az', 'el'):
        assert not [r for r in ranking[axis] if r['numerically_valid_historical'] is False and r['result'] in ('PASS', 'MARGINAL')]
        assert any(r['numerically_valid_historical'] is False for r in ranking[axis])
    rec = da.design_record('manufacturer.maxon.148877', 'reference.kollmorgen.kbms-35x01-a', 'manufacturer.maxon.203115', 1.0, None)
    nv = rec['numerical_validity']
    assert nv['az']['valid'] is False and 'NUMERICALLY INVALID UNDER HISTORICAL SOLVER' in nv['az']['label']
    assert nv['el']['valid'] is True and nv['historical_solver_valid'] is False

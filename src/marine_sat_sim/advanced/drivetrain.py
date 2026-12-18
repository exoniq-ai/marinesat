"""ADVANCED ENGINEERING MODE — per-axis drivetrain binder for a BUILT historical scenario (non-core).

apply_advanced(scenario, resolved, dt) modifies scenario objects at run time, the way drive_design/apply.py and
components/binding.apply_components already do. The scenario CLASSES are never edited; everything is an instance attribute:
  * motors per axis: DCMotor (LEVEL A, RK4 or ETD1) or AlgebraicMotor (A-QS 'QS', B 'TORQUE'); drives CORE_BARRIER
    (core CurrentSpeedLimiter, RK4 only) | CURRENT_CLAMP (ETD1 / QS) | TORQUE_SOURCE (LEVEL B)       (motor_models.py)
  * gears per axis: IdealGearbox(N_j); rotor body coordinate_multiplier = N_j; motor coordinates of the initial state
    rescaled by N_new/N_old (joint angle preserved; the prescribed heading is applied before us and is kept)
  * rotor bodies: J_axial = J_rotor (record) + J_gear,in (VERIFIED only, else 0 lower bound); transverse J_axial/2 ASSUMED
    (thin-disk convention of components/binding.apply_components); the mechanism includes them once (coupled_plant.py)
  * PID per axis from the AxisControlSpec gains; Agent E's hooks (estimator attitude, command shaping, after_tick, columns)
  * encoders per axis (record counts, ordered option, mounting JOINT | MOTOR_SHAFT, noise UNKNOWN -> 0 labelled)
  * wind override (AdvancedSpec.wind, DESIGN §5): scenario.wind replaced on the instance by advanced/wind.build (lazy import);
    wind None leaves the scenario's wind object untouched. Controller Lab (advanced/controllers): the control tick records
    scenario._advanced_tick = dict(t, state, rhs, attitude, visible) for the Lab hooks (no effect on any other kind)
  * ONE instance-level control tick = faithful copy of SyntheticIntegrationDemo.sample_and_control (+ the
    HydrodynamicDemo prelude) calling the hooks. With default hooks it reproduces the historical rows BIT-EXACTLY
    (tests T1); CORE_SOURCE_SHA256 is the drift guard (tests T2).

CONSTANTS
  | name                | value | status                                                                         |
  | ROTOR_BODY_INDEX    | 4, 5  | FIXTURE layout of scenarios/moving_base_demo.synthetic_bodies (az_rotor, el_rotor) |
  | AXIAL_INDEX         | 2, 1  | rotor spin axes z (az) and y (el) in that fixture                              |
  | TRANSVERSE_FRACTION | 1/2   | ASSUMED thin-disk transverse inertia (same convention as components/binding.py) |
"""
from __future__ import annotations
import hashlib
import importlib
import inspect
import math
import numpy as np

from marine_sat_sim.antenna.coupled_plant import CoupledAntennaPlant
from marine_sat_sim.antenna.gearbox import IdealGearbox
from marine_sat_sim.antenna.moving_base import MovingBaseMechanism, RigidBodyParameters
from marine_sat_sim.motors.dc_motor import DCMotor, MotorParameters
from marine_sat_sim.motors.limits import CurrentSpeedLimiter, LimitParameters
from marine_sat_sim.control.pid import PID, PIDParameters
from marine_sat_sim.sensors.encoder import Encoder, EncoderParameters
from marine_sat_sim.sensors.base import Measurement
from marine_sat_sim.satellite.geo import az_el
from marine_sat_sim.math.rotations import euler_rotation
from marine_sat_sim.scenarios.scenario import SyntheticIntegrationDemo
from marine_sat_sim.scenarios.hydrodynamic_demo import HydrodynamicDemo

from . import motor_models as mm
from .mode import MODEL_MODE, AXES, ResolvedAdvanced, resolve, wind_module as mode_wind_module

ROTOR_BODY_INDEX = (4, 5)
AXIAL_INDEX = (2, 1)
TRANSVERSE_FRACTION = .5

# Drift guard (T2): sha256 of inspect.getsource of every core function this module copies or relies on.
CORE_SOURCE_SHA256 = {
    'scenarios.scenario.SyntheticIntegrationDemo.sample_and_control': '6593800fa06946b28148f5eb0e20393af25601055118828c6c1dd726523554ef',
    'scenarios.hydrodynamic_demo.HydrodynamicDemo.sample_and_control': '90e2c873134f551296d41728cd33598b1e5030951477662883e3576733998545',
    'antenna.coupled_plant.CoupledAntennaPlant.solve': '132a8da2cbc0ccb86d1146a49083492923ab4ec7880aab86b308fd635486e96c',
    'scenarios.moving_base_demo.MovingBaseDemo.solve_antenna': '091ea46c8c7657bffc160965fb04d24bab683cd9afd9a03832aa24cd623757b8',
    'core.simulation_engine.SimulationEngine.run': '15530e3fd2d4d69d4d92e9bfbd70b1527fc600371ca3299b65a738b58077d346',
}


def source_sha256(qualname):
    module, _, attr = qualname.rpartition('.')
    module, _, cls = module.rpartition('.')
    obj = getattr(getattr(importlib.import_module('marine_sat_sim.' + module), cls), attr)
    return hashlib.sha256(inspect.getsource(obj).encode('utf-8')).hexdigest()


# ------------------------------------------------------------------------------------------------ plant
class AdvancedPlant(CoupledAntennaPlant):
    """CoupledAntennaPlant with a per-axis electrical mode: 'RK4' (unchanged equations), 'ETD1' (DESIGN §2.5),
    'QS' (L UNKNOWN), 'TORQUE' (LEVEL B). With every axis 'RK4' solve() IS the core solve (delegation)."""
    def __init__(self, mechanism, motors, gears, axes, modes, ctx):
        super().__init__(mechanism, motors, gears, axes)
        self.modes, self.ctx, self.stage_t = tuple(modes), ctx, 0.

    @property
    def algebraic(self):
        return any(m != 'RK4' for m in self.modes)

    def solve(self, state, commands, base, wind_callback=None):
        if not self.algebraic:
            return super().solve(state, commands, base, wind_callback)
        q, qd, current = self.coordinates(state)
        current = current.copy(); volts = np.zeros(2); torque = np.zeros(2)
        for j, (m, mode) in enumerate(zip(self.motors, self.modes)):
            volts[j] = m.applied_voltage(commands[j], state[3*j:3*j+3])
            w = qd[j]*self.ratios[j]
            if mode == 'ETD1':
                p = m.parameters
                current[j] = mm.etd1_current(self.ctx.i0[j], self.ctx.w0[j], w, volts[j], p.resistance_ohm, p.inductance_H,
                                             p.ke_V_s_rad, self.stage_t - self.ctx.t0)
            elif mode == 'QS':
                current[j] = m.current(commands[j], w)
            elif mode == 'TORQUE':
                current[j] = 0.
            torque[j] = (m.torque(commands[j], w) if mode == 'TORQUE' else m.parameters.kt_Nm_A*current[j])*self.ratios[j]
        mass, bias, kin = self.mechanism.terms(q, qd, base)
        wind, force, moment = (np.zeros(2), np.zeros(3), np.zeros(3)) if wind_callback is None else wind_callback(kin)
        friction = self.friction(qd)
        qdd = self._constrained_acceleration(mass, torque+wind-bias-friction, q, qd)
        derivative = np.zeros(6)
        for j, (m, mode) in enumerate(zip(self.motors, self.modes)):
            if mode == 'RK4':
                p = m.parameters
                derivative[3*j] = (volts[j]-p.resistance_ohm*current[j]-p.ke_V_s_rad*qd[j]*self.ratios[j])/p.inductance_H
            derivative[3*j+1] = qdd[j]*self.ratios[j]
            derivative[3*j+2] = qd[j]*self.ratios[j]
        return dict(derivative=derivative, qdd=qdd, mass=mass, bias=bias, kin=kin, wind=wind, wind_force=force, wind_moment=moment,
                    drive=torque, friction=friction, voltage=volts)

    def finish(self, state, commands, h):
        """Write the step-end current of ETD1/QS/TORQUE axes after an accepted (sub)step of length h."""
        y = np.array(state, dtype=float).copy(); _, qd, _ = self.coordinates(y)
        for j, (m, mode) in enumerate(zip(self.motors, self.modes)):
            w = qd[j]*self.ratios[j]
            if mode == 'ETD1':
                p = m.parameters
                V = m.applied_voltage(commands[j], np.array([self.ctx.i0[j], w, 0.]))
                y[3*j] = mm.etd1_current(self.ctx.i0[j], self.ctx.w0[j], w, V, p.resistance_ohm, p.inductance_H, p.ke_V_s_rad, h)
            elif mode == 'QS':
                y[3*j] = m.current(commands[j], w)
            elif mode == 'TORQUE':
                y[3*j] = 0.
        return y


class AdvancedRuntime:
    """Step anchoring shared by the tick, the engines and the project hook."""
    def __init__(self, scenario, h):
        self.scenario, self.ctx, self.h = scenario, mm.StepContext(), h

    @property
    def active(self):
        return isinstance(self.scenario.plant, AdvancedPlant) and self.scenario.plant.algebraic

    def begin_step(self, t, state, h=None):
        if not self.active:
            return
        plant = self.scenario.plant; c = self.ctx
        c.t0, c.h = t, (self.h if h is None else h)
        _, qd, i = plant.coordinates(state[12:]); c.i0 = i.copy(); c.w0 = qd*plant.ratios

    def finish(self, state, h=None):
        if not self.active:
            return state
        y = np.array(state, dtype=float).copy()
        y[12:] = self.scenario.plant.finish(y[12:], self.scenario.commands, self.ctx.h if h is None else h)
        return y


# ------------------------------------------------------------------------------------------------ hooks
class HistoricalHooks:
    """Default (historical) hooks: estimated roll/pitch from the existing IMU + exact yaw state[5]; identity command."""
    label = 'HISTORICAL_CF (core IMU complementary filter; exact yaw = ideal heading aid)'
    controller_label = 'HISTORICAL_PID (core PID, angular=False)'

    def attitude(self, t, state, rhs, imu_sample):
        return imu_sample.roll, imu_sample.pitch, state[5]

    def command(self, k, target_k, measured_k, t):
        return target_k

    def after_tick(self, t, scenario):
        return None

    def columns(self, t):
        return {}


class CompositeHooks:
    """attitude from the estimator hook; command/after_tick from the command hook; columns from both."""
    def __init__(self, attitude=None, command=None):
        d = HistoricalHooks()
        self._att = attitude or d; self._cmd = command or d
        self.attitude = getattr(self._att, 'attitude', d.attitude)
        self.command = getattr(self._cmd, 'command', d.command)
        self.estimator_label = _label(self._att, d.label, ('estimator_label', 'label', 'labels'))
        self.controller_label = _label(self._cmd, d.controller_label, ('controller_label', 'label', 'labels'))   # historical default hook: its controller_label, not its estimator label
        self.labels = {}                      # hooks.labels() dicts (Agent E), merged; absent method -> {}
        for h in {id(self._att): self._att, id(self._cmd): self._cmd}.values():
            f = getattr(h, 'labels', None)
            if callable(f):
                self.labels.update(f() or {})

    def after_tick(self, t, scenario):
        for h in {id(self._att): self._att, id(self._cmd): self._cmd}.values():
            f = getattr(h, 'after_tick', None)
            if f is not None:
                f(t, scenario)

    def columns(self, t):
        out = {}
        for h in {id(self._att): self._att, id(self._cmd): self._cmd}.values():
            f = getattr(h, 'columns', None)
            if f is not None:
                out.update(f(t) or {})
        return out


def _label(hook, default, names=('label', 'labels', 'controller_label', 'estimator_label')):
    for name in names:
        v = getattr(hook, name, None)
        if isinstance(v, str):
            return v
        if isinstance(v, dict) and v:
            return '; '.join(f'{k}: {x}' for k, x in v.items())
    return default


def _optional_module(name):
    """Agent E's modules: absent -> None (historical defaults); a broken import inside them still raises."""
    full = f'marine_sat_sim.advanced.{name}'
    try:
        return importlib.import_module(full)
    except ModuleNotFoundError as exc:
        if exc.name == full:
            return None
        raise


def make_hooks(scenario, resolved: ResolvedAdvanced, dt):
    att = cmd = None
    if resolved.estimator is not None:
        est = _optional_module('estimator')
        if est is None:
            raise ValueError('an estimator spec was given but advanced/estimator.py is not available')
        att = est.make_attitude_hook(resolved.estimator, scenario, dt)
    specs = [resolved.axes[a].controller for a in AXES]
    if any(s is not None for s in specs):
        ctl = _optional_module('control')
        if ctl is None:
            if any(getattr(s, 'kind', 'HISTORICAL_PID') != 'HISTORICAL_PID' for s in specs if s is not None):
                raise ValueError('a non-historical controller spec was given but advanced/control.py is not available')
        else:
            filled = []
            for s in specs:
                if s is None:
                    try:
                        s = ctl.AxisControlSpec()
                    except Exception:
                        s = None
                filled.append(s)
            cmd = ctl.make_command_hooks(filled[0], filled[1], scenario, dt, resolved=resolved)
    return CompositeHooks(att, cmd)


# ------------------------------------------------------------------------------------------------ encoders
class MotorShaftEncoder(Encoder):
    """Encoder on the motor shaft: measured joint angle = quantise(θ_m)/N (resolution ×N; no backlash/compliance)."""
    def __init__(self, parameters, ratio):
        super().__init__(parameters); self.ratio = float(ratio)

    def sample(self, t, true_angle):
        m = super().sample(t, true_angle*self.ratio)
        return Measurement(m.time_s, m.true_value/self.ratio, m.measured_value/self.ratio, m.saturated)


# ------------------------------------------------------------------------------------------------ binder
def _rotor(body, j, J_axial):
    rotor = dict(body); principal = [J_axial*TRANSVERSE_FRACTION]*3; principal[AXIAL_INDEX[j]] = J_axial
    rotor['inertia_com_kg_m2'] = tuple(tuple(r) for r in np.diag(principal))
    return rotor


def _motor_objects(r, ctx):
    """(motor object, integrator mode) for a resolved axis with a motor selection."""
    m = r.motor; v = m.v
    I_lim, w_max, V_bus = v('I_cont'), v('speed_max'), v('V_bus')
    if r.level == 'A':
        mp = MotorParameters(resistance_ohm=v('R'), inductance_H=v('L'), kt_Nm_A=v('K'), ke_V_s_rad=v('K'), inertia_kg_m2=v('J'),
                             damping_Nm_s=v('B') or 0., voltage_limit_V=V_bus)
        if r.drive_model == 'CORE_BARRIER':
            limiter = CurrentSpeedLimiter(LimitParameters(current_limit_A=I_lim, speed_limit_rad_s=w_max), mp)
        else:
            limiter = mm.ClampDrive(mp, I_lim, w_max, ctx, AXES.index(r.axis))
        return DCMotor(mp, limiter), r.integrator
    if r.level == 'A-QS':
        qp = mm.QSMotorParameters(resistance_ohm=v('R'), kt_Nm_A=v('K'), ke_V_s_rad=v('K'), inertia_kg_m2=v('J'), damping_Nm_s=v('B') or 0.,
                                  voltage_limit_V=V_bus)
        return mm.AlgebraicMotor(qp, mm.QSDrive(qp, I_lim, w_max), 'QS'), 'QS'
    tp = mm.TorqueSourceParameters(t_peak_Nm=v('T_peak'), t_cont_Nm=v('T_cont'), inertia_kg_m2=v('J'), damping_Nm_s=v('B') or 0.,
                                   voltage_limit_V=v('T_peak'))
    return mm.AlgebraicMotor(tp, mm.TorqueSourceDrive(tp, w_max), 'TORQUE'), 'TORQUE'


def _gains(ctrl):
    g = getattr(ctrl, 'gains', None)
    if g is None:
        return None
    g = g.model_dump() if hasattr(g, 'model_dump') else dict(g)
    if 'limits' in g and g['limits'] is not None and 'lower' not in g:
        g['lower'], g['upper'] = g.pop('limits')
    return {k: g[k] for k in ('kp', 'ki', 'kd', 'lower', 'upper', 'derivative_filter_s', 'angular') if g.get(k) is not None}


def _install_pid(spec, existing, design):
    """Agent E's control.controller_factory when present (explicit gains or design gains); else explicit gains only."""
    ctl = _optional_module('control')
    if ctl is not None and hasattr(ctl, 'controller_factory'):
        return ctl.controller_factory(spec, existing, design)
    g = _gains(spec) or (None if design is None else {k: design[k] for k in ('kp', 'ki', 'kd', 'lower', 'upper')})
    if g is None:
        return existing
    values = existing.parameters.model_dump(); values.update(g)
    return PID(PIDParameters(**values))


def _jsonable_design(d):
    out = {}
    for k, v in d.items():
        if isinstance(v, complex):
            out[k] = [v.real, v.imag]
        elif isinstance(v, list) and v and isinstance(v[0], complex):
            out[k] = [[x.real, x.imag] for x in v]
        elif isinstance(v, dict):
            out[k] = _jsonable_design(v)
        elif isinstance(v, tuple):
            out[k] = list(v)
        else:
            out[k] = v
    return out


def _design_axis(scenario, r, j, spec):
    """Linear per-axis design request (Agent E's control.design_axis) on the plant as bound: J_load = mechanism mass-matrix
    diagonal at the initial joint angles MINUS the rotor axial reflected inertia (J_rotor + J_gear,in)·N² (DERIVED); motor
    K, R, L, V_bus from the resolved record or the historical motor. LEVEL A-QS / B are refused (L or K UNKNOWN)."""
    ctl = _optional_module('control')
    if ctl is None or not hasattr(ctl, 'design_axis'):
        raise ValueError('a controller design request needs advanced/control.py (design_axis)')
    if r.level in ('A-QS', 'B'):
        raise ValueError(f'{r.axis}: controller design request refused for LEVEL {r.level} (L or Kt UNKNOWN); give explicit gains')
    N = float(scenario.axes[j].gearbox.ratio)
    p = scenario.axes[j].motor.parameters
    body = scenario.mechanism.bodies[ROTOR_BODY_INDEX[j]]
    J_axial = float(np.asarray(body.inertia_com_kg_m2)[AXIAL_INDEX[j], AXIAL_INDEX[j]])
    J_gear = float(r.gear['input_inertia_kg_m2']['value']) if r.gear is not None else 0.
    q0 = np.array([scenario.initial_state[14]/float(scenario.axes[0].gearbox.ratio), scenario.initial_state[17]/float(scenario.axes[1].gearbox.ratio)])
    M = scenario.mechanism.mass_matrix(q0)
    J_load = float(M[j, j]) - J_axial*N*N
    pid = scenario.controllers[j].parameters
    d = ctl.design_axis(J_load, J_axial - J_gear, p.kt_Nm_A, p.resistance_ohm, p.inductance_H, N, p.voltage_limit_V,
                        sample_time_s=pid.sample_time_s, derivative_filter_s=pid.derivative_filter_s, targets=spec.design,
                        J_gear_in=J_gear, axis=r.axis)
    d = _jsonable_design(d)
    d['J_load_source'] = 'DERIVED: mechanism mass-matrix diagonal at the initial joint angles minus (J_rotor + J_gear,in)·N²'
    return d


def _check_scenario(scenario):
    if not hasattr(scenario, 'plant') or not isinstance(scenario.plant, CoupledAntennaPlant):
        raise ValueError('ADVANCED mode requires the coupled moving-base scenario (CoupledAntennaPlant)')
    for name in ('sample_and_control', 'solve_antenna', 'project', 'observe'):
        if name in vars(scenario):
            raise ValueError(f'scenario already carries an instance-level {name}: refusing to stack a second binder')
    known = (SyntheticIntegrationDemo.sample_and_control, HydrodynamicDemo.sample_and_control)
    if type(scenario).sample_and_control not in known:
        raise ValueError(f'{type(scenario).__name__}.sample_and_control is not a known historical tick; the advanced copy would not be faithful')


def apply_advanced(scenario, resolved, dt, hooks=None):
    """Apply a ResolvedAdvanced (or AdvancedSpec / JSON dict) to a built scenario. Returns the scenario (modified in place).
    hooks: None = built from the spec through Agent E's factories (historical defaults when absent); an explicit object with
    attitude / command / after_tick / columns is wrapped as both estimator and command hook (test / integration seam)."""
    if not isinstance(resolved, ResolvedAdvanced):
        resolved = resolve(resolved, dt)
    _check_scenario(scenario)
    if resolved.spec.wind is not None:            # DESIGN §5: replaced on the instance; None -> the wind object is not touched
        w = resolved.spec.wind
        scenario.wind = mode_wind_module().build(scenario.wind, speed_m_s=w.speed_m_s, gain=w.gust_gain, seed=w.gust_seed, z_m=w.z_m)
    runtime = AdvancedRuntime(scenario, dt/resolved.substeps)
    bodies = [b.model_dump() for b in scenario.mechanism.bodies]
    old_ratio = [float(ax.gearbox.ratio) for ax in scenario.axes]
    modes = []; rebuild = False; binding = {}
    for j, a in enumerate(AXES):
        r = resolved.axes[a]; ax = scenario.axes[j]; info = {}
        if r.gear is not None:
            ax.gearbox = IdealGearbox(ratio=float(r.gear['ratio']['value'])); rebuild = True
        if r.motor is not None:
            ax.motor, mode = _motor_objects(r, runtime.ctx); rebuild = True
        else:
            mode = 'RK4'
        modes.append(mode)
        if r.motor is not None or r.gear is not None:
            body = bodies[ROTOR_BODY_INDEX[j]]
            J_rotor = r.motor.v('J') if r.motor is not None else float(np.asarray(body['inertia_com_kg_m2'])[AXIAL_INDEX[j], AXIAL_INDEX[j]])
            J_gear = r.gear['input_inertia_kg_m2']['value'] if r.gear is not None else 0.
            J_axial = J_rotor + J_gear
            bodies[ROTOR_BODY_INDEX[j]] = _rotor(body, j, J_axial)
            bodies[ROTOR_BODY_INDEX[j]]['coordinate_multiplier'] = float(ax.gearbox.ratio)
            info = dict(J_rotor_kg_m2=mm.tag(J_rotor, r.motor.values['J']['status'] if r.motor is not None else 'HISTORICAL BINDING'),
                        J_gear_input_kg_m2=mm.tag(J_gear, r.gear['input_inertia_kg_m2']['status'] if r.gear is not None else 'NOT SELECTED'),
                        J_axial_kg_m2=mm.tag(J_axial, 'DERIVED', formula='J_axial = J_rotor + J_gear,in'),
                        J_transverse_kg_m2=mm.tag(J_axial*TRANSVERSE_FRACTION, 'ASSUMED', note='thin-disk J/2 (components/binding convention)'),
                        coordinate_multiplier=float(ax.gearbox.ratio), reflected_axial_kg_m2=J_axial*float(ax.gearbox.ratio)**2)
        binding[a] = info
    if rebuild:
        scenario.mechanism = MovingBaseMechanism(tuple(RigidBodyParameters(**b) for b in bodies))
        scenario.plant = AdvancedPlant(scenario.mechanism, tuple(x.motor for x in scenario.axes), tuple(x.gearbox for x in scenario.axes),
                                       tuple(x.parameters for x in scenario.axes), modes, runtime.ctx)
        for j in range(2):
            scale = float(scenario.axes[j].gearbox.ratio)/old_ratio[j]
            if scale != 1.:
                scenario.initial_state[13+3*j] *= scale; scenario.initial_state[14+3*j] *= scale
    # encoders
    for j, a in enumerate(AXES):
        e = resolved.axes[a].encoder
        if e is None:
            continue
        old = scenario.encoders[j].parameters
        params = EncoderParameters(sample_rate_hz=old.sample_rate_hz, seed=old.seed,
                                   counts_per_revolution=(e['counts']['value'] if e['counts'] is not None else old.counts_per_revolution),
                                   noise_std_rad=e['noise_std_rad']['value'])
        scenario.encoders[j] = (MotorShaftEncoder(params, scenario.axes[j].gearbox.ratio) if e['mounting']['value'] == 'MOTOR_SHAFT'
                                else Encoder(params))
    # controllers (explicit gains or a design request) before Agent E's hooks see the scenario
    for j, a in enumerate(AXES):
        spec = resolved.axes[a].controller
        if spec is None:
            continue
        design = None
        if getattr(spec, 'design', None) is not None:
            design = _design_axis(scenario, resolved.axes[a], j, spec)
            binding[a] = dict(binding.get(a) or {}, controller_design=design)
        scenario.controllers[j] = _install_pid(spec, scenario.controllers[j], design)
    hooks = make_hooks(scenario, resolved, dt) if hooks is None else CompositeHooks(hooks, hooks)
    _install(scenario, resolved, runtime, hooks, dt, binding)
    return scenario


def _install(scenario, resolved, runtime, hooks, dt, binding):
    hydro = isinstance(scenario, HydrodynamicDemo)
    orig_solve, orig_project, orig_observe, orig_configuration = (scenario.solve_antenna, scenario.project, scenario.observe,
                                                                  scenario.configuration)

    def sample_and_control(tick, t, state):
        """Faithful copy of SyntheticIntegrationDemo.sample_and_control (+ HydrodynamicDemo prelude) with the hook calls."""
        if hydro:
            scenario._accepted_time = t
        if tick % scenario.sensor_ticks:
            runtime.begin_step(t, state)
            return
        rhs = scenario.vessel_rhs(t, state)
        inertial_accel = rhs[6:9]+np.cross(state[9:12], state[6:9])
        scenario.imu_sample = (scenario.installed_imu.sample(t, state, rhs) if hasattr(scenario, 'installed_imu')
                               else scenario.imu.sample(t, state[3:6], state[9:12], inertial_accel))
        scenario.encoder_samples = [s.sample(t, state[14+3*k]/scenario.axes[k].gearbox.ratio) for k, s in enumerate(scenario.encoders)]
        scenario.current_samples = [s.sample(t, state[12+3*k]) for k, s in enumerate(scenario.current_sensors)]
        los, _, visible = scenario.geometry(state, t)
        roll, pitch, yaw = hooks.attitude(t, state, rhs, scenario.imu_sample)
        scenario._advanced_tick = dict(t=t, state=state, rhs=rhs, attitude=(roll, pitch, yaw), visible=visible)
        measured_r = euler_rotation(roll, pitch, yaw)
        scenario.target = az_el(scenario.pedestal.rotation.T@measured_r.T@los)
        scenario.commands = np.array([pid.update(hooks.command(k, scenario.target[k], scenario.encoder_samples[k].measured_value, t),
                                                 scenario.encoder_samples[k].measured_value)
                                      if visible else 0 for k, pid in enumerate(scenario.controllers)])
        hooks.after_tick(t, scenario)
        runtime.begin_step(t, state)

    def solve_antenna(t, state, vessel_derivative):
        if isinstance(scenario.plant, AdvancedPlant):
            scenario.plant.stage_t = t
        return orig_solve(t, state, vessel_derivative)

    def project(state):
        return orig_project(runtime.finish(state))

    labels = resolved.labels(); codes = resolved.codes()
    torque_axes = [j for j, a in enumerate(AXES) if resolved.axes[a].integrator == 'TORQUE']
    flagged = [j for j, a in enumerate(AXES) if resolved.axes[a].motor is not None]
    thermal = {j: [] for j in torque_axes}
    wind_columns = resolved.spec.wind is not None and callable(getattr(scenario.wind, 'columns', None))

    def observe(t, state):
        row = orig_observe(t, state)
        row['advanced_engineering_mode'] = True          # numeric flag; text labels are in run metadata
        row.update(codes)
        for j in flagged:
            a = AXES[j]; w_max = resolved.axes[a].motor.v('speed_max')
            row[f'{a}_speed_exceeded'] = bool(w_max is not None and abs(float(state[13+3*j])) > w_max)
        for j in torque_axes:
            a = AXES[j]; r = resolved.axes[a]; m = scenario.axes[j].motor
            tau = mm.torque_source(float(scenario.commands[j]), m.parameters.t_peak_Nm)
            window = r.drive['thermal_window_s']['value']
            hist = thermal[j]; hist.append((t, tau*tau))
            if window is not None:
                while hist and hist[0][0] < t - window:
                    hist.pop(0)
            rms = math.sqrt(sum(x for _, x in hist)/len(hist))
            row[f'{a}_motor_torque_command_Nm'] = tau
            row[f'{a}_torque_rms_Nm'] = rms
            T_cont = r.motor.v('T_cont')
            row[f'{a}_thermal_exceeded'] = bool(T_cont is not None and rms > T_cont)   # THERMAL PROXY (RMS torque > T_cont; no thermal model); key kept
            key = f'controller_{a}_command_V'
            if key in row:
                row[f'controller_{a}_command_Nm'] = row.pop(key)
        row.update({k: v for k, v in hooks.columns(t).items() if not isinstance(v, str)})   # text belongs in hooks.labels()
        if wind_columns:
            row.update({k: float(v) for k, v in scenario.wind.columns(t).items()})
        return row

    unmodelled = {AXES[j]: 'current_A, voltage_V, electrical_power_W NOT MODELLED (LEVEL B torque source; row columns are 0 placeholders)'
                  for j in torque_axes}

    def configuration():
        config = orig_configuration()
        config['model_mode'] = MODEL_MODE
        config['advanced_mode'] = dict(resolved.canonical(), rotor_binding=binding, estimator_label=hooks.estimator_label,
                                       controller_label=hooks.controller_label, labels=labels, hook_labels=hooks.labels,
                                       row_codes=resolved.metadata()['row_codes'], unmodelled_channels=unmodelled,
                                       legacy_fingerprint_note='legacy scientific_fingerprint is PROJECT-ONLY; compare identities.advanced.fingerprint')
        return config

    scenario.sample_and_control = sample_and_control
    scenario.solve_antenna = solve_antenna
    scenario.project = project
    scenario.observe = observe
    scenario.configuration = configuration
    scenario._advanced_runtime = runtime
    scenario._advanced_resolved = resolved
    scenario._advanced_hooks = hooks
    scenario._advanced_binding = binding

"""Controller Lab — signal contract, law protocol and the installation into the advanced control tick (DESIGN §1; U0).

Installation (tick flow unchanged): advanced/control.make_command_hooks returns LabHooks when an axis has kind 'LAB'. LabHooks
designs each law in its constructor (after the controllers were installed, drivetrain.apply_advanced) and replaces
scenario.controllers[k] by LabAxisController(update(ref, meas) -> u[k]; .parameters.model_dump() for configuration()['pid']).
Per control tick the drivetrain copy of sample_and_control calls hooks.command(k, ...) then controllers[k].update(...):
the first command call of a tick computes every LAB axis at once (travel shaping of CommandHooks, freeze rule, signals,
law.step); update() returns the stored u[k]. On a satellite-not-visible tick no command call happens, the plant receives
u = 0 and after_tick calls law.hold(sig). The scenario attribute _advanced_tick (drivetrain, one line) supplies the estimated
attitude and, for DIAGNOSTIC_FAMILIES only, the truth.

Signals (one per LAB axis and tick; read-only):
  r, r_dot, r_ddot   shaped command (CommandHooks travel shaping) and the command-filter derivatives (reference.py, DERIVED)
  y, y_rate          encoder sample (scenario.encoder_samples[k]) and filtered backward difference (DERIVED)
  y_all, y_rate_all  the same for both axes (gain schedules and multibody terms need the other joint)
  i_meas             current sensor sample (scenario.current_samples[k]); None at LEVEL B (NOT MODELLED)
  gyro, specific_force  IMU sample (scenario.imu_sample); attitude_hat = (roll, pitch, yaw) of the attitude hook
  freeze_integral    stop-aware rule of control.should_freeze_integrator (only when the spec enables stop_aware_anti_windup)
  visible            False on hold ticks
  model              model.AxisPlantModel (read-only mechanism terms / mass matrix, N, K, R, L, friction, V_bus, I_lim, w_max,
                     T_peak, travel); None only for a scenario without a mechanism (unit-test doubles)
  truth              None, except for a family in DIAGNOSTIC_FAMILIES (Truth: true q, qd, i, attitude, base motion, wind torque)
Output u: V at forms A, A-QS and the historical binding; motor-shaft N m at LEVEL B (advanced/motor_models.py torque source).

Law protocol (a family factory(spec, ctx) returns an object with):
  reset(sig)         once, with the first tick's signals, before step/hold
  step(sig) -> u     one control tick; u finite (clipping to the actuator limits is the law's job: the drive clips again)
  hold(sig)          satellite not visible: the plant receives u = 0 this tick
  columns() -> dict  finite numeric values; key set fixed from construction; written as rows '{axis}_lab_{key}'
  inputs_record()    family, resolved parameters, method id: enters the run identity (hook labels). INPUTS ONLY (DESIGN §6, RT6-08): no
                     value derived from LAPACK eigenvalues / Riccati solutions (achieved zeta, min_zeta_met, design warnings, DERIVED
                     lambda / phi) — their last bits are platform dependent
  outputs_record()   design outputs (gains, residuals, poles, zeta, warnings): metadata['advanced']['controller_lab'], outside the identity
LawBase gives no-op defaults.

Lab columns per LAB axis (numeric, finite; 0.0 sentinels until the first tick):
  {a}_lab_u (V or N m), {a}_lab_r_dot, {a}_lab_r_ddot, {a}_lab_y_rate, {a}_lab_freeze_integral 0/1, {a}_lab_valid 0/1
  (0 = hold tick, law not stepped), then the law's own columns.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Protocol

import numpy as np
from pydantic import BaseModel, ConfigDict

from marine_sat_sim.advanced.control import AXES, CommandHooks
from . import DIAGNOSTIC_LABEL, FAMILIES, LAB_LABEL, factory, is_diagnostic
from .budget import run_context
from .model import axis_model
from .reference import CommandFilter, RateEstimator, derive_reference

SIGNAL_CONTRACT = ('r = shaped command; r_dot, r_ddot = second-order state-variable filter (DERIVED); y = encoder sample; '
                   'y_rate = filtered backward difference (DERIVED); i_meas = current sensor (NOT MODELLED at LEVEL B); gyro, '
                   'specific_force = IMU sample; attitude_hat = attitude hook estimate; freeze_integral = stop-aware rule; '
                   'model = per-axis design model DERIVED from the bound plant; truth = None (diagnostic families only)')


@dataclass(frozen=True)
class Truth:
    """Plant truth at the control tick. Given ONLY to DIAGNOSTIC_FAMILIES (DIAGNOSTIC ONLY — NOT DEPLOYABLE)."""
    t: float
    q: np.ndarray
    qd: np.ndarray
    i: np.ndarray
    attitude: tuple
    state: np.ndarray
    rhs: np.ndarray
    base: object = None             # antenna.moving_base.BaseMotion (scenario.base_motion)
    wind_torque: Optional[np.ndarray] = None


@dataclass(frozen=True)
class Signals:
    t: float
    k: int
    axis: str
    r: float
    r_dot: float
    r_ddot: float
    y: float
    y_rate: float
    y_all: tuple
    y_rate_all: tuple
    i_meas: Optional[float]
    gyro: Optional[tuple]
    specific_force: Optional[tuple]
    attitude_hat: Optional[tuple]
    freeze_integral: bool
    visible: bool
    model: object = None
    truth: Optional[Truth] = None


class Law(Protocol):
    family: str

    def reset(self, sig: Signals) -> None: ...
    def step(self, sig: Signals) -> float: ...
    def hold(self, sig: Signals) -> None: ...
    def columns(self) -> dict: ...
    def inputs_record(self) -> dict: ...
    def outputs_record(self) -> dict: ...


class LawBase:
    """No-op defaults for the Law protocol."""
    family = ''
    method_id = ''

    def reset(self, sig):
        return None

    def step(self, sig):
        raise NotImplementedError

    def hold(self, sig):
        return None

    def columns(self):
        return {}

    def inputs_record(self):
        return dict(family=self.family, method_id=self.method_id)

    def outputs_record(self):
        return {}


@dataclass(frozen=True)
class LawContext:
    """What a family factory may read at design time."""
    axis: str
    k: int
    Ts: float
    level: str
    model: object                   # model.AxisPlantModel (None for test doubles)
    axis_spec: object               # control.AxisControlSpec (kind LAB)
    reference: dict                 # resolved command-filter / rate settings (reference.derive_reference)
    existing_pid: object            # the controller installed before the Lab (control/pid.PID); PASSTHROUGH_PID only
    diagnostic: bool
    run: Optional[dict] = None      # U5 (additive): budget.run_context — mean wind, radome drag, estimator kind (no truth)


# ------------------------------------------------------------------------------------------------ PASSTHROUGH_PID
class PassthroughPID(LawBase):
    """The installed control/pid.PID driven through the Lab interface: u = PID.update(r, y); on freeze_integral the PID runs
    with ki = 0 for this tick (the TRAVEL_AWARE_PID parameter swap, applied inside the law). params: {} (installed PID) or
    {'gains': {kp, ki, kd, lower, upper}} (a new PID with the installed parameters updated, = control.controller_factory)."""
    family = 'PASSTHROUGH_PID'
    method_id = 'control/pid.PID.update unmodified; freeze_integral -> parameters ki = 0 for the tick'

    def __init__(self, spec, ctx: LawContext):
        from marine_sat_sim.advanced.control import PIDGains
        from marine_sat_sim.control.pid import PID
        extra = set(spec.params) - {'gains'}
        if extra:
            raise ValueError(f'PASSTHROUGH_PID: unknown params {sorted(extra)} (only gains)')
        if ctx.existing_pid is None or not hasattr(ctx.existing_pid, 'parameters'):
            raise ValueError('PASSTHROUGH_PID needs the installed PID')
        if 'gains' in spec.params:
            gains = PIDGains.model_validate(spec.params['gains']).model_dump()
            self.pid = PID(ctx.existing_pid.parameters.model_copy(update=gains)); self.source = 'USER params.gains on the installed PID parameters'
        else:
            self.pid = ctx.existing_pid; self.source = 'installed PID (historical, record or drive design)'

    def step(self, sig):
        pid = self.pid
        if sig.freeze_integral:
            saved = pid.parameters
            pid.parameters = saved.model_copy(update={'ki': 0.0})
            try:
                return pid.update(sig.r, sig.y)
            finally:
                pid.parameters = saved
        return pid.update(sig.r, sig.y)

    def columns(self):
        return dict(pid_integral=float(self.pid.integral))

    def inputs_record(self):
        return dict(family=self.family, method_id=self.method_id, source=self.source,
                    parameters=self.pid.parameters.model_dump(mode='json'))

    def outputs_record(self):
        return dict(note='no design step: gains are the installed PID parameters')


def make_passthrough_pid(spec, ctx):
    return PassthroughPID(spec, ctx)


# ------------------------------------------------------------------------------------------------ installed controller
class LabControllerParameters(BaseModel):
    """configuration()['pid'][k] of a LAB axis (identity input): family, rails, control period, output unit."""
    model_config = ConfigDict(extra='forbid', frozen=True, allow_inf_nan=False)
    controller: str = LAB_LABEL
    family: str
    lower: float
    upper: float
    sample_time_s: float
    output_unit: str
    diagnostic: bool = False


class LabAxisController:
    """scenario.controllers[k] of a LAB axis: update() returns the u[k] LabHooks computed for this tick."""
    def __init__(self, hooks, k, parameters: LabControllerParameters):
        self.hooks, self.k, self.parameters = hooks, k, parameters

    def update(self, target, measured):
        return self.hooks.output(self.k)

    def reset(self):
        return None


# ------------------------------------------------------------------------------------------------ hooks
def _finite(value, what):
    v = float(value)
    if not math.isfinite(v):
        raise RuntimeError(f'Controller Lab: non-finite {what} ({v!r})')
    return v


def jsonable(value):
    """JSON-safe copy for metadata (arrays -> lists, complex -> [re, im], non-finite -> None)."""
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    if isinstance(value, np.ndarray):
        return jsonable(value.tolist())
    if isinstance(value, (complex, np.complexfloating)):
        return [jsonable(float(value.real)), jsonable(float(value.imag))]
    if isinstance(value, (bool, np.bool_)):
        return bool(value)
    if isinstance(value, (int, np.integer)):
        return int(value)
    if isinstance(value, (float, np.floating)):
        return float(value) if math.isfinite(float(value)) else None
    if hasattr(value, 'model_dump'):
        return jsonable(value.model_dump(mode='json'))
    return value


class LabHooks(CommandHooks):
    """CommandHooks with Controller Lab laws on the axes of kind 'LAB' (other axes keep the CommandHooks behaviour)."""

    def __init__(self, az_spec, el_spec, scenario, dt, resolved=None):
        super().__init__(az_spec, el_spec, scenario, dt)
        self.resolved = resolved
        self.laws, self.contexts, self.filters, self.law_keys = {}, {}, {}, {}
        self.rates = [None, None]
        self._u, self._r, self._stepped = {}, {}, set()
        self._lab_ticked = False; self._started = False
        for k, spec in enumerate(self.specs):
            if spec.kind != 'LAB':
                continue
            a = AXES[k]; existing = scenario.controllers[k]
            Ts = float(getattr(getattr(existing, 'parameters', None), 'sample_time_s', 0.01))
            ticks = getattr(scenario, 'sensor_ticks', None)
            if ticks is not None and abs(ticks*float(dt) - Ts) > 1e-9*Ts:
                raise ValueError(f'{a}: Controller Lab law period {Ts} s differs from the control tick {ticks*float(dt)} s')
            raxis = resolved.axes[a] if resolved is not None else None
            model = axis_model(scenario, k, raxis, Ts) if hasattr(scenario, 'mechanism') and hasattr(scenario, 'plant') else None
            level = model.level if model is not None else 'HISTORICAL BINDING'
            ref = derive_reference(spec.law.reference, model, Ts, existing)
            ctx = LawContext(axis=a, k=k, Ts=Ts, level=level, model=model, axis_spec=spec, reference=ref, existing_pid=existing,
                             diagnostic=is_diagnostic(spec.law.family), run=run_context(scenario, resolved))
            law = factory(spec.law.family)(spec.law, ctx)
            self.laws[k], self.contexts[k] = law, ctx
            self.filters[k] = CommandFilter(Ts, ref['w_f_rad_s'], ref['zeta_f'], periodic=(k == 0))
            self.rates[k] = RateEstimator(Ts, ref['rate_filter_s'])
            lower, upper = (model.u_limit if model is not None else (existing.parameters.lower, existing.parameters.upper))
            scenario.controllers[k] = LabAxisController(self, k, LabControllerParameters(
                family=spec.law.family, lower=float(lower), upper=float(upper), sample_time_s=Ts,
                output_unit=(model.output_unit if model is not None else 'V'), diagnostic=ctx.diagnostic))
            for key in ('u', 'r_dot', 'r_ddot', 'y_rate', 'freeze_integral', 'valid'):
                self._cols[f'{a}_lab_{key}'] = 0.0
            cols = law.columns() or {}
            self.law_keys[k] = tuple(cols)
            for key, v in cols.items():
                self._cols[f'{a}_lab_{key}'] = _finite(v, f'{a} law column {key}')
        for k in range(2):                          # y_rate_all needs both axes
            if self.rates[k] is None:
                tau = getattr(getattr(scenario.controllers[k], 'parameters', None), 'derivative_filter_s', None)
                Ts = next(iter(self.contexts.values())).Ts if self.contexts else .01
                self.rates[k] = RateEstimator(Ts, .02 if tau is None else tau)

    # ---- tick
    def command(self, k, target_k, measured_k, t):
        if k not in self.laws:
            return super().command(k, target_k, measured_k, t)
        if not self._lab_ticked:
            self._lab_tick(t, visible=True)
        return self._r[k]

    def output(self, k):
        if k not in self._stepped:
            raise RuntimeError(f'Controller Lab: {AXES[k]} output requested before the law ran this tick')
        return self._u[k]

    def _signals(self, k, t, visible, r, r_dot, r_ddot, freeze, y_all, rate_all, tick):
        sc = self.scenario; ctx = self.contexts[k]
        imu = getattr(sc, 'imu_sample', None)
        cur = getattr(sc, 'current_samples', None)
        i_meas = None if (ctx.model is not None and ctx.model.form == 'B') or not cur else float(cur[k].measured_value)
        att = tick.get('attitude') if isinstance(tick, dict) else None
        truth = self._truth(t, tick) if ctx.diagnostic else None
        return Signals(t=float(t), k=k, axis=AXES[k], r=float(r), r_dot=float(r_dot), r_ddot=float(r_ddot), y=float(y_all[k]),
                       y_rate=float(rate_all[k]), y_all=tuple(y_all), y_rate_all=tuple(rate_all), i_meas=i_meas,
                       gyro=None if imu is None else tuple(float(x) for x in getattr(imu, 'measured_gyro', ())) or None,
                       specific_force=None if imu is None else tuple(float(x) for x in getattr(imu, 'measured_specific_force', ())) or None,
                       attitude_hat=None if att is None else tuple(float(x) for x in att), freeze_integral=bool(freeze),
                       visible=bool(visible), model=ctx.model, truth=truth)

    def _truth(self, t, tick):
        """DIAGNOSTIC_FAMILIES only."""
        sc = self.scenario
        if not isinstance(tick, dict) or tick.get('state') is None:
            raise RuntimeError('Controller Lab: a diagnostic law needs scenario._advanced_tick (drivetrain control tick)')
        state = np.array(tick['state'], float); rhs = np.array(tick['rhs'], float)
        ratios = np.array([float(ax.gearbox.ratio) for ax in sc.axes])
        q, qd, i = state[[14, 17]]/ratios, state[[13, 16]]/ratios, state[[12, 15]].copy()
        base = sc.base_motion(state, rhs) if hasattr(sc, 'base_motion') else None
        wind = None
        if base is not None and hasattr(sc, 'wind_load'):
            kin = sc.mechanism.kinematics(q, qd, base)
            wind = np.array(sc.wind_load(t, state, kin)[0], float)
        return Truth(t=float(t), q=q, qd=qd, i=i, attitude=tuple(float(x) for x in state[3:6]), state=state, rhs=rhs, base=base,
                     wind_torque=wind)

    def _lab_tick(self, t, visible):
        sc = self.scenario
        tick = getattr(sc, '_advanced_tick', None)
        y_all = tuple(float(sc.encoder_samples[j].measured_value) for j in range(2))
        rate_all = tuple(self.rates[j].update(y_all[j]) for j in range(2))
        for k, law in self.laws.items():
            a = AXES[k]; f = self.filters[k]
            if visible:
                r = CommandHooks.command(self, k, sc.target[k], sc.encoder_samples[k].measured_value, t)
                freeze = self._cols[f'{a}_integrator_frozen'] == 1.0
                if not f.started:
                    f.reset(r)
                r_dot, r_ddot = f.update(r)
            else:
                r = self._r.get(k, y_all[k]); freeze = False
                r_dot, r_ddot = f.hold()
            self._r[k] = r
            sig = self._signals(k, t, visible, r, r_dot, r_ddot, freeze, y_all, rate_all, tick)
            if not self._started:
                law.reset(sig)
            if visible:
                self._u[k] = _finite(law.step(sig), f'{a} law output')
                self._stepped.add(k)
            else:
                law.hold(sig)
            self._cols[f'{a}_lab_u'] = self._u.get(k, 0.0) if visible else 0.0
            self._cols[f'{a}_lab_r_dot'] = _finite(r_dot, f'{a} r_dot')
            self._cols[f'{a}_lab_r_ddot'] = _finite(r_ddot, f'{a} r_ddot')
            self._cols[f'{a}_lab_y_rate'] = _finite(rate_all[k], f'{a} y_rate')
            self._cols[f'{a}_lab_freeze_integral'] = 1.0 if freeze else 0.0
            self._cols[f'{a}_lab_valid'] = 1.0 if visible else 0.0
            cols = law.columns() or {}
            if tuple(cols) != self.law_keys[k]:
                raise RuntimeError(f'Controller Lab: {a} law columns changed from {self.law_keys[k]} to {tuple(cols)}')
            for key, v in cols.items():
                self._cols[f'{a}_lab_{key}'] = _finite(v, f'{a} law column {key}')
        self._started = True
        self._lab_ticked = True

    def after_tick(self, t, scenario):
        super().after_tick(t, scenario)
        if self.laws and not self._lab_ticked:
            self._lab_tick(t, visible=False)
        self._lab_ticked = False
        self._stepped = set()

    # ---- labels and metadata
    def labels(self):
        out = super().labels()
        for k, law in self.laws.items():
            a = AXES[k]
            out[f'{a}_controller_lab'] = jsonable(dict(law.inputs_record(), reference=self.contexts[k].reference))
            if self.contexts[k].diagnostic:
                out[f'{a}_controller_lab_warning'] = DIAGNOSTIC_LABEL
        return out

    def lab_metadata(self):
        """metadata['advanced']['controller_lab'] (outside the identity): per LAB axis records, model, units, columns."""
        axes = {}
        for k, law in self.laws.items():
            a = AXES[k]; ctx = self.contexts[k]; fam = FAMILIES[ctx.axis_spec.law.family]
            axes[a] = dict(family=ctx.axis_spec.law.family, status=fam.status, reason=fam.reason, diagnostic=ctx.diagnostic,
                           warning=DIAGNOSTIC_LABEL if ctx.diagnostic else None, level=ctx.level, Ts_s=ctx.Ts,
                           output_unit=(ctx.model.output_unit if ctx.model is not None else 'V'),
                           inputs_record=law.inputs_record(), outputs_record=law.outputs_record(), reference=ctx.reference,
                           model=None if ctx.model is None else ctx.model.summary(),
                           columns=[f'{a}_lab_{key}' for key in ('u', 'r_dot', 'r_ddot', 'y_rate', 'freeze_integral', 'valid')+self.law_keys[k]])
        return jsonable(dict(label=LAB_LABEL, signal_contract=SIGNAL_CONTRACT, axes=axes,
                             column_meaning={'{a}_lab_u': 'law output (V; N m motor shaft at LEVEL B)',
                                             '{a}_lab_valid': '1 = law stepped this tick; 0 = hold (satellite not visible, plant u = 0)',
                                             '{a}_lab_freeze_integral': 'stop-aware freeze signal given to the law (0/1)'}))

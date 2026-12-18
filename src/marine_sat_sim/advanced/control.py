"""ADVANCED ENGINEERING MODE — per-axis command shaping, stop-aware anti-windup and linear PID design.

Hook contract (p2/CONTRACT.md): ``make_command_hooks(az_spec, el_spec, scenario, dt)`` returns an object with
``command(k, target_k, measured_k, t) -> commanded joint angle``, ``after_tick(t, scenario)``, ``columns(t)`` and a
pass-through ``attitude`` is NOT provided (attitude belongs to advanced/estimator.py).  The existing PID objects in
``scenario.controllers`` (control/pid.py, protected, not edited) stay installed; per-axis gains are installed by M with
``controller_factory``.

Kinds
-----
HISTORICAL_PID     identity command, no integrator intervention -> bit-exact historical control law.  Telemetry
                   columns (travel margins) are read-only.
TRAVEL_AWARE_PID   (a) az_unwrap = TRAVEL_AWARE: the commanded angle is chosen among target + 2*pi*n as the
                       equivalent inside the usable travel [lo + b, hi - b] (b = keep-out band) closest to the
                       measured joint angle, with switching hysteresis h between equivalents (only matters for travel
                       wider than 2*pi - 2b, e.g. cable wrap); the selected equivalent is CLIPPED to the usable travel,
                       so the command never lies outside it.  If no equivalent lies inside the usable travel the axis is
                       flagged KINEMATICALLY UNREACHABLE and the nearest usable limit-margin angle (on the side of the
                       measured joint) is commanded instead of driving into the stop; the flag clears only when an
                       equivalent is at least h inside the usable travel (hysteresis), and the side is frozen during
                       the episode.  Only AZ with az_unwrap = TRAVEL_AWARE is shaped this way.  Other axes (EL, or AZ
                       with unwrap OFF) keep the command unchanged; their unreachable flag is report-only
                       (target outside the mechanical travel) and the stop is handled by (b).
                       Note: with the AZ clamp active the command never lies beyond the keep-out edge, so (b) cannot
                       trigger on AZ (the clamp already prevents windup into a stop); (b) protects EL and unshaped AZ.
                   (b) stop_aware_anti_windup: when the measured joint is within the keep-out band b of a stop and the
                       error (command - measured; PID uses angular=False) pushes further into that stop, the
                       integrator of that axis is frozen for this tick.  Implementation (exact, no re-implementation
                       of control/pid.py): command() installs ``parameters.model_copy(update={'ki': 0})`` on the
                       existing PID just before M calls ``pid.update`` -> candidate = integral (frozen) and the output
                       uses the frozen integral; after_tick() restores the original parameters object.
                   (c) columns (NUMERIC ONLY, finite; text in labels()): az/el_travel_margin_rad (instantaneous distance of the MEASURED joint to the nearest
                       stop; no time forecast), az/el_kinematic_unreachable 0/1, az/el_integrator_frozen 0/1, commanded angle,
                       az/el_command_valid 0/1 (0 = sentinel 0.0 / held: command() did not run, e.g. satellite not visible).
LAB                Controller Lab law (advanced/controllers, DESIGN §1): AxisControlSpec.law = LawSpec(family, params, reference).
                   Travel shaping (a) as TRAVEL_AWARE_PID; the stop-aware rule (b) is computed but NOT applied as a parameter swap:
                   the law receives it as Signals.freeze_integral. Columns (c) unchanged plus the {axis}_lab_* columns.
                   Refused together with gains/design (the law designs itself). make_command_hooks returns LabHooks
                   (controllers/base.py), which replaces scenario.controllers[k] by a LabAxisController. The spec dump drops
                   `law` when it is None (stored specs and identities of the other kinds stay byte-identical).

design_axis(...) : linear single-axis PID design on the 5-state loop as implemented (port of
drive_design/sizing.controller_design for ONE axis, reusing sizing.closed_loop_poles), with the reflected rotor
inertia J_rotor*N^2 (+ verified gear input inertia * N^2) INCLUDED in J_eff.  AZ and EL are designed independently.

CONSTANTS
---------
| name                       | value          | tag                                                              |
| DEFAULT_KEEP_OUT_RAD       | radians(2.0)   | ASSUMED keep-out band near a travel stop (user-overridable)       |
| DEFAULT_HYSTERESIS_RAD     | radians(1.0)   | ASSUMED hysteresis for branch switching / unreachable-flag exit   |
| 2*pi                       | -              | exact (AZ periodicity)                                           |
| design targets             | sizing.STIFFNESS_TARGET_NM_RAD 600, DAMPING_RATIO 0.7, MIN_ACHIEVED_ZETA 0.5, STIFFNESS_FLOOR_NM_RAD 100 | ASSUMED (imported from drive_design/sizing, same labels) |
| STIFFNESS_REDUCTION        | 0.7            | ASSUMED iteration factor (same as sizing.controller_design)      |
| INTEGRATOR_DECADE          | 10             | ASSUMED: integrator corner a decade below omega_n (same as sizing) |
"""
from __future__ import annotations

import math
from typing import Literal, Optional

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_serializer, model_validator

from marine_sat_sim.drive_design.sizing import (STIFFNESS_TARGET_NM_RAD, DAMPING_RATIO, MIN_ACHIEVED_ZETA,
                                                STIFFNESS_FLOOR_NM_RAD, closed_loop_poles, _pole_summary)
from .controllers.spec import LawSpec

MODEL_MODE = 'ADVANCED ENGINEERING MODE'
TWO_PI = 2*math.pi
DEFAULT_KEEP_OUT_RAD = math.radians(2.0)
DEFAULT_HYSTERESIS_RAD = math.radians(1.0)
STIFFNESS_REDUCTION = 0.7
INTEGRATOR_DECADE = 10.0
AXES = ('az', 'el')
UNREACHABLE_LABEL = 'KINEMATICALLY UNREACHABLE'
KEEP_OUT_LABEL = 'ASSUMED keep-out band near travel stops'
SHAPED_KINDS = ('TRAVEL_AWARE_PID', 'LAB')          # travel shaping (a) and the stop-aware rule (b) apply


class PIDGains(BaseModel):
    model_config = ConfigDict(extra='forbid', frozen=True, allow_inf_nan=False)
    kp: float = Field(ge=0)
    ki: float = Field(ge=0)
    kd: float = Field(ge=0)
    lower: float
    upper: float

    @model_validator(mode='after')
    def _ordered(self):
        if self.lower >= self.upper:
            raise ValueError('lower must be < upper')
        return self


class DesignTargets(BaseModel):
    """ASSUMED design targets (defaults = drive_design/sizing constants)."""
    model_config = ConfigDict(extra='forbid', frozen=True, allow_inf_nan=False)
    stiffness_Nm_rad: float = Field(default=STIFFNESS_TARGET_NM_RAD, gt=0)
    zeta: float = Field(default=DAMPING_RATIO, gt=0)
    min_zeta: float = Field(default=MIN_ACHIEVED_ZETA, ge=0)
    stiffness_floor_Nm_rad: float = Field(default=STIFFNESS_FLOOR_NM_RAD, gt=0)


class AxisControlSpec(BaseModel):
    """Per-axis controller selection (default = HISTORICAL_PID, bit-exact)."""
    model_config = ConfigDict(extra='forbid', frozen=True, allow_inf_nan=False)
    kind: Literal['HISTORICAL_PID', 'TRAVEL_AWARE_PID', 'LAB'] = 'HISTORICAL_PID'
    gains: Optional[PIDGains] = None                  # explicit gains (USER), or
    design: Optional[DesignTargets] = None            # a design request resolved by M through design_axis()
    az_unwrap: Literal['OFF', 'TRAVEL_AWARE'] = 'OFF'
    stop_aware_anti_windup: bool = False
    keep_out_rad: float = Field(default=DEFAULT_KEEP_OUT_RAD, ge=0)     # ASSUMED
    hysteresis_rad: float = Field(default=DEFAULT_HYSTERESIS_RAD, ge=0) # ASSUMED
    law: Optional[LawSpec] = None                     # kind LAB only (Controller Lab); dropped from dumps when None

    @model_validator(mode='after')
    def _consistent(self):
        if self.gains is not None and self.design is not None:
            raise ValueError('give either gains or a design request, not both')
        if self.kind == 'HISTORICAL_PID' and (self.az_unwrap != 'OFF' or self.stop_aware_anti_windup):
            raise ValueError('HISTORICAL_PID is the unmodified control law: az_unwrap OFF and no anti-windup')
        if self.kind == 'LAB':
            if self.law is None:
                raise ValueError('kind LAB needs a law (advanced/controllers FAMILIES)')
            if self.gains is not None or self.design is not None:
                raise ValueError('kind LAB is refused together with gains or a design request: the law designs itself from its params')
        elif self.law is not None:
            raise ValueError('a Controller Lab law needs kind LAB')
        return self

    @model_serializer(mode='wrap')
    def _drop_unset_law(self, handler):
        """A spec without a law dumps byte-identically to the pre-Lab schema (stored projects, manifest ids, fingerprints)."""
        data = handler(self)
        if data.get('law') is None:
            data.pop('law', None)
        return data

    @classmethod
    def travel_aware(cls, **kw):
        """Convenience: TRAVEL_AWARE_PID with unwrap + stop-aware anti-windup on."""
        return cls(**dict(dict(kind='TRAVEL_AWARE_PID', az_unwrap='TRAVEL_AWARE', stop_aware_anti_windup=True), **kw))

    def label(self) -> str:
        if self.kind == 'HISTORICAL_PID':
            return 'HISTORICAL_PID (control/pid.py, unmodified)'
        if self.kind == 'LAB':
            from .controllers import DIAGNOSTIC_LABEL, is_diagnostic
            warn = f' — {DIAGNOSTIC_LABEL}' if is_diagnostic(self.law.family) else ''
            return (f'LAB {self.law.family} (CONTROLLER LAB; unwrap {self.az_unwrap}, stop-aware freeze signal {self.stop_aware_anti_windup}, '
                    f'{KEEP_OUT_LABEL} {math.degrees(self.keep_out_rad):g} deg, ASSUMED hysteresis {math.degrees(self.hysteresis_rad):g} deg){warn}')
        return (f'TRAVEL_AWARE_PID (unwrap {self.az_unwrap}, stop-aware anti-windup {self.stop_aware_anti_windup}, '
                f'{KEEP_OUT_LABEL} {math.degrees(self.keep_out_rad):g} deg, ASSUMED hysteresis {math.degrees(self.hysteresis_rad):g} deg)')

    def provenance(self) -> dict:
        out = dict(kind=('USER SELECTION', self.label()))
        if self.kind in SHAPED_KINDS:
            out['keep_out_rad'] = ('ASSUMED', KEEP_OUT_LABEL)
            out['hysteresis_rad'] = ('ASSUMED', 'hysteresis for equivalent switching and unreachable-flag exit')
        if self.gains is not None:
            out['gains'] = ('USER OVERRIDE', self.gains.model_dump())
        if self.design is not None:
            out['design'] = ('ASSUMED', 'design targets ' + str(self.design.model_dump()))
        if self.law is not None:
            out['law'] = ('USER SELECTION', self.law.model_dump(mode='json'))
        return out


# ---------------------------------------------------------------- travel-aware command selection (pure)
class TravelAwareCommand:
    """Stateful per-axis command selector.  `periodic` = True for AZ with unwrap (equivalents target + 2*pi*n)."""

    def __init__(self, lower: float, upper: float, keep_out: float, hysteresis: float, periodic: bool):
        if not lower < upper:
            raise ValueError('travel lower must be < upper')
        self.lower, self.upper = float(lower), float(upper)
        self.keep_out, self.hyst, self.periodic = float(keep_out), float(hysteresis), periodic
        if self.upper-self.lower <= 2*self.keep_out:
            raise ValueError('keep-out band leaves no usable travel')
        self.lo_use, self.hi_use = self.lower+self.keep_out, self.upper-self.keep_out
        self.branch = None              # selected 2*pi multiple (periodic) of the previous tick
        self.unreachable = False
        self.side = None                # frozen limit-margin side during an unreachable episode

    def candidates(self, target):
        if not self.periodic:
            return {0: float(target)}
        n0 = math.floor((self.lower-target)/TWO_PI)
        n1 = math.ceil((self.upper-target)/TWO_PI)
        return {n: float(target+n*TWO_PI) for n in range(n0, n1+1)}

    def __call__(self, target: float, measured: float) -> float:
        cands = self.candidates(target)
        inside = {n: c for n, c in cands.items() if self.lo_use <= c <= self.hi_use}
        deep = {n: c for n, c in inside.items() if self.lo_use+self.hyst <= c <= self.hi_use-self.hyst}
        if self.unreachable and deep:
            self.unreachable, self.side = False, None
        elif not self.unreachable and not inside:
            self.unreachable = True
            self.side = self.hi_use if abs(measured-self.hi_use) <= abs(measured-self.lo_use) else self.lo_use
        if self.unreachable:
            self.branch = None
            return self.side
        # reachable (possibly still inside the hysteresis band right after an episode: clip keeps the command usable)
        pool = inside if inside else cands
        best = min(pool, key=lambda n: abs(pool[n]-measured))
        if self.branch in pool and abs(pool[self.branch]-measured) <= abs(pool[best]-measured)+self.hyst:
            best = self.branch
        self.branch = best
        return float(min(max(pool[best], self.lo_use), self.hi_use))

    def margin(self, measured: float) -> float:
        """Instantaneous distance of the joint to the nearest stop (negative = beyond a stop)."""
        return float(min(measured-self.lower, self.upper-measured))


def should_freeze_integrator(measured: float, command: float, lower: float, upper: float, keep_out: float) -> bool:
    """Joint within the keep-out band of a stop AND error (command - measured) pushing further into that stop."""
    error = command-measured
    return bool((measured >= upper-keep_out and error > 0) or (measured <= lower+keep_out and error < 0))


# ---------------------------------------------------------------- hooks
def axis_travel(scenario, k):
    p = scenario.axes[k].parameters
    return float(p.minimum_rad), float(p.maximum_rad)


class CommandHooks:
    """Per-axis command / after_tick / columns hooks for M's advanced control tick."""

    def __init__(self, az_spec: AxisControlSpec, el_spec: AxisControlSpec, scenario, dt: float):
        self.specs = (az_spec, el_spec)
        self.label = f'AZ: {az_spec.label()}; EL: {el_spec.label()}'    # read by drivetrain._label (controller_label column)
        self.scenario, self.dt = scenario, float(dt)
        self.travel = tuple(axis_travel(scenario, k) for k in range(2))
        self.selectors = []
        for k, spec in enumerate(self.specs):
            lo, hi = self.travel[k]
            if spec.kind in SHAPED_KINDS and k == 0 and spec.az_unwrap == 'TRAVEL_AWARE':
                self.selectors.append(TravelAwareCommand(lo, hi, spec.keep_out_rad, spec.hysteresis_rad, periodic=True))
            else:
                self.selectors.append(None)     # command unchanged; unreachable flag is report-only
        self._pending = {}             # k -> original PID parameters while frozen for one tick
        self._ticked = set()
        self._cols = {}
        for k, a in enumerate(AXES):        # finite sentinels; *_command_valid = 0.0 until command() ran this tick
            self._cols.update({f'{a}_travel_margin_rad': 0.0, f'{a}_kinematic_unreachable': 0.0,
                               f'{a}_integrator_frozen': 0.0, f'{a}_commanded_joint_rad': 0.0, f'{a}_command_valid': 0.0})

    def command(self, k, target_k, measured_k, t):
        self._restore(k)
        spec, sel = self.specs[k], self.selectors[k]
        a = AXES[k]; lo, hi = self.travel[k]
        cmd = target_k if sel is None else sel(float(target_k), float(measured_k))
        frozen = False
        if spec.kind in SHAPED_KINDS and spec.stop_aware_anti_windup and \
                should_freeze_integrator(float(measured_k), float(cmd), lo, hi, spec.keep_out_rad):
            if spec.kind == 'TRAVEL_AWARE_PID':      # LAB: the law receives the rule as Signals.freeze_integral, no swap
                pid = self.scenario.controllers[k]
                self._pending[k] = pid.parameters
                pid.parameters = pid.parameters.model_copy(update={'ki': 0.0})
            frozen = True
        self._cols[f'{a}_travel_margin_rad'] = float(min(measured_k-lo, hi-measured_k))
        self._cols[f'{a}_kinematic_unreachable'] = 1.0 if (sel.unreachable if sel is not None else not (lo <= target_k <= hi)) else 0.0
        self._cols[f'{a}_integrator_frozen'] = 1.0 if frozen else 0.0
        self._cols[f'{a}_commanded_joint_rad'] = float(cmd)
        self._cols[f'{a}_command_valid'] = 1.0
        self._ticked.add(k)
        return cmd

    def _restore(self, k):
        if k in self._pending:
            self.scenario.controllers[k].parameters = self._pending.pop(k)

    def after_tick(self, t, scenario):
        for k in list(self._pending):
            self._restore(k)
        for k, a in enumerate(AXES):        # satellite not visible -> PID not updated -> command() not called
            if k not in self._ticked:
                self._cols[f'{a}_command_valid'] = 0.0
                self._cols[f'{a}_integrator_frozen'] = 0.0
        self._ticked = set()

    def columns(self, t):
        """NUMERIC ONLY, always finite floats (0/1 flags; *_command_valid = 0.0 means the other per-axis values are
        sentinels/held because command() did not run on the last control tick, e.g. satellite not visible)."""
        return {k: float(v) for k, v in self._cols.items()}

    def labels(self):
        """Text labels for run METADATA (not telemetry rows)."""
        return dict(az_controller_kind=self.specs[0].label(), el_controller_kind=self.specs[1].label(), model_mode=MODEL_MODE,
                    kinematic_unreachable_flag_meaning=f'1.0 = {UNREACHABLE_LABEL}: no equivalent of the target inside the usable travel '
                                                       '(AZ travel-aware: nearest limit-margin angle commanded; other axes: report only)',
                    az_controller_provenance=self.specs[0].provenance(), el_controller_provenance=self.specs[1].provenance())


def make_command_hooks(az_spec, el_spec, scenario, dt, resolved=None) -> CommandHooks:
    """CONTRACT entry point (specs may be AxisControlSpec or dicts). An axis of kind LAB -> controllers.base.LabHooks (laws
    designed now, scenario.controllers[k] replaced); `resolved` (mode.ResolvedAdvanced) gives the per-axis fidelity level."""
    az_spec = az_spec if isinstance(az_spec, AxisControlSpec) else AxisControlSpec.model_validate(az_spec or {})
    el_spec = el_spec if isinstance(el_spec, AxisControlSpec) else AxisControlSpec.model_validate(el_spec or {})
    if 'LAB' in (az_spec.kind, el_spec.kind):
        from .controllers.base import LabHooks
        return LabHooks(az_spec, el_spec, scenario, dt, resolved=resolved)
    return CommandHooks(az_spec, el_spec, scenario, dt)


def controller_factory(axis_spec: AxisControlSpec, existing_pid, gains: Optional[dict] = None):
    """Controller M installs for one axis.  Returns `existing_pid` unchanged when no gains are given (historical);
    otherwise a NEW control/pid.PID with the existing parameters updated by the gains (explicit `axis_spec.gains`
    or the `gains` dict returned by design_axis for a design request).  angular stays as in the existing
    parameters (False): the travel-aware unwrap supplies an in-travel command, so the plain error is correct and
    stays correct for travel wider than 2*pi.  Anti-windup is applied by CommandHooks on whatever PID is installed."""
    from marine_sat_sim.control.pid import PID
    g = axis_spec.gains.model_dump() if axis_spec.gains is not None else gains
    if g is None:
        return existing_pid
    keep = {k: g[k] for k in ('kp', 'ki', 'kd', 'lower', 'upper')}
    return PID(existing_pid.parameters.model_copy(update=keep))


# ---------------------------------------------------------------- linear design (one axis)
def effective_inertia(J_load: float, J_rotor: float, ratio: float, J_gear_in: float = 0.0) -> float:
    """J_eff = J_load + (J_rotor + J_gear_in) * N^2  (reflected rotor and gear-input inertia INCLUDED)."""
    return float(J_load+(J_rotor+J_gear_in)*ratio*ratio)


def design_axis(J_load: float, J_rotor: float, K: float, R: float, L: float, ratio: float, V_bus: float,
                sample_time_s: float = 0.01, derivative_filter_s: float = 0.02, targets: Optional[DesignTargets] = None,
                J_gear_in: float = 0.0, axis: str = '') -> dict:
    """Single-axis port of drive_design/sizing.controller_design:
        tpv = K N / R,  b_emf = (K N)^2 / R,  J = J_load + (J_rotor + J_gear_in) N^2
        kp = S / tpv,   kd = max(0, 2 zeta sqrt(S J) - b_emf) / tpv,   ki = kp omega_n / 10,  omega_n = sqrt(S/J)
    then the eigenvalues of the 5-state loop x = [theta, omega, i, x_I, x_D] (sizing.closed_loop_poles: derivative
    filter, electrical lag L, back-EMF, rigid joint; 100 Hz sampling and limiters NOT modelled).  If the least-damped
    pair has zeta < min_zeta: S <- 0.7 S (floor) and repeat.  Gains in V/rad at the motor terminals; limits +-V_bus."""
    t = targets or DesignTargets()
    J = effective_inertia(J_load, J_rotor, ratio, J_gear_in)
    KN = K*ratio; tpv = KN/R; b_emf = KN*KN/R
    S = float(t.stiffness_Nm_rad); iterations = []
    while True:
        kp = S/tpv
        kd = max(0.0, 2*t.zeta*math.sqrt(S*J)-b_emf)/tpv
        wn = math.sqrt(S/J)
        ki = kp*wn/INTEGRATOR_DECADE
        poles = closed_loop_poles(kp, ki, kd, K, ratio, R, L, J, derivative_filter_s)
        zeta, wn_cl, tau_i, plist = _pole_summary(poles)
        iterations.append(dict(stiffness_Nm_rad=S, kp=kp, ki=ki, kd=kd, achieved_zeta=zeta))
        if zeta >= t.min_zeta or S <= t.stiffness_floor_Nm_rad+1e-9:
            break
        S = max(t.stiffness_floor_Nm_rad, STIFFNESS_REDUCTION*S)
    stable = bool(np.all(np.real(poles) < 0))
    return dict(axis=axis, kp=kp, ki=ki, kd=kd, lower=-float(V_bus), upper=float(V_bus),
                sample_time_s=sample_time_s, derivative_filter_s=derivative_filter_s,
                effective_inertia_kg_m2=J,
                effective_inertia_terms=dict(J_load=J_load, J_rotor=J_rotor, J_gear_in=J_gear_in, ratio=ratio,
                                             reflected=(J_rotor+J_gear_in)*ratio*ratio,
                                             formula='J_load + (J_rotor + J_gear_in)*N^2'),
                torque_per_volt_Nm_V=tpv, back_emf_damping_Nm_s_rad=b_emf, stiffness_Nm_rad=S,
                poles=plist, poles_complex=[complex(p) for p in poles], stable=stable,
                achieved_zeta=zeta, achieved_wn_rad_s=wn_cl, integrator_tau_s=tau_i, iterations=iterations,
                labels=dict(targets=('ASSUMED', t.model_dump()), gains='DERIVED (linear design, formulas above)',
                            poles='DERIVED (eig of 5-state continuous loop; sampling and limiters not modelled)',
                            effective_inertia='DERIVED J_load + (J_rotor + J_gear_in)*N^2'),
                status=('stable' if stable else 'UNSTABLE')+f'; achieved zeta {zeta:.3f} (target min {t.min_zeta:g}); verified by simulation only')

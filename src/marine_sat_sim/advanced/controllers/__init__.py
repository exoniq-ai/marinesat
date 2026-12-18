"""Controller Lab (ADVANCED ENGINEERING MODE, additive; DESIGN §1-2). Per-axis control laws behind one signal contract.

Registry
  FAMILIES[name] = Family(status, reason, factory)
    status   AVAILABLE | PLANNED | UNAVAILABLE | FUTURE. Rejected and planned families stay registered so the GUI and the record
             show why. A family is AVAILABLE only when its implementation module is installed (U2-U6 flipped to AVAILABLE on 2026-11-12 after
             implementation, tests and two independent controls-review passes); describe() reports the effective state, never AVAILABLE for a missing module.
    factory  'module:function' inside this package, imported lazily (None for a rejected family; a callable is accepted for
             test doubles and extensions). The function is
             factory(spec: LawSpec, ctx: LawContext) -> Law  (controllers/base.py). A planned family whose module is not
             installed yet is refused by LawSpec validation (`installed(name)` False), never silently replaced.
  DIAGNOSTIC_FAMILIES  the only families that receive Signals.truth (full-information bound, DIAGNOSTIC ONLY — NOT DEPLOYABLE).

Modules
  spec.py        LawSpec / ReferenceSpec (AxisControlSpec.law)
  base.py        Signals, Truth, Law protocol, LawContext, LabAxisController, LabHooks, PASSTHROUGH_PID
  model.py       per-axis design model A / A-QS / B, ZOH, actuator map and window (U1)
  reference.py   command filter (r, r_dot, r_ddot) and rate estimator (U1)
  pid_family.py (U2) lq.py (U3) observers.py (U4) nonlinear.py (U5) qp.py, mpc.py (U6)
No import side effects: submodules are imported when a law is designed.
"""
from __future__ import annotations

import importlib
import importlib.util
from typing import NamedTuple

AVAILABLE, PLANNED, UNAVAILABLE, FUTURE = 'AVAILABLE', 'PLANNED', 'UNAVAILABLE', 'FUTURE'
STATUSES = (AVAILABLE, PLANNED, UNAVAILABLE, FUTURE)
# Effective state shown to the user (describe()['state']).
STATE_EXECUTABLE = 'AVAILABLE / EXECUTABLE'
STATE_DIAGNOSTIC = 'DIAGNOSTIC ONLY'
STATE_PLANNED = 'PLANNED / NOT INSTALLED'
STATE_UNAVAILABLE = 'UNAVAILABLE'
STATE_FUTURE = 'FUTURE / NOT IMPLEMENTED'
DIAGNOSTIC_LABEL = 'DIAGNOSTIC ONLY — NOT DEPLOYABLE'
LAB_LABEL = 'CONTROLLER LAB'


class Family(NamedTuple):
    status: str
    reason: str
    factory: object                 # 'module:function' | callable | None


FAMILIES = {
    'PASSTHROUGH_PID': Family(AVAILABLE, 'the installed control/pid.PID driven through the Lab interface (identity reference: '
                                         'bit-identical to TRAVEL_AWARE_PID rows)', 'base:make_passthrough_pid'),
    'PID_IMPROVED': Family(AVAILABLE, 'PID with set-point weight and back-calculation anti-windup on the actuator window (U2)',
                           'pid_family:make_pid_improved'),
    'GS_PID': Family(AVAILABLE, 'gain-scheduled PID on the EL-dependent load inertia (U2)', 'pid_family:make_gs_pid'),
    'FF_PID': Family(AVAILABLE, 'PID plus model feedforward of r_dot, r_ddot and gravity (U2)', 'pid_family:make_ff_pid'),
    'LQR': Family(AVAILABLE, 'discrete LQR on the axis design model with a steady-state Kalman estimator (U3)', 'lq:make_lqr'),
    'LQI': Family(AVAILABLE, 'LQR with integral action and integrator freeze (U3)', 'lq:make_lqi'),
    'DOB': Family(AVAILABLE, 'nominal law plus disturbance observer (U4)', 'observers:make_dob'),
    'ADRC': Family(AVAILABLE, 'linear ADRC with a third-order extended state observer (U4)', 'observers:make_adrc'),
    'COMPUTED_TORQUE': Family(AVAILABLE, "MODEL-BASED — simulator's own mechanism parameters (U5)", 'nonlinear:make_computed_torque'),
    'SMC': Family(AVAILABLE, 'sliding-mode control with a boundary layer (U5)', 'nonlinear:make_smc'),
    'SUPER_TWISTING': Family(AVAILABLE, 'super-twisting sliding mode, Levels B and A-QS only (U5)', 'nonlinear:make_super_twisting'),
    'IDEAL_UPPER_BOUND': Family(AVAILABLE, f'computed torque on plant truth: {DIAGNOSTIC_LABEL} (U5)', 'nonlinear:make_ideal_upper_bound'),
    'MPC': Family(AVAILABLE, 'linear constrained MPC per axis, own ADMM QP solver (U6)', 'mpc:make_mpc'),
    'H_INFINITY': Family(UNAVAILABLE, 'no synthesis library (no python-control or slycot) and no weighting or uncertainty data; '
                                      'Ms/Mt peaks are reported as analysis for the linear laws', None),
    'TUBE_MPC': Family(FUTURE, 'no sourced bound for the disturbance set W; an assumed W would carry no guarantee', None),
    'ADAPTIVE': Family(FUTURE, 'no parameter-uncertainty data; convergence under saturation and friction cannot be shown by a test', None),
}
DIAGNOSTIC_FAMILIES = frozenset({'IDEAL_UPPER_BOUND'})


def installed(name) -> bool:
    """True when the family is registered with a factory whose module exists (not imported here)."""
    fac = FAMILIES[name].factory if name in FAMILIES else None
    if fac is None:
        return False
    if callable(fac):
        return True
    return importlib.util.find_spec(f'{__name__}.{fac.split(":")[0]}') is not None


def check_family(name):
    """Raise ValueError unless `name` is a registered, AVAILABLE and installed family."""
    if name not in FAMILIES:
        raise ValueError(f'unknown controller family {name!r}; registered: {sorted(FAMILIES)}')
    fam = FAMILIES[name]
    if fam.status == PLANNED:
        raise ValueError(f'controller family {name} is {STATE_PLANNED}: {fam.reason}')
    if fam.status != AVAILABLE:
        raise ValueError(f'controller family {name} is {fam.status}: {fam.reason}')
    if not installed(name):
        raise ValueError(f'controller family {name}: implementation {fam.factory} is not installed')
    return fam


def factory(name):
    """The family's factory(spec, ctx) -> Law (module imported now)."""
    fam = check_family(name)
    if callable(fam.factory):
        return fam.factory
    module, _, func = fam.factory.partition(':')
    return getattr(importlib.import_module(f'{__name__}.{module}'), func)


def is_diagnostic(name) -> bool:
    return name in DIAGNOSTIC_FAMILIES


def state(name) -> str:
    """Effective, user-facing state: executable only when AVAILABLE and the module is installed."""
    fam = FAMILIES[name]
    if fam.status == AVAILABLE and installed(name):
        return STATE_DIAGNOSTIC if is_diagnostic(name) else STATE_EXECUTABLE
    if fam.status in (AVAILABLE, PLANNED):
        return STATE_PLANNED
    return STATE_UNAVAILABLE if fam.status == UNAVAILABLE else STATE_FUTURE


def executable(name) -> bool:
    return name in FAMILIES and FAMILIES[name].status == AVAILABLE and installed(name)


def describe():
    """Registry rows for display: name, status, state, reason, installed, executable, diagnostic."""
    return [dict(name=n, status=f.status, state=state(n), reason=f.reason, installed=installed(n), executable=executable(n),
                 diagnostic=is_diagnostic(n)) for n, f in FAMILIES.items()]

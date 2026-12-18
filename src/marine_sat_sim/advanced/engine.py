"""ADVANCED ENGINEERING MODE — sub-stepped engine (non-core).

SubsteppedEngine(dt, duration, n): identical tick / sample_and_control / observe / project cadence as the core
core/simulation_engine.SimulationEngine; the RK4 step of length dt is split into n sub-steps of h = dt/n
(ETD/QS axes are re-anchored at each sub-step through the scenario's AdvancedRuntime). n = 1 reproduces the core
SimulationEngine bit-exactly (tests T3). The core RK4 (core/solver.rk4) is used unchanged.

CONSTANTS: none (n is a resolved numerics setting).
"""
from __future__ import annotations
import numpy as np
from marine_sat_sim.core.solver import rk4
from marine_sat_sim.core.scheduler import ticks_for


class SubsteppedEngine:
    def __init__(self, dt_s, duration_s, substeps=1, runtime=None):
        if int(substeps) != substeps or substeps < 1:
            raise ValueError('substeps must be a positive integer')
        self.steps = ticks_for(duration_s, dt_s); self.dt_s = dt_s; self.duration_s = duration_s
        self.n = int(substeps); self.runtime = runtime

    def run(self, system):
        runtime = self.runtime if self.runtime is not None else getattr(system, '_advanced_runtime', None)
        state = system.initial_state.copy(); rows = []; h = self.dt_s/self.n
        for tick in range(self.steps+1):
            t = tick*self.dt_s
            system.sample_and_control(tick, t, state)
            row = system.observe(t, state)
            if not all(np.isfinite(v) for v in row.values() if isinstance(v, (float, int, np.number))):
                raise FloatingPointError('Nonfinite observable')
            rows.append(row)
            if tick == self.steps:
                break
            if self.n == 1:
                state = system.project(rk4(system.derivatives, t, state, self.dt_s))
                continue
            for k in range(self.n):
                if runtime is not None:
                    runtime.begin_step(t+k*h, state, h)
                state = rk4(system.derivatives, t+k*h, state, h)
                if runtime is not None and k < self.n-1:
                    state = runtime.finish(state, h)
            state = system.project(state)
        return rows


def engine_for(resolved, dt_s, duration_s, runtime=None):
    """Core SimulationEngine when one step per dt suffices, else SubsteppedEngine."""
    if resolved.engine == 'core' or resolved.substeps == 1:
        from marine_sat_sim.core.simulation_engine import SimulationEngine
        return SimulationEngine(dt_s, duration_s)
    return SubsteppedEngine(dt_s, duration_s, resolved.substeps, runtime)

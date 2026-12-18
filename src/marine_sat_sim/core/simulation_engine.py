"""Generic fixed-step engine: discrete sample/command, RK4, projection, observation."""
from typing import Protocol
import numpy as np
from .solver import rk4
from .scheduler import ticks_for

class SimulationSystem(Protocol):
    """Domain composition lives in scenarios, not inside the numerical engine."""
    initial_state: np.ndarray
    def sample_and_control(self, tick: int, t: float, state: np.ndarray) -> None: ...
    def derivatives(self, t: float, state: np.ndarray) -> np.ndarray: ...
    def project(self, state: np.ndarray) -> np.ndarray: ...
    def observe(self, t: float, state: np.ndarray) -> dict: ...

class SimulationEngine:
    """Single-use composition; rows include t=0 and final endpoint."""
    def __init__(self, dt_s: float, duration_s: float):
        self.steps = ticks_for(duration_s, dt_s)
        self.dt_s = dt_s
        self.duration_s = duration_s

    def run(self, system: SimulationSystem) -> list[dict]:
        """Commands logged at t apply to [t,t+dt); no hidden recursive stepping."""
        state = system.initial_state.copy()
        rows = []
        for tick in range(self.steps+1):
            t = tick*self.dt_s
            system.sample_and_control(tick,t,state)
            row = system.observe(t,state)
            if not all(np.isfinite(v) for v in row.values() if isinstance(v,(float,int,np.number))):
                raise FloatingPointError('Nonfinite observable')
            rows.append(row)
            if tick != self.steps:
                state = system.project(rk4(system.derivatives,t,state,self.dt_s))
        return rows

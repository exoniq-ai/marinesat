"""Stateless fixed-step integration."""
from collections.abc import Callable
import numpy as np

def rk4(rhs: Callable, t: float, state: np.ndarray, dt: float) -> np.ndarray:
    """Classical fourth-order Runge-Kutta; reject invalid state/derivatives."""
    if not np.isfinite(dt) or dt <= 0 or not np.isfinite(t):
        raise ValueError('Invalid integration time')
    y = np.asarray(state, dtype=float)
    def f(time, x):
        value = np.asarray(rhs(time, x), dtype=float)
        if value.shape != y.shape or not np.all(np.isfinite(value)):
            raise FloatingPointError('Invalid derivative')
        return value
    k1 = f(t, y)
    k2 = f(t+dt/2, y+dt*k1/2)
    k3 = f(t+dt/2, y+dt*k2/2)
    k4 = f(t+dt, y+dt*k3)
    result = y + dt*(k1+2*k2+2*k3+k4)/6
    if not np.all(np.isfinite(result)):
        raise FloatingPointError('Invalid integrated state')
    return result

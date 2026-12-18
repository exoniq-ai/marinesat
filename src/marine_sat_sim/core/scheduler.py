"""Integer ticks prevent accumulated scheduling drift."""
import numpy as np

def ticks_for(period: float, dt: float) -> int:
    """Require a positive integral number of base steps."""
    if not np.isfinite([period, dt]).all() or min(period, dt) <= 0:
        raise ValueError('Periods must be finite and positive')
    count = round(period/dt)
    if count < 1 or not np.isclose(count*dt, period, rtol=1e-10, atol=1e-12):
        raise ValueError('Period must be an integer multiple of dt')
    return count

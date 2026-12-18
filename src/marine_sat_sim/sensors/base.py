"""Truth/measurement records and sampled sensor configuration."""
from dataclasses import dataclass
from pydantic import Field
from marine_sat_sim.core.validation import Parameters

class SensorParameters(Parameters):
    """Noise values are per-sample standard deviations, not spectral densities."""
    sample_rate_hz: float = Field(default=100, gt=0)
    seed: int = Field(default=0, ge=0)

@dataclass(frozen=True)
class Measurement:
    """A timestamped scalar measurement; truth remains distinct."""
    time_s: float
    true_value: float
    measured_value: float
    saturated: bool = False

class SampleClock:
    """Sample/hold timing for standalone sensor use; engine uses integer ticks."""
    def __init__(self, period: float):
        self.period = period
        self.last_time = None

    def due(self, t: float) -> bool:
        """Return whether a new sample is required, reject time reversal."""
        import numpy as np
        if not np.isfinite(t) or (self.last_time is not None and t < self.last_time-1e-12):
            raise ValueError('Invalid sensor time')
        if self.last_time is None or t-self.last_time >= self.period-1e-12:
            self.last_time = t
            return True
        return False

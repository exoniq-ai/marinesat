"""Biased noisy current measurement, independently saturated and sampled."""
import numpy as np
from pydantic import Field
from marine_sat_sim.core.validation import array
from .base import SensorParameters, Measurement, SampleClock

class CurrentSensorParameters(SensorParameters):
    """Symmetric measurement range in amperes."""
    noise_std_A: float = Field(default=0, ge=0)
    bias_A: float = 0
    range_A: float = Field(default=20, gt=0)

class CurrentSensor:
    """Measurement saturation never modifies physical motor current."""
    def __init__(self, parameters: CurrentSensorParameters):
        self.parameters = parameters
        self.rng = np.random.default_rng(parameters.seed)
        self.clock = SampleClock(1/parameters.sample_rate_hz)
        self.measurement = None

    def sample(self, t: float, true_current: float) -> Measurement:
        """Bias/noise followed by measurement-range clipping."""
        array([true_current], (1,))
        if self.clock.due(t):
            p = self.parameters
            raw = true_current+p.bias_A+self.rng.normal(0, p.noise_std_A)
            measured = float(np.clip(raw, -p.range_A, p.range_A))
            self.measurement = Measurement(t, true_current, measured, bool(measured != raw))
        return self.measurement

"""Absolute unwrapped encoder with finite counts/revolution and sample/hold."""
import numpy as np
from pydantic import Field
from marine_sat_sim.core.validation import array
from .base import SensorParameters, Measurement, SampleClock

class EncoderParameters(SensorParameters):
    """Counts include any quadrature multiplication; ties round to even."""
    counts_per_revolution: int = Field(default=65536, gt=0)
    noise_std_rad: float = Field(default=0, ge=0)

class Encoder:
    """Output angle remains unwrapped to represent cable/mechanical travel."""
    def __init__(self, parameters: EncoderParameters):
        self.parameters = parameters
        self.rng = np.random.default_rng(parameters.seed)
        self.clock = SampleClock(1/parameters.sample_rate_hz)
        self.measurement = None

    def sample(self, t: float, true_angle: float) -> Measurement:
        """Noise then quantization; holds prior timestamp/truth between samples."""
        array([true_angle], (1,))
        if self.clock.due(t):
            step = 2*np.pi/self.parameters.counts_per_revolution
            value = true_angle+self.rng.normal(0, self.parameters.noise_std_rad)
            self.measurement = Measurement(t, true_angle, float(np.rint(value/step)*step))
        return self.measurement

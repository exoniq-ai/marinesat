"""Discrete voltage PID, filtered derivative-on-measurement and conditional integration."""
import numpy as np
from pydantic import Field, model_validator
from marine_sat_sim.core.validation import Parameters, array
from marine_sat_sim.math.rotations import wrap_pi

class PIDParameters(Parameters):
    """Gain units follow input radians and output volts."""
    kp: float = Field(ge=0)
    ki: float = Field(ge=0)
    kd: float = Field(ge=0)
    sample_time_s: float = Field(gt=0)
    lower: float
    upper: float
    derivative_filter_s: float = Field(default=0.02, ge=0)
    angular: bool = False

    @model_validator(mode='after')
    def bounds(self):
        """Saturation interval must be ordered."""
        if self.lower >= self.upper:
            raise ValueError('Invalid PID limits')
        return self

class PID:
    """Stateful sampled controller; never modifies plant state."""
    def __init__(self, parameters: PIDParameters):
        self.parameters = parameters
        self.reset()

    def reset(self) -> None:
        """Clear integral, derivative and measurement history."""
        self.integral = 0.0
        self.derivative = 0.0
        self.previous = None

    def update(self, target: float, measured: float) -> float:
        """Calculate saturated actuator command once per configured sample time."""
        array([target, measured], (2,))
        p = self.parameters
        error = wrap_pi(target-measured) if p.angular else target-measured
        difference = 0 if self.previous is None else measured-self.previous
        if p.angular:
            difference = wrap_pi(difference)
        alpha = p.sample_time_s/(p.derivative_filter_s+p.sample_time_s)
        self.derivative += alpha*(difference/p.sample_time_s-self.derivative)
        candidate = self.integral+p.ki*error*p.sample_time_s
        raw = p.kp*error+candidate-p.kd*self.derivative
        if not ((raw > p.upper and error > 0) or (raw < p.lower and error < 0)):
            self.integral = candidate
        self.previous = measured
        return float(np.clip(p.kp*error+self.integral-p.kd*self.derivative, p.lower, p.upper))

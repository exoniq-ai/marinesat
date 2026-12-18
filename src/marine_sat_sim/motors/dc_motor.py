"""SI brushed DC motor: electrical plus mechanical dynamics (Krause et al.)."""
from typing import Protocol
import numpy as np
from pydantic import Field, model_validator
from marine_sat_sim.core.validation import Parameters, array

class DriveLimiter(Protocol):
    """Future current/speed feedback limiter returns applied voltage, never clips state."""
    def voltage(self, command: float, current: float, speed: float) -> float: ...

class MotorParameters(Parameters):
    """SI motor constants must be reciprocal for passive energy conversion."""
    resistance_ohm: float = Field(gt=0)
    inductance_H: float = Field(gt=0)
    kt_Nm_A: float = Field(gt=0)
    ke_V_s_rad: float = Field(gt=0)
    inertia_kg_m2: float = Field(gt=0)
    damping_Nm_s: float = Field(default=0, ge=0)
    voltage_limit_V: float = Field(default=24, gt=0)

    @model_validator(mode='after')
    def reciprocity(self):
        """Kt=Ke in SI for the selected ideal electromagnetic conversion model."""
        if not np.isclose(self.kt_Nm_A, self.ke_V_s_rad, rtol=1e-10):
            raise ValueError('Kt must equal Ke in SI for this model')
        return self

class DCMotor:
    """State [current A, motor speed rad/s, motor angle rad]."""
    def __init__(self, parameters: MotorParameters, limiter: DriveLimiter | None = None):
        self.parameters = parameters
        self.limiter = limiter

    def applied_voltage(self, command: float, state) -> float:
        """Driver voltage saturation; optional current/speed-aware drive policy."""
        array([command], (1,))
        i, w, _ = array(state, (3,))
        value = command if self.limiter is None else self.limiter.voltage(command, i, w)
        array([value], (1,))
        return float(np.clip(value, -self.parameters.voltage_limit_V, self.parameters.voltage_limit_V))

    def derivatives(self, t: float, state, voltage: float, load_torque: float = 0,
                    friction_torque: float = 0, locked_rotor: bool = False) -> np.ndarray:
        """Locked rotor is an explicit ideal constraint; angle/speed derivatives vanish."""
        i, w, _ = array(state, (3,))
        array([load_torque, friction_torque], (2,))
        if locked_rotor and w != 0:
            raise ValueError('Locked rotor initial speed must be zero')
        p = self.parameters
        v = self.applied_voltage(voltage, state)
        di = (v-p.resistance_ohm*i-p.ke_V_s_rad*w)/p.inductance_H
        dw = (p.kt_Nm_A*i-p.damping_Nm_s*w-load_torque-friction_torque)/p.inertia_kg_m2
        return np.array([di, 0 if locked_rotor else dw, 0 if locked_rotor else w])

    def outputs(self, state, command: float) -> dict[str, float]:
        """Shaft electromagnetic power before friction/transmission losses."""
        i, w, theta = array(state, (3,))
        v = self.applied_voltage(command, state)
        torque = self.parameters.kt_Nm_A*i
        return dict(current_A=float(i), voltage_V=v, torque_Nm=float(torque), speed_rad_s=float(w),
                    position_rad=float(theta), electrical_power_W=float(v*i), mechanical_power_W=float(torque*w))

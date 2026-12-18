"""Rigid motor-load axis, one mechanical state, dissipative unilateral stops."""
import numpy as np
from pydantic import Field, model_validator
from marine_sat_sim.core.validation import Parameters, array
from marine_sat_sim.motors.dc_motor import DCMotor
from .gearbox import IdealGearbox

class AxisParameters(Parameters):
    """Load-side parameters; Coulomb term regularized by tanh near zero speed."""
    inertia_kg_m2: float = Field(gt=0)
    damping_Nm_s: float = Field(default=0, ge=0)
    coulomb_Nm: float = Field(default=0, ge=0)
    friction_transition_rad_s: float = Field(default=0.01, gt=0)
    minimum_rad: float
    maximum_rad: float

    @model_validator(mode='after')
    def limits(self):
        """Reject reversed/zero travel."""
        if self.minimum_rad >= self.maximum_rad:
            raise ValueError('Invalid axis travel')
        return self

class DynamicAxis:
    """State [i, omega_motor, theta_motor]; antenna angle is theta_motor/N."""
    def __init__(self, motor: DCMotor, gearbox: IdealGearbox, parameters: AxisParameters):
        if gearbox.efficiency != 1:
            raise ValueError('Coupled axis currently supports lossless gearbox only; loss model deferred')
        self.motor, self.gearbox, self.parameters = motor, gearbox, parameters
        self.inertia = motor.parameters.inertia_kg_m2+gearbox.reflected_inertia(parameters.inertia_kg_m2)

    def derivatives(self, t: float, state, voltage: float, external_torque: float = 0) -> np.ndarray:
        """External torque is signed resisting load-side torque."""
        i, w, theta = array(state, (3,))
        array([external_torque], (1,))
        n, p, m = self.gearbox.ratio, self.parameters, self.motor.parameters
        wl, angle = w/n, theta/n
        friction = p.coulomb_Nm*np.tanh(wl/p.friction_transition_rad_s)
        torque = m.kt_Nm_A*i-m.damping_Nm_s*w-(p.damping_Nm_s*wl+friction+external_torque)/n
        acceleration = torque/self.inertia
        if (angle <= p.minimum_rad and w <= 0 and acceleration < 0) or (angle >= p.maximum_rad and w >= 0 and acceleration > 0):
            acceleration = 0.0
        di = (self.motor.applied_voltage(voltage, state)-m.resistance_ohm*i-m.ke_V_s_rad*w)/m.inductance_H
        return np.array([di, acceleration, w])

    def project_limits(self, state) -> tuple[np.ndarray, bool]:
        """Perfectly inelastic stop projection: no penetration and no outward speed."""
        result = array(state, (3,)).copy()
        low, high = self.parameters.minimum_rad*self.gearbox.ratio, self.parameters.maximum_rad*self.gearbox.ratio
        hit = result[2] <= low or result[2] >= high
        if result[2] <= low:
            result[2], result[1] = low, max(0, result[1])
        if result[2] >= high:
            result[2], result[1] = high, min(0, result[1])
        return result, bool(hit)

"""Rigid reduction gearbox; explicit motoring/backdriving efficiency convention."""
from pydantic import Field
from marine_sat_sim.core.validation import Parameters

class IdealGearbox(Parameters):
    """N=omega_motor/omega_load; eta=1 is ideal lossless transmission."""
    ratio: float = Field(gt=0)
    efficiency: float = Field(default=1, gt=0, le=1)

    def load_speed(self, motor_speed: float) -> float:
        """Rigid velocity reduction."""
        return motor_speed/self.ratio

    def load_position(self, motor_position: float) -> float:
        """Aligned-zero rigid angle reduction."""
        return motor_position/self.ratio

    def output_torque(self, input_torque: float, *, backdriving: bool = False) -> float:
        """Signed transmitted torque; select power-flow direction explicitly."""
        return self.ratio*input_torque*(1/self.efficiency if backdriving else self.efficiency)

    def reflected_inertia(self, load_inertia: float) -> float:
        """Lossless kinetic-energy inertia reflection."""
        if load_inertia <= 0:
            raise ValueError('Invalid load inertia')
        return load_inertia/self.ratio**2

"""Steady NED wind and isotropic lumped drag-body approximation."""
from typing import Protocol
import numpy as np
from pydantic import Field
from marine_sat_sim.core.validation import Parameters, array

class WindField(Protocol):
    """Seam for gust/turbulence fields."""
    def velocity(self, t: float, position_ned: np.ndarray) -> np.ndarray: ...

class SteadyWind(Parameters):
    """Direction means blowing TOWARD, clockwise from north; horizontal wind."""
    speed_mps: float = Field(ge=0)
    direction_rad: float
    rho_air: float = Field(default=1.225, gt=0)

    def velocity(self, t: float, position_ned: np.ndarray) -> np.ndarray:
        """Return uniform wind velocity in NED, m/s."""
        return self.speed_mps*np.array([np.cos(self.direction_rad), np.sin(self.direction_rad), 0])

class DragLoad(Parameters):
    """Isotropic scalar Cd*A fixture; not a directional ship aerodynamic model."""
    cd: float = Field(ge=0)
    area_m2: float = Field(ge=0)
    application_point_m: tuple[float, float, float]

    def wrench(self, air_velocity_body, body_velocity, body_omega, rho_air: float) -> np.ndarray:
        """Relative velocity at application point; body-frame force and moment."""
        if not np.isfinite(rho_air) or rho_air <= 0:
            raise ValueError('Invalid air density')
        r = np.array(self.application_point_m)
        relative = array(air_velocity_body, (3,))-array(body_velocity, (3,))-np.cross(array(body_omega, (3,)), r)
        force = 0.5*rho_air*self.cd*self.area_m2*np.linalg.norm(relative)*relative
        return np.r_[force, np.cross(r, force)]

"""Full constant inertia/damping matrices at a declared body reference point."""
import numpy as np
from pydantic import model_validator
from marine_sat_sim.core.validation import Parameters, symmetric

class VesselParameters(Parameters):
    """Nested tuples remain immutable; restoring is a small-displacement potential Hessian."""
    rigid_body: tuple[tuple[float, ...], ...]
    added_mass: tuple[tuple[float, ...], ...]
    damping: tuple[tuple[float, ...], ...]
    restoring: tuple[tuple[float, ...], ...]
    equilibrium: tuple[float, float, float, float, float, float] = (0,0,0,0,0,0)
    reference_point: str = 'body origin at CG'

    @model_validator(mode='after')
    def matrices(self):
        """Validate full shapes, symmetry and positive definiteness/passivity."""
        rb = symmetric(self.rigid_body, 6, True)
        ma = symmetric(self.added_mass, 6)
        symmetric(rb+ma, 6, True)
        symmetric(self.damping, 6)
        symmetric(self.restoring, 6)
        return self

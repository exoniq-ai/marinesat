"""AZ about +down then EL about rotated +y; +x boresight."""
import numpy as np
from marine_sat_sim.math.rotations import Ry, Rz
from marine_sat_sim.math.transforms import rotation
from marine_sat_sim.core.validation import array

class Pedestal:
    """Explicit ship-fixed mount transform; two axis serial kinematics."""
    def __init__(self, r_body_pedestal, mount_position_body):
        self.rotation = rotation(r_body_pedestal).copy()
        self.position = array(mount_position_body, (3,)).copy()

    def antenna_rotation(self, az: float, el: float) -> np.ndarray:
        """R_p_a = Rz(az) Ry(el); positive EL lifts +x toward -z."""
        return Rz(az) @ Ry(el)

    def boresight_body(self, az: float, el: float) -> np.ndarray:
        """Unit boresight expressed in ship body."""
        return self.rotation @ self.antenna_rotation(az, el)[:,0]

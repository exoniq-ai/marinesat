"""Constant-inertia Kirchhoff/Fossen 6-DOF core; zero-current initial model."""
import numpy as np
from marine_sat_sim.math.rotations import skew, euler_rotation, euler_rate_matrix
from marine_sat_sim.core.validation import array
from .vessel_parameters import VesselParameters

class SixDOFVessel:
    """State [eta,nu], body generalized loads; small-pose restoring potential."""
    def __init__(self, parameters: VesselParameters):
        self.parameters = parameters
        self.mass = np.array(parameters.rigid_body)+np.array(parameters.added_mass)
        self.damping = np.array(parameters.damping)
        self.stiffness = np.array(parameters.restoring)

    def coriolis(self, nu) -> np.ndarray:
        """Skew-symmetric momentum construction for constant full mass matrix."""
        momentum = self.mass @ array(nu, (6,))
        a, b = skew(momentum[:3]), skew(momentum[3:])
        return np.block([[np.zeros((3,3)), -a], [-a, -b]])

    def kinematics(self, eta) -> np.ndarray:
        """Block pose Jacobian; Euler singularities raise explicitly."""
        eta = array(eta, (6,))
        j = np.zeros((6,6))
        j[:3,:3] = euler_rotation(*eta[3:])
        j[3:,3:] = euler_rate_matrix(*eta[3:5])
        return j

    def derivatives(self, t: float, state, tau_external) -> np.ndarray:
        """Solve M nu_dot = tau-Cnu-Dnu-J.T grad(U), U=delta.T K delta/2."""
        state = array(state, (12,))
        eta, nu = state[:6], state[6:]
        j = self.kinematics(eta)
        restoring = j.T @ self.stiffness @ (eta-np.array(self.parameters.equilibrium))
        rhs = array(tau_external, (6,))-self.coriolis(nu)@nu-self.damping@nu-restoring
        return np.r_[j@nu, np.linalg.solve(self.mass, rhs)]

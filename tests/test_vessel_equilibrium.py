import numpy as np
import pytest
from marine_sat_sim.vessel.vessel_parameters import VesselParameters
from marine_sat_sim.vessel.six_dof import SixDOFVessel
from marine_sat_sim.vessel.rigid_body import mass_matrix
from marine_sat_sim.core.solver import rk4

def vessel(damping=0,restoring=0):
    return SixDOFVessel(VesselParameters(rigid_body=np.eye(6).tolist(),added_mass=np.zeros((6,6)).tolist(),
        damping=(damping*np.eye(6)).tolist(),restoring=(restoring*np.eye(6)).tolist()))

def test_equilibrium():
    model = vessel(1,2)
    state = np.zeros(12)
    for k in range(100):
        state = rk4(lambda t,y:model.derivatives(t,y,np.zeros(6)),k*.01,state,.01)
    np.testing.assert_array_equal(state,np.zeros(12))

def test_constant_force_and_decay():
    model = vessel()
    state = np.zeros(12)
    for k in range(100):
        state = rk4(lambda t,y:model.derivatives(t,y,[1,0,0,0,0,0]),k*.01,state,.01)
    assert state[0] == pytest.approx(.5)
    assert state[6] == pytest.approx(1)
    damped = vessel(2)
    state = np.zeros(12); state[6]=1
    for k in range(100):
        state = rk4(lambda t,y:damped.derivatives(t,y,np.zeros(6)),k*.01,state,.01)
    assert state[6] == pytest.approx(np.exp(-2),rel=1e-7)

def test_coriolis_and_full_mass():
    rb = mass_matrix(5,np.diag([2,3,4]),[.2,.3,.4])
    model = SixDOFVessel(VesselParameters(rigid_body=rb.tolist(),added_mass=np.zeros((6,6)).tolist(),
        damping=np.eye(6).tolist(),restoring=np.zeros((6,6)).tolist()))
    nu=np.arange(6,dtype=float)
    c=model.coriolis(nu)
    np.testing.assert_allclose(c+c.T,0,atol=1e-12)
    assert abs(nu@c@nu)<1e-10

@pytest.mark.parametrize('bad',[np.eye(5),-np.eye(6),np.ones((6,6)),np.full((6,6),np.nan)])
def test_invalid_matrices(bad):
    with pytest.raises(ValueError):
        VesselParameters(rigid_body=bad.tolist(),added_mass=np.zeros((6,6)).tolist(),
            damping=np.eye(6).tolist(),restoring=np.zeros((6,6)).tolist())

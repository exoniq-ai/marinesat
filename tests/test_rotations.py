import numpy as np
import pytest
from marine_sat_sim.math.rotations import Rx,Ry,Rz,skew,euler_rotation,quaternion_rotation,euler_rate_matrix

@pytest.mark.parametrize('rotation,vector,expected',[(Rx,[0,1,0],[0,0,1]),(Ry,[1,0,0],[0,0,-1]),(Rz,[1,0,0],[0,1,0])])
def test_cardinal(rotation,vector,expected):
    np.testing.assert_allclose(rotation(np.pi/2)@vector,expected,atol=1e-15)

def test_so3_and_identity():
    np.testing.assert_array_equal(euler_rotation(0,0,0),np.eye(3))
    for angles in np.random.default_rng(5).uniform(-3,3,(50,3)):
        r = euler_rotation(*angles)
        np.testing.assert_allclose(r.T@r,np.eye(3),atol=1e-14)
        assert np.linalg.det(r) == pytest.approx(1)
    np.testing.assert_allclose(skew([1,2,3])@[4,5,6],np.cross([1,2,3],[4,5,6]))

def test_wrap_pi_and_principal_rate_reject_naive_branch_cut():
    from marine_sat_sim.math.rotations import wrap_pi, principal_delta, principal_rate
    assert wrap_pi(np.pi) == pytest.approx(-np.pi)
    naive = (-3.13) - 3.13
    assert abs(naive) > np.pi
    assert abs(principal_delta(-3.13, 3.13)) < 0.1
    naive_rate = naive / 0.002
    wrap_rate = principal_rate(-3.13, 3.13, 0.002)
    assert abs(naive_rate) > 1000
    assert abs(wrap_rate) < 50
    with pytest.raises(ValueError):
        principal_rate(1., 0., 0.)

def test_quaternion_seam_and_singularity():
    np.testing.assert_allclose(quaternion_rotation([np.cos(.3),0,0,np.sin(.3)]),Rz(.6),atol=1e-14)
    with pytest.raises(ValueError):
        quaternion_rotation([0,0,0,0])
    with pytest.raises(ValueError):
        euler_rate_matrix(0,np.pi/2)

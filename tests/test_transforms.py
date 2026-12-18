import numpy as np
import pytest
from marine_sat_sim.math.transforms import body_to_ned,ned_to_body,transform_point,transform_vector
from marine_sat_sim.math.rotations import Rz,wrap_pi,wrap_2pi

def test_inverse_and_point():
    vector = [2,3,4]
    attitude = [.4,-.2,.8]
    np.testing.assert_allclose(ned_to_body(body_to_ned(vector,attitude),attitude),vector)
    np.testing.assert_allclose(transform_point(Rz(np.pi/2),[1,0,0],[5,6,7]),[5,7,7])
    assert wrap_pi(3*np.pi) == pytest.approx(-np.pi)
    assert wrap_2pi(-np.pi/2) == pytest.approx(1.5*np.pi)

def test_invalid_rotation():
    with pytest.raises(ValueError):
        transform_vector(np.ones((3,3)),[1,0,0])

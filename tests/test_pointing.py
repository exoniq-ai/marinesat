import numpy as np
import pytest
from marine_sat_sim.satellite.pointing import pointing_error,pointing_statistics
from marine_sat_sim.antenna.pedestal import Pedestal

def test_known_angles():
    assert pointing_error([1,0,0],[2,0,0])==0
    assert pointing_error([1,0,0],[0,1,0])==pytest.approx(np.pi/2)
    assert pointing_error([1,0,0],[-1,0,0])==pytest.approx(np.pi)
    assert pointing_statistics([0,2])['rms_rad']==pytest.approx(np.sqrt(2))

def test_pedestal_signs():
    pedestal=Pedestal(np.eye(3),[0,0,0])
    np.testing.assert_allclose(pedestal.boresight_body(np.pi/2,0),[0,1,0],atol=1e-14)
    np.testing.assert_allclose(pedestal.boresight_body(0,np.pi/2),[0,0,-1],atol=1e-14)

import numpy as np
import pytest
from marine_sat_sim.math.coordinates import geodetic_to_ecef,ecef_to_ned_rotation,WGS84_A,WGS84_F
from marine_sat_sim.satellite.geo import GEOSatellite,az_el

def test_equator_pole():
    np.testing.assert_allclose(geodetic_to_ecef(0,0,0),[WGS84_A,0,0])
    np.testing.assert_allclose(geodetic_to_ecef(np.pi/2,0,0),[0,0,WGS84_A*(1-WGS84_F)],atol=1e-8)
    np.testing.assert_allclose(ecef_to_ned_rotation(0,0)@[1,0,0],[0,0,-1])

def test_overhead_opposite_horizon():
    sat=GEOSatellite(longitude_rad=0)
    los,visible=sat.line_of_sight(0,0,0)
    assert visible
    np.testing.assert_allclose(los,[0,0,-1])
    assert az_el(los)[1]==pytest.approx(np.pi/2)
    assert not sat.line_of_sight(0,np.pi,0)[1]
    horizon=np.arccos(WGS84_A/sat.radius_m)
    assert sat.line_of_sight(0,horizon-1e-5,0)[1]
    assert not sat.line_of_sight(0,horizon+1e-5,0)[1]

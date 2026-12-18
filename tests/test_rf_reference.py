import math
import pytest
from marine_sat_sim.rf.free_space import free_space_loss_db,received_power_reference

def test_spherical_spreading_reference():
    assert free_space_loss_db(1000,1e9)==pytest.approx(92.4477832219,abs=1e-9)
    assert free_space_loss_db(2000,1e9)-free_space_loss_db(1000,1e9)==pytest.approx(20*math.log10(2))

def test_missing_pattern_is_not_zero_loss():
    r=received_power_reference(1e6,1e9,eirp_dbw=30,receive_gain_dbi=20)
    assert r['received_power_dbw'] is None and r['missing']==['pointing_loss_db']
    assert r['link_closed'] is None

def test_explicit_idealized_budget():
    r=received_power_reference(1000,1e9,eirp_dbw=30,receive_gain_dbi=20,pointing_loss_db=2)
    assert r['received_power_dbw']==pytest.approx(48-free_space_loss_db(1000,1e9))
    assert r['status']=='IDEALIZED_FREE_SPACE_ONLY' and r['link_closed'] is None
    with pytest.raises(ValueError):free_space_loss_db(0,1e9)
    with pytest.raises(ValueError):free_space_loss_db(1000,float('nan'))


def test_analytical_rf_without_pattern_and_wavelength():
    from marine_sat_sim.rf.free_space import analytical_rf,wavelength_m
    assert wavelength_m(1e9)==pytest.approx(0.299792458)
    missing=analytical_rf(4e7)
    assert missing['pointing_loss_status']=='UNKNOWN' and missing['frequency_hz'] is None
    assert missing['rain_attenuation']=='NOT_MODELED'
    result=analytical_rf(4e7,14e9,pointing_error_rad=0.01)
    assert result['free_space_loss_db']==pytest.approx(free_space_loss_db(4e7,14e9))
    assert result['pointing_loss_db'] is None and result['pointing_loss_status']=='UNKNOWN'
    patterned=analytical_rf(4e7,14e9,pointing_error_rad=0.01,pattern=lambda error: 3.0)
    assert patterned['pointing_loss_db']==3 and patterned['pointing_loss_status']=='PATTERN_MODEL'
    with pytest.raises(ValueError):analytical_rf(4e7,14e9,pattern=lambda error: -1)

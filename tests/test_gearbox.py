import pytest
from marine_sat_sim.antenna.gearbox import IdealGearbox

def test_ratio_power_and_backdrive():
    gear=IdealGearbox(ratio=10,efficiency=.8)
    assert gear.load_speed(20)==2
    assert gear.load_position(30)==3
    assert gear.output_torque(2)==16
    assert gear.output_torque(2)*gear.load_speed(20)==pytest.approx(.8*2*20)
    assert 2*20==pytest.approx(.8*gear.output_torque(2,backdriving=True)*gear.load_speed(20))
    assert gear.reflected_inertia(4)==.04

@pytest.mark.parametrize('kwargs',[dict(ratio=0),dict(ratio=1,efficiency=0),dict(ratio=1,efficiency=1.1)])
def test_invalid(kwargs):
    with pytest.raises(ValueError): IdealGearbox(**kwargs)

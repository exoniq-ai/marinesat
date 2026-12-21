import pytest
from marine_sat_sim.locations import resource_root
from marine_sat_sim.antenna.definition import AntennaReference, FrequencyRange, TrackingRequirement, compatibility

def antenna():
    return AntennaReference(identity=dict(asset_id='antenna.fixture',version='1.0.0',kind='AntennaDefinition'),
        provenance=dict(classification='SYNTHETIC',source='Compatibility fixture'),
        tx=FrequencyRange(minimum_hz=1e9,maximum_hz=2e9))

def test_unknown_not_compatible():
    assert compatibility(antenna(),TrackingRequirement())['status']=='UNKNOWN'
    result=compatibility(antenna(),TrackingRequirement(tx_hz=1.5e9,tracking_rate_rad_s=.1))
    assert result['status']=='UNKNOWN' and result['unknown']==['tracking_rate']

def test_frequency_boundaries_and_rejection():
    for frequency in (1e9,2e9):
        assert compatibility(antenna(),TrackingRequirement(tx_hz=frequency))['status']=='COMPATIBLE_FOR_CHECKED_REQUIREMENTS'
    assert compatibility(antenna(),TrackingRequirement(tx_hz=3e9))['status']=='INCOMPATIBLE'
    with pytest.raises(ValueError):FrequencyRange(minimum_hz=2,maximum_hz=1)

def test_rate_and_accuracy_directions():
    a=antenna().model_copy(update={'maximum_tracking_rate_rad_s':.2,'pointing_accuracy_rad':.01})
    assert compatibility(a,TrackingRequirement(tracking_rate_rad_s=.1,pointing_accuracy_rad=.02))['status']=='COMPATIBLE_FOR_CHECKED_REQUIREMENTS'
    assert compatibility(a,TrackingRequirement(tracking_rate_rad_s=.3,pointing_accuracy_rad=.005))['failed']==['tracking_rate','pointing_accuracy']


def test_manufacturer_reference_keeps_unknown_dynamics():
    from pathlib import Path
    from marine_sat_sim.assets.registry import AssetRegistry
    from marine_sat_sim.assets.models import AssetReference
    from marine_sat_sim.antenna.definition import load_antenna_reference
    registry=AssetRegistry().discover(resource_root()/'assets/antenna-reference')
    a=load_antenna_reference(registry,AssetReference(asset_id='antenna.intellian-v100nx-ku',version='1.0.0',kind='AntennaDefinition'))
    assert a.dynamics is None and a.visual is None and a.rf is None
    assert a.reflector_diameter_m==1.05
    assert a.provenance.classification=='MANUFACTURER_DATA'
    assert compatibility(a,TrackingRequirement(tx_hz=29e9))['status']=='INCOMPATIBLE'
    assert compatibility(a,TrackingRequirement(tx_hz=14e9,tracking_rate_rad_s=.1))['status']=='UNKNOWN'

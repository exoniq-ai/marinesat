from datetime import datetime, timezone
import numpy as np
import pytest
from marine_sat_sim.locations import resource_root
from marine_sat_sim.satellite.reference import NominalGEOReference, OrbitState
from marine_sat_sim.satellite.geo import GEOSatellite


def reference():
    return NominalGEOReference(satellite=dict(asset_id='satellite.test',version='1.0.0',kind='SatelliteDefinition'),
        orbit=dict(asset_id='orbit.nominal-geo',version='1.0.0',kind='OrbitModel'),
        provenance=dict(classification='SYNTHETIC',source='Analytical test fixture'),
        longitude_deg=42, radius_m=42164000, radius_basis='Explicit test approximation')


def test_subsatellite_geometry():
    result = reference().observe(0, np.deg2rad(42), 0)
    np.testing.assert_allclose(result['los_ned'], [0,0,-1], atol=1e-15)
    assert result['range_m'] == pytest.approx(42164000-6378137)
    assert result['elevation_rad'] == pytest.approx(np.pi/2)
    assert result['visible']
    assert result['fidelity'] == 'NOMINAL_GEO_NOT_EPHEMERIS'


def test_far_side_occultation():
    assert not reference().observe(0,np.deg2rad(-138),0)['visible']


def test_existing_geo_parity_and_translation():
    target=reference()
    old=GEOSatellite(longitude_rad=np.deg2rad(42))
    for latitude in (-.8,0,.8):
        for offset in ([0,0,0],[20,-50,3]):
            result=target.observe(latitude,.5,5,offset)
            los,visible=old.line_of_sight(latitude,.5,5,offset)
            np.testing.assert_array_equal(result['los_ned'],los)
            assert result['visible']==visible


def test_invalid_mask_and_epoch():
    with pytest.raises(ValueError): reference().observe(0,0,0,elevation_mask_rad=float('nan'))
    with pytest.raises(ValueError): reference().observe(0,0,0,elevation_mask_rad=-.1)
    fields=dict(frame='ECEF',position_m=(1,2,3),velocity_m_s=(0,0,0),source=reference().orbit)
    with pytest.raises(ValueError,match='Timezone-aware'): OrbitState(epoch_utc=datetime(2026,1,1),**fields)
    assert OrbitState(epoch_utc=datetime(2026,1,1,tzinfo=timezone.utc),**fields).frame=='ECEF'


def test_registered_operator_slot_assets():
    from pathlib import Path
    from marine_sat_sim.assets.registry import AssetRegistry
    from marine_sat_sim.assets.models import AssetReference
    from marine_sat_sim.satellite.reference import load_nominal_geo
    registry=AssetRegistry().discover(resource_root()/'assets/geo-reference')
    for name in ('5b','6a'):
        ref=AssetReference(asset_id='satellite.turksat-'+name,version='1.0.0',kind='SatelliteDefinition')
        result=load_nominal_geo(registry,ref)
        assert result.longitude_deg==42
        assert result.provenance.classification=='OPERATOR_DATA'
        assert result.fidelity=='NOMINAL_GEO_NOT_EPHEMERIS'
        assert 'NOT operator-measured' in result.radius_basis
        with pytest.raises(ValueError,match='Undeclared'):
            registry.read_payload(ref,'../unregistered.json')

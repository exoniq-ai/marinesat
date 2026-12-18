from marine_sat_sim.satellite.constellation import ConstellationPayload,ConstellationTracker,ConstellationMember
from marine_sat_sim.satellite.reference import NominalGEOReference
from marine_sat_sim.assets.models import VisualAssetMetadata
import pytest
import numpy as np


def geo(asset, longitude):
    return NominalGEOReference(satellite=dict(asset_id=asset,version='1.0.0',kind='SatelliteDefinition'),
        orbit=dict(asset_id='orbit.nominal-geo',version='1.0.0',kind='OrbitModel'),
        provenance=dict(classification='SYNTHETIC',source='Constellation software fixture; not an operator ephemeris'),
        longitude_deg=longitude,radius_m=42164000,radius_basis='Synthetic GEO slot for handover tests')


def test_keep_visible_then_handover_and_loss():
    west=geo('satellite.west',42);east=geo('satellite.east',50)
    tracker=ConstellationTracker({'satellite.west':west,'satellite.east':east},elevation_mask_rad=0.)
    first,_=tracker.update(np.deg2rad(36),np.deg2rad(30),0)
    assert first.event=='ACQUISITION' and first.active_id in first.visible_ids
    second,_=tracker.update(np.deg2rad(36),np.deg2rad(30),0)
    assert second.event=='NONE' and second.active_id==first.active_id
    lost,_=tracker.update(0.,np.deg2rad(-138),0)
    assert lost.event=='LOSS' and lost.active_id is None


def test_payload_requires_two_real_members_and_rejects_duplicates():
    members=[ConstellationMember(satellite=dict(asset_id='satellite.a',version='1.0.0',kind='SatelliteDefinition'),rank_priority=0),
             ConstellationMember(satellite=dict(asset_id='satellite.b',version='1.0.0',kind='SatelliteDefinition'),rank_priority=1)]
    payload=ConstellationPayload(constellation=dict(asset_id='constellation.fixture',version='1.0.0',kind='ConstellationDefinition'),
        members=members,provenance=dict(classification='SYNTHETIC',source='Software fixture'))
    assert payload.handover=='KEEP_WHILE_VISIBLE_ELSE_HIGHEST'
    with pytest.raises(ValueError):
        ConstellationPayload(constellation=dict(asset_id='constellation.fixture',version='1.0.0',kind='ConstellationDefinition'),
            members=members[:1],provenance=dict(classification='SYNTHETIC',source='Software fixture'))
    members[1]=ConstellationMember(satellite=dict(asset_id='satellite.a',version='1.0.0',kind='SatelliteDefinition'),rank_priority=1)
    with pytest.raises(ValueError,match='Duplicate'):
        ConstellationPayload(constellation=dict(asset_id='constellation.fixture',version='1.0.0',kind='ConstellationDefinition'),
            members=members,provenance=dict(classification='SYNTHETIC',source='Software fixture'))


def test_visual_asset_is_not_scientific_and_s_t_deferred():
    visual=VisualAssetMetadata(visual_asset_id='visual.vessel.placeholder',version='0.0.1',
        source='Not downloaded',creator='MarineSat',license='NONE',attribution='n/a',
        coordinate_frame='render X-forward Y-up Z-starboard',
        linked_scientific_asset=dict(asset_id='vessel.synthetic',version='1.0.0',kind='VesselDefinition'))
    assert visual.status=='NOT_DOWNLOADED' and visual.gates_s_t=='DEFERRED'
    with pytest.raises(ValueError):
        VisualAssetMetadata(visual_asset_id='visual.vessel.placeholder',version='0.0.1',
            source='x',creator='x',license='x',attribution='x',coordinate_frame='x',
            linked_scientific_asset=dict(asset_id='visual.other',version='1.0.0',kind='VesselVisualAsset'))

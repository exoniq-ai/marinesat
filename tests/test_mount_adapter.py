import copy
import math
import pytest
from marine_sat_sim.locations import resource_root
from marine_sat_sim.visualization.mount_adapter import surface_adapter, SITES
from marine_sat_sim.visualization.vessel_runtime import IDS
from marine_sat_sim.visualization.antenna_geometry import HIERARCHY
from marine_sat_sim.visualization.antenna_runtime import stage_degrees, angles
from marine_sat_sim.visualization.presentation_frame import mount_world_cm
from marine_sat_sim.application.project import new_project
from marine_sat_sim.experiments.models import scientific_project


def test_adapter_uses_measured_surface_not_legacy_height():
    a=surface_adapter(IDS[0],(35,0),[392.]*9,{'actor':'bridge'})
    assert a['translation_cm']==[35,0,392]
    assert a['coordinate_space']=='VESSEL_VISUAL_ROOT_LOCAL'
    assert a['classification']=='VISUAL_ONLY'
    assert a['maximum_contact_gap_cm']==0
    assert len(SITES)==3 and SITES[IDS[2]][0]=='MarijemBetV3'


@pytest.mark.parametrize('heights',[[None]*9,[math.nan]*9,[1]*8,[1]*8+[9]])
def test_unsupported_surface_is_rejected_not_magic_fallback(heights):
    with pytest.raises(ValueError):surface_adapter(IDS[2],(-800,0),heights,{})


def test_mount_chain_and_single_inheritance():
    assert HIERARCHY['AZIMUTH_STAGE'][0]=='PEDESTAL_BASE'
    assert HIERARCHY['PEDESTAL_BASE'][0]=='ANTENNA_MOUNT_ROOT'
    assert HIERARCHY['ELEVATION_STAGE'][0]=='ELEVATION_SUPPORT'
    assert HIERARCHY['ELEVATION_SUPPORT'][0]=='AZIMUTH_STAGE'
    assert HIERARCHY['RADOME'][0]=='ANTENNA_MOUNT_ROOT'
    # V1 visual root is -10 cm relative to the simulation root. Local deck is 392.
    deck=(35,0,382)
    assert mount_world_cm((100,200,300),(0,0,0),deck)==(135,200,682)
    moved=mount_world_cm((100,200,300),(12,34,56),deck)
    assert moved!=deck and all(math.isfinite(v) for v in moved)
    relative=stage_degrees(23,41)
    assert relative['AZIMUTH_STAGE']['yaw_deg']==23
    assert relative['ELEVATION_STAGE']['pitch_deg']==41


def test_sloped_deck_uses_surface_rotation_without_clearance_offset():
    heights=[300+.01*x-.02*y for x in (-77,0,77) for y in (-77,0,77)]
    adapter=surface_adapter(IDS[2],(-800,0),heights,{})
    assert adapter['translation_cm'][2]==pytest.approx(300)
    assert adapter['maximum_contact_gap_cm']<1e-10
    for point in ((-77,-77,0),(77,77,0),(0,0,0)):
        world=mount_world_cm((0,0,300),adapter['rotation_deg'],point)
        assert world[2]==pytest.approx(300+.01*world[0]-.02*world[1])


def test_measured_adapters_are_complete_and_carry_asset_hashes():
    import json
    from pathlib import Path
    data=json.loads((resource_root()/'assets/visual-mount-adapters.json').read_text())
    assert set(data['mounts'])==set(IDS)
    assert not data['native_visual_acceptance']
    for adapter in data['mounts'].values():
        assert adapter['maximum_contact_gap_cm']<.05
        assert adapter['source_signature']['assets']
        assert len(adapter['source_signature']['assets'][0]['sha256']['.uasset'])==64


def test_visual_adapter_never_enters_science_and_actual_angles_win():
    project=new_project();before=copy.deepcopy(scientific_project(project))
    surface_adapter(IDS[2],(-800,0),[650.]*9,{})
    assert scientific_project(project)==before
    az,el=angles({'schema_version':1,'antenna':{'drives':'actual_plant',
        'azimuth_rad':.2,'elevation_rad':.4,'azimuth_deg':99,'elevation_deg':88},
        'tracking':{'target_azimuth_rad':2}})
    assert (az,el)==pytest.approx((math.degrees(.2),math.degrees(.4)))

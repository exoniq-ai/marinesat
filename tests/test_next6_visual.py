"""NEXT-6 visual contracts: display-only, no physics mutation."""
import numpy as np
from marine_sat_sim.application.visual_geometry import (hull_mesh,split_hull_waterline,waterline_boot_mesh,
    contact_foam_ribbon,wake_trail_ned,ocean_parameter_link,OceanSurface,water_colors)
from marine_sat_sim.application.visual_catalog import production_visuals,visual_fallback_active
from marine_sat_sim.application.presentation import display_settings
from marine_sat_sim.application.scene import scene_snapshot
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.modular import composition_summary,tracking_composition
from marine_sat_sim.application.service import build_scenario,replay_wave_components
from marine_sat_sim.core.simulation_engine import SimulationEngine


def _row():
    return {**{f'vessel_{x}_m':0. for x in ['surge','sway','heave']},
            **{f'vessel_{x}_rad':0. for x in ['roll','pitch','yaw']},
            'antenna_azimuth_rad':.2,'antenna_elevation_rad':.3,
            'target_azimuth_rad':1.1,'target_elevation_rad':.05}


def test_hull_waterline_split_preserves_complete_mesh_contract():
    vertices,indices,deck,_=hull_mesh()
    assert vertices[:,1].min()<0<deck[:,1].min()
    assert np.ptp(vertices[:,0])==17
    above,below=split_hull_waterline(vertices,indices)
    assert len(above)%3==0 and len(below)%3==0
    assert len(above) and len(below)
    assert set(above.tolist())|set(below.tolist())==set(np.asarray(indices).ravel().tolist())


def test_boot_foam_and_wake_are_finite_visual_only():
    boot_v,boot_i=waterline_boot_mesh();foam_v,foam_i=contact_foam_ribbon()
    assert np.all(np.isfinite(boot_v)) and boot_i.max()<len(boot_v)
    assert np.all(np.isfinite(foam_v)) and abs(foam_v[:,1].mean())<0.2
    row=_row();saved=dict(row)
    wv,wi=wake_trail_ned(row,1.2,'MEDIUM')
    assert np.all(np.isfinite(wv)) and wi.max()<len(wv)
    assert row==saved


def test_ocean_parameter_link_copies_hs_tp_heading_without_claiming_vertices():
    link=ocean_parameter_link(1.25,8.,.31)
    assert link['synchronization']=='PARAMETER_LINKED'
    assert link['physical_ocean']['hs_m']==link['visual_ocean']['hs_m']==1.25
    assert link['physical_ocean']['tp_s']==link['visual_ocean']['tp_s']==8.
    assert 'NOT vertex-equal' in link['visual_ocean']['implementation']


def test_visual_catalog_is_not_s175_and_not_oem():
    catalog=production_visuals()
    for asset in catalog.values():
        assert asset.status=='VISUAL_ONLY' and asset.gates_s_t=='DEFERRED'
    assert 'S175' in catalog['vessel'].attribution and 'NOT S175' in catalog['vessel'].attribution
    assert 'NOT OEM' in catalog['antenna'].attribution
    assert visual_fallback_active() in (True,False)


def test_draft_offset_is_display_metadata_not_a_pose_channel():
    assert display_settings({'visual_draft_offset_m':0.4})['visual_draft_offset_m']==0.4
    assert display_settings({'visual_draft_offset_m':99})['visual_draft_offset_m']==0.
    frame=scene_snapshot(_row())
    assert frame['position']==[0.,0.,0.]
    assert 'antenna_azimuth_rad' in frame and frame['antenna_azimuth_rad']==.2
    assert frame['target_azimuth_rad']==1.1
    assert frame['az_rotation']!=scene_snapshot({**_row(),'antenna_azimuth_rad':1.1})['az_rotation']
    assert 'VISUAL MARKER' in frame['satellite_visual']


def test_visual_quality_does_not_change_physics():
    p=new_project();p.duration_s=.02
    before=SimulationEngine(.002,.02).run(build_scenario(p))
    p.display.update(quality='HIGH',foam=False,radome_visible=False,visual_draft_offset_m=.25)
    after=SimulationEngine(.002,.02).run(build_scenario(p))
    assert after==before
    assert len(OceanSurface('LOW').vertices)!=len(OceanSurface('HIGH').vertices)


def test_scientific_composition_exposes_visual_physical_split():
    p=new_project();p.asset_composition=tracking_composition()
    text=composition_summary(p)
    assert 'VesselVisualAsset != VesselDefinition' in text['Visual Assets']
    assert 'NOT S175' in text['Visual Assets']
    assert text['Synchronization']=='PARAMETER_LINKED'
    assert 'PATH C' in text['S175 Hydrodynamics']
    assert text['Physical Ocean'].startswith('Hs ')


def test_wake_and_foam_do_not_mutate_ocean_samples():
    waves=replay_wave_components({'configuration':{'waves':dict(hs_m=1.,tp_s=7.,bins=128,seed=42)}})
    sea=OceanSurface('LOW');points,normals=sea.sample(waves,1.5);before=points.copy()
    water_colors(points,normals,waves,True)
    wake_trail_ned(_row(),0.8,'LOW')
    np.testing.assert_array_equal(points,before)

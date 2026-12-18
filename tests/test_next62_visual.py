"""NEXT-6.2 visual correction contracts. Display-only; no physics mutation."""
import json
import numpy as np
from marine_sat_sim.application.visual_geometry import (
    hull_mesh, split_hull_regions, waterline_boot_mesh,
    contact_system_vessel, wake_layers_ned, engineering_wake_layers_ned,
    visual_sea_detail, OceanSurface, OCEAN_REPETITION_CAUSE, VISUAL_WAKE_CLASSIFICATION,
    smooth_vertex_normals, drape_visual_wake)
from marine_sat_sim.application.presentation import display_settings
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.modular import composition_summary, tracking_composition
from marine_sat_sim.application.validation_status import current_validation_text, load_current_regression
from marine_sat_sim.application.service import build_scenario, replay_wave_components
from marine_sat_sim.core.simulation_engine import SimulationEngine


def _row():
    return {**{f'vessel_{x}_m':0. for x in ['surge','sway','heave']},
            **{f'vessel_{x}_rad':0. for x in ['roll','pitch','yaw']},
            'antenna_azimuth_rad':.2,'antenna_elevation_rad':.3,
            'target_azimuth_rad':1.1,'target_elevation_rad':.05}


def test_hull_vertex_paint_has_boot_and_underwater():
    from marine_sat_sim.application.visual_geometry import hull_region_colors
    vertices,_,_,_=hull_mesh()
    rgb=hull_region_colors(vertices)
    assert rgb.shape==(len(vertices),4)
    under=vertices[:,1]<-0.4
    boot=np.abs(vertices[:,1])<0.08
    assert rgb[under,0].mean()<rgb[~under,0].mean()
    assert rgb[boot,:3].mean()<0.35
    assert rgb[np.abs(vertices[:,1]-0.20)<0.04,:3].mean()<0.20
    vertices,indices,deck,_=hull_mesh()
    assert abs(float(np.ptp(vertices[:,0]))-17)<1e-12
    assert vertices[:,1].min()<0<deck[:,1].min()
    n_long=len(np.unique(np.round(vertices[:,0],6)))
    assert n_long>=90
    assert len(vertices)>73*41
    above,below,boot=split_hull_regions(vertices,indices)
    assert len(above) and len(below) and len(boot)
    assert len(above)%3==0 and len(below)%3==0 and len(boot)%3==0


def test_full_hull_smooth_normals_are_unit_and_finite():
    vertices,indices,_,_=hull_mesh()
    n=smooth_vertex_normals(vertices,indices)
    assert np.all(np.isfinite(n))
    np.testing.assert_allclose(np.linalg.norm(n,axis=1),1,atol=1e-9)


def test_boot_band_is_visual_metadata():
    v,i=waterline_boot_mesh(waterline_y=0.,band=0.18)
    assert np.all(np.isfinite(v)) and i.max()<len(v)
    assert v[:,1].min()<0<v[:,1].max()
    higher=waterline_boot_mesh(visual_draft_offset=0.2)[0]
    assert higher[:,1].mean()>v[:,1].mean()


def test_contact_system_follows_vessel_frame_and_speed():
    slow_v,slow_i,_=contact_system_vessel(0.)
    fast_v,fast_i,_=contact_system_vessel(4.)
    assert np.all(np.isfinite(slow_v)) and slow_i.max()<len(slow_v)
    assert abs(slow_v[:,1].mean())<0.2
    assert float(np.ptp(fast_v[:,0]))>=float(np.ptp(slow_v[:,0]))


def test_wake_is_short_at_near_zero_and_longer_at_speed():
    row=_row();saved=dict(row)
    zero=engineering_wake_layers_ned(row,0.05,'MEDIUM')
    cruise=engineering_wake_layers_ned(row,4.0,'MEDIUM')
    assert zero['classification']==VISUAL_WAKE_CLASSIFICATION
    assert zero['gate']<0.05
    assert cruise['gate']>0.8
    assert float(np.ptp(cruise['diverging'][0][:,0]))>float(np.ptp(zero['diverging'][0][:,0]))
    assert row==saved
    sheet,core=wake_layers_ned(row,1.1,'MEDIUM')
    assert np.all(np.isfinite(sheet[0])) and np.all(np.isfinite(core[0]))


def test_visual_sea_detail_is_seeded_and_does_not_change_sample():
    waves=replay_wave_components({'configuration':{'waves':dict(hs_m=1.,tp_s=7.,bins=128,seed=42)}})
    sea=OceanSurface('LOW')
    a,_=sea.sample(waves,1.5)
    b,_=sea.sample(waves,1.5)
    np.testing.assert_array_equal(a,b)
    v1,n1=visual_sea_detail(a,np.broadcast_to(np.array([0.,1.,0.]),a.shape),1.5,seed=17)
    v2,n2=visual_sea_detail(a,np.broadcast_to(np.array([0.,1.,0.]),a.shape),1.5,seed=17)
    np.testing.assert_allclose(v1,v2)
    np.testing.assert_allclose(n1,n2)
    assert not np.allclose(v1[:,1],a[:,1])
    again,_=sea.sample(waves,1.5)
    np.testing.assert_array_equal(again,a)
    assert 'long-crested' in OCEAN_REPETITION_CAUSE
    pts=np.array([[0.,0.,0.],[12.,0.,5.]])
    a_before=a.copy()
    draped=drape_visual_wake(pts,waves,1.5)
    again,_=sea.sample(waves,1.5)
    np.testing.assert_array_equal(again,a_before)
    assert draped.shape==pts.shape
    assert not np.allclose(draped[:,1],0.)


def test_illustrated_speed_is_display_metadata_not_physics():
    assert display_settings({'visual_illustrated_speed_m_s':4.2})['visual_illustrated_speed_m_s']==4.2
    assert display_settings({'visual_illustrated_speed_m_s':99})['visual_illustrated_speed_m_s']==0.
    p=new_project();p.duration_s=.02
    before=SimulationEngine(.002,.02).run(build_scenario(p))
    p.display.update(visual_illustrated_speed_m_s=5.,boot_stripe_band=0.22,quality='HIGH')
    after=SimulationEngine(.002,.02).run(build_scenario(p))
    assert after==before


def test_composition_keeps_scientific_visual_identities():
    text=composition_summary(new_project())
    for key in ('Visual Vessel','Physical Vessel','Hydrodynamic Model','Visual Ocean','Physical Ocean',
                'Antenna Visual','Antenna Dynamic Model','Orbit provider'):
        assert key in text
    keys=list(text)
    assert keys.index('Visual Vessel')<keys.index('Physical Vessel')<keys.index('Hydrodynamic Model')
    assert 'GENERIC_MARITIME' in text['Antenna Visual'] or 'NOT OEM' in text['Antenna Visual']
    p=new_project();p.asset_composition=tracking_composition()
    assert 'PATH C' in composition_summary(p)['S175 Hydrodynamics']


def test_validation_separates_current_from_historical():
    text=current_validation_text()
    assert 'CURRENT VALIDATION STATE' in text
    assert 'HISTORICAL EVIDENCE' in text
    current=text.split('HISTORICAL EVIDENCE')[0]
    assert '93' not in current
    assert 'CURRENT REGRESSION STATUS' in current
    data=load_current_regression()
    assert data.get('_source_kind') in ('GENERATED_REGRESSION_ARTIFACT','FALLBACK_DECLARED_CONSTANTS')


def test_tracking_az_el_still_in_composition_project():
    p=new_project();p.asset_composition=tracking_composition()
    p.duration_s=.02
    row=SimulationEngine(.002,.02).run(build_scenario(p))[-1]
    assert 'antenna_azimuth_rad' in row and 'antenna_elevation_rad' in row
    json.dumps(composition_summary(p))

"""0.4.1 numerical display contracts; no GUI required."""
import copy
from pathlib import Path
import numpy as np
import pytest
from marine_sat_sim.application.visual_geometry import OceanSurface,hull_mesh,reflector_mesh,QUALITY
from marine_sat_sim.application.presentation import (property_label,display_unit,to_display,from_display,display_settings)
from marine_sat_sim.application.project import new_project,save_project,load_project,REGISTRY
from marine_sat_sim.application.service import replay_wave_components,build_scenario
from marine_sat_sim.application.scene import scene_snapshot
from marine_sat_sim.application.diagram import layout_positions,orthogonal_route
from marine_sat_sim.core.simulation_engine import SimulationEngine


def components(**overrides):
    return replay_wave_components({'configuration':{'waves':dict(hs_m=1.,tp_s=7.,bins=128,seed=42,**overrides)}})


def test_same_seed_identical_and_other_seed_different():
    a=components();assert a==components()
    b=replay_wave_components({'configuration':{'waves':dict(hs_m=1.,tp_s=7.,bins=128,seed=43)}})
    assert a['phases']!=b['phases'];assert a['amplitudes']==b['amplitudes']


def test_hs_amplitude_scaling():
    a=components();b=replay_wave_components({'configuration':{'waves':dict(hs_m=2.,tp_s=7.,bins=128,seed=42)}})
    sea=OceanSurface('LOW');first,_=sea.sample(a,3.2);second,_=sea.sample(b,3.2)
    np.testing.assert_allclose(second[:,1],2*first[:,1],rtol=0,atol=1e-14)


def test_tp_changes_spectrum_and_wave_character():
    a=components();b=replay_wave_components({'configuration':{'waves':dict(hs_m=1.,tp_s=10.,bins=128,seed=42)}})
    wa=np.array(a['omega'])[np.argmax(a['amplitudes'])];wb=np.array(b['omega'])[np.argmax(b['amplitudes'])]
    assert wb<wa
    sea=OceanSurface('LOW');first,_=sea.sample(a,3.2);second,_=sea.sample(b,3.2)
    assert not np.allclose(first[:,1],second[:,1])


@pytest.mark.parametrize('heading',[0.,np.pi/2,.31])
def test_exact_components_time_and_analytic_normals(heading):
    a=components(direction_rad=heading);saved=copy.deepcopy(a);sea=OceanSurface('LOW')
    points,normals=sea.sample(a,4.2)
    chosen=points[::101];w=np.array(a['omega']);amp=np.array(a['amplitudes']);phase=np.array(a['phases'])
    d=chosen[:,0]*np.cos(heading)+chosen[:,2]*np.sin(heading)
    expected=np.cos(w*4.2-d[:,None]*(w*w/9.80665)+phase)@amp
    np.testing.assert_allclose(chosen[:,1],expected,rtol=0,atol=1e-13)
    np.testing.assert_allclose(np.linalg.norm(normals,axis=1),1,atol=1e-14)
    assert a==saved
    later,_=sea.sample(a,4.3);assert not np.allclose(points[:,1],later[:,1])
    repeated,_=sea.sample(a,4.2);np.testing.assert_array_equal(repeated,points)


def test_heading_rotates_spatial_field():
    sea=OceanSurface('LOW');a=components();first,_=sea.sample(a,2.)
    a['direction_rad']=np.pi/2;second,_=sea.sample(a,2.);n=int(np.sqrt(len(first)))
    np.testing.assert_allclose(first[:,1].reshape(n,n).T,second[:,1].reshape(n,n),atol=1e-12)


@pytest.mark.parametrize('quality',list(QUALITY))
def test_quality_mesh_and_waterline(quality):
    sea=OceanSurface(quality);assert np.all(sea.vertices[:,1]==0)
    assert len(sea.vertices)==(QUALITY[quality]+32)**2
    assert sea.indices.min()==0 and sea.indices.max()==len(sea.vertices)-1
    hull,_,deck,_=hull_mesh();assert hull[:,1].min()<0<deck[:,1].min()
    assert np.ptp(hull[:,0])==17


def test_dish_is_paraboloid_opening_along_actual_forward():
    vertices,indices=reflector_mesh();assert len(vertices)>3000
    np.testing.assert_allclose(vertices[:,0],(vertices[:,1]**2+vertices[:,2]**2)/(4*.42),atol=1e-15)
    assert indices.max()==len(vertices)-1


@pytest.mark.parametrize('unit,value,expected',[('rad',np.pi,180.),('rad/s',np.pi/2,90.),('A',.001,.001),('N m',.2,.2),('V',24.,24.),('m',.3,.3)])
def test_display_conversion_only(unit,value,expected):
    assert to_display(value,unit)==pytest.approx(expected,abs=1e-14)
    assert from_display(expected,unit)==pytest.approx(value,abs=1e-14)
    assert display_unit(unit) in ('deg','deg/s','A','N·m','V','m')


def test_friendly_labels_all_registry_fields():
    assert property_label('hs_m')=='Significant Wave Height (Hs)'
    assert property_label('tp_s')=='Peak Period (Tp)'
    for definition in REGISTRY.values():
        for spec in definition.parameters:assert '_' not in property_label(spec.name)


def test_display_serialization_and_physics_separation(tmp_path):
    project=new_project();project.duration_s=.02
    before=SimulationEngine(.002,.02).run(build_scenario(project))
    graph=project.graph.model_dump()
    project.display.update(quality='HIGH',show_hud=False,shadows=False,world_axes=True)
    path=tmp_path/'display.msatproj';save_project(project,path);after=load_project(path)
    assert after.graph.model_dump()==graph
    assert display_settings(after.display)['quality']=='HIGH'
    assert SimulationEngine(.002,.02).run(build_scenario(after))==before
    assert display_settings({'quality':'bogus','shadows':'false'})['shadows'] is True


def test_default_routes_avoid_all_node_interiors():
    project=new_project();pos=layout_positions(project.graph.components)
    rectangles=[(*v,256,144) for v in pos.values()]
    for e in project.graph.connections:
        source=next(c for c in project.graph.components if c.id==e.source);target=next(c for c in project.graph.components if c.id==e.target)
        out=[p.name for p in REGISTRY[source.type].ports if p.direction=='out'];inp=[p.name for p in REGISTRY[target.type].ports if p.direction=='in']
        start=(pos[e.source][0]+256,pos[e.source][1]+32+24*out.index(e.source_port))
        end=(pos[e.target][0],pos[e.target][1]+32+24*inp.index(e.target_port))
        route=orthogonal_route(start,end,rectangles);assert route
        for a,b in zip(route,route[1:]):
            assert a[0]==b[0] or a[1]==b[1]
            for x,y,w,h in rectangles:
                if a[0]==b[0]:assert not (x<a[0]<x+w and max(min(a[1],b[1]),y)<min(max(a[1],b[1]),y+h))
                else:assert not (y<a[1]<y+h and max(min(a[0],b[0]),x)<min(max(a[0],b[0]),x+w))


def test_asset_provenance_is_present():
    assert (Path(__file__).resolve().parents[1]/'docs/ASSET_PROVENANCE.md').is_file()


def test_water_tint_foam_bounded_and_display_only():
    from marine_sat_sim.application.visual_geometry import water_colors
    a=components();sea=OceanSurface('LOW');vertices,normals=sea.sample(a,2.)
    before=vertices.copy();colors=water_colors(vertices,normals,a,True)
    assert colors.shape==(len(vertices),4)
    assert np.all((colors>=0)&(colors<=1));assert np.all(colors[:,3]==1)
    np.testing.assert_array_equal(vertices,before)
    assert np.mean(np.max(colors[:,:3],axis=1)>.5)<.1


def test_calm_sea_has_no_foam_or_motion():
    from marine_sat_sim.application.visual_geometry import water_colors
    a=replay_wave_components({'configuration':{'waves':dict(hs_m=0.,tp_s=7.,bins=128,seed=42)}})
    vertices,normals=OceanSurface('LOW').sample(a,100.)
    assert np.all(vertices[:,1]==0)
    np.testing.assert_array_equal(water_colors(vertices,normals,a,True),water_colors(vertices,normals,a,False))


def test_original_detail_meshes_are_finite():
    from marine_sat_sim.application.visual_geometry import bevelled_box,reflector_rim,rail_mesh
    for vertices,indices in [bevelled_box(6.2,1.6,3.4),reflector_rim()]:
        assert np.all(np.isfinite(vertices));assert indices.min()==0;assert indices.max()==len(vertices)-1
    assert np.all(np.isfinite(rail_mesh()))

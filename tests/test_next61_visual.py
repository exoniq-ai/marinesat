"""NEXT-6.1 acquired visuals: display-only, fallback-safe, no physics mutation."""
import numpy as np
from marine_sat_sim.application.visual_geometry import (
    production_hull, production_dish, hull_mesh, wake_layers_ned, resolved_sky_path,
    acquired_vessel_npz, load_triangle_npz)
from marine_sat_sim.application.visual_catalog import production_visuals
from marine_sat_sim.application.modular import composition_summary
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine


def _row():
    return {**{f'vessel_{x}_m':0. for x in ['surge','sway','heave']},
            **{f'vessel_{x}_rad':0. for x in ['roll','pitch','yaw']},
            'antenna_azimuth_rad':.2,'antenna_elevation_rad':.3,
            'target_azimuth_rad':1.1,'target_elevation_rad':.05}


def test_archived_cc0_carola_exists_but_is_not_the_live_hull():
    hull=production_hull()
    assert hull['acquired'] is False
    archived=acquired_vessel_npz()
    if archived.is_file():
        loaded=load_triangle_npz(archived)
        assert loaded is not None
        assert abs(float(np.ptp(loaded[0][:,0]))-17)<0.05
        assert hull.get('archived_cc0') is True


def test_production_hull_is_seventeen_metres_and_crosses_waterline():
    hull=production_hull()
    assert hull['vertices'].shape[1]==3 and len(hull['indices'])>=3
    assert abs(float(np.ptp(hull['vertices'][:,0]))-17)<0.05
    assert hull['vertices'][:,1].min()<0<hull['vertices'][:,1].max()
    v,_,_,_=hull_mesh()
    assert np.ptp(v[:,0])==17


def test_production_dish_fallback_or_acquired_is_finite():
    dish=production_dish()
    assert np.all(np.isfinite(dish['vertices']))
    assert dish['indices'].max()<len(dish['vertices'])


def test_catalog_checksums_are_valid_when_acquired():
    catalog=production_visuals()
    assert 'NOT S175' in catalog['vessel'].attribution
    assert 'NOT OEM' in catalog['antenna'].attribution
    for asset in catalog.values():
        assert asset.status=='VISUAL_ONLY' and asset.gates_s_t=='DEFERRED'
        if asset.checksum_sha256:
            assert len(asset.checksum_sha256)==64


def test_composition_exposes_visual_physical_hydro_split():
    text=composition_summary(new_project())
    assert 'Visual Vessel' in text and 'Physical Vessel' in text and 'Hydrodynamic Model' in text
    assert text['Visual Vessel'] != text['Physical Vessel'] or 'NOT S175' in text['Visual Vessel']
    assert 'VesselVisualAsset != VesselDefinition' in text['Visual Assets']


def test_layered_wake_does_not_mutate_pose():
    row=_row();saved=dict(row)
    sheet,core=wake_layers_ned(row,1.1,'MEDIUM')
    assert np.all(np.isfinite(sheet[0])) and np.all(np.isfinite(core[0]))
    assert row==saved


def test_sky_probe_path_is_a_file_or_honest_fallback():
    path=resolved_sky_path()
    assert path.name in ('kloofendal_43d_clear_puresky.png','marine_sky.png')


def test_display_quality_still_does_not_change_physics():
    p=new_project();p.duration_s=.02
    before=SimulationEngine(.002,.02).run(build_scenario(p))
    p.display.update(quality='HIGH',foam=True)
    after=SimulationEngine(.002,.02).run(build_scenario(p))
    assert after==before

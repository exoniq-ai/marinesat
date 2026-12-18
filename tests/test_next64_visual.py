"""NEXT-6.4 visual contracts. Display-only; no physics mutation."""
import numpy as np
from marine_sat_sim.application.visual_geometry import (
    hull_mesh, hull_mesh_v2, production_hull, contact_system_vessel,
    engineering_wake_layers_ned, VISUAL_WAKE_CLASSIFICATION)
from marine_sat_sim.application.visual_catalog import production_visuals
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine


def _row():
    return {**{f'vessel_{x}_m': 0. for x in ['surge', 'sway', 'heave']},
            **{f'vessel_{x}_rad': 0. for x in ['roll', 'pitch', 'yaw']},
            'antenna_azimuth_rad': .2, 'antenna_elevation_rad': .3,
            'target_azimuth_rad': 1.1, 'target_elevation_rad': .05}


def test_v2_hull_is_seventeen_metres_and_not_s175():
    v, i, deck, _ = hull_mesh_v2()
    assert abs(float(np.ptp(v[:, 0])) - 17) < 1e-6
    assert v[:, 1].min() < 0 < deck[:, 1].min()
    assert len(v) > len(hull_mesh()[0])
    hull = production_hull()
    assert hull['visual_id'] == 'visual.vessel.generic-research-v3'
    assert hull['fallback'] == 'procedural.loft.hull_mesh'
    assert hull['acquired'] is False
    cat = production_visuals()
    assert 'GENERIC_RESEARCH_VESSEL_VISUAL_V3' in cat['vessel'].attribution
    assert 'NOT S175' in cat['vessel'].attribution
    assert 'NOT OEM' in cat['antenna'].attribution
    v2, _, _, _ = hull_mesh_v2()
    assert abs(float(np.ptp(v2[:, 0])) - 17) < 1e-6


def test_contact_patches_are_not_a_solid_belt():
    slow_v, slow_i, _ = contact_system_vessel(0.)
    fast_v, fast_i, _ = contact_system_vessel(4.)
    assert slow_i.max() < len(slow_v)
    assert float(np.ptp(fast_v[:, 0])) >= float(np.ptp(slow_v[:, 0])) - 1e-9
    assert abs(slow_v[:, 1].mean()) < 0.2


def test_wake_patches_scale_with_speed_and_stay_visual_only():
    row = _row(); saved = dict(row)
    zero = engineering_wake_layers_ned(row, 0.05, 'MEDIUM')
    cruise = engineering_wake_layers_ned(row, 4.0, 'MEDIUM')
    assert zero['classification'] == VISUAL_WAKE_CLASSIFICATION
    assert cruise['gate'] > zero['gate']
    assert float(np.ptp(cruise['diverging'][0][:, 0])) > float(np.ptp(zero['diverging'][0][:, 0]))
    assert row == saved


def test_visual_v2_does_not_change_physics():
    p = new_project(); p.duration_s = .02
    before = SimulationEngine(.002, .02).run(build_scenario(p))
    p.display.update(quality='HIGH', particle_foam=True, visual_illustrated_speed_m_s=3.2)
    after = SimulationEngine(.002, .02).run(build_scenario(p))
    assert after == before

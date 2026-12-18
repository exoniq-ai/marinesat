"""NEXT-6.5 visual contracts. Display-only; no physics mutation."""
import numpy as np
from marine_sat_sim.application.visual_geometry import (
    hull_mesh_v3, production_hull, production_dish, contact_system_vessel,
    stern_source_foam)
from marine_sat_sim.application.visual_antenna import (
    radome_v2_mesh, thick_reflector_v2, feed_assembly_v2, circular_deck_mesh,
    az_column_mesh, EL_PIVOT_Y, DISH_OFFSET)
from marine_sat_sim.application.visual_catalog import production_visuals
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine


def test_v3_hull_seventeen_metres_chine_not_s175():
    v, i, deck, _ = hull_mesh_v3()
    assert abs(float(np.ptp(v[:, 0])) - 17) < 1e-6
    assert v[:, 1].min() < 0 < deck[:, 1].min()
    assert i.max() < len(v)
    hull = production_hull()
    assert hull['visual_id'] == 'visual.vessel.generic-research-v3'
    cat = production_visuals()
    assert 'GENERIC_MARITIME_STABILIZED_DISH_VISUAL_V2' in cat['antenna'].attribution
    assert 'NOT OEM' in cat['antenna'].attribution
    assert cat['antenna'].visual_asset_id == 'visual.antenna.generic-maritime-stabilized-v2'


def test_thick_reflector_has_depth_and_radome_is_opaque_shell():
    dv, di = thick_reflector_v2()
    assert float(np.ptp(dv[:, 0])) > 0.25
    assert di.max() < len(dv)
    dish = production_dish()
    assert dish['visual_id'] == 'visual.antenna.generic-maritime-stabilized-v2'
    rv, ri = radome_v2_mesh()
    assert rv[:, 1].max() - rv[:, 1].min() > 1.4
    fv, fi = feed_assembly_v2()
    assert len(fv) > 20
    deck, _ = circular_deck_mesh()
    assert float(np.hypot(deck[:, 0], deck[:, 2]).max()) > 1.0
    col, _ = az_column_mesh()
    # Column is a vertical pedestal — it must not occupy the dish aperture.
    assert float(np.hypot(col[:, 0], col[:, 2]).max()) < 0.40
    assert float(col[:, 1].max()) > 0.55
    assert EL_PIVOT_Y > 0.5
    assert DISH_OFFSET[0] > 0.15 and DISH_OFFSET[1] > 0.20


def test_contact_is_bow_and_stern_not_full_belt():
    v, i, _ = contact_system_vessel(3.5, quality='HIGH')
    xs = v[:, 0]
    # Midships should not dominate the foam span.
    mid = np.mean((xs > -2) & (xs < 2))
    assert mid < 0.55
    sv, si, sc = stern_source_foam(3.5)
    assert sv[:, 0].max() < -7.5
    assert sc.shape[0] == len(sv)


def test_visual_v3_does_not_change_physics():
    p = new_project(); p.duration_s = .02
    before = SimulationEngine(.002, .02).run(build_scenario(p))
    p.display.update(quality='HIGH', particle_foam=True, visual_illustrated_speed_m_s=3.2, radome_visible=False)
    after = SimulationEngine(.002, .02).run(build_scenario(p))
    assert after == before

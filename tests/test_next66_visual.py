"""NEXT-6.6 visual contracts. Display-only; no physics mutation."""
import numpy as np
from marine_sat_sim.application.visual_antenna import (
    az_column_mesh, heatsink_mesh, cable_loops_mesh, el_yoke_mesh,
    EL_PIVOT_Y, DISH_OFFSET)
from marine_sat_sim.application.visual_catalog import production_visuals
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine


def test_heatsink_is_horizontal_fin_module_not_column_drum():
    hv, hi = heatsink_mesh()
    assert hi.max() < len(hv)
    span = hv.max(axis=0) - hv.min(axis=0)
    assert span[1] > 0.18
    assert span[0] > 0.20 and span[2] > 0.25
    ys = np.unique(np.round(hv[:, 1], 3))
    assert len(ys) >= 12
    col, _ = az_column_mesh()
    assert float(np.hypot(col[:, 0], col[:, 2]).max()) < 0.40
    assert float(col[:, 1].max()) > 0.55
    assert EL_PIVOT_Y > 0.5
    assert DISH_OFFSET[0] > 0.15 and DISH_OFFSET[1] > 0.20


def test_cable_harness_and_el_gearbox_present():
    cv, ci = cable_loops_mesh()
    assert ci.max() < len(cv)
    assert len(cv) > 400
    yv, yi = el_yoke_mesh()
    assert yi.max() < len(yv)
    assert float(yv[:, 1].max()) > EL_PIVOT_Y
    cat = production_visuals()
    assert 'NOT OEM' in cat['antenna'].attribution
    assert cat['antenna'].visual_asset_id == 'visual.antenna.generic-maritime-stabilized-v2'
    assert 'horizontal-fin' in cat['antenna'].attribution


def test_next66_visual_does_not_change_physics():
    p = new_project(); p.duration_s = .02
    before = SimulationEngine(.002, .02).run(build_scenario(p))
    p.display.update(quality='HIGH', particle_foam=True, visual_illustrated_speed_m_s=3.2, radome_visible=False)
    after = SimulationEngine(.002, .02).run(build_scenario(p))
    assert after == before

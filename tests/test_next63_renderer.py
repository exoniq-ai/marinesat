"""NEXT-6.3 renderer architecture contracts. Display-only; no physics mutation."""
from pathlib import Path
import numpy as np
from marine_sat_sim.application.presentation import display_settings
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.modular import composition_summary
from marine_sat_sim.application.renderer import (
    create_renderer, PRODUCTION_BACKEND, QtQuick3DRenderer)
from marine_sat_sim.application.render_scene_state import (
    default_render_scene_state, from_simulation_row, state_fingerprint)
from marine_sat_sim.application.visual_geometry import production_hull, hull_mesh
from marine_sat_sim.application.visual_mesh import (
    load_obj, normalize_external_visual_mesh, PREFERRED_INTERCHANGE, SUPPORTED_FORMATS,
    write_foam_sprite)
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine

ROOT = Path(__file__).resolve().parents[1]
# The unmodified Kenney model is repository content (it is not shipped in the wheel), so it is read from the checkout.
KENNEY_OBJ = ROOT / 'src/marine_sat_sim/resources/assets/visual-acquired/original/kenney_watercraft-pack/Models/OBJ format/ship-small.obj'


def test_production_backend_is_qt_quick_3d():
    assert PRODUCTION_BACKEND == 'qt_quick_3d'
    assert display_settings({})['render_backend'] == 'qt_quick_3d'
    assert display_settings({'render_backend': 'vtk'})['render_backend'] == 'qt_quick_3d'
    assert display_settings({'particle_foam': False})['particle_foam'] is False


def test_create_renderer_rejects_unapproved_backends():
    try:
        create_renderer('vtk_pyvista')
        assert False
    except ValueError as exc:
        assert 'qt_quick_3d' in str(exc)
    renderer = create_renderer()
    assert isinstance(renderer, QtQuick3DRenderer)
    assert renderer.status == 'PRODUCTION'


def test_render_state_is_independent_of_physics_row_identity():
    p = new_project()
    p.duration_s = 0.02
    row = SimulationEngine(0.002, 0.02).run(build_scenario(p))[-1]
    saved = dict(row)
    a = from_simulation_row(row, visual_vessel_id='visual.vessel.research-loft-17m')
    b = from_simulation_row(row, visual_vessel_id='visual.vessel.research-loft-17m')
    assert state_fingerprint(a) == state_fingerprint(b)
    ra, rb = create_renderer(), create_renderer()
    ra.set_scene_state(a)
    rb.set_scene_state(b)
    assert ra.last_state()['antenna_azimuth_rad'] == rb.last_state()['antenna_azimuth_rad']
    assert ra.last_state()['antenna_elevation_rad'] == rb.last_state()['antenna_elevation_rad']
    assert row == saved


def test_visual_mesh_import_does_not_replace_physical_hull():
    assert PREFERRED_INTERCHANGE == 'gltf'
    assert SUPPORTED_FORMATS['obj'] == 'SUPPORTED'
    assert SUPPORTED_FORMATS['stl'] == 'LIMITED'
    hull = production_hull()
    assert hull['acquired'] is False
    loft_v, _, _, _ = hull_mesh()
    assert abs(float(np.ptp(loft_v[:, 0])) - 17) < 1e-12
    assert KENNEY_OBJ.is_file()
    v, faces = load_obj(KENNEY_OBJ)
    n = normalize_external_visual_mesh(v, length_m=17.0)
    assert abs(float(np.ptp(n[:, 0])) - 17) < 1e-4
    assert faces.max() < len(v)
    assert 's175' not in str(KENNEY_OBJ).lower()


def test_particle_foam_sprite_is_generated_not_licensed_art():
    path = write_foam_sprite(ROOT / 'src/marine_sat_sim/gui/assets/foam_sprite.png')
    assert path.is_file() and path.stat().st_size > 80
    header = path.read_bytes()[:8]
    assert header == b'\x89PNG\r\n\x1a\n'


def test_visual_identities_remain_replaceable_without_science_change():
    text = composition_summary(new_project())
    assert 'Visual Vessel' in text and 'Physical Vessel' in text
    assert 'Antenna Visual' in text
    state = default_render_scene_state()
    state['visual_vessel_id'] = 'visual.vessel.future-licensed-mesh'
    state['visual_antenna_id'] = 'visual.antenna.future-licensed-mesh'
    assert 'VesselDefinition' not in state['visual_vessel_id']
    p = new_project()
    p.duration_s = 0.02
    p.display.update(render_backend='qt_quick_3d', particle_foam=True)
    before = SimulationEngine(0.002, 0.02).run(build_scenario(p))
    p.display.update(particle_foam=False, visual_illustrated_speed_m_s=4.0)
    after = SimulationEngine(0.002, 0.02).run(build_scenario(p))
    assert after == before

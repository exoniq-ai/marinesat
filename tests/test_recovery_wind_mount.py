"""Wind sensor is bolted to the real yardarm: geometry checked against the vessel mesh itself."""
import math

import numpy as np
import pytest

from marine_sat_sim.visualization import wind_instrument as wi
from marine_sat_sim.visualization.research_vessel_mesh import runtime_cache


def _mesh():
    path = runtime_cache()
    if not path.is_file():
        pytest.skip('runtime vessel mesh cache not present')
    d = np.load(path, allow_pickle=True)
    P = d['positions'].astype(float); T = d['triangles']
    c = P[T].mean(1)
    keep = (c[:, 0] > 6.5) & (c[:, 0] < 8.6) & (c[:, 1] > 9.0) & (c[:, 1] < 12.2) & (np.abs(c[:, 2]) < 2.3)
    return P[T[keep]]


def _ray(tris, origin, direction):
    """Nearest hit distance of a ray against triangles (Moller-Trumbore), inf if none."""
    o = np.asarray(origin, float); d = np.asarray(direction, float)
    v0, v1, v2 = tris[:, 0], tris[:, 1], tris[:, 2]
    e1, e2 = v1 - v0, v2 - v0; p = np.cross(d, e2); det = np.einsum('ij,ij->i', e1, p)
    ok = np.abs(det) > 1e-12; inv = np.where(ok, 1/np.where(ok, det, 1), 0)
    s = o - v0; u = np.einsum('ij,ij->i', s, p)*inv; q = np.cross(s, e1); v = (q@d)*inv
    t = np.einsum('ij,ij->i', e2, q)*inv
    hit = ok & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t > -1e-6)
    return float(t[hit].min()) if hit.any() else math.inf


def test_yard_planform_constants_match_the_mesh():
    tris = _mesh()
    for kind, side in wi.SIDES.items():
        m = np.asarray(wi.mount_point(kind))
        # Straight down from just above the yard: the first surface is the yard top at YARD_TOP_Y.
        assert _ray(tris, m + [0, .05, 0], (0, -1, 0)) == pytest.approx(.05, abs=2e-3)
        # Straight up from below: the first surface is the yard underside.
        assert _ray(tris, m + [0, -(wi.YARD_TOP_Y - wi.YARD_BOTTOM_Y) - .05, 0], (0, 1, 0)) == pytest.approx(.05, abs=2e-3)


def test_base_plate_and_bolts_sit_on_the_yard_not_in_air():
    tris = _mesh()
    for kind in wi.SIDES:
        m = np.asarray(wi.mount_point(kind)); hx, hz = wi.PLATE[0]/2 - .002, wi.PLATE[2]/2 - .002
        for dx in (-hx, hx):
            for dz in (-hz, hz):                                  # every plate corner rests on yard material
                assert _ray(tris, m + [dx, .02, dz], (0, -1, 0)) == pytest.approx(.02, abs=2e-3), (kind, dx, dz)
        for bx, bz in wi.BOLTS:                                   # bolts pass through the yard plate
            assert _ray(tris, m + [bx, .02, bz], (0, -1, 0)) == pytest.approx(.02, abs=2e-3)


def test_cable_ends_at_the_mast_face_and_never_hangs_in_air():
    tris = _mesh()
    for kind, side in wi.SIDES.items():
        path = wi.cable_path(kind); sign = 1. if side == 'starboard' else -1.
        end = path[-1]
        # The cable ends inside the 30 mm cable gland on the mast side face: a ray inward hits the mast within 30 mm.
        assert _ray(tris, end, (0, 0, -sign)) < .030
        # Cable samples on the yard rest on the yard top (support within 2 mm below the cable surface).
        m = np.asarray(wi.mount_point(kind)); supported = 0
        for p in path:
            if wi.YARD_TOP_Y < p[1] < wi.YARD_TOP_Y + .02 and abs(p[2]) < abs(m[2]) - .08 and abs(p[2]) > .15:
                gap = _ray(tris, p, (0, -1, 0)) - wi.CABLE_RADIUS_M
                assert -1e-3 < gap < 2e-3, (kind, p, gap); supported += 1
        assert supported >= 20


def test_mount_report_and_hierarchy():
    r = wi.mount_report()
    for kind, q in r.items():
        assert q['base_plate_gap_m'] == 0 and q['under_plate_gap_m'] == 0
        assert q['plate_inside_yard_margin_m'] > .02 and q['bolt_inside_yard_margin_m'] > .04
        assert q['connector_to_plug_m'] < 1e-9 and q['cable_start_to_plug_m'] < 1e-9 and q['cable_end_to_gland_m'] < 1e-9
        assert q['gland_on_mast_face_m'] < 1e-9 and q['gland_inside_mast_x']
        assert q['clearance_to_nav_light_m'] > .2 and q['sensor_top_y'] < q['radar_bottom_y'] - .5
    parts = wi.instrument_parts()
    for kind in wi.SIDES:
        a = parts['anchors'][kind]
        for name in ('MAST_MOUNT', 'BASE_INTERFACE', 'SENSOR_AXIS', 'ELECTRICAL_CONNECTOR', 'FASTENER_POINTS'):
            assert name in a
        assert ('ANEMOMETER_AXIS' if kind == 'anemometer' else 'WIND_VANE_AXIS') in a
    assert parts['rotor_hub_height'] == pytest.approx(a['WIND_VANE_AXIS'][0][1] + .01)
    assert wi.DISPLAY_SCALE == 1.0 and wi.rotor_rate(11.) == pytest.approx(11./(3*.11))


def test_antenna_platform_foot_has_no_gap_to_the_roof():
    from marine_sat_sim.visualization.antenna_platform import FOOT_RADIUS, ROOF_CONTACT_Y
    from marine_sat_sim.visualization.research_vessel_mesh import mount_local_m, runtime_cache
    path = runtime_cache()
    if not path.is_file():
        pytest.skip('runtime vessel mesh cache not present')
    d = np.load(path, allow_pickle=True); P = d['positions'].astype(float); T = d['triangles']; c = P[T].mean(1)
    x0, _, z0 = mount_local_m()
    tris = P[T[(np.abs(c[:, 0] - x0) < 3) & (c[:, 1] > 2) & (c[:, 1] < 6) & (np.abs(c[:, 2] - z0) < 3)]]
    for r in np.linspace(0., FOOT_RADIUS, 5):
        for a in np.linspace(0., 2*np.pi, 16, endpoint=False):
            roof = 5. - _ray(tris, (x0 + r*np.cos(a), 5., z0 + r*np.sin(a)), (0, -1, 0))
            assert ROOF_CONTACT_Y <= roof + 1e-6 and roof - ROOF_CONTACT_Y < .11     # foot bottom never above the roof

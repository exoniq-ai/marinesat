"""MECHANICAL / 3D integrity of the antenna assembly AS THE GUI RENDERS IT. Presentation QA only.

Audits engineering_bench.structure() minus the parts routed to the replaceable-component meshes
(mount_audit.rendered_inventory) plus the installed replaceable hardware at default scale
(mount_audit.hardware_solids). Revolved parts are judged exactly (mount_audit revolve records),
fasteners by an exact washer-seat test. All lengths are DESIGN UNITS: 1 unit = SCALE m = 6 mm.
"""
import math

import numpy as np
import pytest

from marine_sat_sim.visualization import antenna_geometry as ag
from marine_sat_sim.visualization import attachments as at
from marine_sat_sim.visualization import engineering_bench as eb
from marine_sat_sim.visualization import mount_audit as ma
from marine_sat_sim.visualization.component_identity import PART_ROLES

EL_GROUPS = {'DISH_BACK_STRUCTURE', 'PARABOLIC_REFLECTOR', 'FEED_SUPPORT', 'FEED_HORN', 'RF_ELECTRONICS'}


@pytest.fixture(scope='module')
def rendered():
    return ma.rendered_inventory(eb.structure())


@pytest.fixture(scope='module')
def hardware_rows(rendered):
    return ma.hardware_audit(rendered)


def _parts(inventory, name):
    return [p for p in inventory if p['name'] == name]


def _one(inventory, name):
    found = _parts(inventory, name)
    assert found, name
    return found[0]


# ------------------------------------------------------------------ D-17 / D-15 audit tool
def test_rendered_structure_has_no_floating_or_penetrating_part(rendered):
    assert not any(p['name'] in PART_ROLES for p in rendered)             # unrendered proxies excluded
    report = ma.audit(rendered); s = ma.summary(report)
    assert s['audited'] >= 80 and s['FLOATING'] == 0 and s['PENETRATION'] == 0, s['defects']
    assert sum(1 for r in report if _one(rendered, r['name'])['method'] == 'revolve') >= 25   # revolves are audited now


def test_default_assembly_audit_stays_clean():
    s = ma.summary(ma.audit(ag.build_assembly().inventory))
    assert s['FLOATING'] == 0 and s['PENETRATION'] == 0, s['defects']


def test_revolve_records_are_exact():
    a = ag.build_assembly()
    horn = _one(a.inventory, 'Feed horn flare')
    assert horn['revolve']['axis'] == pytest.approx((1., 0., 0.)) and horn['revolve']['profile'][0] == (10., 83.)
    boss = _one(a.inventory, 'EL bearing boss')
    assert boss['ring'] == (0., 25., 0., 18.) and boss['revolve']['origin'][2] == pytest.approx(ag.PIVOT_Z)


def test_hardware_solids_match_the_rendered_hardware_meshes():
    """mount_audit.HARDWARE_SOLIDS (bolts omitted) must envelope engineering_bench.hardware()."""
    for role in at.ROLES:
        V = np.concatenate([np.asarray(v) for v, _, _ in eb.hardware(role).values()])
        design = (eb.QT.T @ (V*at.BASE_SIZE).T).T/eb.SCALE + at.to_design(at.seat_origin(role))
        solids = ma.hardware_solids(role)
        lo = np.min([s['bbox_lo'] for s in solids], 0); hi = np.max([s['bbox_hi'] for s in solids], 0)
        assert np.all(np.abs(design.min(0)-lo) <= 1.5) and np.all(np.abs(design.max(0)-hi) <= 1.5), role


def test_installed_hardware_seats_on_its_fixed_seat_and_is_never_buried(hardware_rows):
    for role in at.ROLES:
        seats = [r for r in hardware_rows if r['role'] == role and r['is_seat']]
        assert seats and all(r['kind'] == 'FACE' and r['value'] <= ma.TOLERANCE_UNITS for r in seats), (role, seats)
    for r in hardware_rows:
        if r['kind'] == 'PENETRATION':
            assert False, r
        if r['kind'] in ('EMBEDDED', 'COARSE'):
            assert r['value'] <= 2., r                                    # D-07: nothing buried > 2 units


STATIONARY_GROUPS = {'PEDESTAL_BASE', 'DECK_MOUNT', 'STATIC_ELECTRONICS', 'CABLE_GUIDES'}
CATEGORY_ROLES = {'MOTOR': ('az_motor', 'el_motor'), 'GEARBOX': ('gearbox',), 'ENCODER': ('encoder',),
                  'IMU': ('imu',), 'CURRENT SENSOR': ('current_sensor',)}


def _installable():
    """Every installable variant of every replaceable role: the generic catalog (motor baseline/
    higher_k(motor-b)/lower_inertia(motor-c) on BOTH motor seats, gearbox 8(-b)/10/12(-c), encoders,
    IMUs, current sensors) and the 11 class-A real definitions."""
    from marine_sat_sim.components.catalog import generic_catalog
    from marine_sat_sim.application.component_extension import real_definitions
    defs = [d for d in generic_catalog().definitions.values() if d.category in CATEGORY_ROLES]
    defs += list(real_definitions().values())
    return [(role, d) for d in defs for role in CATEGORY_ROLES[d.category]]


def _variant_rows(rendered, role, d):
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.components.service import replace
    from marine_sat_sim.visualization.bench_components import component_nodes
    nodes = component_nodes(replace(new_project(), role, d, 'audit'), [0., 0., 0.], 0., 0)
    scales = {n['kind']: tuple(float(x) for x in at.scale_of(n)) for n in nodes if n.get('instanceId')}
    roles = sorted(scales)
    return nodes, scales, roles, ma.hardware_audit(rendered, roles, scales=scales)


def test_every_installable_variant_fits_the_fixed_structure(rendered):
    """CHANGE COMPONENT, the SAME rule as examples/red_team_probe.py check_i4: for every installed role
    every is_seat row is FACE within TOLERANCE_UNITS (else FLOATING), no PENETRATION, no EMBEDDED/COARSE
    > 2 design units. Each variant at its real display scale (attachments.scale_of of the
    bench_components node). No exemption: a gearbox whose flange is smaller than the saddle bore seats
    in the generated 'AZ gearbox adapter ring'. Also: rotating hardware never embeds in stationary
    structure (only the pinion may meet the ring gear) and attachment_report stays all-PASS."""
    cases = _installable()
    assert len(cases) >= 17 + 11
    for role, d in cases:
        nodes, scales, roles, rows = _variant_rows(rendered, role, d)
        tag = (d.id, role, scales.get(role))
        for r_ in roles:
            seats = [x for x in rows if x['role'] == r_ and x['is_seat']]
            assert seats and all(x['kind'] == 'FACE' and x['value'] <= ma.TOLERANCE_UNITS for x in seats), (tag, r_, seats)
        for x in rows:
            assert x['kind'] != 'PENETRATION', (tag, x)
            assert not (x['kind'] in ('EMBEDDED', 'COARSE') and x['value'] > 2.), (tag, x)
            if x['role'] in at.ROTATING and x['group'] in STATIONARY_GROUPS and not x['is_shaft']:
                assert x['kind'] in ('FACE', 'EDGE') and x['value'] <= ma.TOLERANCE_UNITS, (tag, x)
        report = at.attachment_report(nodes, at.cable_states(nodes))
        assert len(report) == 53 and all(c['passed'] for c in report), (tag, [c for c in report if not c['passed']])


def test_generated_gearbox_adapter_is_seated_for_every_gearbox_variant(rendered):
    """The fixed adapter generated per variant: top face on the AZ motor saddle (FACE), screws seated on
    the saddle top and clear of every motor flange, nothing buried, fixed mesh topology."""
    gearboxes = [(r, d) for r, d in _installable() if r == 'gearbox']
    assert len(gearboxes) >= 6
    counts = set()
    for role, d in gearboxes:
        _, scales, _, _ = _variant_rows(rendered, role, d)
        rows = ma.adapter_audit(rendered, scales['gearbox'])
        assert any(p == 'AZ motor saddle' and k == 'FACE' and v <= ma.TOLERANCE_UNITS for p, k, v in rows), (d.id, rows)
        assert all(k != 'PENETRATION' and not (k in ('EMBEDDED', 'COARSE') and v > 2.) for _, k, v in rows), (d.id, rows)
        spec = ag.gearbox_adapter(scales['gearbox']); assert spec['inner'] < spec['outer']
        mesh = ag.gearbox_adapter_mesh(scales['gearbox']); counts.add((len(mesh.vertices), len(mesh.triangles)))
    assert len(counts) == 1
    screws = [w for w in ma.washer_seats(rendered) if w['name'] == 'AZ gearbox adapter screw']
    assert len(screws) == 4 and all(w['status'] == 'FACE' and w['seat'] == 'AZ motor saddle' for w in screws)
    for role, d in _installable():
        if role != 'az_motor':
            continue
        _, scales, _, _ = _variant_rows(rendered, role, d)
        flange = next(h for h in ma.hardware_solids('az_motor', scale=scales['az_motor']) if h['name'].endswith('mount flange'))
        r_flange = max(r for r, _ in flange['revolve']['profile'])
        cx, cy = ag.GEARBOX_ADAPTER['axis_point']
        for x, y in ag.GEARBOX_ADAPTER['FASTENER_POINTS']:                   # washer (1.45 r) clear of the flange rim
            assert math.hypot(x-cx, y-cy) - 1.45*ag.GEARBOX_ADAPTER['screw_radius'] > r_flange, (d.id, r_flange)


# ------------------------------------------------------------------ D-06 / D-12 fasteners
@pytest.mark.parametrize('which', ['rendered', 'assembly'])
def test_every_washer_is_seated_on_a_face(which, rendered):
    inventory = rendered if which == 'rendered' else ag.build_assembly().inventory
    seats = ma.washer_seats(inventory)
    assert len(seats) >= 100
    bad = [w for w in seats if w['status'] != 'FACE']
    assert not bad, bad[:5]


# ------------------------------------------------------------------ D-04 feed horn
def test_feed_horn_is_carried_by_its_cradle(rendered):
    horn = _one(rendered, 'Feed horn flare'); cradle = _one(rendered, 'Feed support cradle')
    inner, outer, x0, x1 = cradle['ring']
    for x in np.linspace(x0+.05, x1-.05, 9):
        assert ma._slice(horn['revolve']['profile'], x)[-1][1] == pytest.approx(inner, abs=1e-9)
    kind = ma.contact(horn, cradle)
    assert kind[0] == 'FACE' and len(kind) == 5 and kind[2] <= ma.TOLERANCE_UNITS     # radial fit


# ------------------------------------------------------------------ D-05 EL motor adapter
def test_el_motor_adapter_flange_is_seated_on_the_reducer_housing(rendered, hardware_rows):
    flange = _one(rendered, 'EL motor flange'); spigot = _one(rendered, 'EL motor flange spigot')
    housing = _one(rendered, 'Shared EL reducer housing')
    assert ma.contact(flange, spigot)[0] == 'FACE'
    assert ma.contact(spigot, housing)[0] in ('COARSE', 'EMBEDDED', 'FACE')
    # exact: the spigot end lies inside the r23 housing cylinder over its whole face
    r_end = max(r for r, _ in spigot['revolve']['profile'])
    end_x = spigot['revolve']['origin'][0]
    for dz in (-r_end, 0., r_end):
        assert ma._inside(housing, (end_x - 1e-3, -141., ag.PIVOT_Z + dz*.999), 0.)
    assert any(r['role'] == 'el_motor' and r['primitive'] == 'mount flange' and r['part'] == 'EL motor flange'
               and r['kind'] == 'FACE' for r in hardware_rows)


def test_el_coupling_engagement_is_kept():
    from test_modular_attachments import nodes_for
    from marine_sat_sim.application.project import new_project
    nodes = nodes_for(new_project())
    report = {c['pair']: c for c in at.attachment_report(nodes, at.cable_states(nodes))}
    assert all(c['passed'] for c in report.values())
    assert report['el_motor.OUTPUT_SHAFT <-> EL reducer input (engagement)']['value'] >= 3.
    assert report['az_motor.OUTPUT_SHAFT <-> AZ coupling (engagement)']['value'] >= 2.
    assert report['gearbox.OUTPUT_SHAFT <-> AZ driven axis (engagement)']['value'] >= 2.


# ------------------------------------------------------------------ D-11 IMU pad
def test_imu_pad_is_supported_and_clear_of_foundation_bolts(rendered, hardware_rows):
    pad = _one(rendered, 'IMU instrument pad'); leg = _one(rendered, 'IMU pad outboard leg')
    assert ma.contact(pad, _one(rendered, 'Machined base flange'))[0] == 'FACE'
    assert ma.contact(pad, leg)[0] == 'FACE'
    assert ma.contact(leg, _one(rendered, 'Deck load-spreading plate'))[0] == 'FACE'
    for w in (p for p in rendered if p['name'].endswith(' washer') or p['name'].endswith(' hex')):
        assert np.any(ma._axis_gaps(w, pad) > 0.), w['name']
    assert pad['bbox_hi'][2] == pytest.approx(at.SEATS['imu'][2])               # seat on the pad top


# ------------------------------------------------------------------ D-09 travel stops
def _rotate_el(points, el):
    c, s = math.cos(el), math.sin(el); q = points.copy(); x = points[:, 0]; z = points[:, 2]-ag.PIVOT_Z
    q[:, 0] = x*c - z*s; q[:, 2] = x*s + z*c + ag.PIVOT_Z
    return q


def _depth_into(points, box):
    lo, hi = np.asarray(box['bbox_lo']), np.asarray(box['bbox_hi'])
    return float(np.minimum(points-lo, hi-points).min(1).max())               # >0: inside by that much


def test_travel_stop_pads_are_reached_by_the_el_stage_at_both_limits(rendered):
    pads = _parts(rendered, 'Travel stop pad'); assert len(pads) == 4
    movers = [p for p in rendered if p['group'] in EL_GROUPS and p['method'] == 'box']
    grids = []
    for m in movers:
        lo, hi = np.asarray(m['bbox_lo']), np.asarray(m['bbox_hi'])
        grids.append(np.stack(np.meshgrid(*[np.linspace(lo[i], hi[i], 7) for i in range(3)], indexing='ij'), -1).reshape(-1, 3))
    def worst(el_deg):
        return [max(_depth_into(_rotate_el(g, math.radians(el_deg)), pad) for g in grids) for pad in pads]
    tol = ma.TOLERANCE_UNITS
    for el in (5., 30., 60., 85.):                                             # free travel: no stop touched
        assert all(d < -tol/2 for d in worst(el))
    at_low, at_high = worst(0.), worst(90.)
    assert sum(abs(d) <= 1e-6 for d in at_low) == 2 and sum(abs(d) <= 1e-6 for d in at_high) == 2
    assert sum(d > .5 for d in worst(-3.)) == 2 and sum(d > .5 for d in worst(93.)) == 2   # the stop acts
    for pad in pads:                                                          # pads are on fixed structure
        assert pad['group'] == 'ELEVATION_SUPPORT'
        assert any(ma.contact(pad, boss)[0] == 'FACE' for boss in _parts(rendered, 'EL bearing boss'))


# ------------------------------------------------------------------ D-07 AZ drive
def test_az_drive_hangs_on_a_visible_bracket(rendered, hardware_rows):
    for name in ('AZ motor saddle', 'AZ drive bracket arm', 'AZ gearbox hanger strap'):
        assert _parts(rendered, name), name
    arm = _one(rendered, 'AZ drive bracket arm'); cross = _one(rendered, 'Fork cross member')
    assert ma.contact(arm, cross)[0] == 'FACE'
    straps = [r for r in hardware_rows if r['role'] == 'gearbox' and r['primitive'] == 'mount plate'
              and r['part'] == 'AZ gearbox hanger strap']
    assert len(straps) == 2 and all(r['kind'] == 'FACE' and r['value'] == 0. for r in straps)
    assert 'AZ coupling flange' not in {p['name'] for p in rendered}
    # nothing rotating rests on stationary structure within the contact tolerance
    stationary = {'PEDESTAL_BASE', 'DECK_MOUNT', 'STATIC_ELECTRONICS', 'CABLE_GUIDES'}
    for r in hardware_rows:
        if r['role'] in at.ROTATING and r['group'] in stationary:
            assert r['is_shaft'] and r['kind'] in ('COARSE', 'FACE', 'EDGE') and r['value'] <= 2., r   # only the pinion meets the ring gear


def test_az_pinion_meshes_with_the_stationary_ring_gear(rendered):
    gear = _one(rendered, 'AZ ring gear (representative)')
    assert gear['group'] == 'PEDESTAL_BASE'
    inner, outer, z0, z1 = gear['ring']
    c = at.COUPLINGS['AZ_DRIVEN_AXIS']; radial = math.hypot(c['axis_point'][0], c['axis_point'][1])
    assert radial - 3. < outer < radial                                        # pinion r3 overlaps the gear OD
    zc0, zc1 = c['axis_point'][2] + c['span'][0], c['axis_point'][2] + c['span'][1]
    assert min(z1, zc1) - max(z0, zc0) >= 1.                                  # gear inside the driven-axis zone
    pinion = [r for r in ma.hardware_audit(rendered, ['gearbox']) if r['primitive'].startswith('shaft')]
    assert any(r['part'] == 'AZ ring gear (representative)' and r['kind'] in ('FACE', 'EDGE', 'COARSE')
               and r['value'] <= ma.TOLERANCE_UNITS + 1. for r in pinion)     # default pinion meets the gear


# ------------------------------------------------------------------ D-08 AZ encoder / index / seal
def test_az_encoder_index_sensor_and_dust_seal_are_on_the_stationary_base(rendered):
    assert 'encoder' not in at.ROTATING and at.ROUTES['encoder']['stage'] == 'BASE'
    for name in ('Encoder instrument boss', 'Encoder boss foot', 'AZ index sensor bracket', 'Dust seal'):
        assert _one(rendered, name)['group'] not in ag.ROTATING_GROUPS, name
    for name in ('Rotary race', 'Upper slew housing'):                       # what they face rotates
        assert _one(rendered, name)['group'] in ag.ROTATING_GROUPS
    seal = _one(rendered, 'Dust seal')
    assert seal['bbox_lo'][2] == pytest.approx(_one(rendered, 'Stationary lower race')['bbox_hi'][2])
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.visualization.bench_components import component_nodes
    pos = [next(n for n in component_nodes(new_project(), [0., 0., 0.], az, 0) if n['kind'] == 'encoder')['position']
           for az in (0., 1.)]
    assert pos[0] == pytest.approx(pos[1], abs=1e-12)                         # does not co-rotate


def test_el_encoder_is_representative_and_seated(rendered):
    enc = _one(rendered, 'EL encoder (representative, not replaceable)')
    assert enc['group'] == 'ELEVATION_SUPPORT' and 'el_encoder' not in at.ROLES
    kinds = [ma.contact(enc, cap) for cap in _parts(rendered, 'EL bearing cap')]
    assert any(k[0] == 'FACE' and k[2] <= ma.TOLERANCE_UNITS for k in kinds)


# ------------------------------------------------------------------ D-12 misc
def test_loom_bars_removed_and_stationary_leads_do_not_pierce_structure(rendered):
    assert not _parts(rendered, 'Loom clamp support')
    from test_modular_attachments import nodes_for
    from marine_sat_sim.application.project import new_project
    solids = [p for p in rendered if not ma._is_cable(p) and not ma._is_fastener(p) and p['group'] not in ma.ENCLOSURE_GROUPS]
    solids += [h for role in at.ROLES for h in ma.hardware_solids(role)]
    cables = at.cable_states(nodes_for(new_project(), 0.))
    for role in ('encoder', 'imu', 'current_sensor', 'az_motor'):
        path = np.asarray(cables[role]['path'])
        for i, point in enumerate(path[:-2]):                                 # last samples terminate in the junction box
            hit = [p['name'] for p in solids if ma._inside(p, point, 0.)]
            assert not hit, (role, i, hit)


# ------------------------------------------------------------------ D-10 units
def test_units_are_design_units_of_six_millimetres():
    assert eb.SCALE == pytest.approx(.006)
    assert ma.TOLERANCE_UNITS == ma.TOLERANCE_CM == pytest.approx(.6)
    doc = ag.__doc__
    assert 'centimetres' not in doc.split('\n')[0] and '6 mm' in doc and 'DESIGN UNITS' in doc
    assert '6 mm' in eb.__doc__ and '6 mm' in ma.__doc__


def test_rotating_hardware_stays_inside_the_radome():
    for assembly in (None, eb.structure()):
        c = ag.rotating_clearance_cm(assembly)
        assert c['inside'] and c['worst_cm'] < ag.RADOME_RADIUS

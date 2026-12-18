"""MECHANICAL MOUNTING INTEGRITY: no floating component in the antenna assembly geometry.

Presentation-layer QA (design units, cm). The user-reported defect was the dark finned
'Rear RF electronics' enclosure under the dish: it had no mount part, clipped the hub plate
rim and only the two cables terminated in it (cable looked like the support).
"""
import numpy as np
import pytest

from marine_sat_sim.visualization.antenna_geometry import build_assembly, FIXTURE_MOUNTS
from marine_sat_sim.visualization.mount_audit import audit, summary, load_path, contact, TOLERANCE_CM


@pytest.fixture(scope='module')
def inventory():
    return build_assembly().inventory


def _part(inventory, name):
    return [p for p in inventory if p['name'] == name]


def test_no_floating_or_penetrating_enclosure_in_the_assembly(inventory):
    report = audit(inventory); s = summary(report)
    assert s['audited'] >= 40
    assert s['FLOATING'] == 0 and s['PENETRATION'] == 0, s['defects']


def test_rear_rf_electronics_has_a_mount_and_a_structural_load_path(inventory):
    rf = next(r for r in audit(inventory) if r['name'] == 'Rear RF electronics')
    assert rf['status'] == 'SUPPORTED' and not rf['cable_only']
    feet = [s for s in rf['supports'] if s['name'] == 'RF bracket foot' and s['kind'] == 'FACE']
    assert len(feet) == 2 and all(s['gap_cm'] == 0. for s in feet)         # contact gap = 0
    links, ok = load_path(inventory, 'Rear RF electronics', FIXTURE_MOUNTS['Rear RF electronics']['load_path'])
    assert ok and all(g == 0. for _, _, g in links), links                   # COMPONENT -> MOUNT -> STRUCTURE


def test_rear_rf_electronics_no_longer_clips_the_hub_plate(inventory):
    box = _part(inventory, 'Rear RF electronics')[0]; hub = _part(inventory, 'Hub plate')[0]
    kind = contact(box, hub)
    assert kind[0] == 'GAP' and kind[1] >= 1.0 - 1e-9                       # 1 cm clear of the rim


def test_fixture_anchors_match_the_generated_geometry(inventory):
    f = FIXTURE_MOUNTS['Rear RF electronics']
    box = _part(inventory, 'Rear RF electronics')[0]
    lo, hi = np.asarray(box['bbox_lo']), np.asarray(box['bbox_hi'])
    # MOUNT_INTERFACE lies on the enclosure top face (z) within its footprint (group offset +205 cm)
    (mx, my, mz), normal = f['MOUNT_INTERFACE']; z_top = hi[2]
    assert abs(mz + 205. - z_top) < 1e-9 and lo[0] <= mx <= hi[0] and lo[1] <= my <= hi[1] and tuple(normal) == (0., 0., 1.)
    # every foot fastener head sits on a bracket foot
    feet = _part(inventory, 'RF bracket foot')
    for x, y, z in f['FASTENER_POINTS']:
        assert any(p['bbox_lo'][0] <= x <= p['bbox_hi'][0] and p['bbox_lo'][1] <= y <= p['bbox_hi'][1]
                   and abs(p['bbox_hi'][2] - (z + 205.)) < 1e-9 for p in feet)
    # both electrical connectors enter the enclosure (cables terminate in the box, not in air)
    for cx, cy, cz in f['ELECTRICAL_CONNECTOR']:
        assert lo[0] <= cx <= hi[0] and lo[1] <= cy <= hi[1] and lo[2] <= cz + 205. <= hi[2]


def test_cables_are_not_structural_support(inventory):
    without_cables = [p for p in inventory if not (p['method'] == 'tube' and p['material'] == 'Rubber')]
    report = audit(without_cables)
    assert summary(report)['FLOATING'] == 0                                  # support never comes from a cable
    assert not any(r['cable_only'] for r in audit(inventory))


def test_loom_stand_off_clamps_are_bolted_to_the_fork_upright(inventory):
    uprights = _part(inventory, 'Fork upright')
    for clamp in _part(inventory, 'Loom stand-off clamp'):
        kinds = [contact(clamp, u) for u in uprights]
        assert any(k[0] == 'FACE' and k[2] <= TOLERANCE_CM for k in kinds), kinds


def test_deck_cable_clamps_sit_on_the_deck_plate(inventory):
    plate = _part(inventory, 'Deck load-spreading plate')[0]
    for clamp in _part(inventory, 'Deck cable clamp'):
        k = contact(clamp, plate); assert k[0] == 'FACE' and k[2] == 0.


def test_mount_follows_the_fixture_anchor_not_a_world_patch():
    """Moving the semantic MOUNT_INTERFACE regenerates the mount in place: no fixed offsets."""
    from marine_sat_sim.visualization import antenna_geometry as ag
    spec = dict(ag.FIXTURE_MOUNTS['Rear RF electronics'])
    shifted = dict(spec, component_center=(-31., 0., -50.), MOUNT_INTERFACE=((-31., 0., -36.), (0., 0., 1.)),
                   FASTENER_POINTS=[(x, y, z - 4.) for x, y, z in spec['FASTENER_POINTS']],
                   ELECTRICAL_CONNECTOR=[(x, y, z - 4.) for x, y, z in spec['ELECTRICAL_CONNECTOR']])
    saved = ag.FIXTURE_MOUNTS['Rear RF electronics']
    try:
        ag.FIXTURE_MOUNTS['Rear RF electronics'] = shifted
        inv = ag.build_assembly().inventory
    finally:
        ag.FIXTURE_MOUNTS['Rear RF electronics'] = saved
    rf = next(r for r in audit(inv) if r['name'] == 'Rear RF electronics')
    assert rf['status'] == 'SUPPORTED'
    links, ok = load_path(inv, 'Rear RF electronics', spec['load_path']); assert ok and all(g == 0. for _, _, g in links)

"""G-031 / G-038: attachment state read from the real component graph; 3D IMU seat follows the installation; consistency check."""
import numpy as np
import pytest
from marine_sat_sim.application.project import Connection, new_project
from marine_sat_sim.components.catalog import assembly_for, generic_catalog
from marine_sat_sim.components.service import relocate, replace
from marine_sat_sim.drive_design import apply as da, mechanical_fit as mf
from marine_sat_sim.visualization import attachments as at
from marine_sat_sim.visualization import engineering_bench as eb, mount_audit as ma
from marine_sat_sim.visualization.bench_components import assembly_nodes, component_nodes

MOUNT = [2., 8.55, 3.]


@pytest.fixture(scope='module')
def structure():
    return ma.rendered_inventory(eb.structure())


def _fit(project):
    motors, gears = da.catalogue()
    m, g = next(iter(motors.values())), next(iter(gears.values()))
    return mf.project_assessment(project, m, m, g)


def test_graph_has_no_motor_gearbox_edge_and_default_is_unknown_not_attached():
    p = new_project()
    assert not mf.graph_edge(p, 'az_motor') and not mf.graph_edge(p, 'el_motor')
    type_of = {c.id: c.type for c in p.graph.components}
    related = {(type_of[c.source], type_of[c.target]) for c in p.graph.connections}
    assert ('az_motor', 'gearbox') not in related and ('gearbox', 'az_motor') not in related
    for fit in _fit(p).values():
        assert fit['attachment_state'] == mf.ATTACH_UNKNOWN and fit['semantically_attached'] is False
        assert mf.SEMANTICALLY_ATTACHED not in fit['states']
        assert 'both children of' in fit['attachment_evidence'][0]


def test_catalogue_installed_motor_and_gearbox_stay_unknown_without_an_edge():
    cat = generic_catalog().definitions
    p = replace(replace(new_project(), 'az_motor', cat['generic.motor.higher_k']), 'gearbox', cat['generic.gearbox.12'])
    assert _fit(p)['az']['attachment_state'] == mf.ATTACH_UNKNOWN


def test_real_edge_is_attached_and_cited():
    p = new_project()
    p.graph.connections.append(Connection(source='az_motor', source_port='drive', target='gearbox', target_port='joints'))
    fit = _fit(p)
    assert fit['az']['attachment_state'] == mf.ATTACHED and fit['az']['semantically_attached'] is True
    assert 'graph edge az_motor.drive -> gearbox.joints' in fit['az']['attachment_evidence']
    assert fit['el']['attachment_state'] == mf.ATTACH_UNKNOWN
    assert fit['az']['verdict'] == mf.FIT_UNKNOWN          # attachment never upgrades the mechanical fit


def test_orphan_and_wrong_parent():
    p = new_project()
    p.graph.remove('gearbox')
    assert _fit(p)['az']['attachment_state'] == mf.ORPHAN
    q = replace(new_project(), 'az_motor', generic_catalog().definitions['generic.motor.higher_k'])
    q.engineering.instances['az_motor'] = q.engineering.instances['az_motor'].model_copy(update={'parent_instance_id': 'vessel'})
    assert _fit(q)['az']['attachment_state'] == mf.WRONG_PARENT
    q.engineering.instances['az_motor'] = q.engineering.instances['az_motor'].model_copy(update={'parent_instance_id': None})
    assert _fit(q)['az']['attachment_state'] == mf.ORPHAN


def test_project_label_names_the_state():
    assert mf.ATTACH_UNKNOWN in mf.project_label(_fit(new_project())['az'])


# ------------------------------------------------------------------ G-038
def _imu_node(project):
    return next(n for n in component_nodes(project, MOUNT, 0., 0.) if n['kind'] == 'imu')


def test_default_imu_seat_is_bit_identical_to_the_fixed_seat():
    n = _imu_node(new_project())
    assert n['seat_design'] == [float(v) for v in at.SEATS['imu']]
    assert n['seat_local'] == [float(v) for v in at.seat_origin('imu', np.array(n['size'])/at.BASE_SIZE)]


def test_imu_relocation_moves_the_3d_box_by_the_physics_lever_arm():
    moved = relocate(new_project(), 'imu', 'imu.deck')
    lever = np.asarray(assembly_for(moved).instances['imu'].installation.position_m, float)
    assert np.any(lever)
    a, b = _imu_node(new_project()), _imu_node(moved)
    shift_qt = np.asarray(b['position']) - np.asarray(a['position'])
    shift_body = np.array([shift_qt[0], shift_qt[2], -shift_qt[1]])        # Qt (x, -z, y) of the z-down body frame
    assert np.allclose(shift_body, lever, atol=1e-9)


def test_unplaceable_imu_frame_is_unknown_not_pass(structure):
    p = relocate(new_project(), 'imu', 'imu.deck')
    inst = p.engineering.instances['imu']
    p.engineering.instances['imu'] = inst.model_copy(update={'installation': inst.installation.model_copy(update={'parent_frame': 'az_frame', 'position_m': (.3, 0., 0.)})})
    row = {r['component']: r for r in at.consistency_check(p, structure=structure)}['IMU']
    assert row['state'] == at.UNKNOWN


# ------------------------------------------------------------------ consistency check
def test_default_assembly_consistency(structure):
    rows = {r['component']: r for r in at.consistency_check(new_project(), structure=structure)}
    for name in ('AZ motor', 'EL motor', 'gearbox', 'encoder', 'IMU', 'current sensor', 'hardware fasteners', 'structure fasteners (washer seats)',
                 'cable clamps', 'RF electronics', 'AZ motor connector', 'AZ motor cable', 'IMU cable'):
        assert rows[name]['state'] == at.PASS, rows[name]
    assert rows['wind instrument']['state'] == at.UNKNOWN and rows['IMU cable supports']['state'] == at.UNKNOWN


def test_relocated_imu_floats_and_orphan_wrong_parent_are_reported(structure):
    rows = {r['component']: r for r in at.consistency_check(relocate(new_project(), 'imu', 'imu.deck'), structure=structure)}
    assert rows['IMU']['state'] == at.FLOATING and 'delta' in rows['IMU']['evidence']
    q = replace(new_project(), 'az_motor', generic_catalog().definitions['generic.motor.higher_k'])
    q.engineering.instances['az_motor'] = q.engineering.instances['az_motor'].model_copy(update={'parent_instance_id': 'vessel'})
    q.engineering.instances['encoder'] = q.engineering.instances['encoder'].model_copy(update={'parent_instance_id': None})
    rows = {r['component']: r for r in at.consistency_check(q, structure=structure)}
    assert rows['AZ motor']['state'] == at.WRONG_PARENT and rows['encoder']['state'] == at.ORPHAN


def test_disconnected_connector(structure):
    p = new_project()
    nodes = assembly_nodes(assembly_for(p), {c.type: c.id for c in p.graph.components}, MOUNT, 0.)
    rows = {r['component']: r for r in at.consistency_check(p, nodes=nodes, cables=at.cable_states(nodes, mode='EXPLODED'), structure=structure)}
    assert rows['AZ motor connector']['state'] == at.DISCONNECTED

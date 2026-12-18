"""Semantic attachment architecture: every installable variant stays mated. Presentation only."""
import numpy as np
import pytest
from marine_sat_sim.application.project import new_project
from marine_sat_sim.components.catalog import generic_catalog
from marine_sat_sim.components.service import replace
from marine_sat_sim.engineering.importer import import_project
from marine_sat_sim.visualization import attachments as at
from marine_sat_sim.visualization.bench_components import component_nodes
from marine_sat_sim.visualization.service_sequence import ServiceSequence, offset_nodes, DURATION, STEP_ORDER

CATEGORY = {'az_motor': 'MOTOR', 'el_motor': 'MOTOR', 'gearbox': 'GEARBOX', 'encoder': 'ENCODER',
            'imu': 'IMU', 'current_sensor': 'CURRENT SENSOR'}
VARIANTS = [(role, d.id) for role, category in CATEGORY.items()
            for d in generic_catalog().definitions.values() if d.category == category]


def nodes_for(project, azimuth=.4, mode='NORMAL', sequence=None, candidate=None):
    return offset_nodes(component_nodes(project, [2., 8.55, 3.], azimuth, 0), mode, azimuth, sequence, candidate)


@pytest.mark.parametrize('role,definition', VARIANTS)
def test_every_installable_variant_is_mated(role, definition):
    project = replace(new_project(), role, generic_catalog().definitions[definition])
    nodes = nodes_for(project)
    report = at.attachment_report(nodes, at.cable_states(nodes))
    failed = [c for c in report if not c['passed']]
    assert not failed, failed
    assert any(c['pair'].startswith(role+'.') for c in report)


def test_smaller_and_larger_motor_move_connector_and_cable_endpoint():
    base = nodes_for(new_project())
    tips = {}
    for definition in ('generic.motor.baseline', 'generic.motor.lower_inertia', 'generic.motor.higher_k'):
        project = replace(new_project(), 'az_motor', generic_catalog().definitions[definition])
        nodes = nodes_for(project); cable = at.cable_states(nodes)['az_motor']
        node = next(n for n in nodes if n['kind'] == 'az_motor')
        tip = at.to_design(at.node_anchor(node, 'ELECTRICAL_CONNECTOR')[0])
        assert np.allclose(cable['plug_tip'], tip, atol=1e-9) and cable['mated']
        tips[definition] = tip
    # The variant geometry really differs; the lead follows it instead of a fixed point.
    assert np.linalg.norm(tips['generic.motor.lower_inertia']-tips['generic.motor.baseline']) > 2.
    assert np.linalg.norm(tips['generic.motor.higher_k']-tips['generic.motor.baseline']) > 2.
    assert base  # baseline nodes exist


def test_baseline_layout_is_preserved():
    nodes = {n['kind']: n for n in component_nodes(new_project(), [0., 0., 0.], 0., 0)}
    from marine_sat_sim.visualization.engineering_bench import local_offset
    for role, node in nodes.items():
        assert node['position'] == pytest.approx(local_offset(role), abs=1e-12)
    cables = at.cable_states(list(nodes.values()))
    # Baseline connector anchors reproduce the previously accepted route start points.
    expected = {'az_motor': (-50, 1, 126), 'el_motor': (-56, -157, 205), 'encoder': (69, 0, 81), 'imu': (49, -55, 22)}
    for role, point in expected.items():
        assert cables[role]['plug_tip'] == pytest.approx(point, abs=1e-9)


def test_gearbox_variant_reseats_on_mount_interface():
    for definition in ('generic.gearbox.8', 'generic.gearbox.12'):
        project = replace(new_project(), 'gearbox', generic_catalog().definitions[definition])
        node = next(n for n in nodes_for(project, 0.) if n['kind'] == 'gearbox')
        mount, _ = at.node_anchor(node, 'MOUNT_INTERFACE')
        assert at.to_design(mount).tolist() == pytest.approx(at.SEATS['gearbox'], abs=1e-9)


@pytest.mark.parametrize('role', at.ROLES)
def test_fasteners_follow_variant_flange(role):
    definition = {'az_motor': 'generic.motor.lower_inertia', 'el_motor': 'generic.motor.higher_k',
                  'gearbox': 'generic.gearbox.12'}.get(role)
    project = replace(new_project(), role, generic_catalog().definitions[definition]) if definition else new_project()
    node = next(n for n in nodes_for(project, 0., 'SERVICE') if n['kind'] == role)
    bolts = at.node_anchor(node, 'FASTENER_POINTS')
    for offset, bolt in zip(node['fastener_offsets'], bolts):
        assert np.allclose(np.asarray(node['seat_local'])+offset, bolt, atol=1e-12)


@pytest.mark.parametrize('role', ['az_motor', 'el_motor', 'gearbox', 'encoder', 'imu', 'current_sensor'])
def test_installation_sequence_reconnects_to_new_anchor(role):
    candidate_id = {'az_motor': 'generic.motor.lower_inertia', 'el_motor': 'generic.motor.higher_k',
                    'gearbox': 'generic.gearbox.12', 'encoder': 'generic.encoder.16384',
                    'imu': 'generic.imu.lower_noise', 'current_sensor': 'generic.current_sensor.lower_noise'}[role]
    project = new_project(); prepared = replace(new_project(), role, generic_catalog().definitions[candidate_id])
    before = import_project(project).physics_identity
    candidate = next(n for n in component_nodes(prepared, [2., 8.55, 3.], 0, 0) if n['kind'] == role)
    sequence = ServiceSequence(role); steps = []; states = []
    while True:
        frame = sequence.frame(); steps.append(frame['step'])
        nodes = nodes_for(project, .4, 'SERVICE', sequence, candidate)
        cables = at.cable_states(nodes, frame, 'SERVICE', role, candidate)
        if role in cables:
            states.append(cables[role]['state'])
            if cables[role]['state'] in ('PARKED', 'DISCONNECTING', 'RECONNECTING'):
                assert not cables[role]['mated'] or cables[role]['state'] == 'RECONNECTING'
        if sequence.done:
            break
        sequence.advance(.1)
    assert list(dict.fromkeys(steps)) == list(STEP_ORDER)
    if role in at.ROUTES:
        final = at.cable_states(nodes, sequence.frame(), 'SERVICE', role, candidate)[role]
        new_tip = at.to_design(at.node_anchor(dict(candidate, service_delta_local=(0, 0, 0)), 'ELECTRICAL_CONNECTOR')[0])
        assert final['mated'] and np.allclose(final['plug_tip'], new_tip, atol=1e-9)
        assert 'PARKED' in states and 'RECONNECTING' in states
    assert import_project(project).physics_identity == before  # presentation never edits the plant


def test_sequence_bolts_are_sequential_and_end_seated():
    sequence = ServiceSequence('az_motor'); rotating_counts = []
    while not sequence.done:
        frame = sequence.frame(); rotating_counts.append(sum(b['rotating'] for b in frame['bolts'])); sequence.advance(1/30)
    assert max(rotating_counts) == 1  # one driver, one fastener at a time
    assert all(b['travel'] == 0 and b['turns'] == 0 for b in sequence.frame()['bolts'])
    assert sequence.elapsed == pytest.approx(DURATION)


def test_staged_candidate_with_different_seat_has_no_jump():
    for role, definition in (('gearbox', 'generic.gearbox.12'), ('az_motor', 'generic.motor.lower_inertia')):
        nodes = component_nodes(new_project(), [2., 8.55, 3.], .4, 0)
        prepared = replace(new_project(), role, generic_catalog().definitions[definition])
        candidate = next(n for n in component_nodes(prepared, [2., 8.55, 3.], 0, 0) if n['kind'] == role)
        before = offset_nodes(nodes, 'SERVICE', .4, ServiceSequence(role, 6.499999), candidate)
        after = offset_nodes(nodes, 'SERVICE', .4, ServiceSequence(role, 6.5), candidate)
        staged = next(n for n in before if n['kind'] == 'candidate')
        incoming = next(n for n in after if n['kind'] == role)
        assert np.allclose(staged['position'], incoming['position'], atol=1e-6)

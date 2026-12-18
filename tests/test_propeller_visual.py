"""VISUAL_ONLY propeller presentation. No propulsion claim and no fingerprint move."""
import json
from pathlib import Path

import numpy as np
import pytest

from marine_sat_sim.control_study.product_fingerprint import assert_default_fingerprint_unchanged
from marine_sat_sim.engineering.frame import frame_from_row
from marine_sat_sim.math.rotations import euler_rotation
from marine_sat_sim.visualization.propeller_visual import (
    CLASSIFICATION, DAE_GEOMETRY, DAE_NODE, DAE_PARENT, INITIAL_ANGLE_RAD, MESH_GROUP,
    OBJ_OBJECT, PROPULSION_PHYSICS_CLAIMED, SCIENTIFIC_SHAFT_SPEED_INTEGRATED,
    VISUAL_ONLY_SHAFT_SPEED_RAD_S, PropellerVisualClock, discover_propeller_mounts,
    extract_propeller_meshes, rotate_about_axis, sync_presentation, vessel_attached_point,
)
from marine_sat_sim.visualization.research_vessel_mesh import load_material_groups

FINGERPRINT = '69e93f51b23581cfcf06b3cd553890630eaf9dc956b77611aaa093281dcd3b4a'
ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / 'src' / 'marine_sat_sim' / 'gui' / 'scene.qml'


def _scientific_row(**overrides):
    row = dict(
        time_s=1.0, vessel_surge_m=0.0, vessel_sway_m=0.0, vessel_heave_m=0.0,
        vessel_roll_rad=0.0, vessel_pitch_rad=0.0, vessel_yaw_rad=0.0,
        vessel_u_m_s=0.0, vessel_v_m_s=0.0, vessel_w_m_s=0.0,
        vessel_p_rad_s=0.0, vessel_q_rad_s=0.0, vessel_r_rad_s=0.0,
        antenna_azimuth_rad=0.0, antenna_elevation_rad=0.0, pointing_error_rad=0.0,
    )
    row.update(overrides)
    return row


def test_measured_propeller_group_pivot_and_shaft_axis():
    mounts = discover_propeller_mounts()
    assert PROPULSION_PHYSICS_CLAIMED is False
    assert SCIENTIFIC_SHAFT_SPEED_INTEGRATED is False
    assert CLASSIFICATION == 'VISUAL_ONLY'
    assert len(mounts) == 2
    assert {item['object'] for item in mounts} == {OBJ_OBJECT}
    assert {item['material'] for item in mounts} == {MESH_GROUP}
    assert [item['side'] for item in mounts] == ['port', 'starboard']
    port, starboard = mounts
    assert port['pivot_qt'] == pytest.approx([-10.942758, -2.239699, -1.857296], abs=1e-3)
    assert port['axis_qt'] == pytest.approx([0.970613, -0.240633, -0.002360], abs=1e-3)
    assert starboard['pivot_qt'] == pytest.approx([-10.941616, -2.241334, 1.853300], abs=1e-3)
    assert starboard['axis_qt'] == pytest.approx([0.970042, -0.242908, -0.003802], abs=1e-3)
    assert float(np.dot(port['axis_qt'], starboard['axis_qt'])) > 0.999
    assert port['radius_min_m'] < 0.08
    assert port['radius_max_m'] == pytest.approx(0.709, abs=1e-2)
    assert DAE_NODE == 'ID1inst_036' and DAE_PARENT == 'ID1inst_002'
    assert DAE_GEOMETRY == 'ID1inst_036-geom'


def test_runtime_mesh_stays_on_the_measured_pivots():
    meshes = extract_propeller_meshes(load_material_groups())
    discovered = discover_propeller_mounts()
    assert [item['side'] for item in meshes] == ['port', 'starboard']
    for mesh, measured in zip(meshes, discovered):
        assert mesh['material'] == MESH_GROUP
        assert mesh['pivot'] == pytest.approx(measured['pivot_qt'], abs=2e-2)
        assert float(np.dot(mesh['axis'], measured['axis_qt'])) > 0.999
        assert mesh['local_positions'] + mesh['pivot'] == pytest.approx(mesh['positions'], abs=1e-5)
        assert mesh['triangles'].min() >= 0
        assert mesh['triangles'].max() < len(mesh['local_positions'])


def test_state_machine_holds_and_resets_the_presentation_angle():
    rate = VISUAL_ONLY_SHAFT_SPEED_RAD_S
    clock = PropellerVisualClock()
    assert clock.state == 'READY'
    assert clock.angle_rad == pytest.approx(INITIAL_ANGLE_RAD)
    assert clock.rate_source == 'VISUAL_ONLY'
    clock.sample(4.0)
    assert clock.angle_rad == pytest.approx(INITIAL_ANGLE_RAD)
    clock.run()
    clock.sample(0.0)
    clock.sample(1.0)
    assert clock.angle_rad == pytest.approx(rate * 1.0)
    clock.pause()
    clock.sample(50.0)
    assert clock.state == 'PAUSED'
    assert clock.angle_rad == pytest.approx(rate * 1.0)
    clock.resume()
    assert clock.angle_rad == pytest.approx(rate * 1.0)
    clock.sample(1.0)
    assert clock.angle_rad == pytest.approx(rate * 1.0)
    clock.sample(1.25)
    assert clock.angle_rad == pytest.approx(rate * 1.25)
    clock.stop()
    clock.sample(9.0)
    assert clock.state == 'STOPPED'
    assert clock.angle_rad == pytest.approx(rate * 1.25)
    clock.reset()
    assert clock.state == 'READY'
    assert clock.elapsed_s == 0.0
    assert clock.angle_rad == pytest.approx(INITIAL_ANGLE_RAD)


def test_angle_depends_on_elapsed_time_not_frame_spacing():
    dense = PropellerVisualClock()
    dense.run()
    for time_s in (0.0, 0.016, 0.2, 0.21, 1.7):
        dense.sample(time_s)
    sparse = PropellerVisualClock()
    sparse.run()
    sparse.sample(1.7)
    assert dense.angle_rad == pytest.approx(sparse.angle_rad)
    assert dense.angle_rad == pytest.approx(VISUAL_ONLY_SHAFT_SPEED_RAD_S * 1.7)
    assert dense.elapsed_s == pytest.approx(1.7)
    driven = PropellerVisualClock()
    driven.shaft_speed_rad_s = 1.5
    driven.run()
    driven.sample(2.0)
    assert driven.rate_source == 'SCIENTIFIC_SIGNAL'
    assert driven.angle_rad == pytest.approx(3.0)
    assert driven.frame_fields()['propeller_classification'] == 'VISUAL_ONLY'


def test_propeller_spin_is_carried_by_the_vessel_transform():
    mount = discover_propeller_mounts()[0]
    pivot = mount['pivot_qt']
    axis = mount['axis_qt']
    local = np.array([0.15, 0.45, -0.2])
    angle = 0.8
    position = np.array([4.0, -2.0, 6.0])
    roll_pitch_yaw = euler_rotation(0.3, -0.2, 1.1)
    other = euler_rotation(-0.4, 0.25, 0.7)
    world = vessel_attached_point(position, roll_pitch_yaw, pivot, axis, local, angle)
    recovered = roll_pitch_yaw.T @ (world - position)
    expected = pivot + rotate_about_axis(axis, angle, local)
    assert recovered == pytest.approx(expected)
    world_other = vessel_attached_point(position, other, pivot, axis, local, angle)
    local_again = other.T @ (world_other - position)
    assert local_again == pytest.approx(recovered)
    assert np.linalg.norm(world - world_other) > 0.2


def test_propeller_node_is_parented_to_the_vessel():
    text = SCENE.read_text(encoding='utf-8')
    vessel = text.index('id: vessel')
    propellers = text.index('model: propellerGroups')
    platform = text.index('id: antennaPlatform')
    assert vessel < propellers < platform
    assert 'shaftQuaternion(modelData.axis, root.f.propeller_angle_rad || 0)' in text
    assert 'VISUAL_ONLY' in text[propellers - 400:propellers]


def test_visual_clock_does_not_change_the_scientific_fingerprint_or_frame():
    assert assert_default_fingerprint_unchanged() == FINGERPRINT
    row = _scientific_row()
    before = dict(row)
    frame = frame_from_row(row, 0, FINGERPRINT, 'hash')
    blob = json.dumps(frame)
    assert 'propeller' not in blob
    assert 'shaft_speed' not in blob
    clock = PropellerVisualClock()
    sync_presentation(clock, 'RUNNING', row['time_s'])
    assert row == before
    assert 'propeller_shaft_speed_rad_s' not in row
    assert clock.frame_fields()['propeller_rate_source'] == 'VISUAL_ONLY'
    assert frame['schema'] == 'marinesat.frame'

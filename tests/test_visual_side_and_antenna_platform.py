"""Visual-only side bulwark and antenna platform. Scientific fingerprint stays put."""
import numpy as np
import pytest
from marine_sat_sim.application.project import new_project
from marine_sat_sim.engineering.importer import import_project
from marine_sat_sim.visualization.antenna_platform import (
    CLASSIFICATION as PLATFORM_CLASS, FOOT_RADIUS, LABEL as PLATFORM_LABEL,
    PAD_RADIUS, ROOF_CONTACT_Y, platform_mesh)
from marine_sat_sim.visualization.research_vessel_mesh import (
    MOUNT_FILE_XYZ, WATERLINE_Y, adapt_points, load_runtime_arrays, mount_local_m)
from marine_sat_sim.visualization.visual_bulwark import (
    CLASSIFICATION as BULWARK_CLASS, LABEL as BULWARK_LABEL, bulwark_mesh)

FINGERPRINT = '69e93f51b23581cfcf06b3cd553890630eaf9dc956b77611aaa093281dcd3b4a'


def test_visual_edits_leave_the_scientific_fingerprint():
    assert import_project(new_project()).scientific_fingerprint == FINGERPRINT


def test_mount_is_authored_above_the_wheelhouse_not_the_masthead():
    local = mount_local_m()
    adapted = adapt_points(np.array([MOUNT_FILE_XYZ], float))[0]
    assert local == pytest.approx(tuple(adapted))
    assert local[0] == pytest.approx(-1.0)
    assert local[2] == pytest.approx(0.0)
    assert local[1] == pytest.approx(MOUNT_FILE_XYZ[1] - WATERLINE_Y)
    assert 8.2 < local[1] < 10.5


def test_platform_stands_on_the_roof_and_clears_the_column():
    assert PLATFORM_CLASS == 'VISUAL_ONLY'
    assert 'NOT OEM' in PLATFORM_LABEL
    vertices, triangles = platform_mesh()
    mount_y = mount_local_m()[1]
    assert float(vertices[:, 1].max()) == pytest.approx(0.0, abs=1e-5)
    assert float(vertices[:, 1].min()) == pytest.approx(ROOF_CONTACT_Y - mount_y, abs=1e-4)
    assert triangles.min() >= 0 and triangles.max() < len(vertices)
    positions, _, _, _ = load_runtime_arrays()
    center = np.array([mount_local_m()[0], 0.0, mount_local_m()[2]])
    horizontal = np.hypot(positions[:, 0] - center[0], positions[:, 2] - center[2])
    column = (horizontal < FOOT_RADIUS) & (positions[:, 1] > ROOF_CONTACT_Y + 0.12) & (positions[:, 1] < mount_y - 0.2)
    pad = (horizontal < PAD_RADIUS) & (positions[:, 1] > mount_y - 0.05) & (positions[:, 1] < mount_y + 1.5)
    assert int(column.sum()) == 0
    assert int(pad.sum()) == 0


def test_bulwark_is_generic_and_covers_both_aft_sides():
    assert BULWARK_CLASS == 'VISUAL_ONLY'
    assert 'NOT source-vessel' in BULWARK_LABEL
    vertices, triangles = bulwark_mesh()
    assert len(triangles) > 100
    assert float(vertices[:, 0].min()) < -10.0
    assert float(vertices[:, 0].max()) < 3.0
    assert float(vertices[:, 1].min()) > 2.2
    assert float(vertices[:, 1].max()) < 4.0
    assert float(vertices[:, 2].min()) < -3.5
    assert float(vertices[:, 2].max()) > 3.5
    assert triangles.min() >= 0 and triangles.max() < len(vertices)

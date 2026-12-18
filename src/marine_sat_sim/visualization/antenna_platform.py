"""Generic antenna platform. VISUAL ONLY.

NOT OEM. NOT source-vessel geometry. NOT a runtime mount search.
The column stands on the reviewed wheelhouse-roof contact and the pad top is
ANTENNA_MOUNT_01. The pad is below the masthead and above the flanking towers.
"""
from __future__ import annotations
import numpy as np

CLASSIFICATION = 'VISUAL_ONLY'
LABEL = 'VISUAL_ONLY generic antenna platform — NOT OEM — NOT source-vessel geometry'
# Lowest wheelhouse-roof point under the 0.62 m foot is y 3.822 (the roof is cambered: 3.82-3.91).
# The foot reaches 1 cm below it, so no edge of the foot stands off the roof (audit 2026-10-28;
# the former 3.90 left a gap of up to 8 cm on the low side).
ROOF_CONTACT_Y = 3.81
PAD_RADIUS = 1.20
COLUMN_RADIUS = 0.34
FOOT_RADIUS = 0.62


def _cylinder(radius, y0, y1, segments=28) -> tuple[np.ndarray, np.ndarray]:
    """Closed cylinder. Local +Y up. Side, top, and bottom normals point out."""
    angles = np.linspace(0.0, 2.0 * np.pi, segments, endpoint=False)
    ring = np.c_[radius * np.cos(angles), np.zeros(segments), radius * np.sin(angles)]
    bottom = ring.copy()
    bottom[:, 1] = y0
    top = ring.copy()
    top[:, 1] = y1
    cap_bottom = np.array([[0.0, y0, 0.0]])
    cap_top = np.array([[0.0, y1, 0.0]])
    vertices = np.vstack([bottom, top, cap_bottom, cap_top])
    indices = []
    top_center = 2 * segments + 1
    bottom_center = 2 * segments
    for i in range(segments):
        j = (i + 1) % segments
        indices.extend((i, i + segments, j, j, i + segments, j + segments))
        indices.extend((top_center, i + segments, j + segments))
        indices.extend((bottom_center, j, i))
    return vertices.astype(np.float64), np.asarray(indices, dtype=np.int32)


def platform_mesh() -> tuple[np.ndarray, np.ndarray]:
    """Local frame: origin on the pad top, which is the mount socket. +Y up."""
    from marine_sat_sim.visualization.research_vessel_mesh import mount_local_m
    drop = float(mount_local_m()[1]) - ROOF_CONTACT_Y
    if drop <= 0.2:
        raise ValueError('Antenna platform would not reach the wheelhouse roof')
    foot_top = -drop + 0.08
    parts = [
        _cylinder(FOOT_RADIUS, -drop, foot_top, segments=24),
        _cylinder(COLUMN_RADIUS, foot_top, -0.10, segments=20),
        _cylinder(PAD_RADIUS, -0.10, 0.0, segments=32),
    ]
    vertices = []
    indices = []
    offset = 0
    for verts, tris in parts:
        vertices.append(verts)
        indices.append(tris + offset)
        offset += len(verts)
    return np.vstack(vertices).astype(np.float32), np.concatenate(indices).astype(np.int32)

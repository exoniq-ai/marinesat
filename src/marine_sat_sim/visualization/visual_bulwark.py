"""Generic side bulwark. VISUAL ONLY.

NOT source-vessel original geometry. NOT OEM. NOT a hydrodynamic surface.
The Research Vessel II sheer along the aft and midship sides is a single-sided
shell that ends at the deck edge. This plate closes that presentation gap.
The path is an authored polyline from an offline section of the source mesh.
It is not inferred while the simulation runs.
"""
from __future__ import annotations
import numpy as np

CLASSIFICATION = 'VISUAL_ONLY'
LABEL = (
    'VISUAL_ONLY generic bulwark/rail — NOT source-vessel original geometry — NOT OEM'
)

# Qt vessel metres. Absolute starboard coordinate of the outer sheer, authored
# from offline cross-sections at Hs = 0. The plate sits a few centimetres
# inboard of that sheer so it meets the gunwale without a visible gap.
_SHEER_X = np.array([-10.6, -8.0, -4.0, -1.0, 2.2], dtype=np.float64)
_SHEER_Z = np.array([4.06, 4.18, 4.23, 4.22, 4.26], dtype=np.float64)
_BASE_Y = 2.50
_PLATE_TOP_Y = 3.38
_RAIL_TOP_Y = 3.50
_INBOARD_M = 0.045
_SAMPLES = 18


def _box_corners(corners: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Eight corners, triangles wound so the normal leaves the box."""
    center = corners.mean(axis=0)
    quads = (
        (0, 1, 2, 3), (4, 7, 6, 5), (0, 3, 7, 4),
        (1, 5, 6, 2), (0, 4, 5, 1), (3, 2, 6, 7),
    )
    indices = []
    for a, b, c, d in quads:
        normal = np.cross(corners[b] - corners[a], corners[c] - corners[a])
        face_center = corners[[a, b, c, d]].mean(axis=0)
        if float(np.dot(normal, face_center - center)) < 0.0:
            b, d = d, b
        indices.extend((a, b, c, a, c, d))
    return corners, np.asarray(indices, dtype=np.int32)


def _segment_box(x0, z0, x1, z1, y0, y1, half_thickness, inboard_sign):
    z0_in = z0 + inboard_sign * half_thickness
    z0_out = z0 - inboard_sign * half_thickness
    z1_in = z1 + inboard_sign * half_thickness
    z1_out = z1 - inboard_sign * half_thickness
    corners = np.array([
        [x0, y0, z0_out], [x1, y0, z1_out], [x1, y1, z1_out], [x0, y1, z0_out],
        [x0, y0, z0_in], [x1, y0, z1_in], [x1, y1, z1_in], [x0, y1, z0_in],
    ], dtype=np.float64)
    return _box_corners(corners)


def bulwark_mesh() -> tuple[np.ndarray, np.ndarray]:
    """Closed plate and top rail, port and starboard. Both sides have normals."""
    xs = np.linspace(float(_SHEER_X[0]), float(_SHEER_X[-1]), _SAMPLES)
    z_abs = np.interp(xs, _SHEER_X, _SHEER_Z)
    parts_v = []
    parts_i = []
    offset = 0
    for sign in (-1.0, 1.0):
        # sign < 0 is port. Inboard is toward the centerline.
        inboard = -sign
        center_z = sign * z_abs - sign * _INBOARD_M
        for i in range(len(xs) - 1):
            for y0, y1, half in (
                (_BASE_Y, _PLATE_TOP_Y, 0.026),
                (_PLATE_TOP_Y - 0.04, _RAIL_TOP_Y, 0.038),
            ):
                corners, indices = _segment_box(
                    xs[i], center_z[i], xs[i + 1], center_z[i + 1],
                    y0, y1, half, inboard)
                parts_v.append(corners)
                parts_i.append(indices + offset)
                offset += len(corners)
    vertices = np.vstack(parts_v).astype(np.float32)
    triangles = np.concatenate(parts_i).astype(np.int32)
    return vertices, triangles

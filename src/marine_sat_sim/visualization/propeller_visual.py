"""VISUAL_ONLY propeller presentation for Research Vessel II.

The executable plant has no propeller shaft speed and no thrust model.
Antenna ``az_motor_speed_rad_s`` / ``el_motor_speed_rad_s`` are pedestal
drives, not this shaft. This module does not write SimulationFrame, does
not integrate vessel motion, and does not claim propulsion.

Mesh identity, measured from the source OBJ (not from the node name):
    OBJ object NODE514, material group acmat_48.012.
    Collada parent ID1inst_002 / geometry node ID1inst_036
    (url #ID1inst_036-geom), matched by vertex count 1765 and file-X extent.
Two stern disks share that group. Each pivot is the component centroid.
Each shaft axis is the minimum-variance direction, signed so vessel-forward
(Qt +X) is non-negative. The surrounding annulus NODE306 is a shroud on the
shared hull material and is not rotated.
"""
from __future__ import annotations

import math
import zipfile
from collections import defaultdict
from functools import lru_cache
from pathlib import Path

import numpy as np

from marine_sat_sim.visualization.research_vessel_mesh import (
    INNER, OBJ, SOURCE_ZIP, WATERLINE_Y, adapt_points, repository_root,
)

CLASSIFICATION = 'VISUAL_ONLY'
PROPULSION_PHYSICS_CLAIMED = False
SCIENTIFIC_SHAFT_SPEED_INTEGRATED = False
OBJ_OBJECT = 'NODE514'
MESH_GROUP = 'acmat_48.012'
DAE_NODE = 'ID1inst_036'
DAE_PARENT = 'ID1inst_002'
DAE_GEOMETRY = 'ID1inst_036-geom'
INITIAL_ANGLE_RAD = 0.0
# One revolution per presentation second. Not a measured or modeled RPM.
VISUAL_ONLY_SHAFT_SPEED_RAD_S = 2.0 * math.pi

_SPINNING = {'RUNNING', 'REPLAY · PLAYING'}
_PAUSED = {'PAUSED', 'REPLAY · PAUSED'}
_STOPPED = {'STOPPED', 'STOPPING', 'COMPLETED', 'ERROR'}


def _unit(vector) -> np.ndarray:
    axis = np.asarray(vector, dtype=np.float64)
    length = float(np.linalg.norm(axis))
    if length < 1e-12:
        raise ValueError('Shaft axis is degenerate')
    return axis / length


def shaft_frame(points_qt: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Pivot at the centroid. Axis is the thin direction, forward component >= 0."""
    points = np.asarray(points_qt, dtype=np.float64)
    pivot = points.mean(axis=0)
    _values, vectors = np.linalg.eigh(np.cov((points - pivot).T))
    axis = _unit(vectors[:, 0])
    if axis[0] < 0.0:
        axis = -axis
    return pivot, axis


def rotate_about_axis(axis, angle_rad: float, vector) -> np.ndarray:
    """Rodrigues rotation of one vessel-local offset about the shaft."""
    k = _unit(axis)
    v = np.asarray(vector, dtype=np.float64)
    angle = float(angle_rad)
    cosine = math.cos(angle)
    sine = math.sin(angle)
    return v * cosine + np.cross(k, v) * sine + k * float(np.dot(k, v)) * (1.0 - cosine)


def shaft_quaternion(axis, angle_rad: float) -> tuple[float, float, float, float]:
    """Qt order (w, x, y, z) for a right-handed rotation about the shaft."""
    k = _unit(axis)
    half = 0.5 * float(angle_rad)
    sine = math.sin(half)
    return (math.cos(half), float(k[0] * sine), float(k[1] * sine), float(k[2] * sine))


def vessel_attached_point(vessel_position, vessel_rotation, pivot, axis, local_offset, angle_rad: float) -> np.ndarray:
    """World point. Shaft spin is inside the vessel transform, not a world spinner."""
    spun = rotate_about_axis(axis, angle_rad, local_offset)
    vessel_point = np.asarray(pivot, dtype=np.float64) + spun
    return np.asarray(vessel_position, dtype=np.float64) + np.asarray(vessel_rotation, dtype=np.float64) @ vessel_point


def _components(faces: list[tuple[int, int, int]]) -> list[list[int]]:
    parent: dict[int, int] = {}

    def find(index: int) -> int:
        parent.setdefault(index, index)
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    def union(left: int, right: int) -> None:
        root_left, root_right = find(left), find(right)
        if root_left != root_right:
            parent[root_right] = root_left

    for a, b, c in faces:
        union(a, b)
        union(b, c)
    groups: dict[int, list[int]] = defaultdict(list)
    for index in parent:
        groups[find(index)].append(index)
    return list(groups.values())


def _disk_mount(points_file: np.ndarray) -> dict | None:
    if len(points_file) < 400:
        return None
    qt = adapt_points(points_file)
    center_file = points_file.mean(axis=0)
    if center_file[1] > 1.0 or center_file[2] > -12.0:
        return None
    pivot, axis = shaft_frame(qt)
    centered = qt - pivot
    values = np.linalg.eigvalsh(np.cov(centered.T))
    large = float(values[2])
    if large <= 1e-8 or float(values[1]) / large < 0.75 or float(values[0]) / large > 0.25:
        return None
    radial = np.linalg.norm(centered - np.outer(centered @ axis, axis), axis=1)
    if float(radial.min()) > 0.2 or not 0.4 < float(radial.max()) < 1.5:
        return None
    return {
        'pivot_qt': pivot,
        'axis_qt': axis,
        'radius_min_m': float(radial.min()),
        'radius_max_m': float(radial.max()),
        'vertices': int(len(points_file)),
        'side': 'starboard' if float(pivot[2]) >= 0.0 else 'port',
        'waterline_clearance_note': f'file Y centroid {float(center_file[1]):.3f} m; visual waterline Y {WATERLINE_Y:.2f} m',
    }


@lru_cache(maxsize=2)
def discover_propeller_mounts(root: str = '') -> tuple[dict, ...]:
    """Find stern propeller disks from OBJ geometry. Returns Qt pivots and axes."""
    archive = Path(root) if root else repository_root()
    archive = archive / SOURCE_ZIP
    vertices: list[tuple[float, float, float]] = []
    kept: list[tuple[str, str, list[tuple[int, int, int]]]] = []
    name = ''
    material = ''
    materials: set[str] = set()
    faces: list[tuple[int, int, int]] = []
    total = np.zeros(3)
    count = 0

    def finish() -> None:
        nonlocal faces, materials, total, count
        if name and count >= 200:
            center = total / count
            if center[1] < 1.0 and center[2] < -11.5 and abs(float(center[0])) < 1.0:
                kept.append((name, material if len(materials) == 1 else '', list(faces)))
        faces = []
        materials = set()
        total = np.zeros(3)
        count = 0

    with zipfile.ZipFile(archive) as outer, zipfile.ZipFile(outer.open(INNER)) as inner:
        with inner.open(OBJ) as stream:
            for raw in stream:
                if raw.startswith(b'o '):
                    finish()
                    name = raw.split(None, 1)[1].decode().strip()
                elif raw.startswith(b'usemtl '):
                    material = raw.split(None, 1)[1].decode().strip()
                    materials.add(material)
                elif raw.startswith(b'v '):
                    point = tuple(float(part) for part in raw.split()[1:4])
                    vertices.append(point)
                    total += np.asarray(point)
                    count += 1
                elif raw.startswith(b'f ') and name:
                    corners = [int(corner.split(b'/')[0]) - 1 for corner in raw.split()[1:]]
                    for index in range(1, len(corners) - 1):
                        faces.append((corners[0], corners[index], corners[index + 1]))
            finish()
    points = np.asarray(vertices, dtype=np.float64)
    mounts = []
    for object_name, object_material, object_faces in kept:
        for component in _components(object_faces):
            unique = np.unique(np.asarray(component, dtype=np.int64))
            mount = _disk_mount(points[unique])
            if mount is None:
                continue
            mount['object'] = object_name
            mount['material'] = object_material
            mounts.append(mount)
    mounts.sort(key=lambda item: float(item['pivot_qt'][2]))
    return tuple(mounts)


def _connected_indices(triangles: np.ndarray, vertex_count: int) -> list[np.ndarray]:
    parent = np.arange(vertex_count, dtype=np.int32)

    def find(index: int) -> int:
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = int(parent[index])
        return index

    def union(left: int, right: int) -> None:
        root_left, root_right = find(left), find(right)
        if root_left != root_right:
            parent[root_right] = root_left

    for a, b, c in triangles:
        union(int(a), int(b))
        union(int(b), int(c))
    roots = np.array([find(i) for i in range(vertex_count)], dtype=np.int32)
    groups = []
    for root in np.unique(roots):
        groups.append(np.flatnonzero(roots == root))
    return groups


def extract_propeller_meshes(loaded: dict) -> list[dict]:
    """Split the runtime material group into vessel-local propeller meshes."""
    group = next((item for item in loaded['groups'] if item['name'] == MESH_GROUP), None)
    if group is None:
        return []
    start = int(group['start'])
    count = int(group['count'])
    triangles = np.asarray(loaded['triangles'])
    chosen = triangles[(triangles[:, 0] >= start) & (triangles[:, 0] < start + count)] - start
    positions = np.asarray(loaded['positions'][start:start + count], dtype=np.float64)
    normals = np.asarray(loaded['normals'][start:start + count], dtype=np.float64)
    uvs = np.asarray(loaded['uvs'][start:start + count], dtype=np.float64)
    used = np.zeros(len(positions), dtype=bool)
    used[chosen.reshape(-1)] = True
    meshes = []
    for indices in _connected_indices(chosen, len(positions)):
        indices = indices[used[indices]]
        if len(indices) < 100:
            continue
        remap = {int(old): new for new, old in enumerate(indices)}
        member = set(remap)
        local_triangles = [
            (remap[int(a)], remap[int(b)], remap[int(c)])
            for a, b, c in chosen
            if int(a) in member and int(b) in member and int(c) in member
        ]
        pts = positions[indices]
        pivot, axis = shaft_frame(pts)
        meshes.append({
            'positions': pts,
            'local_positions': pts - pivot,
            'normals': normals[indices],
            'uvs': uvs[indices],
            'triangles': np.asarray(local_triangles, dtype=np.int32),
            'pivot': pivot,
            'axis': axis,
            'material': MESH_GROUP,
            'texture': group.get('texture') or '',
            'kd': list(group.get('kd') or (0.7, 0.72, 0.74)),
            'side': 'starboard' if float(pivot[2]) >= 0.0 else 'port',
        })
    meshes.sort(key=lambda item: float(item['pivot'][2]))
    return meshes


class PropellerVisualClock:
    """Presentation clock. ``shaft_speed_rad_s`` is the only rate input.

    None selects ``VISUAL_ONLY_SHAFT_SPEED_RAD_S``. The angle is
    ``initial + rate * elapsed``. Elapsed is the supplied simulation or
    presentation time while RUNNING. Samples while paused, stopped, or
    ready do not move it, and the value at a given elapsed time does not
    depend on how many frames fell in between.
    """

    def __init__(self, initial_angle_rad: float = INITIAL_ANGLE_RAD):
        self.initial_angle_rad = float(initial_angle_rad)
        self.shaft_speed_rad_s: float | None = None
        self.state = 'READY'
        self.elapsed_s = 0.0
        self._origin_t = 0.0

    @property
    def rate_source(self) -> str:
        return 'VISUAL_ONLY' if self.shaft_speed_rad_s is None else 'SCIENTIFIC_SIGNAL'

    @property
    def effective_shaft_speed_rad_s(self) -> float:
        if self.shaft_speed_rad_s is None:
            return VISUAL_ONLY_SHAFT_SPEED_RAD_S
        value = float(self.shaft_speed_rad_s)
        if not math.isfinite(value):
            raise ValueError('shaft_speed_rad_s must be finite')
        return value

    @property
    def angle_rad(self) -> float:
        return self.initial_angle_rad + self.effective_shaft_speed_rad_s * self.elapsed_s

    def run(self) -> None:
        if self.state not in ('READY', 'STOPPED'):
            raise ValueError(f'RUN only valid from READY or STOPPED, not {self.state}')
        self.state = 'RUNNING'
        self.elapsed_s = 0.0
        self._origin_t = 0.0

    def pause(self) -> None:
        if self.state != 'RUNNING':
            raise ValueError('PAUSE only valid while RUNNING')
        self.state = 'PAUSED'

    def resume(self) -> None:
        if self.state != 'PAUSED':
            raise ValueError('RESUME only valid while PAUSED')
        self.state = 'RUNNING'

    def stop(self) -> None:
        if self.state in ('RUNNING', 'PAUSED'):
            self.state = 'STOPPED'

    def reset(self) -> None:
        self.state = 'READY'
        self.elapsed_s = 0.0
        self._origin_t = 0.0

    def sample(self, simulation_time_s: float) -> float:
        if self.state != 'RUNNING':
            return self.angle_rad
        time_s = float(simulation_time_s)
        if not math.isfinite(time_s):
            raise ValueError('simulation time must be finite')
        self.elapsed_s = time_s - self._origin_t
        return self.angle_rad

    def frame_fields(self) -> dict:
        """Scene-bridge fields. Not a SimulationFrame and not a physical RPM."""
        return {
            'propeller_angle_rad': self.angle_rad,
            'propeller_classification': CLASSIFICATION,
            'propeller_rate_source': self.rate_source,
            'propeller_elapsed_s': self.elapsed_s,
            'propeller_shaft_speed_rad_s': self.effective_shaft_speed_rad_s,
        }


def sync_presentation(clock: PropellerVisualClock, mode: str | None, simulation_time_s: float) -> float:
    """Map the GUI run state onto the presentation clock. Does not edit ``mode``."""
    label = str(mode or 'READY')
    if label in _SPINNING:
        if clock.state in ('READY', 'STOPPED'):
            clock.run()
        elif clock.state == 'PAUSED':
            clock.resume()
        return clock.sample(simulation_time_s)
    if label in _PAUSED:
        if clock.state == 'RUNNING':
            clock.pause()
        return clock.angle_rad
    if label in _STOPPED:
        if clock.state == 'RUNNING':
            clock.sample(simulation_time_s)
            clock.stop()
        elif clock.state == 'PAUSED':
            clock.stop()
        return clock.angle_rad
    if label == 'READY' and clock.state != 'READY':
        clock.reset()
    return clock.angle_rad

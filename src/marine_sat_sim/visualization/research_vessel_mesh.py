"""Research Vessel II runtime mesh. Source ZIP is not modified.

File frame: Blender Y-up, bow toward +Z, metres.
Qt frame: +X forward, +Y up, +Z starboard.
Adapter, applied once when building the runtime mesh:
    forward = file_z - file_z_center
    up = file_y - waterline_y
    starboard = -file_x
The waterline value is a visual estimate, not a survey.
"""
from __future__ import annotations
import hashlib
import zipfile
from pathlib import Path
import numpy as np

VISUAL_ID = 'visual.vessel.research-vessel-ii'
LEGACY_ID = 'visual.vessel.legacy-procedural'
SOURCE_ZIP = 'research-vessel-ii.zip'
INNER = 'source/Research vessel II.zip'
OBJ = 'Research Vessel II/Research Vessel II.obj'
WATERLINE_Y = 2.20
LENGTH_CENTER_Z = (-17.6399 + 13.391799) / 2.0
# Wheelhouse centerline, raised on the generic visual platform so the
# reflector is above the flanking towers. File coordinates (x, y, z).
# Authored after inspection. Not a runtime search and not the highest vertex.
MOUNT_FILE_XYZ = (0.0, 10.75, -3.1240505)


def repository_root() -> Path:
    return Path(__file__).resolve().parents[3]


def runtime_cache(root: Path | None = None) -> Path:
    return (root or repository_root()) / 'data' / 'assets' / 'visuals' / 'research-vessel-ii' / 'runtime_qt_materials.npz'


def texture_dir(root: Path | None = None) -> Path:
    return (root or repository_root()) / 'data' / 'assets' / 'visuals' / 'research-vessel-ii' / 'textures'


def adapt_points(points: np.ndarray) -> np.ndarray:
    """File XYZ metres -> Qt vessel metres. Vectorised."""
    out = np.empty_like(points, dtype=np.float64)
    out[:, 0] = points[:, 2] - LENGTH_CENTER_Z
    out[:, 1] = points[:, 1] - WATERLINE_Y
    out[:, 2] = -points[:, 0]
    return out


def mount_local_m() -> tuple[float, float, float]:
    x, y, z = MOUNT_FILE_XYZ
    adapted = adapt_points(np.array([[x, y, z]], dtype=np.float64))[0]
    return float(adapted[0]), float(adapted[1]), float(adapted[2])


def _parse_mtl(text: str) -> dict:
    materials = {}
    current = None
    for line in text.splitlines():
        if line.startswith('newmtl '):
            current = line.split(None, 1)[1].strip()
            materials[current] = {'kd': (0.7, 0.72, 0.74), 'map_kd': None}
        elif current and line.startswith('Kd '):
            parts = line.split()
            materials[current]['kd'] = (float(parts[1]), float(parts[2]), float(parts[3]))
        elif current and line.startswith('map_Kd '):
            materials[current]['map_kd'] = line.split(None, 1)[1].strip()
    return materials


def _match_texture(name: str | None, outer_names: dict) -> str | None:
    if not name:
        return None
    if name in outer_names:
        return outer_names[name]
    stem = name.rsplit('.', 1)[0]
    exact = [path for filename, path in outer_names.items() if filename.rsplit('.', 1)[0] == stem]
    return exact[0] if len(exact) == 1 else None


def build_runtime_mesh(root: Path | None = None) -> dict:
    """Keep every OBJ material group and its UV set. The grey cache did not."""
    root = root or repository_root()
    archive = root / SOURCE_ZIP
    if not archive.is_file():
        raise FileNotFoundError(str(archive))
    source_hash = hashlib.sha256(archive.read_bytes()).hexdigest()
    positions = []
    texcoords = []
    corner_v = []
    corner_vt = []
    material_per_face = []
    current = ''
    with zipfile.ZipFile(archive) as outer, zipfile.ZipFile(outer.open(INNER)) as inner:
        materials = _parse_mtl(inner.read('Research Vessel II/Research Vessel II.mtl').decode('utf-8', 'replace'))
        outer_names = {item.split('/')[-1]: item for item in outer.namelist()}
        with inner.open(OBJ) as stream:
            for raw in stream:
                if raw.startswith(b'v '):
                    parts = raw.split()
                    positions.append((float(parts[1]), float(parts[2]), float(parts[3])))
                elif raw.startswith(b'vt '):
                    parts = raw.split()
                    texcoords.append((float(parts[1]), float(parts[2])))
                elif raw.startswith(b'usemtl '):
                    current = raw.split(None, 1)[1].strip().decode('utf-8', 'replace')
                elif raw.startswith(b'f '):
                    parsed = []
                    for corner in raw.split()[1:]:
                        bits = corner.split(b'/')
                        vertex = int(bits[0]) - 1
                        uv = int(bits[1]) - 1 if len(bits) > 1 and bits[1] else 0
                        parsed.append((vertex, uv))
                    for index in range(1, len(parsed) - 1):
                        triangle = (parsed[0], parsed[index], parsed[index + 1])
                        corner_v.extend(item[0] for item in triangle)
                        corner_vt.extend(item[1] for item in triangle)
                        material_per_face.append(current)
        points = adapt_points(np.asarray(positions, dtype=np.float64))
        uvs = np.asarray(texcoords, dtype=np.float64) if texcoords else np.zeros((1, 2))
        corner_v = np.asarray(corner_v, dtype=np.int32)
        corner_vt = np.asarray(corner_vt, dtype=np.int32)
        material_per_face = np.asarray(material_per_face)
        extracted = texture_dir(root)
        extracted.mkdir(parents=True, exist_ok=True)
        groups = []
        diagnostic = []
        all_positions, all_normals, all_uvs, all_triangles = [], [], [], []
        vertex_base = 0
        for name in dict.fromkeys(material_per_face.tolist()):
            chosen = np.flatnonzero(material_per_face == name)
            triples_v = np.column_stack((corner_v[chosen * 3], corner_v[chosen * 3 + 1], corner_v[chosen * 3 + 2]))
            triples_t = np.column_stack((corner_vt[chosen * 3], corner_vt[chosen * 3 + 1], corner_vt[chosen * 3 + 2]))
            keys = np.stack((triples_v.ravel(), triples_t.ravel()), axis=1)
            unique, inverse = np.unique(keys, axis=0, return_inverse=True)
            local_points = points[unique[:, 0]]
            local_uv = uvs[np.clip(unique[:, 1], 0, len(uvs) - 1)].copy()
            local_uv[:, 1] = 1.0 - local_uv[:, 1]
            local_triangles = inverse.reshape(-1, 3).astype(np.int32)
            local_normals = np.zeros_like(local_points)
            edges = np.cross(local_points[local_triangles[:, 1]] - local_points[local_triangles[:, 0]],
                             local_points[local_triangles[:, 2]] - local_points[local_triangles[:, 0]])
            for column in range(3):
                np.add.at(local_normals, local_triangles[:, column], edges)
            lengths = np.linalg.norm(local_normals, axis=1)
            local_normals /= np.maximum(lengths[:, None], 1e-12)
            record = materials.get(name, {'kd': (0.7, 0.72, 0.74), 'map_kd': None})
            matched = _match_texture(record['map_kd'], outer_names)
            texture_file = ''
            if matched:
                data = outer.read(matched)
                suffix = Path(matched).suffix.lower() or '.jpeg'
                texture_file = f'{len(groups):03d}{suffix}'
                destination = extracted / texture_file
                if not destination.exists() or hashlib.sha256(destination.read_bytes()).digest() != hashlib.sha256(data).digest():
                    destination.write_bytes(data)
            diagnostic.append({
                'material': name, 'triangles': int(len(local_triangles)), 'map_kd': record['map_kd'],
                'texture_in_zip': matched, 'extracted': texture_file, 'uvs': True, 'kd': list(record['kd']),
            })
            groups.append({'name': name, 'start': int(vertex_base), 'count': int(len(local_points)),
                           'triangle_start': int(sum(len(item) for item in all_triangles)),
                           'triangle_count': int(len(local_triangles)), 'texture': texture_file, 'kd': list(record['kd'])})
            all_positions.append(local_points.astype(np.float32))
            all_normals.append(local_normals.astype(np.float32))
            all_uvs.append(local_uv.astype(np.float32))
            all_triangles.append(local_triangles + vertex_base)
            vertex_base += len(local_points)
    return {
        'positions': np.concatenate(all_positions), 'normals': np.concatenate(all_normals),
        'uvs': np.concatenate(all_uvs), 'triangles': np.concatenate(all_triangles),
        'groups': groups, 'diagnostic': diagnostic, 'source_zip_sha256': source_hash,
        'triangles_count': int(sum(item['triangle_count'] for item in groups)),
    }


def ensure_runtime_mesh(root: Path | None = None) -> Path:
    path = runtime_cache(root)
    archive = (root or repository_root()) / SOURCE_ZIP
    source_hash = hashlib.sha256(archive.read_bytes()).hexdigest()
    if path.is_file():
        with np.load(path, allow_pickle=True) as cache:
            if str(cache['source_zip_sha256']) == source_hash and int(cache['pipeline_version']) == 2:
                return path
    mesh = build_runtime_mesh(root)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        path, positions=mesh['positions'], normals=mesh['normals'], uvs=mesh['uvs'],
        triangles=mesh['triangles'], groups=np.array(mesh['groups'], dtype=object),
        diagnostic=np.array(mesh['diagnostic'], dtype=object),
        source_zip_sha256=np.array(source_hash), pipeline_version=np.array(2))
    return path


def load_runtime_arrays(root: Path | None = None):
    path = ensure_runtime_mesh(root)
    with np.load(path, allow_pickle=True) as cache:
        return cache['positions'], cache['triangles'], cache['normals'], str(cache['source_zip_sha256'])


def load_material_groups(root: Path | None = None):
    path = ensure_runtime_mesh(root)
    with np.load(path, allow_pickle=True) as cache:
        return {
            'positions': cache['positions'], 'normals': cache['normals'], 'uvs': cache['uvs'],
            'triangles': cache['triangles'], 'groups': list(cache['groups']),
            'diagnostic': list(cache['diagnostic']), 'source_zip_sha256': str(cache['source_zip_sha256']),
        }

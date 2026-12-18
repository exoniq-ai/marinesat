"""Indexed visual-mesh interchange. Display-only. Never a physical hull or antenna plant."""
from __future__ import annotations
from pathlib import Path
import struct
import numpy as np

PREFERRED_INTERCHANGE = 'gltf'
SUPPORTED_FORMATS = {
    'gltf': 'SUPPORTED',
    'glb': 'SUPPORTED_WITH_CUSTOM_WORK',
    'obj': 'SUPPORTED',
    'stl': 'LIMITED',
    'ply': 'LIMITED',
    'fbx': 'NOT_PRACTICAL',
}


def load_obj(path: Path):
    """Minimal OBJ triangle loader (positions only). Visual interchange, not physics."""
    vertices = []
    faces = []
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        if line.startswith('v '):
            vertices.append([float(x) for x in line.split()[1:4]])
        elif line.startswith('f '):
            idx = []
            for part in line.split()[1:]:
                idx.append(int(part.split('/')[0]) - 1)
            for i in range(1, len(idx) - 1):
                faces.extend([idx[0], idx[i], idx[i + 1]])
    if not vertices or not faces:
        raise ValueError(f'no triangles in {path}')
    return np.asarray(vertices, np.float32), np.asarray(faces, np.uint32)


def normalize_external_visual_mesh(vertices, length_m=17.0, waterline_frac=0.16, y_up_z_forward=True):
    """Scale/center a Y-up visual mesh into MarineSat render metres.

    waterline_frac is visual metadata only. It does not change VesselDefinition draft.
    """
    v = np.asarray(vertices, np.float32).copy()
    if y_up_z_forward:
        v[:, [0, 2]] = np.c_[v[:, 2], -v[:, 0]]
    span = float(np.ptp(v[:, 0]))
    v *= float(length_m) / max(span, 1e-6)
    ymin = float(v[:, 1].min())
    height = float(v[:, 1].max() - ymin)
    v[:, 1] -= ymin + float(waterline_frac) * height
    v[:, 0] -= 0.5 * float(v[:, 0].min() + v[:, 0].max())
    v[:, 2] -= 0.5 * float(v[:, 2].min() + v[:, 2].max())
    return v


def write_foam_sprite(path: Path, size: int = 64) -> Path:
    """Soft white disc with alpha. Generated sprite, not a third-party texture."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    y, x = np.mgrid[0:size, 0:size]
    r = np.hypot(x - (size - 1) / 2, y - (size - 1) / 2) / ((size - 1) / 2)
    a = np.clip(1.0 - r, 0, 1) ** 1.6
    rgb = np.full((size, size, 3), 245, np.uint8)
    alpha = (a * 255).astype(np.uint8)
    raw_rows = []
    for i in range(size):
        row = np.column_stack([rgb[i], alpha[i]])
        raw_rows.append(b'\x00' + np.asarray(row, np.uint8).tobytes())
    raw = b''.join(raw_rows)

    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib_crc(tag, data))

    import zlib
    def zlib_crc(tag, data):
        return zlib.crc32(tag + data) & 0xffffffff

    ihdr = struct.pack('>IIBBBBB', size, size, 8, 6, 0, 0, 0)
    path.write_bytes(
        b'\x89PNG\r\n\x1a\n'
        + chunk(b'IHDR', ihdr)
        + chunk(b'IDAT', zlib.compress(raw, 9))
        + chunk(b'IEND', b''))
    return path


def write_spray_sprite(path: Path, size: int = 32) -> Path:
    """Hard-edged small droplet (spray). Generated sprite; deliberately NOT a soft blob, so a
    few-centimetre falling particle reads as a droplet rather than smoke. VISUAL_ONLY."""
    import zlib
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    y, x = np.mgrid[0:size, 0:size]
    c = (size - 1) / 2
    r = np.hypot(x - c, y - c) / c
    alpha = (np.clip((1.0 - r) * 5.0, 0, 1) * 235).astype(np.uint8)
    shade = np.clip(1.0 - 0.18 * np.hypot(x - c * 0.7, y - c * 0.7) / c, 0.75, 1.0)
    rgb = (np.stack([shade * 236, shade * 244, shade * 246], axis=-1)).astype(np.uint8)
    raw = b''.join(b'\x00' + np.column_stack([rgb[i], alpha[i]]).astype(np.uint8).tobytes() for i in range(size))

    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)
    ihdr = struct.pack('>IIBBBBB', size, size, 8, 6, 0, 0, 0)
    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', ihdr) + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))
    return path

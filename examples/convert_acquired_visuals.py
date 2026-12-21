"""One-shot conversion of acquired CC0 meshes into MarineSat visual coordinates.

Does not change hydrodynamics. Output is display-only.
"""
from __future__ import annotations
import hashlib, json, struct
from datetime import datetime, timezone
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ORIG = ROOT / 'src/marine_sat_sim/resources/assets/visual-acquired/original'
DERIVED = ROOT / 'src/marine_sat_sim/resources/assets/visual-acquired/derived'
GUI_ENV = ROOT / 'src/marine_sat_sim/gui/assets/environment'


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def read_ascii_stl(data: bytes) -> np.ndarray:
    verts = []
    for line in data.decode('latin-1', errors='ignore').splitlines():
        parts = line.strip().split()
        if parts and parts[0] == 'vertex' and len(parts) >= 4:
            verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
    if len(verts) < 9:
        raise ValueError('ASCII STL has too few vertices')
    return np.asarray(verts, dtype=np.float64)


def read_binary_stl(data: bytes) -> np.ndarray:
    count = struct.unpack_from('<I', data, 80)[0]
    dt = np.dtype([('n', '<f4', 3), ('v', '<f4', 9), ('ab', '<u2')])
    tris = np.frombuffer(data, dtype=dt, offset=84, count=count)
    return np.asarray(tris['v'], dtype=np.float64).reshape(-1, 3)


def read_stl(path: Path) -> np.ndarray:
    data = path.read_bytes()
    ascii_like = data[:5].lower() == b'solid' and b'\x00' not in data[:200]
    if ascii_like:
        try:
            return read_ascii_stl(data)
        except ValueError:
            pass
    return read_binary_stl(data)


def permute_longest_to_x(vertices: np.ndarray) -> np.ndarray:
    extent = vertices.max(0) - vertices.min(0)
    order = np.argsort(extent)[::-1]
    # longest -> X, remaining: prefer the second-largest as Z (beam) and smallest as Y (up)
    # after putting longest on X, assign up as the axis with greater vertical-looking spread
    # if we map order[0]->X, choose up as order[2] (smallest extent often draft+freeboard of a hull)
    mapped = np.empty_like(vertices)
    mapped[:, 0] = vertices[:, order[0]]
    mapped[:, 1] = vertices[:, order[2]]
    mapped[:, 2] = vertices[:, order[1]]
    return mapped


def normalize_vessel(vertices: np.ndarray, length_m=17.0, waterline_frac=0.34) -> np.ndarray:
    vertices = permute_longest_to_x(vertices)
    # Flip so more mass sits below mid-height (keel down).
    mid = 0.5 * (vertices[:, 1].min() + vertices[:, 1].max())
    if np.mean(vertices[:, 1] < mid) < 0.5:
        vertices[:, 1] *= -1
    # Bow toward +X: more taper / smaller width near max X.
    lo, hi = vertices[:, 0].min(), vertices[:, 0].max()
    bow = vertices[vertices[:, 0] > hi - 0.15 * (hi - lo)]
    stern = vertices[vertices[:, 0] < lo + 0.15 * (hi - lo)]
    if np.ptp(bow[:, 2]) > np.ptp(stern[:, 2]) + 1e-6:
        vertices[:, 0] *= -1
        vertices[:, 2] *= -1
    span = vertices.max(0) - vertices.min(0)
    scale = length_m / max(span[0], 1e-6)
    vertices = vertices * scale
    keel = vertices[:, 1].min()
    height = vertices[:, 1].max() - keel
    vertices[:, 1] -= keel + waterline_frac * height
    vertices[:, 0] -= 0.5 * (vertices[:, 0].min() + vertices[:, 0].max())
    vertices[:, 2] -= 0.5 * (vertices[:, 2].min() + vertices[:, 2].max())
    return vertices.astype(np.float32)


def normalize_dish(vertices: np.ndarray, diameter_m=1.4) -> np.ndarray:
    vertices = vertices - vertices.mean(0)
    extent = vertices.max(0) - vertices.min(0)
    # Dish face should open along +X (boresight). Use the two larger extents as the aperture.
    order = np.argsort(extent)
    mapped = np.empty_like(vertices)
    mapped[:, 0] = vertices[:, order[0]]  # thinnest = dish depth / boresight
    mapped[:, 1] = vertices[:, order[2]]
    mapped[:, 2] = vertices[:, order[1]]
    if mapped[:, 0].mean() < 0:
        mapped[:, 0] *= -1
    span = max(float(np.ptp(mapped[:, 1])), float(np.ptp(mapped[:, 2])), 1e-6)
    mapped *= diameter_m / span
    mapped[:, 0] -= mapped[:, 0].min()
    return mapped.astype(np.float32)


def triangles_from_soup(vertices: np.ndarray, max_tris=140000):
    n = len(vertices) // 3
    stride = max(1, int(np.ceil(n / max_tris)))
    used = vertices.reshape(-1, 3, 3)[::stride].reshape(-1, 3)
    indices = np.arange(len(used), dtype=np.int32)
    return used, indices


def write_receipt(path: Path, payload: dict):
    path.write_text(json.dumps(payload, indent=2), encoding='utf-8')


def convert_environment():
    from PySide6.QtGui import QImage
    from PySide6.QtWidgets import QApplication
    QApplication.instance() or QApplication([])
    src = ORIG / 'kloofendal_43d_clear_puresky_tonemapped.jpg'
    GUI_ENV.mkdir(parents=True, exist_ok=True)
    image = QImage(str(src))
    if image.isNull():
        raise SystemExit('Failed to read Poly Haven tonemapped JPG')
    scaled = image.scaled(4096, 2048)
    dest = GUI_ENV / 'kloofendal_43d_clear_puresky.png'
    if not scaled.save(str(dest), 'PNG'):
        raise SystemExit('Failed to write environment PNG')
    return dest


def main():
    DERIVED.mkdir(parents=True, exist_ok=True)
    carola_src = ORIG / 'SY_Carola.stl'
    dish_src = ORIG / 'Satelite_Dish_Large.stl'
    print('reading', carola_src.name, flush=True)
    carola_v, carola_i = triangles_from_soup(normalize_vessel(read_stl(carola_src)), max_tris=80000)
    print('reading', dish_src.name, flush=True)
    dish_v, dish_i = triangles_from_soup(normalize_dish(read_stl(dish_src)), max_tris=40000)
    print(f'carola {len(carola_v)} verts / {len(carola_i)//3} tris', flush=True)
    print(f'dish {len(dish_v)} verts / {len(dish_i)//3} tris', flush=True)
    carola_npz = DERIVED / 'sy_carola_visual.npz'
    dish_npz = DERIVED / 'generic_dish_visual.npz'
    np.savez_compressed(carola_npz, vertices=carola_v, indices=carola_i)
    np.savez_compressed(dish_npz, vertices=dish_v, indices=dish_i)
    print('converting environment JPG', flush=True)
    env = convert_environment()
    receipt = dict(
        retrieved_utc=datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ'),
        originals=dict(
            sy_carola=dict(path=str(carola_src.relative_to(ROOT)), bytes=carola_src.stat().st_size, sha256=sha256(carola_src),
                           source='https://commons.wikimedia.org/wiki/File:SY_Carola_-_3D_model_by_Scottish_Maritime_Museum_-_Sketchfab.stl',
                           creator='Scottish Maritime Museum / Scanning The Horizon',
                           license='CC0 1.0', license_url='https://creativecommons.org/publicdomain/zero/1.0/'),
            dish=dict(path=str(dish_src.relative_to(ROOT)), bytes=dish_src.stat().st_size, sha256=sha256(dish_src),
                      source='https://commons.wikimedia.org/wiki/File:Satelite_Dish_Large.stl',
                      creator='RichardEdwards (BlendSwap, Wikimedia reviewed 2019-03-26)',
                      license='CC0 1.0', license_url='https://creativecommons.org/publicdomain/zero/1.0/',
                      label='GENERIC_MARITIME_VISUAL — not an OEM product'),
            sky_hdr=dict(path=str((ORIG/'kloofendal_43d_clear_puresky_2k.hdr').relative_to(ROOT)),
                         bytes=(ORIG/'kloofendal_43d_clear_puresky_2k.hdr').stat().st_size,
                         sha256=sha256(ORIG/'kloofendal_43d_clear_puresky_2k.hdr'),
                         source='https://polyhaven.com/a/kloofendal_43d_clear_puresky',
                         creator='Poly Haven (sky-only edit of Kloofendal 43d Clear)',
                         license='CC0 1.0', license_url='https://polyhaven.com/license'),
            sky_jpg=dict(path=str((ORIG/'kloofendal_43d_clear_puresky_tonemapped.jpg').relative_to(ROOT)),
                         bytes=(ORIG/'kloofendal_43d_clear_puresky_tonemapped.jpg').stat().st_size,
                         sha256=sha256(ORIG/'kloofendal_43d_clear_puresky_tonemapped.jpg')),
        ),
        derived=dict(
            sy_carola=dict(path=str(carola_npz.relative_to(ROOT)), sha256=sha256(carola_npz),
                           vertices=int(len(carola_v)), triangles=int(len(carola_i)//3),
                           bbox_min=carola_v.min(0).tolist(), bbox_max=carola_v.max(0).tolist(),
                           conversion='binary STL → longest axis +X, keel down, length 17 m, waterline at 0.34 of height'),
            dish=dict(path=str(dish_npz.relative_to(ROOT)), sha256=sha256(dish_npz),
                      vertices=int(len(dish_v)), triangles=int(len(dish_i)//3),
                      conversion='binary STL → aperture in YZ, boresight +X, diameter 1.4 m visual'),
            sky_png=dict(path=str(env.relative_to(ROOT)), sha256=sha256(env),
                         conversion='Poly Haven tonemapped JPG scaled to 4096x2048 PNG for Qt light probe'),
        ),
        note='Visual scale 17 m is independent of the synthetic hydrodynamic oscillator. Not S175.',
    )
    write_receipt(DERIVED / 'conversion_receipt.json', receipt)
    print(json.dumps({k: receipt['derived'][k] for k in receipt['derived']}, indent=2))


if __name__ == '__main__':
    main()

"""Canonical NPZ and long-form CSV; explicit, audited source conversion."""
import csv
import json
from pathlib import Path
import numpy as np
from .dataset import HydrodynamicDataset, HydroMetadata

ARRAYS = ('frequency_rad_s', 'heading_rad', 'rigid_body_mass_matrix', 'added_mass',
          'radiation_damping', 'excitation_force_complex', 'hydrostatic_restoring', 'infinite_added_mass')


def save_npz(dataset, path):
    np.savez_compressed(path, **{key: getattr(dataset, key) for key in ARRAYS if getattr(dataset, key) is not None},
                        metadata_json=np.array(dataset.metadata.model_dump_json()))


def load_npz(path):
    with np.load(path, allow_pickle=False) as data:
        if set(data.files) - set(ARRAYS) - {'metadata_json'}:
            raise ValueError('unknown NPZ fields')
        return HydrodynamicDataset(**{key: data[key] for key in ARRAYS if key in data},
                                   metadata=HydroMetadata.model_validate_json(str(data['metadata_json'])))


def save_csv(dataset, path):
    """One CSV plus required .json sidecar with array shapes and metadata."""
    path = Path(path)
    arrays = {key: getattr(dataset, key) for key in ARRAYS if getattr(dataset, key) is not None}
    path.with_suffix('.json').write_text(json.dumps(dict(metadata=dataset.metadata.model_dump(),
        shapes={key: list(value.shape) for key, value in arrays.items()}), indent=2), encoding='utf-8')
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['array', 'flat_index', 'real', 'imag'])
        for key, value in arrays.items():
            for index, element in enumerate(value.ravel()):
                writer.writerow([key, index, element.real, element.imag])


def load_csv(path):
    path = Path(path)
    sidecar = json.loads(path.with_suffix('.json').read_text(encoding='utf-8'))
    if set(sidecar) != {'metadata', 'shapes'} or set(sidecar['shapes']) - set(ARRAYS):
        raise ValueError('unknown CSV schema fields')
    arrays = {key: np.full(shape, np.nan, dtype=complex if key == 'excitation_force_complex' else float)
              for key, shape in sidecar['shapes'].items()}
    seen = set()
    with path.open(newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != ['array', 'flat_index', 'real', 'imag']:
            raise ValueError('CSV columns mismatch')
        for row in reader:
            key, index = row['array'], int(row['flat_index'])
            if key not in arrays or (key, index) in seen or not 0 <= index < arrays[key].size:
                raise ValueError('unknown, duplicate or out-of-range CSV element')
            real, imag = float(row['real']), float(row['imag'])
            if key != 'excitation_force_complex' and imag != 0:
                raise ValueError('real coefficient has imaginary part')
            arrays[key].flat[index] = complex(real, imag) if key == 'excitation_force_complex' else real
            seen.add((key, index))
    return HydrodynamicDataset(**arrays, metadata=HydroMetadata.model_validate(sidecar['metadata']))


def convert_source(*, frequency, headings, mass, added_mass, damping, restoring, excitation_values,
                   metadata, source_frame, frequency_unit, angle_unit, phase_convention,
                   excitation_representation='complex', infinite_added_mass=None):
    """Dimensional SI coefficients only. No density/length normalization guessed.

    Angles govern headings and magnitude/phase input, NOT generalized rotational
    coefficients (which must already be SI/rad). Reference point is in source frame.
    """
    if source_frame not in ('forward_starboard_down', 'forward_port_up'):
        raise ValueError('unsupported frame; explicit adapter required')
    if frequency_unit not in ('rad/s', 'Hz') or angle_unit not in ('rad', 'deg'):
        raise ValueError('unsupported frequency/angle units')
    if phase_convention not in ('exp(+iwt)', 'exp(-iwt)'):
        raise ValueError('unsupported phase convention')
    w = np.asarray(frequency, float) * (2*np.pi if frequency_unit == 'Hz' else 1)
    h = np.asarray(headings, float) * (np.pi/180 if angle_unit == 'deg' else 1)
    values = np.asarray(excitation_values)
    if excitation_representation == 'magnitude_phase':
        if values.shape[-1] != 2 or np.any(values[..., 0] < 0):
            raise ValueError('magnitude_phase requires nonnegative magnitude and phase pairs')
        values = values[..., 0]*np.exp(1j*values[..., 1]*(np.pi/180 if angle_unit == 'deg' else 1))
    elif excitation_representation != 'complex':
        raise ValueError('unsupported excitation representation')
    if phase_convention == 'exp(-iwt)':
        values = values.conj()
    p = np.diag([1., -1., -1.]) if source_frame == 'forward_port_up' else np.eye(3)
    transform = np.zeros((6, 6)); transform[:3, :3] = p; transform[3:, 3:] = np.linalg.det(p)*p
    if source_frame == 'forward_port_up':
        h = -h
    h = h % (2*np.pi)
    order = np.argsort(h)
    def convert_matrix(value):
        converted = transform@np.asarray(value)@transform.T
        return converted[order] if converted.ndim == 4 else converted
    meta = dict(metadata)
    meta.update(coordinate_frame='forward_starboard_down', units='SI_m_rad_N_Nm_generalized',
        phase_convention='exp(+iwt)', heading_convention='propagation_toward_clockwise_from_forward',
        reference_point_m=(p@np.asarray(meta['reference_point_m'])).tolist(),
        conversions=tuple(meta.get('conversions', ())) + (f'explicit conversion: frame={source_frame}; frequency={frequency_unit}; '
            f'angles={angle_unit}; phase={phase_convention}; representation={excitation_representation}; heading wrap/sort',))
    # Caller must explicitly assert dimensional coefficient units before conversion.
    if metadata.get('units') != 'SI_m_rad_N_Nm_generalized':
        raise ValueError('dimensional SI coefficients required; normalized/per-degree coefficients need an adapter')
    return HydrodynamicDataset(w, h[order], convert_matrix(mass), convert_matrix(added_mass),
        convert_matrix(damping), np.einsum('ij,hwj->hwi', transform, values)[order],
        convert_matrix(restoring), HydroMetadata.model_validate(meta),
        None if infinite_added_mass is None else convert_matrix(infinite_added_mass))

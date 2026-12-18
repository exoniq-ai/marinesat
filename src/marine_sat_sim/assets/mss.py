"""Read MSS vessel arrays without claiming a canonical physics conversion.

MSS transfer functions can contain preallocated unused velocity slots. This
reader retains every source value, labels active slots, and never clips,
symmetrizes, extrapolates, or executes MATLAB code.
"""
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
import numpy as np
from scipy.io import loadmat


def _array(value, shape, name):
    result = np.array(value, dtype=float, copy=True)
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError(f'{name}: expected finite array {shape}, got {result.shape}')
    result.setflags(write=False)
    return result


@dataclass(frozen=True)
class MSSSourceVessel:
    source_sha256: str
    frequency: np.ndarray
    headings: np.ndarray
    velocities: np.ndarray
    mass: np.ndarray
    added_mass: np.ndarray
    damping: np.ndarray
    restoring: np.ndarray
    force_amplitude: np.ndarray
    force_phase: np.ndarray
    motion_amplitude: np.ndarray
    motion_phase: np.ndarray

    def canonical_dataset(self):
        raise ValueError('SOURCE_CONVENTION_REVIEW_PENDING: no implicit MSS physics conversion')

    def summary(self):
        return dict(status='SOURCE_ARRAYS_READ_NOT_PHYSICS_VALIDATED',
            sha256=self.source_sha256, frequencies=len(self.frequency),
            headings=len(self.headings), active_velocities=self.velocities.tolist(),
            transfer_velocity_slots=self.force_amplitude.shape[-1],
            coefficient_shape=list(self.added_mass.shape),
            transfer_shape=list(self.force_amplitude.shape),
            transformations=[], canonical_execution_enabled=False)


def read_mss_vessel(path, expected_sha256):
    path = Path(path)
    data = path.read_bytes()
    digest = sha256(data).hexdigest()
    if digest != expected_sha256:
        raise ValueError('MSS payload SHA-256 mismatch')
    # Parse the exact verified bytes, not a second potentially changed file read.
    from io import BytesIO
    raw = loadmat(BytesIO(data), simplify_cells=True)
    vessel = raw.get('vessel')
    if not isinstance(vessel, dict):
        raise ValueError('Missing MSS vessel structure')
    axes = []
    for key in ('freqs', 'headings', 'velocities'):
        value = np.atleast_1d(vessel[key])
        if value.ndim != 1 or not len(value) or not np.all(np.diff(value) > 0):
            raise ValueError(f'{key}: strictly increasing vector required')
        axes.append(_array(value, value.shape, key))
    w, h, speed = axes
    if w[0] < 0 or speed[0] < 0 or h[0] < 0 or h[-1] >= 2*np.pi:
        raise ValueError('Invalid source axis domain')
    coefficients = [_array(vessel[key], (6, 6, len(w), len(speed)), key)
                    for key in ('A', 'B', 'C')]
    transfers = []
    for key in ('forceRAO', 'motionRAO'):
        rao = vessel[key]
        if not np.array_equal(np.atleast_1d(rao['w']), w):
            raise ValueError('Different source RAO frequency grid; explicit mapping required')
        for field in ('amp', 'phase'):
            cells = rao[field]
            if len(cells) != 6:
                raise ValueError('Six source RAO DOFs required')
            array = np.stack(list(cells))
            if array.ndim != 4 or array.shape[-1] < len(speed):
                raise ValueError('Insufficient RAO velocity slots')
            transfers.append(_array(array, (6, len(w), len(h), array.shape[-1]), key+'.'+field))
    if any(array.shape != transfers[0].shape for array in transfers):
        raise ValueError('RAO array shapes differ')
    return MSSSourceVessel(digest, w, h, speed,
        _array(vessel['MRB'], (6, 6), 'MRB'), *coefficients, *transfers)

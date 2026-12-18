"""Shared finite SI-value and immutable configuration validation."""
from typing import Literal
import numpy as np
from pydantic import BaseModel, ConfigDict

class Parameters(BaseModel):
    """Immutable, finite configuration; no inferred measurement provenance."""
    model_config = ConfigDict(frozen=True, extra='forbid', allow_inf_nan=False)
    source: Literal['synthetic', 'estimated', 'manufacturer', 'measured', 'validated'] = 'synthetic'

def array(value, shape: tuple[int, ...]) -> np.ndarray:
    """Validate finite array shape at public numerical boundaries."""
    result = np.asarray(value, dtype=float)
    if result.shape != shape or not np.all(np.isfinite(result)):
        raise ValueError(f'Expected finite array of shape {shape}')
    return result

def symmetric(value, size: int, positive: bool = False) -> np.ndarray:
    """Validate symmetric positive (semi)definite matrix."""
    result = array(value, (size, size))
    if not np.allclose(result, result.T, atol=1e-12, rtol=1e-12):
        raise ValueError('Matrix must be symmetric')
    eig = np.linalg.eigvalsh(result)
    if (eig.min() <= 0 if positive else eig.min() < -1e-10):
        raise ValueError('Matrix has invalid eigenvalues')
    return result

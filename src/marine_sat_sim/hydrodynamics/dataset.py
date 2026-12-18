"""Strict canonical SI, body-at-equilibrium, forward/starboard/down dataset."""
from dataclasses import dataclass
from typing import Literal
import numpy as np
from pydantic import BaseModel, ConfigDict, Field

DOFS = ('surge', 'sway', 'heave', 'roll', 'pitch', 'yaw')


class HydroMetadata(BaseModel):
    model_config = ConfigDict(extra='forbid', frozen=True, allow_inf_nan=False, revalidate_instances='always')
    source: Literal['synthetic', 'benchmark', 'manufacturer', 'solver_generated',
                    'measured', 'estimated', 'validated']
    source_reference: str = Field(min_length=1)
    solver_name: str = Field(min_length=1)
    solver_version: str = Field(min_length=1)
    date: str = Field(min_length=1)
    vessel: str = Field(min_length=1)
    case_name: str = Field(min_length=1)
    scale: float = Field(gt=0)
    coordinate_frame: Literal['forward_starboard_down']
    dof_order: tuple[str, ...]
    units: Literal['SI_m_rad_N_Nm_generalized']
    phase_convention: Literal['exp(+iwt)']
    heading_convention: Literal['propagation_toward_clockwise_from_forward']
    frequency_basis: Literal['encounter']
    reference_point_m: tuple[float, float, float]
    water_density_kg_m3: float = Field(gt=0)
    water_depth_m: float | Literal['infinite']
    vessel_speed_m_s: float = Field(ge=0)
    periodic_headings: bool
    uncertainty: dict
    conversions: tuple[str, ...] = ()
    notes: str = ''


def checked(value, shape, name, matrix=False, positive=False):
    if name != 'excitation' and np.iscomplexobj(value):
        raise ValueError(f'{name}: real coefficients required; imaginary parts cannot be discarded')
    result = np.array(value, dtype=complex if name == 'excitation' else float, copy=True)
    if result.shape != shape or not np.all(np.isfinite(result)):
        raise ValueError(f'{name}: expected finite {shape}, got {result.shape}')
    if matrix:
        if not np.allclose(result, result.swapaxes(-1, -2), rtol=1e-9, atol=1e-10):
            raise ValueError(f'{name}: must be symmetric')
        eigenvalues = np.linalg.eigvalsh(result)
        tolerance = 1e-10 * max(1., float(np.max(np.abs(result))))
        if (positive and np.any(eigenvalues <= 0)) or (not positive and np.any(eigenvalues < -tolerance)):
            raise ValueError(f'{name}: not positive {"definite" if positive else "semidefinite"}')
    result.setflags(write=False)
    return result


@dataclass(frozen=True)
class HydrodynamicDataset:
    frequency_rad_s: np.ndarray
    heading_rad: np.ndarray
    rigid_body_mass_matrix: np.ndarray
    added_mass: np.ndarray
    radiation_damping: np.ndarray
    excitation_force_complex: np.ndarray
    hydrostatic_restoring: np.ndarray
    metadata: HydroMetadata
    infinite_added_mass: np.ndarray | None = None

    def __post_init__(self):
        meta = HydroMetadata.model_validate(self.metadata)
        if meta.dof_order != DOFS:
            raise ValueError('canonical DOF order required')
        if meta.water_depth_m != 'infinite' and meta.water_depth_m <= 0:
            raise ValueError('water depth must be positive')
        object.__setattr__(self, 'metadata', meta)
        w = np.asarray(self.frequency_rad_s)
        h = np.asarray(self.heading_rad)
        if w.ndim != 1 or len(w) < 2 or not np.all(np.diff(w) > 0) or w[0] < 0:
            raise ValueError('frequency: at least two strictly increasing nonnegative values')
        if h.ndim != 1 or len(h) < 1 or not np.all(np.diff(h) > 0) or np.any(h < 0) or np.any(h >= 2*np.pi):
            raise ValueError('heading: strictly increasing in [0, 2pi)')
        for name, value, shape in [('frequency_rad_s', w, w.shape), ('heading_rad', h, h.shape)]:
            object.__setattr__(self, name, checked(value, shape, name))
        for name in ('rigid_body_mass_matrix', 'hydrostatic_restoring', 'infinite_added_mass'):
            value = getattr(self, name)
            if value is None and name != 'infinite_added_mass':
                raise ValueError(f'{name}: required matrix missing')
            if value is not None:
                # A_inf may be indefinite; only M+A_inf must be SPD.
                object.__setattr__(self, name, checked(value, (6, 6), name,
                    matrix=name != 'infinite_added_mass', positive=name == 'rigid_body_mass_matrix'))
        for name in ('added_mass', 'radiation_damping'):
            value = np.asarray(getattr(self, name))
            shape = (len(w), 6, 6) if value.ndim == 3 else (len(h), len(w), 6, 6)
            value = checked(value, shape, name, matrix=name == 'radiation_damping')
            if not np.allclose(value, value.swapaxes(-1, -2), rtol=1e-9, atol=1e-10):
                raise ValueError(f'{name}: must be symmetric')
            object.__setattr__(self, name, value)
        checked(self.rigid_body_mass_matrix + self.added_mass, self.added_mass.shape,
                'M+A', matrix=True, positive=True)
        if self.infinite_added_mass is not None:
            checked(self.rigid_body_mass_matrix + self.infinite_added_mass, (6, 6),
                    'M+A_inf', matrix=True, positive=True)
        object.__setattr__(self, 'excitation_force_complex', checked(self.excitation_force_complex,
            (len(h), len(w), 6), 'excitation'))

    def summary(self):
        return dict(metadata=self.metadata.model_dump(), frequency_range_rad_s=[float(self.frequency_rad_s[0]),
            float(self.frequency_rad_s[-1])], frequency_count=len(self.frequency_rad_s),
            headings_rad=self.heading_rad.tolist(), added_mass_shape=list(self.added_mass.shape),
            radiation_damping_shape=list(self.radiation_damping.shape),
            a_infinity_policy='provided' if self.infinite_added_mass is not None else 'Cummins unavailable',
            response_units=['m/m']*3+['rad/m']*3)

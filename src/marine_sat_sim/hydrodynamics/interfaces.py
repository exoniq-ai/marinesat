"""Future ports only. No mesh processing, hydrostatics synthesis or BEM solver."""
from dataclasses import dataclass
from typing import Protocol
import numpy as np
from .dataset import HydrodynamicDataset


@dataclass(frozen=True)
class Panel:
    vertex_indices: tuple[int, ...]


@dataclass(frozen=True)
class Mesh:
    vertices_m: np.ndarray
    panels: tuple[Panel, ...]
    coordinate_frame: str


@dataclass(frozen=True)
class HullGeometry:
    source_path: str
    length_unit: str
    coordinate_frame: str


@dataclass(frozen=True)
class HydrostaticProperties:
    displacement_m3: float
    waterplane_area_m2: float
    center_of_buoyancy_m: tuple[float, float, float]
    metacentric_heights_m: tuple[float, float]
    source_reference: str


class HydrodynamicSolver(Protocol):
    def solve(self, mesh: Mesh, frequency_rad_s: np.ndarray, heading_rad: np.ndarray,
              properties: HydrostaticProperties) -> HydrodynamicDataset: ...


class RadiationMemory(Protocol):
    """Future state-space/Prony implementation must expose implicit velocity term."""
    def known_force_and_velocity_jacobian(self, dt_s: float) -> tuple[np.ndarray, np.ndarray]: ...
    def commit(self, velocity: np.ndarray) -> None: ...


class DirectionalSpectrum(Protocol):
    def density(self, frequency_rad_s: np.ndarray, heading_rad: np.ndarray) -> np.ndarray: ...

"""Versioned nominal GEO reference, explicitly distinct from measured ephemerides."""
from datetime import datetime
from typing import Literal, Protocol
import numpy as np
from pydantic import Field, model_validator
from marine_sat_sim.components.models import Model
from marine_sat_sim.assets.models import AssetReference, DatasetProvenance
from marine_sat_sim.math.coordinates import geodetic_to_ecef, ecef_to_ned_rotation
from marine_sat_sim.core.validation import array
from .geo import az_el


class NominalGEOReference(Model):
    satellite: AssetReference
    orbit: AssetReference
    provenance: DatasetProvenance
    longitude_deg: float = Field(ge=-180, le=180)
    radius_m: float = Field(gt=6378137)
    radius_basis: str = Field(min_length=1)
    fidelity: Literal['NOMINAL_GEO_NOT_EPHEMERIS'] = 'NOMINAL_GEO_NOT_EPHEMERIS'

    @model_validator(mode='after')
    def kinds(self):
        if self.satellite.kind != 'SatelliteDefinition' or self.orbit.kind != 'OrbitModel':
            raise ValueError('Individual satellite and orbit references required')
        return self

    def position_ecef(self):
        lon = np.deg2rad(self.longitude_deg)
        return self.radius_m * np.array([np.cos(lon), np.sin(lon), 0.])

    def line_of_sight(self, latitude, longitude, altitude, offset_ned=None):
        result=self.observe(latitude,longitude,altitude,offset_ned)
        return result['los_ned'],result['visible']

    def observe(self, latitude, longitude, altitude, offset_ned=None, elevation_mask_rad=0., t_s=None):
        """t_s is ignored: a nominal GEO slot is stationary in ECEF."""
        return observe_ecef(self.position_ecef(), latitude, longitude, altitude,
            offset_ned, elevation_mask_rad, fidelity=self.fidelity)


def observe_ecef(position_ecef, latitude, longitude, altitude, offset_ned=None,
                 elevation_mask_rad=0., *, fidelity, velocity_ecef_m_s=None):
    """LOS, range, az/el from an ECEF satellite position. Optional relative LOS rate."""
    array([elevation_mask_rad], (1,))
    if not 0 <= elevation_mask_rad <= np.pi/2:
        raise ValueError('Elevation mask must be in [0, pi/2]')
    ground = geodetic_to_ecef(latitude, longitude, altitude)
    rotation = ecef_to_ned_rotation(latitude, longitude)
    if offset_ned is not None:
        ground = ground + rotation.T @ array(offset_ned, (3,))
    delta_ecef = np.asarray(position_ecef, float) - ground
    delta = rotation @ delta_ecef
    distance = float(np.linalg.norm(delta))
    if distance == 0:
        raise ValueError('Observer coincides with satellite')
    los = delta / distance
    azimuth, elevation = az_el(los)
    result = dict(los_ned=los, range_m=distance, azimuth_rad=azimuth,
        elevation_rad=elevation, visible=bool(elevation > elevation_mask_rad), fidelity=fidelity)
    if velocity_ecef_m_s is not None:
        relative = rotation @ np.asarray(velocity_ecef_m_s, float)
        result['range_rate_m_s'] = float(np.dot(los, relative))
        result['los_rate_rad_s'] = float(np.linalg.norm(np.cross(los, relative)) / distance)
    else:
        result['range_rate_m_s'] = 0.
        result['los_rate_rad_s'] = 0.
    return result


class OrbitState(Model):
    """Future providers must return explicit epoch/frame; no fake propagation."""
    epoch_utc: datetime
    frame: Literal['ECEF','TEME','GCRF']
    position_m: tuple[float,float,float]
    velocity_m_s: tuple[float,float,float]
    source: AssetReference

    @model_validator(mode='after')
    def explicit_epoch(self):
        if self.epoch_utc.utcoffset() is None:
            raise ValueError('Timezone-aware orbit epoch required')
        if self.source.kind != 'OrbitModel':
            raise ValueError('OrbitModel source required')
        return self


class OrbitProvider(Protocol):
    def state_at(self, epoch_utc: datetime) -> OrbitState: ...


def load_nominal_geo(registry, satellite_reference):
    """Resolve exact registered identities and a hash-verified typed payload."""
    descriptor = registry.resolve(satellite_reference)
    if descriptor.kind != 'SatelliteDefinition':
        raise ValueError('Individual SatelliteDefinition required')
    payloads = [p for p in descriptor.payloads if p.format == 'marinesat.nominal-geo.v1']
    if len(payloads) != 1:
        raise ValueError('Exactly one nominal GEO payload required')
    result = NominalGEOReference.model_validate_json(registry.read_payload(satellite_reference, payloads[0].path))
    if result.satellite.key != descriptor.key or result.orbit not in descriptor.dependencies:
        raise ValueError('GEO payload identities disagree with descriptor')
    registry.resolve(result.orbit)
    return result

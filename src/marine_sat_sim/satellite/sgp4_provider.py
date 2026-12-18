"""Pinned SGP4 provider. TEME is deliberately not labelled ECEF.

Install the ``orbit`` extra. No network retrieval or implicit current epoch.
"""
from datetime import datetime, timezone
from typing import Literal
import hashlib
import json
import math
from importlib.metadata import version
import numpy as np
from pydantic import Field
from sgp4.api import Satrec, WGS72
from sgp4.conveniences import sat_epoch_datetime
from marine_sat_sim.components.models import Model
from marine_sat_sim.assets.models import AssetReference, DatasetProvenance
from .reference import OrbitState
from .frames import teme_to_pef


class SGP4Provider:
    def __init__(self, satellite, source, payload_sha256):
        if version('sgp4') != '2.25':
            raise ValueError('Validated provider requires sgp4==2.25')
        if source.kind != 'OrbitModel':
            raise ValueError('OrbitModel reference required')
        from sgp4.conveniences import check_satrec, sat_epoch_datetime
        check_satrec(satellite)
        values = [getattr(satellite, name) for name in
                  ('ecco', 'inclo', 'nodeo', 'argpo', 'mo', 'no_kozai', 'bstar', 'ndot', 'nddot')]
        if not all(math.isfinite(x) for x in values):
            raise ValueError('Finite orbital elements required')
        if not 0 <= satellite.ecco < 1 or satellite.no_kozai <= 0:
            raise ValueError('Elliptic orbit and positive mean motion required')
        self._satellite = satellite
        self.source = source.model_copy(deep=True)
        self.payload_sha256 = payload_sha256
        self.epoch_utc = sat_epoch_datetime(satellite).astimezone(timezone.utc)

    @classmethod
    def from_tle(cls, line1, line2, source):
        from sgp4.api import Satrec, WGS72
        from sgp4.io import verify_checksum, twoline2rv
        from sgp4.earth_gravity import wgs72
        if any(len(line) != 69 or not line[-1].isdigit() for line in (line1, line2)):
            raise ValueError('Two exact 69-character checksummed TLE lines required')
        verify_checksum(line1, line2)
        twoline2rv(line1, line2, wgs72)  # Strict ASCII/column/identity validation.
        digest = hashlib.sha256((line1+'\n'+line2).encode('ascii')).hexdigest()
        return cls(Satrec.twoline2rv(line1, line2, WGS72), source, digest)

    @classmethod
    def from_omm(cls, fields, source):
        from sgp4.api import Satrec, WGS72
        from sgp4 import omm
        for name, expected in {'CENTER_NAME':'EARTH', 'REF_FRAME':'TEME',
                               'TIME_SYSTEM':'UTC', 'MEAN_ELEMENT_THEORY':'SGP4'}.items():
            if fields.get(name) != expected:
                raise ValueError(f'Explicit {name}={expected} required')
        payload = dict(fields)
        epoch = datetime.fromisoformat(payload['EPOCH'].replace('Z', '+00:00'))
        if epoch.utcoffset() is not None and epoch.utcoffset().total_seconds() != 0:
            raise ValueError('OMM epoch must use declared UTC time system')
        payload['EPOCH'] = epoch.replace(tzinfo=None).isoformat(timespec='microseconds')
        satellite = Satrec()
        omm.initialize(satellite, payload, WGS72)
        digest = hashlib.sha256(json.dumps(fields, sort_keys=True, allow_nan=False).encode()).hexdigest()
        return cls(satellite, source, digest)

    def state_at(self, epoch_utc: datetime) -> OrbitState:
        from sgp4.api import SGP4_ERRORS
        from sgp4.conveniences import jday_datetime
        if epoch_utc.utcoffset() is None:
            raise ValueError('Timezone-aware propagation epoch required')
        epoch = epoch_utc.astimezone(timezone.utc)
        error, position, velocity = self._satellite.sgp4(*jday_datetime(epoch))
        if error:
            raise ValueError(f'SGP4 propagation failed: {SGP4_ERRORS.get(error, error)}')
        return OrbitState(epoch_utc=epoch, frame='TEME', source=self.source,
                          position_m=tuple(x*1000 for x in position),
                          velocity_m_s=tuple(x*1000 for x in velocity))

    def provenance(self):
        return dict(provider='sgp4', version='2.25', gravity='WGS72', frame='TEME',
                    orbit=self.source.model_dump(mode='json'), payload_sha256=self.payload_sha256,
                    orbit_epoch_utc=self.epoch_utc.isoformat(),
                    classification='PROPAGATED_REFERENCE_NOT_MEASURED_EPHEMERIS')


class TwoLineElement(Model):
    name: str = Field(min_length=1)
    line1: str = Field(min_length=68, max_length=69)
    line2: str = Field(min_length=68, max_length=69)
    provenance: DatasetProvenance


class TLESatellitePayload(Model):
    """Registered public TLE. Not a fabricated element set and not a GEO slot."""
    satellite: AssetReference
    orbit: AssetReference
    name: str = Field(min_length=1)
    norad_cat_id: int = Field(ge=0, le=99999)
    line1: str = Field(min_length=68, max_length=69)
    line2: str = Field(min_length=68, max_length=69)
    provenance: DatasetProvenance
    default_simulation_start_utc: datetime
    catalog_sha256: str = Field(pattern=r'^[0-9a-f]{64}$')

    def model_post_init(self, _):
        if self.default_simulation_start_utc.tzinfo is None or self.default_simulation_start_utc.utcoffset() is None:
            raise ValueError('Timezone-aware simulation start required')
        if self.satellite.kind != 'SatelliteDefinition' or self.orbit.kind != 'OrbitModel':
            raise ValueError('TLE payload requires SatelliteDefinition and OrbitModel')

    def tle(self) -> TwoLineElement:
        return TwoLineElement(name=self.name, line1=self.line1, line2=self.line2, provenance=self.provenance)


def parse_tle_catalog(text: str, provenance: DatasetProvenance) -> list[TwoLineElement]:
    lines = [ln.rstrip('\n') for ln in text.splitlines() if ln.strip()]
    if len(lines) % 3:
        raise ValueError('TLE catalog must be name/line1/line2 triples')
    result = []
    for i in range(0, len(lines), 3):
        name, line1, line2 = lines[i].strip(), lines[i+1], lines[i+2]
        if not line1.startswith('1 ') or not line2.startswith('2 '):
            raise ValueError('Invalid TLE line prefix for '+name)
        result.append(TwoLineElement(name=name, line1=line1, line2=line2, provenance=provenance))
    return result


def load_tle_satellite(registry, satellite_reference):
    descriptor = registry.resolve(satellite_reference)
    if descriptor.kind != 'SatelliteDefinition':
        raise ValueError('Individual SatelliteDefinition required')
    payloads = [p for p in descriptor.payloads if p.format == 'marinesat.tle.v1']
    if len(payloads) != 1:
        raise ValueError('Exactly one TLE payload required')
    result = TLESatellitePayload.model_validate_json(registry.read_payload(satellite_reference, payloads[0].path))
    if result.satellite.key != descriptor.key or result.orbit not in descriptor.dependencies:
        raise ValueError('TLE payload identities disagree with descriptor')
    registry.resolve(result.orbit)
    return result


class OrbitMeanMotion(Model):
    """CCSDS OMM Keplerian subset. Unmapped fields remain unused rather than defaulted."""
    object_id: str = Field(min_length=1)
    epoch_utc: datetime
    inclination_deg: float = Field(ge=0, le=180)
    ra_of_asc_node_deg: float = Field(ge=0, lt=360)
    eccentricity: float = Field(ge=0, lt=1)
    arg_of_pericenter_deg: float = Field(ge=0, lt=360)
    mean_anomaly_deg: float = Field(ge=0, lt=360)
    mean_motion_rev_per_day: float = Field(gt=0)
    bstar: float = 0.
    ndot: float = 0.
    nddot: float = 0.
    norad_cat_id: int = Field(ge=0, le=99999)
    provenance: DatasetProvenance

    def model_post_init(self, _):
        if self.epoch_utc.tzinfo is None or self.epoch_utc.utcoffset() is None:
            raise ValueError('Timezone-aware OMM epoch required')


def _satrec_from_tle(tle: TwoLineElement) -> Satrec:
    sat = Satrec.twoline2rv(tle.line1.strip(), tle.line2.strip())
    if sat.error:
        raise ValueError('SGP4 rejected TLE: error '+str(sat.error))
    return sat


def _satrec_from_omm(omm: OrbitMeanMotion) -> Satrec:
    sat = Satrec()
    epoch = omm.epoch_utc.astimezone(timezone.utc)
    days = (epoch - datetime(1949, 12, 31, tzinfo=timezone.utc)).total_seconds() / 86400.
    sat.sgp4init(
        WGS72, 'i', omm.norad_cat_id, days, omm.bstar, omm.ndot, omm.nddot,
        omm.eccentricity, np.deg2rad(omm.arg_of_pericenter_deg), np.deg2rad(omm.inclination_deg),
        np.deg2rad(omm.mean_anomaly_deg), omm.mean_motion_rev_per_day * 2 * np.pi / 1440.,
        np.deg2rad(omm.ra_of_asc_node_deg))
    if sat.error:
        raise ValueError('SGP4 rejected OMM: error '+str(sat.error))
    return sat


class SGP4OrbitProvider:
    """OrbitProvider returning TEME states; ECEF conversion is a separate documented step."""

    def __init__(self, sat: Satrec, source: AssetReference, provenance: DatasetProvenance,
                 element_type: Literal['TLE','OMM']):
        self._sat = sat
        self.source = source
        self.provenance = provenance
        self.element_type = element_type
        epoch = sat_epoch_datetime(sat)
        if epoch.tzinfo is None:
            epoch = epoch.replace(tzinfo=timezone.utc)
        self.epoch_utc = epoch.astimezone(timezone.utc)

    @classmethod
    def from_tle(cls, tle: TwoLineElement, source: AssetReference):
        return cls(_satrec_from_tle(tle), source, tle.provenance, 'TLE')

    @classmethod
    def from_omm(cls, omm: OrbitMeanMotion, source: AssetReference):
        return cls(_satrec_from_omm(omm), source, omm.provenance, 'OMM')

    def state_at(self, epoch_utc: datetime) -> OrbitState:
        if epoch_utc.tzinfo is None or epoch_utc.utcoffset() is None:
            raise ValueError('Timezone-aware orbit epoch required')
        epoch = epoch_utc.astimezone(timezone.utc)
        from sgp4.api import jday as _jday
        fraction = epoch.second + epoch.microsecond * 1e-6
        jd, fr = _jday(epoch.year, epoch.month, epoch.day, epoch.hour, epoch.minute, fraction)
        error, position_km, velocity_km_s = self._sat.sgp4(jd, fr)
        if error:
            raise ValueError('SGP4 propagation error '+str(error))
        position = tuple(float(x)*1000. for x in position_km)
        velocity = tuple(float(x)*1000. for x in velocity_km_s)
        return OrbitState(epoch_utc=epoch, frame='TEME', position_m=position,
                          velocity_m_s=velocity, source=self.source)

    @property
    def norad_cat_id(self) -> int:
        return int(self._sat.satnum)

    def ecef_pef_at(self, epoch_utc: datetime):
        state = self.state_at(epoch_utc)
        r, v, meta = teme_to_pef(state.position_m, state.velocity_m_s, state.epoch_utc)
        return r, v, meta, state

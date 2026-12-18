"""Versioned metadata only; a descriptor never implies an executable model."""
from pathlib import PurePosixPath, PureWindowsPath
from typing import Annotated, Literal
from pydantic import Field, model_validator, field_validator
from marine_sat_sim.components.models import Model

AssetID=Annotated[str,Field(pattern=r'^[a-z][a-z0-9_-]*(?:\.[a-z0-9_-]+)+$')]
Version=Annotated[str,Field(pattern=r'^(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)$')]
Kind=Literal['VesselDefinition','HydrodynamicModel','VesselVisualAsset','OceanEnvironment','OceanVisualAsset',
    'SensorPackage','AntennaDefinition','AntennaDynamics','AntennaRFModel','AntennaVisualAsset',
    'ControllerDefinition','SatelliteDefinition','ConstellationDefinition','OrbitModel','SatelliteRFService',
    'SatelliteVisualAsset','DatasetProvenance','ValidationDataset','ComponentDefinition']
Origin=Literal['SYNTHETIC','VISUAL_ONLY','MANUFACTURER_DATA','OPERATOR_DATA','PUBLISHED_MODEL',
    'EXPERIMENTAL_DATA','VALIDATED_MODEL','DIGITIZED_FROM_FIGURE','USER_PROVIDED','SOURCE_VERIFIED_PAYLOAD_MISSING',
    'SOURCE_REPRODUCTION']

class DatasetProvenance(Model):
    classification: Origin
    source: str=Field(min_length=1)
    source_url_or_doi: str | None=None
    retrieved_utc: str | None=None
    license: str | None=None
    units: str | None=None
    coordinate_convention: str | None=None
    scale: str | None=None
    processing_history: list[str]=Field(default_factory=list)
    validation_evidence: list[str]=Field(default_factory=list)

    @model_validator(mode='after')
    def validation_not_inferred(self):
        if self.classification=='VALIDATED_MODEL' and not self.validation_evidence:
            raise ValueError('VALIDATED_MODEL requires explicit validation evidence')
        return self

class AssetReference(Model):
    asset_id: AssetID
    version: Version
    kind: Kind
    @property
    def key(self):return (self.asset_id,self.version)

class PayloadReference(Model):
    path: str=Field(min_length=1)
    sha256: Annotated[str,Field(pattern=r'^[0-9a-f]{64}$')]
    format: str=Field(min_length=1)
    @field_validator('path')
    @classmethod
    def contained(cls,value):
        win=PureWindowsPath(value);pos=PurePosixPath(value)
        if '\\' in value or win.drive or win.root or pos.is_absolute() or '..' in pos.parts or ':' in value or value=='.':
            raise ValueError('Payload paths must be portable relative paths without traversal')
        return value

class AssetDefinition(AssetReference):
    name: str=Field(min_length=1)
    provenance: DatasetProvenance
    dependencies: list[AssetReference]=Field(default_factory=list)
    payloads: list[PayloadReference]=Field(default_factory=list)
    capabilities: dict[str,str]=Field(default_factory=dict)
    requires: dict[str,str]=Field(default_factory=dict)
    component_definition_ids: list[str]=Field(default_factory=list)
    execution_status: Literal['DESCRIPTOR_ONLY']='DESCRIPTOR_ONLY'
    @model_validator(mode='after')
    def unique(self):
        if len({d.key for d in self.dependencies})!=len(self.dependencies):raise ValueError('Duplicate dependency')
        if len({p.path for p in self.payloads})!=len(self.payloads):raise ValueError('Duplicate payload')
        return self

class AssetComposition(Model):
    """Exact version locks; no renamed graph instance IDs or duplicate catalog."""
    assets: dict[Kind,AssetReference]=Field(default_factory=dict)
    component_bindings: dict[str,str]=Field(default_factory=dict)
    execution_mode: Literal['DESCRIPTOR_ONLY','SYNTHETIC_HYDRO_GEO_REFERENCE','SYNTHETIC_HYDRO_SGP4_REFERENCE']='DESCRIPTOR_ONLY'
    asset_fingerprints: dict[str,str]=Field(default_factory=dict)
    simulation_start_utc: str | None=None
    @model_validator(mode='after')
    def role_types(self):
        if any(role!=ref.kind for role,ref in self.assets.items()):raise ValueError('Composition role/type mismatch')
        if 'SatelliteDefinition' in self.assets and 'ConstellationDefinition' in self.assets:
            raise ValueError('Select an individual satellite OR a constellation target')
        return self


class VisualAssetMetadata(Model):
    """Display-only asset. Never implies vessel hydrodynamics or antenna plant parameters."""
    visual_asset_id: AssetID
    version: Version
    source: str = Field(min_length=1)
    creator: str = Field(min_length=1)
    license: str = Field(min_length=1)
    attribution: str = Field(min_length=1)
    checksum_sha256: str | None = None
    scale: float = Field(default=1., gt=0)
    coordinate_frame: str = Field(min_length=1)
    origin_m: tuple[float, float, float] = (0., 0., 0.)
    mount: str | None = None
    lod: str = 'UNDECLARED'
    materials: list[str] = Field(default_factory=list)
    textures: list[str] = Field(default_factory=list)
    linked_scientific_asset: AssetReference | None = None
    status: Literal['VISUAL_ONLY','NOT_DOWNLOADED'] = 'NOT_DOWNLOADED'
    gates_s_t: Literal['DEFERRED'] = 'DEFERRED'

    @model_validator(mode='after')
    def visual_not_scientific(self):
        if self.checksum_sha256 is not None and (
                len(self.checksum_sha256) != 64 or any(c not in '0123456789abcdef' for c in self.checksum_sha256)):
            raise ValueError('checksum_sha256 must be lowercase hex SHA-256')
        if self.linked_scientific_asset is not None and self.linked_scientific_asset.kind in (
                'VesselVisualAsset','AntennaVisualAsset','OceanVisualAsset','SatelliteVisualAsset'):
            raise ValueError('Visual assets must link to scientific definitions, not other visuals')
        return self

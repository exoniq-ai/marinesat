"""Schema-1 engineering definitions; independent of Qt and project graph classes."""
from datetime import datetime,timezone
from enum import StrEnum
from typing import Literal
from uuid import uuid4
from pydantic import BaseModel,ConfigDict,Field,StrictFloat,StrictInt,StrictStr,model_validator


def identity():return str(uuid4())
def timestamp():return datetime.now(timezone.utc).isoformat()


class Model(BaseModel):
    model_config=ConfigDict(extra='forbid',allow_inf_nan=False,validate_default=True)
    schema_version: Literal[1]=1


class Category(StrEnum):
    VESSEL='VESSEL';MOUNT='MOUNT';ANTENNA='ANTENNA';MOTOR='MOTOR';GEARBOX='GEARBOX';DRIVE='DRIVE'
    ENCODER='ENCODER';IMU='IMU';CURRENT_SENSOR='CURRENT SENSOR';GNSS='GNSS';BEARING='BEARING'
    POWER_SUPPLY='POWER SUPPLY';CONTROLLER='CONTROLLER';PAYLOAD='PAYLOAD';DATA_LOGGER='DATA LOGGER'
    RF='RF';RADOME='RADOME';LEO_RECEIVER='LEO RECEIVER';FAULT_MODULE='FAULT MODULE';COMMUNICATION='COMMUNICATION INTERFACE'


class Provenance(Model):
    origin: Literal['SYNTHETIC','USER PROVIDED','MANUFACTURER SPECIFIED','MEASURED','IDENTIFIED','CALIBRATED','VALIDATED']='SYNTHETIC'
    source: str='Original mathematical fixture; not commercial product data'
    source_url_or_reference: str | None=None
    source_document_hash: str | None=None
    uncertainty: str | None=None
    physical_validation: Literal['NOT PERFORMED']='NOT PERFORMED'


Effect=Literal['PHYSICS-ACTIVE','VISUAL-ONLY','METADATA-ONLY','NOT YET MODELED']


class ComponentParameter(Model):
    key: str
    value: StrictFloat | StrictInt | StrictStr | None
    unit: str
    effect: Effect
    binding: str | None=None
    description: str
    provenance: Provenance=Field(default_factory=Provenance)
    @model_validator(mode='after')
    def active_binding(self):
        if self.effect=='PHYSICS-ACTIVE' and (self.value is None or not self.binding):raise ValueError('Active parameters require a value and binding')
        return self


class ParameterSet(Model):
    id: str
    revision: str='1'
    parameters: list[ComponentParameter]
    @model_validator(mode='after')
    def unique(self):
        if len({p.key for p in self.parameters})!=len(self.parameters):raise ValueError('Duplicate parameter key')
        return self
    def values(self):return {p.key:p.value for p in self.parameters}


class ComponentInterface(Model):
    kind: Literal['MECHANICAL','ELECTRICAL','SIGNAL','DATA']
    name: str
    semantics: str | None=None
    minimum_voltage_V: float | None=Field(default=None,ge=0)
    maximum_voltage_V: float | None=Field(default=None,ge=0)
    required_current_A: float | None=Field(default=None,ge=0)
    protocol: str | None=None


class VisualAsset(Model):
    template: Literal['motor','gearbox','sensor','assembly','payload','vessel','mount']='assembly'
    color: str='#668b9e'
    display_size_m: tuple[float,float,float]=(.25,.25,.25)
    source: str='Original procedural category geometry / GENERIC VISUAL'
    license: str='Project-original'
    precision: Literal['GENERIC VISUAL']='GENERIC VISUAL'
    @model_validator(mode='after')
    def dimensions(self):
        if any(v<=0 or v>50 for v in self.display_size_m):raise ValueError('Invalid generic visual dimensions')
        return self


class Documentation(Model):
    kind: Literal['DATASHEET','MANUAL','CALIBRATION','SOURCE']='SOURCE'
    reference: str
    revision: str | None=None
    sha256: str | None=None


class ComponentDefinition(Model):
    id: str
    name: str
    category: Category
    description: str
    manufacturer: str | None=None
    model_number: str | None=None
    part_number: str | None=None
    revision: str='1'
    physics_model: str
    parameter_set: ParameterSet
    interfaces: list[ComponentInterface]=Field(default_factory=list)
    envelope_m: tuple[float,float,float] | None=None
    housing_mass_kg: float | None=None
    visual: VisualAsset=Field(default_factory=VisualAsset)
    documentation: list[Documentation]=Field(default_factory=list)
    provenance: Provenance=Field(default_factory=Provenance)
    tags: list[str]=Field(default_factory=list)


class InstallationTransform(Model):
    parent_frame: Literal['vessel_body','mount','az_frame','el_frame']='mount'
    position_m: tuple[float,float,float]=(0.,0.,0.)
    orientation_rpy_rad: tuple[float,float,float]=(0.,0.,0.)
    effect: Effect='METADATA-ONLY'


class MountingSlot(Model):
    id: str
    name: str
    parent_instance_id: str | None=None
    transform: InstallationTransform=Field(default_factory=InstallationTransform)
    allowed_categories: list[Category]
    required_interfaces: list[ComponentInterface]=Field(default_factory=list)
    envelope_m: tuple[float,float,float] | None=None
    maximum_mass_kg: float | None=None
    bus_voltage_V: float | None=None
    drive_current_A: float | None=None
    placement_support: Literal['SUPPORTED','NOT YET MODELED']='SUPPORTED'


class ComponentInstance(Model):
    id: str
    definition_id: str
    slot_id: str
    parent_instance_id: str | None=None
    installation: InstallationTransform=Field(default_factory=InstallationTransform)
    unknown_compatibility_acknowledged: bool=False


class CompatibilityResult(Model):
    state: Literal['COMPATIBLE','CONDITIONALLY COMPATIBLE','INCOMPATIBLE','UNKNOWN']
    reasons: list[str]
    checks: dict[str,str]


class ReplacementRecord(Model):
    id: str=Field(default_factory=identity)
    timestamp_utc: str=Field(default_factory=timestamp)
    instance_id: str
    previous_definition_id: str
    new_definition_id: str
    reason: str
    previous_installation: InstallationTransform
    new_installation: InstallationTransform
    previous_slot_id: str
    new_slot_id: str
    compatibility: CompatibilityResult


class ComponentCatalog(Model):
    definitions: dict[str,ComponentDefinition]
    def search(self,query='',category=None,physics_active=False,has_documentation=False,origin=None):
        result=[]
        for d in self.definitions.values():
            text=' '.join([d.name,d.category,d.manufacturer or '',d.model_number or '',*d.tags,*[i.semantics or '' for i in d.interfaces]]).lower()
            if query.lower() not in text or (category and d.category!=category):continue
            if physics_active and not any(p.effect=='PHYSICS-ACTIVE' for p in d.parameter_set.parameters):continue
            if has_documentation and not d.documentation:continue
            if origin and d.provenance.origin!=origin:continue
            result.append(d)
        return sorted(result,key=lambda d:(d.category,d.name,d.id))


class AssemblyConfiguration(Model):
    instances: dict[str,ComponentInstance]
    definitions: dict[str,ComponentDefinition]
    slots: dict[str,MountingSlot]
    history: list[ReplacementRecord]=Field(default_factory=list)
    migration: str='legacy graph IDs preserved'
    @model_validator(mode='after')
    def references(self):
        for key,instance in self.instances.items():
            if key!=instance.id or instance.definition_id not in self.definitions or instance.slot_id not in self.slots:raise ValueError('Invalid assembly instance reference')
            if instance.parent_instance_id and instance.parent_instance_id not in self.instances:raise ValueError('Missing assembly parent')
            seen={key};parent=instance.parent_instance_id
            while parent:
                if parent in seen:raise ValueError('Assembly hierarchy cycle')
                seen.add(parent);parent=self.instances[parent].parent_instance_id
        for key,d in self.definitions.items():
            if key!=d.id:raise ValueError('Definition dictionary ID mismatch')
        return self

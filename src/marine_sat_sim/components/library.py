"""Evidence library over the existing catalog; never a second physics registry."""
import json
from pathlib import Path
from typing import Literal
from pydantic import Field, StrictFloat, StrictInt, StrictStr, model_validator
from .models import Model
from marine_sat_sim.locations import resource_root

SourceClass = Literal['MANUFACTURER_DATASHEET','MANUFACTURER_CAD','MEASURED','DERIVED',
                      'USER_DEFINED','GENERIC_SYNTHETIC','REFERENCE_ONLY','UNKNOWN']
VisualStatus = Literal['EXACT_MANUFACTURER_CAD','DIMENSIONALLY_DERIVED_VISUAL',
                       'REPRESENTATIVE_VISUAL','GENERIC_VISUAL','NO_SPECIFIC_VISUAL']
CATEGORIES = ('MOTOR','GEARBOX','ENCODER','IMU','CURRENT SENSOR','CONTROLLER','ANTENNA',
              'VESSEL','HYDRODYNAMIC MODEL','SATELLITE COMPONENT','MOTOR DRIVE','GNSS',
              'GYROSCOPE','ACCELEROMETER','POWER SYSTEM','RF EQUIPMENT','SATELLITE ATTITUDE')
# Exact units only; importing does not silently convert quantities or noise spectra.
UNITS = {'1','V','A','mA','W','rpm','rad/s','deg/s','deg/h','deg/s/sqrt(Hz)',
         'N m','mNm','N m/A','V s/rad','ohm','H','kg m²','N m s/rad','Hz','s',
         'm/s²','g','ug','rad','deg','counts/rev','bit','m','mm','kg','g_mass',
         '%','text','V/rad','V/(rad s)','V s/rad'}
FIELDS = {
    'MOTOR': {'nominal_voltage':'V','nominal_current':'A','nominal_speed':'rpm',
              'continuous_torque':'mNm','terminal_resistance':'ohm','terminal_inductance':'H',
              'torque_constant_Kt':'N m/A','back_emf_constant_Ke':'V s/rad','rotor_inertia':'kg m²'},
    'GEARBOX': {'ratio':'1','backlash':'deg','efficiency':'%','input_speed_limit':'rpm'},
    'IMU': {'gyro_range':'deg/s','gyro_noise_density':'deg/s/sqrt(Hz)',
            'gyro_bias_stability':'deg/h','accelerometer_range':'g','sample_rate':'Hz'},
    'ENCODER': {'technology':'text','resolution':'counts/rev','accuracy':'deg','interface':'text'},
    'CURRENT SENSOR': {'nominal_current':'A','measuring_range':'A','supply_voltage':'V'},
}


class Evidence(Model):
    source_classification: SourceClass
    source_name: str = Field(min_length=1)
    source_document: str | None = None
    source_url_or_reference: str | None = None
    revision_date: str | None = None
    retrieved_date: str | None = None
    notes: str = ''


class LibraryParameter(Model):
    value: StrictFloat | StrictInt | StrictStr | None
    unit: str
    evidence: Evidence
    availability: Literal['KNOWN','UNKNOWN']
    physics_effect: Literal['REFERENCE_ONLY','NOT_IMPLEMENTED'] = 'REFERENCE_ONLY'

    @model_validator(mode='after')
    def valid(self):
        if self.unit not in UNITS: raise ValueError('Unsupported or malformed unit: '+self.unit)
        if (self.value is None) != (self.availability=='UNKNOWN'):
            raise ValueError('UNKNOWN requires null; KNOWN requires a value')
        if self.availability=='KNOWN' and self.evidence.source_classification=='UNKNOWN':
            raise ValueError('Known value requires provenance')
        if self.evidence.source_classification.startswith('MANUFACTURER') and not self.evidence.source_url_or_reference:
            raise ValueError('Manufacturer value requires a source reference')
        return self


class LibraryRecord(Model):
    component_id: str = Field(pattern=r'^[a-z0-9][a-z0-9_.-]+$')
    manufacturer: str | None = None
    family: str | None = None
    model: str
    part_number: str | None = None
    revision: str | None = None
    component_type: str
    display_name: str
    description: str = ''
    collection: Literal['MANUFACTURER COMPONENTS','GENERIC ENGINEERING COMPONENTS','USER COMPONENTS','REFERENCE-ONLY COMPONENTS']
    parameters: dict[str,LibraryParameter] = Field(default_factory=dict)
    interfaces: list[str] = Field(default_factory=list)
    compatibility_tags: list[str] = Field(default_factory=list)
    physics_model: str | None = None
    physics_model_status: Literal['EXISTING_ADAPTER','NOT_IMPLEMENTED','REFERENCE_ONLY'] = 'NOT_IMPLEMENTED'
    # Only reviewed in-memory catalog adapters set this. Imports cannot claim it.
    executable_definition_id: str | None = None
    visual_asset_id: str | None = None
    visual_status: VisualStatus = 'NO_SPECIFIC_VISUAL'
    visual_source: str | None = None
    datasheet_reference: str | None = None
    cad_reference: str | None = None
    cad_rights: Literal['UNKNOWN','EXTERNAL_REFERENCE_ONLY','REDISTRIBUTION_VERIFIED','PROJECT_ORIGINAL'] = 'UNKNOWN'
    provenance: Evidence
    missing_information: list[str] = Field(default_factory=list)
    lifecycle: str = 'NOT_ASSESSED'

    @model_validator(mode='after')
    def validate_record(self):
        if self.component_type not in CATEGORIES: raise ValueError('Unsupported component category')
        if self.collection=='MANUFACTURER COMPONENTS':
            if not self.manufacturer or not self.provenance.source_url_or_reference:
                raise ValueError('Manufacturer identity and official reference required')
            if not self.provenance.source_classification.startswith('MANUFACTURER'):
                raise ValueError('Manufacturer collection requires manufacturer provenance')
        if self.physics_model_status=='EXISTING_ADAPTER' and not self.executable_definition_id:
            raise ValueError('Executable model requires a reviewed catalog adapter')
        if self.executable_definition_id and self.physics_model_status!='EXISTING_ADAPTER':
            raise ValueError('Reference records cannot bind physics')
        if self.visual_status=='EXACT_MANUFACTURER_CAD' and (
            not self.cad_reference or self.cad_rights!='REDISTRIBUTION_VERIFIED' or not self.visual_asset_id):
            raise ValueError('Exact bundled CAD requires source, asset and verified rights')
        for key,p in self.parameters.items():
            expected=FIELDS.get(self.component_type,{}).get(key)
            if expected and p.unit!=expected: raise ValueError(f'{key} requires {expected}')
            if expected and expected!='text' and p.value is not None and not isinstance(p.value,(int,float)):
                raise ValueError('Numeric engineering field requires a number: '+key)
            if expected and isinstance(p.value,(int,float)) and p.value<0:
                raise ValueError('Magnitude/rating cannot be negative: '+key)
            if key=='ratio' and p.value is not None and p.value<=0:raise ValueError('Ratio must be positive')
            if key=='efficiency' and p.value is not None and not 0<p.value<=100:raise ValueError('Efficiency percent must be in (0,100]')
        return self


ROOT=resource_root()


def load_library(catalog):
    from marine_sat_sim.parametric.assembly import MODEL_ADAPTERS
    records={}
    for d in catalog.definitions.values():
        if str(d.category) not in CATEGORIES: continue
        active=d.physics_model==MODEL_ADAPTERS.get(d.category)
        records[d.id]=LibraryRecord(component_id=d.id,model=d.model_number or d.id,
            display_name=d.name,component_type=str(d.category),description=d.description,
            collection='GENERIC ENGINEERING COMPONENTS' if d.provenance.origin=='SYNTHETIC' else 'USER COMPONENTS',
            physics_model=d.physics_model,physics_model_status='EXISTING_ADAPTER' if active else 'REFERENCE_ONLY',
            executable_definition_id=d.id if active else None,visual_status='GENERIC_VISUAL',
            visual_source=d.visual.source,cad_rights='PROJECT_ORIGINAL',
            provenance=Evidence(source_classification='GENERIC_SYNTHETIC' if d.provenance.origin=='SYNTHETIC' else 'USER_DEFINED',source_name=d.provenance.source))
    data=json.loads((ROOT/'component_library/component_sources.json').read_text(encoding='utf-8'))
    for item in data['components']:
        record=LibraryRecord.model_validate(item)
        if record.component_id in records: raise ValueError('Duplicate library ID')
        records[record.component_id]=record
    user_dir=ROOT/'component_library/user'
    if user_dir.exists():
        for path in sorted(user_dir.glob('*.json')):
            record=validate_import(path.read_text(encoding='utf-8'),records)
            records[record.component_id]=record
    return records


def validate_import(text, existing):
    record=LibraryRecord.model_validate_json(text)
    if record.component_id in existing: raise ValueError('Duplicate component ID')
    if record.executable_definition_id or record.physics_model_status=='EXISTING_ADAPTER':
        raise ValueError('Import cannot claim executable physics; reviewed adapter required')
    if record.collection!='USER COMPONENTS': raise ValueError('Imports must be USER COMPONENTS')
    if record.visual_status=='EXACT_MANUFACTURER_CAD':
        raise ValueError('Imported CAD rights require separate review; use external reference')
    return record


def import_component(path, existing, destination=None):
    record=validate_import(Path(path).read_text(encoding='utf-8'),existing)
    directory=Path(destination) if destination else ROOT/'component_library/user'
    directory.mkdir(parents=True,exist_ok=True)
    with (directory/(record.component_id+'.json')).open('x',encoding='utf-8') as stream:
        stream.write(record.model_dump_json(indent=2))
    return record


def install(config, role, record, catalog):
    """Atomic validated installation; reference records can never replace physics."""
    from marine_sat_sim.parametric.assembly import hot_swap,compile_configuration
    if not record.executable_definition_id: raise ValueError('REFERENCE ONLY / MODEL NOT IMPLEMENTED; installation blocked')
    definition=catalog.definitions[record.executable_definition_id]
    if definition.id!=record.component_id or str(definition.category)!=record.component_type:
        raise ValueError('Library/catalog identity mismatch')
    updated=hot_swap(config,role,definition)
    compile_configuration(updated)
    return updated

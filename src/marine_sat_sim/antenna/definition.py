"""Antenna metadata and conservative compatibility, independent of visuals/plant."""
from typing import Literal
from pydantic import Field, model_validator
from marine_sat_sim.components.models import Model
from marine_sat_sim.assets.models import AssetReference, DatasetProvenance


class FrequencyRange(Model):
    minimum_hz: float = Field(gt=0)
    maximum_hz: float = Field(gt=0)
    @model_validator(mode='after')
    def ordered(self):
        if self.minimum_hz > self.maximum_hz: raise ValueError('Reversed frequency interval')
        return self


class AntennaReference(Model):
    identity: AssetReference
    provenance: DatasetProvenance
    dynamics: AssetReference | None = None
    rf: AssetReference | None = None
    visual: AssetReference | None = None
    reflector_diameter_m: float | None = Field(default=None,gt=0)
    tx: FrequencyRange | None = None
    rx: FrequencyRange | None = None
    polarizations: list[Literal['linear','RHCP','LHCP']] | None = None
    elevation_min_rad: float | None = None
    elevation_max_rad: float | None = None
    maximum_tracking_rate_rad_s: float | None = Field(default=None,gt=0)
    pointing_accuracy_rad: float | None = Field(default=None,ge=0)
    @model_validator(mode='after')
    def identity_types(self):
        for value,kind in [(self.identity,'AntennaDefinition'),(self.dynamics,'AntennaDynamics'),
                           (self.rf,'AntennaRFModel'),(self.visual,'AntennaVisualAsset')]:
            if value is not None and value.kind != kind:raise ValueError('Antenna reference kind mismatch')
        if (self.elevation_min_rad is None) != (self.elevation_max_rad is None):
            raise ValueError('Both elevation limits must be supplied together')
        if self.elevation_min_rad is not None and self.elevation_min_rad > self.elevation_max_rad:
            raise ValueError('Reversed elevation interval')
        return self


class TrackingRequirement(Model):
    tx_hz: float | None = Field(default=None,gt=0)
    rx_hz: float | None = Field(default=None,gt=0)
    polarization: Literal['linear','RHCP','LHCP'] | None = None
    elevation_rad: float | None = None
    tracking_rate_rad_s: float | None = Field(default=None,ge=0)
    pointing_accuracy_rad: float | None = Field(default=None,ge=0)


def compatibility(antenna: AntennaReference, requirement: TrackingRequirement):
    """Unknown specifications never turn into an unconditional compatibility pass."""
    failed=[];unknown=[];checked=[]
    for field in ('tx','rx'):
        needed=getattr(requirement,field+'_hz');available=getattr(antenna,field)
        if needed is not None:
            if available is None:unknown.append(field+'_frequency')
            elif not available.minimum_hz <= needed <= available.maximum_hz:failed.append(field+'_frequency')
            else:checked.append(field+'_frequency')
    checks=[('polarization',requirement.polarization,antenna.polarizations,
             lambda requested,available: requested in available),
            ('elevation',requirement.elevation_rad,
             None if antenna.elevation_min_rad is None else (antenna.elevation_min_rad,antenna.elevation_max_rad),
             lambda requested,available: available[0]<=requested<=available[1]),
            ('tracking_rate',requirement.tracking_rate_rad_s,antenna.maximum_tracking_rate_rad_s,
             lambda requested,available: requested<=available),
            ('pointing_accuracy',requirement.pointing_accuracy_rad,antenna.pointing_accuracy_rad,
             lambda requested,available: available<=requested)]
    for name,needed,available,predicate in checks:
        if needed is None:continue
        if available is None:unknown.append(name)
        elif not predicate(needed,available):failed.append(name)
        else:checked.append(name)
    status='INCOMPATIBLE' if failed else ('UNKNOWN' if unknown or not checked else 'COMPATIBLE_FOR_CHECKED_REQUIREMENTS')
    return dict(status=status,failed=failed,unknown=unknown,checked=checked,
                mechanical_installation='NOT_EVALUATED',dynamic_validation='NOT_EVALUATED')


def load_antenna_reference(registry, reference):
    descriptor=registry.resolve(reference)
    if descriptor.kind!='AntennaDefinition':raise ValueError('AntennaDefinition required')
    payloads=[p for p in descriptor.payloads if p.format=='marinesat.antenna-reference.v1']
    if len(payloads)!=1:raise ValueError('Exactly one antenna reference payload required')
    result=AntennaReference.model_validate_json(registry.read_payload(reference,payloads[0].path))
    if result.identity.key!=descriptor.key:raise ValueError('Antenna identity mismatch')
    for dependency in (result.dynamics,result.rf,result.visual):
        if dependency is not None:
            if dependency not in descriptor.dependencies:raise ValueError('Undeclared antenna dependency')
            registry.resolve(dependency)
    return result

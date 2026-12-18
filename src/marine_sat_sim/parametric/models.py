"""Typed opt-in extensions. Historical ComponentDefinition/Project dumps unchanged."""
import hashlib
import json
from datetime import datetime
from typing import Literal
from pydantic import Field, model_validator, field_validator
from marine_sat_sim.components.models import Model, ComponentDefinition
from marine_sat_sim.application.project import Project
from marine_sat_sim.assets.models import AssetReference
from marine_sat_sim.core.clock import SimulationClock

Origin = Literal['MEASURED','MANUFACTURER_DATASHEET','LITERATURE','IMPORTED_DATASET',
                 'CONFIGURED','ASSUMED','SYNTHETIC','UNKNOWN','VISUAL_ONLY']
Status = Literal['PASS','WARNING','FAIL','UNKNOWN']


def canonical(value):
    if hasattr(value, 'model_dump'):
        value = value.model_dump(mode='json')
    return json.dumps(value, sort_keys=True, separators=(',', ':'), ensure_ascii=False, allow_nan=False)


def digest(value):
    return hashlib.sha256(canonical(value).encode('utf-8')).hexdigest()


class ParameterEvidence(Model):
    classification: Origin = 'UNKNOWN'
    source: str = 'UNKNOWN'
    uncertainty: str | None = None


class OptionalPhysics(Model):
    gear_efficiency: float | None = Field(default=None, gt=0, le=1)
    backlash_rad: float | None = Field(default=None, ge=0)
    compliance_Nm_rad: float | None = Field(default=None, gt=0)
    stiction_Nm: float | None = Field(default=None, ge=0)
    torque_limit_Nm: float | None = Field(default=None, gt=0)
    latency_s: float | None = Field(default=None, ge=0)
    dropout_probability: float | None = Field(default=None, ge=0, le=1)
    # Current and speed governors are already executable motor parameters.


class EngineeringComponent(ComponentDefinition):
    """Extends the existing catalog definition; never creates a second registry."""
    version: str = Field(default='1.0.0', pattern=r'^\d+\.\d+\.\d+$')
    parameter_provenance: dict[str, ParameterEvidence]
    optional_physics: OptionalPhysics = Field(default_factory=OptionalPhysics)
    validation_status: Literal['NOT_PHYSICALLY_VALIDATED'] = 'NOT_PHYSICALLY_VALIDATED'
    visual_asset_id: str | None = None

    @model_validator(mode='after')
    def all_parameters_traced(self):
        keys = {p.key for p in self.parameter_set.parameters}
        if set(self.parameter_provenance) != keys:
            raise ValueError('Every parameter needs explicit provenance, with no orphan entries')
        for p in self.parameter_set.parameters:
            if p.effect == 'PHYSICS-ACTIVE' and self.parameter_provenance[p.key].classification in ('UNKNOWN','VISUAL_ONLY'):
                raise ValueError('UNKNOWN/VISUAL_ONLY cannot supply executable physics: '+p.key)
        return self


class Check(Model):
    rule: str
    state: Status
    reason: str
    evidence: dict = Field(default_factory=dict)


class CompatibilityReport(Model):
    checks: list[Check]

    @property
    def state(self):
        return next((s for s in ('FAIL','UNKNOWN','WARNING') if any(c.state == s for c in self.checks)), 'PASS')


class ComparisonResult(Model):
    validation: Literal['NOT_PHYSICALLY_VALIDATED'] = 'NOT_PHYSICALLY_VALIDATED'
    metrics: dict[str,dict[str,float]]
    configuration_diff: list[dict]
    unavailable: dict[str,str] = Field(default_factory=lambda:dict(
        settling_time='NOT_DEFINED: no step event, tolerance or dwell specified',
        rf_link_margin='NOT_IMPLEMENTED: incomplete RF model'))


class ModelNode(Model):
    model: str
    parameters: dict = Field(default_factory=dict)
    provenance: ParameterEvidence
    asset: AssetReference | None = None
    execution: Literal['EXISTING_ADAPTER','REFERENCE_ONLY','NOT_IMPLEMENTED'] = 'EXISTING_ADAPTER'


class SystemGraph(Model):
    """Fixed supported execution graph; unsupported models remain explicit."""
    environment: ModelNode
    vessel: ModelNode
    hydrodynamics: ModelNode
    antenna_mount: ModelNode
    antenna: ModelNode
    satellite: ModelNode
    orbit: ModelNode
    rf: ModelNode
    # Motors/gears/sensors/controller are versioned catalog components, keyed
    # by role in SimulationConfiguration.components, not duplicate graph owners.


class SolverSettings(Model):
    method: Literal['Cummins-Newmark / RK4'] = 'Cummins-Newmark / RK4'
    dt_s: Literal[.002] = .002
    hydro_dt_s: Literal[.02] = .02
    substeps: Literal[10] = 10
    memory_cutoff_s: Literal[12.] = 12.
    controller_sample_time_s: Literal[.01] = .01
    duration_s: float = Field(ge=.02, le=120)

    @model_validator(mode='after')
    def ticks(self):
        if abs(self.duration_s/.02-round(self.duration_s/.02)) > 1e-8:
            raise ValueError('Duration must be a multiple of 0.02 s')
        return self


class SensorSettings(Model):
    imu_seed: int = Field(default=101, ge=0)
    encoder_seeds: tuple[int,int] = (102,103)
    current_seeds: tuple[int,int] = (104,105)
    gyro_bias: tuple[float,float,float] = (0.,0.,0.)
    accelerometer_bias: tuple[float,float,float] = (0.,0.,0.)

    @model_validator(mode='after')
    def seeds(self):
        if min((*self.encoder_seeds, *self.current_seeds)) < 0:
            raise ValueError('Negative sensor seed')
        return self


class SatelliteComposition(Model):
    satellite: AssetReference | None = None
    orbit: AssetReference | None = None
    bus: str | None = None
    payload: str | None = None
    communication_antenna: str | None = None
    sensors: list[str] = Field(default_factory=list)
    actuators: list[str] = Field(default_factory=list)
    power: str | None = None
    visual_asset_id: str | None = None
    attitude_model: Literal['NOT_IMPLEMENTED'] = 'NOT_IMPLEMENTED'
    composition_status: Literal['METADATA_ONLY'] = 'METADATA_ONLY'

    @model_validator(mode='after')
    def kinds(self):
        if self.satellite and self.satellite.kind != 'SatelliteDefinition':
            raise ValueError('Expected SatelliteDefinition')
        if self.orbit and self.orbit.kind != 'OrbitModel':
            raise ValueError('Expected OrbitModel')
        return self


REQUIRED_ROLES = {'az_motor','el_motor','az_gearbox','el_gearbox','encoder','imu','current_sensor','controller'}


class SimulationConfiguration(Model):
    configuration_type: Literal['NEXT8_EXISTING_MODELS'] = 'NEXT8_EXISTING_MODELS'
    name: str = 'Parametric configuration'
    project: Project
    system: SystemGraph
    components: dict[str, EngineeringComponent]
    solver: SolverSettings
    epoch_utc: datetime
    sensors: SensorSettings
    initial_state: list[float] = Field(min_length=18, max_length=18)
    # Frozen complete model inputs detect changes in implicit historic defaults.
    # The existing builder consumes project; components are applied afterwards.
    baseline_model_inputs: dict
    output_channels: list[str] = Field(default_factory=list)
    satellite_composition: SatelliteComposition = Field(default_factory=SatelliteComposition)
    history: list[dict] = Field(default_factory=list)

    @field_validator('epoch_utc')
    @classmethod
    def utc(cls, value):
        return SimulationClock(value).epoch_utc

    @model_validator(mode='after')
    def consistent(self):
        if set(self.components) != REQUIRED_ROLES:
            raise ValueError('Missing or unknown executable component role')
        if self.project.dt_s != self.solver.dt_s or self.project.duration_s != self.solver.duration_s:
            raise ValueError('Project and solver timing disagree')
        if len(self.output_channels) != len(set(self.output_channels)):
            raise ValueError('Duplicate output channel')
        comp = self.project.asset_composition
        if comp and comp.execution_mode == 'SYNTHETIC_HYDRO_SGP4_REFERENCE':
            if SimulationClock(comp.simulation_start_utc).epoch_utc != self.epoch_utc:
                raise ValueError('Clock epoch must match existing SGP4 configuration')
        return self

    def scientific_payload(self):
        from marine_sat_sim.experiments.models import scientific_project
        data = self.model_dump(mode='json')
        data['project'] = scientific_project(self.project)
        for k in ('name','history','satellite_composition'):
            data.pop(k)
        for d in data['components'].values():
            d.pop('visual', None); d.pop('visual_asset_id', None)
            visual_keys = {p['key'] for p in d['parameter_set']['parameters'] if p['effect']=='VISUAL-ONLY'}
            d['parameter_set']['parameters'] = [p for p in d['parameter_set']['parameters'] if p['key'] not in visual_keys]
            d['parameter_provenance'] = {k:v for k,v in d['parameter_provenance'].items() if k not in visual_keys}
        return data

    @property
    def scientific_fingerprint(self):
        return digest(self.scientific_payload())

    @property
    def configuration_hash(self):
        return digest(self)

    @property
    def physics_identity(self):
        from marine_sat_sim.engineering.identity import simulation_physics_payload, physics_digest
        return physics_digest(simulation_physics_payload(self))

    def identity_metadata(self):
        from marine_sat_sim.engineering.identity import simulation_identities
        return simulation_identities(self)

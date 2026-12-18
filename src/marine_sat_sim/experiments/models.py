"""Scientific definitions. GUI state is deliberately absent from run identity."""
import hashlib
import json
import math
from datetime import datetime, timezone
from itertools import product
from typing import Literal
from uuid import uuid4

import numpy as np
from pydantic import Field, StrictInt, model_validator
from marine_sat_sim.application.project import Strict, Project, new_project
from marine_sat_sim.application.service import STATUS


def uid(): return str(uuid4())
def utc(): return datetime.now(timezone.utc).isoformat()
def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


class Versioned(Strict):
    schema_version: Literal[1] = 1


class ComponentReference(Versioned):
    component_id: str
    manufacturer: str | None = None
    model: str = 'GENERIC / SYNTHETIC'
    revision: str = 'fixture-0.3'
    parameter_set_id: str = 'synthetic-default'
    provenance: str = STATUS
    component_definition_id: str | None = None
    parameter_revision: str | None = None
    installation: dict | None = None


class Installation(Versioned):
    component_id: str
    parent_frame: str
    position_m: tuple[float, float, float] = (0., 0., 0.)
    orientation_rpy_rad: tuple[float, float, float] = (0., 0., 0.)
    execution_status: Literal['METADATA_ONLY'] = 'METADATA_ONLY'


class ScenarioDefinition(Versioned):
    id: str = Field(default_factory=uid)
    name: str = 'Synthetic sea'
    hs_m: float = Field(default=1., ge=0, le=4)
    tp_s: float = Field(default=7., ge=2, le=20)
    gamma: float = Field(default=3.3, ge=1, le=7)
    heading_rad: float = Field(default=0., ge=-math.pi*2, le=math.pi*2)
    wind_speed_m_s: float = Field(default=6., ge=0, le=20)
    wind_heading_rad: float = math.pi/4
    satellite_longitude_deg: float = Field(default=42., ge=-180, le=180)
    duration_s: float = Field(default=20., ge=.02, le=120)
    initial_conditions: Literal['fixture_acquired_alignment'] = 'fixture_acquired_alignment'


class RunConfiguration(Versioned):
    project: Project = Field(default_factory=new_project)
    component_references: list[ComponentReference] = Field(default_factory=list)
    installations: list[Installation] = Field(default_factory=list)
    overrides: dict[str, float] = Field(default_factory=dict)


class ParameterDefinition(Versioned):
    path: str
    unit: str
    minimum: float
    maximum: float
    description: str


PARAMETERS = {
    p.path: p for p in [
        ParameterDefinition(path=k, unit=u, minimum=a, maximum=b, description=d)
        for k,u,a,b,d in [
            ('scenario.hs_m','m',0,4,'Significant wave height'),
            ('scenario.tp_s','s',2,20,'Peak period'),
            ('scenario.gamma','1',1,7,'JONSWAP peakedness'),
            ('scenario.heading_rad','rad',-2*math.pi,2*math.pi,'Synthetic fixture is heading independent; no real hull sensitivity'),
            ('scenario.wind_speed_m_s','m/s',0,20,'Wind at antenna'),
            ('scenario.wind_heading_rad','rad',-2*math.pi,2*math.pi,'Wind propagation heading'),
            ('scenario.satellite_longitude_deg','deg',-180,180,'GEO longitude'),
            ('pid.Kp','V/rad',0,200,'Both existing AZ/EL controllers'),
            ('pid.Ki','V/(rad s)',0,100,'Both existing AZ/EL controllers'),
            ('pid.Kd','V s/rad',0,50,'Both existing AZ/EL controllers'),
            ('gearbox.ratio','1',5,20,'Both lossless gears and rigid rotor coordinate multipliers'),
        ] + [(f'{axis}_motor.{key}', unit, lo, hi, description)
             for axis in ('az','el') for key,unit,lo,hi,description in [
                 ('R','ohm',1,10,'Armature resistance'),('L','H',.02,.2,'Armature inductance'),
                 ('B','N m s/rad',0,.02,'Rotor viscous damping'),
                 ('K','N m/A = V s/rad',.1,.4,'Reciprocal electromagnetic constant: Kt and Ke together')]]
    ]
}


def validate_parameter(path, value):
    if path not in PARAMETERS: raise ValueError(f'Unsupported executable parameter: {path}')
    p = PARAMETERS[path]
    if isinstance(value, bool) or not isinstance(value, (int,float)) or not math.isfinite(value) or not p.minimum <= value <= p.maximum:
        raise ValueError(f'{path} requires {p.minimum} … {p.maximum} {p.unit}')


class ParameterValue(Versioned):
    path: str
    value: float
    @model_validator(mode='after')
    def valid(self):
        validate_parameter(self.path,self.value)
        return self


class ParameterSweep(Versioned):
    path: str
    mode: Literal['LIST','LINEAR','LOG'] = 'LIST'
    values: list[float] = Field(default_factory=list)
    start: float | None = None
    stop: float | None = None
    count: int = Field(default=3,ge=1,le=10000)
    def expanded(self):
        if self.mode == 'LIST': values=self.values
        else:
            if self.start is None or self.stop is None: raise ValueError('Range requires start and stop')
            if self.mode == 'LOG' and min(self.start,self.stop)<=0: raise ValueError('Log range must be positive')
            values=(np.geomspace if self.mode=='LOG' else np.linspace)(self.start,self.stop,self.count).tolist()
        if not values: raise ValueError('Empty sweep')
        for v in values: validate_parameter(self.path,v)
        if len(values)!=len(set(values)): raise ValueError('Duplicate sweep values')
        return values


class SeedPolicy(Versioned):
    mode: Literal['FIXED','SEQUENTIAL','EXPLICIT','REPLICATES'] = 'FIXED'
    base: StrictInt = Field(default=42,ge=0,le=2**31-1)
    count: int = Field(default=3,ge=1,le=10000)
    seeds: list[StrictInt] = Field(default_factory=lambda:[42,43,44])
    common_random_numbers: bool = True
    def expanded(self, configuration_index=0):
        values=([self.base] if self.mode=='FIXED' else self.seeds if self.mode=='EXPLICIT'
                else list(range(self.base,self.base+self.count)))
        if not self.common_random_numbers and self.mode!='EXPLICIT':
            values=[v+configuration_index*len(values) for v in values]
        if not values or any(v<0 or v>=2**31 for v in values): raise ValueError('Invalid or empty seed list')
        if len(set(values))!=len(values): raise ValueError('Duplicate seeds are not independent replicates')
        if not self.common_random_numbers and self.mode=='EXPLICIT':
            raise ValueError('EXPLICIT seeds shared across configurations require common_random_numbers=True')
        return values


class AnalysisWindow(Versioned):
    start_s: float | None = Field(default=None,ge=0)
    end_s: float | None = Field(default=None,ge=0)
    @model_validator(mode='after')
    def ordered(self):
        if (self.start_s is None)!=(self.end_s is None): raise ValueError('Specify both window endpoints')
        if self.start_s is not None and self.end_s<=self.start_s: raise ValueError('Window end must exceed start')
        return self


class MetricDefinition(Versioned):
    id: str
    channel: str
    operation: Literal['mean','std','rms','min','max','abs_peak','peak_to_peak','percentile','integral','above','below','energy']
    threshold: float | None = None
    percentile: float = Field(default=95.,ge=0,le=100)
    second_channel: str | None = None
    absolute: bool = False
    inclusive: bool = False
    unit: str


def default_metrics():
    channels={'vessel_roll_rad':'rad','vessel_pitch_rad':'rad','vessel_yaw_rad':'rad','vessel_heave_m':'m',
              'controller_az_error_rad':'rad','controller_el_error_rad':'rad','pointing_error_deg':'deg'}
    for axis in ('az','el'):
        for key,unit in [('current_A','A'),('torque_Nm','N m'),('speed_rad_s','rad/s'),('voltage_V','V')]:
            channels[f'{axis}_motor_{key}']=unit
    result=[MetricDefinition(id=key+'__'+op,channel=key,operation=op,unit=unit)
            for key,unit in channels.items() for op in ('rms','abs_peak')]
    result += [MetricDefinition(id='pointing_error_deg__'+op,channel='pointing_error_deg',operation=op,unit='deg') for op in ('mean','percentile')]
    for axis in ('az','el'):
        for limit in ('current','speed','torque'):
            result.append(MetricDefinition(id=f'{axis}_{limit}_limit_duration',channel=f'{axis}_{limit}_limit_active',operation='above',threshold=.5,unit='s'))
        result.append(MetricDefinition(id=f'{axis}_voltage_limit_duration',channel=f'{axis}_motor_voltage_V',operation='above',threshold=24.,unit='s',absolute=True,inclusive=True))
        result.append(MetricDefinition(id=f'{axis}_electrical_energy',channel=f'{axis}_motor_voltage_V',second_channel=f'{axis}_motor_current_A',operation='energy',unit='J'))
    return result


class ExperimentDefinition(Versioned):
    id: str = Field(default_factory=uid)
    name: str = 'Sea state sensitivity'
    description: str = ''
    research_question: str = ''
    baseline: RunConfiguration = Field(default_factory=RunConfiguration)
    scenarios: list[ScenarioDefinition] = Field(default_factory=lambda:[ScenarioDefinition()])
    sweeps: list[ParameterSweep] = Field(default_factory=list)
    seed_policy: SeedPolicy = Field(default_factory=SeedPolicy)
    solver: Literal['Cummins-Newmark .02 / RK4 .002'] = 'Cummins-Newmark .02 / RK4 .002'
    output_channels: list[str] = Field(default_factory=list)
    output_policy: Literal['FULL_RAW'] = 'FULL_RAW'
    metrics: list[MetricDefinition] = Field(default_factory=default_metrics)
    analysis_window: AnalysisWindow = Field(default_factory=AnalysisWindow)
    tags: list[str] = Field(default_factory=list)
    notes: str = ''
    created_utc: str = Field(default_factory=utc)
    modified_utc: str = Field(default_factory=utc)
    software_version: Literal['0.5.0'] = '0.5.0'
    revision_of: str | None = None
    safety_threshold: int = Field(default=100,ge=1,le=10000)

    @property
    def asset_composition(self):
        """One composition owner: the existing frozen baseline project."""
        return self.baseline.project.asset_composition

    def clone(self):
        data=self.model_dump();data.update(id=uid(),revision_of=self.id,created_utc=utc(),modified_utc=utc())
        return ExperimentDefinition.model_validate(data)


RunStatus = Literal['QUEUED','PREPARING','RUNNING','COMPLETED','FAILED','CANCELLED','INTERRUPTED']


class RunRecord(Versioned):
    run_id: str = Field(default_factory=uid)
    label: str
    experiment_id: str
    scenario: ScenarioDefinition
    configuration_hash: str
    scenario_hash: str
    input_hash: str
    seed: StrictInt
    project: Project
    overrides: dict[str,float]
    status: RunStatus = 'QUEUED'
    created_utc: str = Field(default_factory=utc)
    started_utc: str | None = None
    ended_utc: str | None = None
    error: str | None = None
    files: dict[str,str] = Field(default_factory=dict)
    file_hashes: dict[str,str] = Field(default_factory=dict)
    validation_status: str = STATUS
    warnings: list[str] = Field(default_factory=lambda:['Synthetic heading-independent oscillators; not vessel hydrodynamics.', 'Wave seeds vary; sensor noise seeds remain fixture values 101–105.'])
    software_version: str = '0.5.0'
    model_version: str = '0.3.0'
    solver: str = 'Cummins-Newmark .02 / RK4 .002'
    component_references: list[ComponentReference] = Field(default_factory=list)
    source_run_id: str | None = None
    scientific_manifest: dict = Field(default_factory=dict)


class BatchDefinition(Versioned):
    experiment_id: str
    workers: Literal[1] = 1
    configurations: int
    seeds_per_configuration: int
    total_runs: int
    simulated_seconds: float
    requires_confirmation: bool


class MetricResult(Versioned):
    metric_id: str
    value: float | None
    unit: str
    status: Literal['OK','N/A'] = 'OK'
    reason: str | None = None
    window: AnalysisWindow
    actual_start_s: float | None = None
    actual_end_s: float | None = None
    samples: int = 0


class ExperimentResult(Versioned):
    experiment_id: str
    contributing_run_ids: list[str]
    validation_status: str = STATUS
    physical_validation: Literal[False] = False


class ComparisonDefinition(Versioned):
    baseline_hash: str
    candidate_hash: str
    metric_id: str
    design: Literal['PAIRED','UNPAIRED'] = 'PAIRED'


class DatasetManifest(Versioned):
    experiment_id: str
    definition_hash: str
    definition_file: str = 'experiment.json'
    runs_directory: str = 'runs'
    validation_status: str = STATUS


def scientific_manifest(project, experiment, seed, overrides):
    from marine_sat_sim import __version__
    from marine_sat_sim.engineering.identity import project_identities
    composition = project.asset_composition
    assets = {}
    hashes = {}
    classification = 'SYNTHETIC'
    orbit_epoch = None
    if composition is not None:
        assets = {role: ref.asset_id+'@'+ref.version for role, ref in composition.assets.items()}
        hashes = dict(composition.asset_fingerprints)
        if composition.execution_mode == 'SYNTHETIC_HYDRO_GEO_REFERENCE':
            classification = 'SYNTHETIC_HYDRO_GEO_REFERENCE'
        elif composition.execution_mode == 'SYNTHETIC_HYDRO_SGP4_REFERENCE':
            classification = 'SYNTHETIC_HYDRO_SGP4_REFERENCE'
            orbit_epoch = composition.simulation_start_utc
    pid = next((c.parameters for c in project.graph.components if c.type == 'pid'), {})
    return dict(identities=project_identities(project, experiment),
        experiment_id=experiment.id, asset_ids=assets, payload_hashes=hashes,
        orbit_epoch_utc=orbit_epoch, random_seed=int(seed), dt_s=project.dt_s,
        duration_s=project.duration_s, controller_parameters=pid, overrides=dict(overrides),
        marinesat_version=__version__, scientific_classification=classification,
        hydrodynamic_model='SYNTHETIC' if 'HydrodynamicModel' not in assets else 'BLOCKED')


def scientific_project(project):
    # Hash historical persisted fields before Pydantic adds newer defaults.
    # Model callers retain exactly the pre-WP1 legacy algorithm/payload.
    from copy import deepcopy
    data=deepcopy(project) if isinstance(project,dict) else project.model_dump()
    if data.get('asset_composition') is None:data.pop('asset_composition',None)
    if data.get('engineering') is None:data.pop('engineering',None)
    else:
        engineering=data['engineering'];engineering.pop('history',None);engineering.pop('migration',None)
        installed={i['definition_id'] for i in engineering['instances'].values()}
        engineering['definitions']={k:v for k,v in engineering['definitions'].items() if k in installed}
        for d in engineering['definitions'].values():d.pop('visual',None)
    for k in ('name','display','plot_layout','experiment_references'): data.pop(k,None)
    for c in data['graph']['components']:
        c.pop('position',None);c.pop('label',None)
    data['graph']['components'].sort(key=lambda c:c['id'])
    data['graph']['connections'].sort(key=lambda c:json.dumps(c,sort_keys=True))
    return data


def preview(experiment):
    paths=[s.path for s in experiment.sweeps]
    if len(set(paths))!=len(paths): raise ValueError('A parameter may only be swept once')
    if not experiment.scenarios: raise ValueError('At least one scenario required')
    if len({s.id for s in experiment.scenarios})!=len(experiment.scenarios): raise ValueError('Duplicate scenario IDs')
    n=math.prod(len(s.expanded()) for s in experiment.sweeps)
    seeds=len(experiment.seed_policy.expanded())
    total=n*len(experiment.scenarios)*seeds
    experiment.seed_policy.expanded(n*len(experiment.scenarios)-1)
    return BatchDefinition(experiment_id=experiment.id,configurations=n*len(experiment.scenarios),
        seeds_per_configuration=seeds,total_runs=total,
        simulated_seconds=sum(s.duration_s for s in experiment.scenarios)*n*seeds,
        requires_confirmation=total>experiment.safety_threshold)


def compile_runs(experiment, confirmed=False):
    from .compiler import compile_project
    plan=preview(experiment)
    if plan.requires_confirmation and not confirmed: raise ValueError('Large batch requires explicit confirmation')
    if plan.total_runs>100000: raise ValueError('Hard safety cap: 100000 runs')
    records=[];seen=set();index=0
    for base in experiment.scenarios:
        for combination in product(*(s.expanded() for s in experiment.sweeps)):
            scenario_data=base.model_dump();overrides=dict(experiment.baseline.overrides)
            for sweep,value in zip(experiment.sweeps,combination):
                if sweep.path.startswith('scenario.'): scenario_data[sweep.path.split('.',1)[1]]=value
                else: overrides[sweep.path]=value
            scenario=ScenarioDefinition.model_validate(scenario_data)
            if experiment.analysis_window.end_s is not None and experiment.analysis_window.end_s>scenario.duration_s:
                raise ValueError('Analysis window exceeds scenario duration')
            for seed in experiment.seed_policy.expanded(index):
                project=compile_project(experiment.baseline,scenario,seed,overrides)
                scientific=scientific_project(project)
                inp=digest(scientific)
                if inp in seen: raise ValueError('Duplicate scientific run inputs')
                seen.add(inp)
                for c in scientific['graph']['components']:
                    if c['type']=='ocean': c['parameters'].pop('seed')
                scen=scenario.model_dump();scen.pop('id');scen.pop('name')
                references=experiment.baseline.component_references
                if project.engineering is not None:
                    references=[ComponentReference(component_id=i.id,component_definition_id=i.definition_id,
                        model=project.engineering.definitions[i.definition_id].name,
                        parameter_set_id=project.engineering.definitions[i.definition_id].parameter_set.id,
                        parameter_revision=project.engineering.definitions[i.definition_id].parameter_set.revision,
                        installation=i.installation.model_dump(mode='json'),provenance=project.engineering.definitions[i.definition_id].provenance.origin)
                        for i in project.engineering.instances.values()]
                records.append(RunRecord(label=f'RUN-{len(records)+1:06}',experiment_id=experiment.id,scenario=scenario,
                    configuration_hash=digest(scientific),scenario_hash=digest(scen),input_hash=inp,seed=seed,project=project,
                    overrides=overrides,component_references=references,
                    scientific_manifest=scientific_manifest(project,experiment,seed,overrides)))
            index+=1
    return records

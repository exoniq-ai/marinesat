"""Versioned project graph and typed, authoritative parameter definitions."""
import json
import math
import os
import uuid
from dataclasses import dataclass, asdict
from pathlib import Path
from typing import Literal
from pydantic import BaseModel, ConfigDict, Field, StrictFloat, StrictInt, StrictStr
from marine_sat_sim.components.models import AssemblyConfiguration
from marine_sat_sim.assets.models import AssetComposition


@dataclass(frozen=True)
class Parameter:
    name: str
    value: float | int | str
    unit: str
    minimum: float | None = None
    maximum: float | None = None
    editable: bool = False
    description: str = 'Verified backend fixture parameter'
    provenance: str = 'synthetic'
    category: str = 'Parameters'

    def validate(self, value):
        if isinstance(self.value, str):
            if not isinstance(value,str): raise ValueError(f'{self.name}: text required')
        else:
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):
                raise ValueError(f'{self.name}: finite number required')
            if isinstance(self.value,int) and int(value)!=value: raise ValueError(f'{self.name}: integer required')
            if self.minimum is not None and value < self.minimum: raise ValueError(f'{self.name}: minimum {self.minimum} {self.unit}')
            if self.maximum is not None and value > self.maximum: raise ValueError(f'{self.name}: maximum {self.maximum} {self.unit}')
        if not self.editable and value != self.value: raise ValueError(f'{self.name}: read-only backend parameter')
        return value


@dataclass(frozen=True)
class Port:
    name: str
    direction: Literal['in','out']
    signal_type: str


@dataclass(frozen=True)
class ComponentType:
    name: str
    category: str
    parameters: tuple[Parameter,...] = ()
    ports: tuple[Port,...] = ()
    available: bool = True


def p(name,value,unit,low=None,high=None,edit=False,category='Parameters',description='Verified backend fixture parameter'):
    return Parameter(name,value,unit,low,high,edit,description,category=category)


REGISTRY = {}
def component(key,name,category,params=(),inputs=(),outputs=(),available=True):
    REGISTRY[key] = ComponentType(name,category,tuple(params),tuple(Port(n,'in',t) for n,t in inputs)+tuple(Port(n,'out',t) for n,t in outputs),available)

component('ocean','JONSWAP Sea','Environment',[
    p('hs_m',1.,'m',0,4,True,'Sea state'),p('tp_s',7.,'s',2,20,True,'Sea state'),
    p('gamma',3.3,'1',1,7,True,'Sea state'),p('bins',128,'components',16,512,True,'Spectrum'),
    p('seed',42,'1',0,2**31-1,True,'Spectrum'),p('direction_rad',0.,'rad',category='Sea state',description='Zero heading supported by the 0.3 demo'),
    p('omega_min',.2,'rad/s'),p('omega_max',4.,'rad/s'),p('density',1025.,'kg/m³'),p('depth','infinite','m')],outputs=[('wave','wave')])
component('hydro','Hydrodynamic Dataset','Hydrodynamics',[p('dataset','synthetic_exponential_oscillators','name'),p('source','synthetic','provenance')],outputs=[('coefficients','coefficients')])
component('seakeeping','Cummins Seakeeping','Hydrodynamics',[p('dt_s',.02,'s'),p('cutoff_s',12.,'s')],inputs=[('wave','wave'),('coefficients','coefficients')],outputs=[('motion','motion')])
component('vessel','Vessel 6DOF','Vessel',[p('mass_diagonal','1, 1, 1','kg'),p('inertia_diagonal','20, 20, 20','kg m²'),p('CG','0, 0, 0','m'),p('heading',0.,'rad'),p('speed',0.,'m/s'),p('model','Mathematical oscillators — NOT a hull','')],inputs=[('motion','motion')],outputs=[('pose','pose')])
component('mount','Antenna Mount','Vessel',[p('position','0, 0, -5','m'),p('orientation','identity','rotation')],inputs=[('pose','pose')],outputs=[('base','base')])
component('antenna','Antenna Assembly','Antenna',[p('coupling','one-way moving base','')],inputs=[('base','base'),('az_drive','drive'),('el_drive','drive'),('wind','wind')],outputs=[('joints','joints')])
for key,name in [('az_axis','Azimuth Axis'),('el_axis','Elevation Axis'),('dish','Dish / Payload')]:
    component(key,name,'Antenna',[p('geometry','v0.2 rigid-body fixture','')],inputs=[('joints','joints')],outputs=[('state','state')])
for key,name in [('az_motor','AZ Motor'),('el_motor','EL Motor')]:
    component(key,name,'Drives',[p('R',2.,'ohm'),p('L',.04,'H'),p('Kt',.2,'N m/A'),p('Ke',.2,'V s/rad'),p('J',.002,'kg m²'),p('B',.002,'N m s/rad'),p('gear_ratio',10.,'1'),p('voltage_limit',24.,'V')],inputs=[('command','command')],outputs=[('drive','drive')])
component('gearbox','Lossless Gearbox','Drives',[p('ratio',10.,'1'),p('efficiency',1.,'1')],inputs=[('joints','joints')],outputs=[('state','state')])
component('drive','Drive Limits','Drives',[p('voltage',24.,'V'),p('current',3.,'A'),p('speed',30.,'rad/s')],inputs=[('command','command')],outputs=[('state','state')])
for key,name in [('imu','IMU'),('encoder','Encoder'),('current_sensor','Current Sensor')]:
    component(key,name,'Sensors',[p('sample_time',.01,'s')],inputs=[('joints','joints')],outputs=[('measurement','measurement')])
component('pid','AZ / EL PID','Control',[p('Kp',60.,'V/rad'),p('Ki',12.,'V/(rad s)'),p('Kd',12.,'V s/rad'),p('sample_time',.01,'s'),p('voltage_limit',24.,'V')],inputs=[('imu','measurement'),('encoder','measurement'),('target','target')],outputs=[('command','command')])
component('satellite','GEO Satellite','Satellite',[p('longitude_deg',42.,'deg',-180,180,True,'Orbit'),p('orbit','GEO',''),p('radius',42164000.,'m')],outputs=[('target','target')])
component('wind','Steady Wind','Environment',[p('speed',6.,'m/s',0,20,True),p('direction',.7853981633974483,'rad')],outputs=[('wind','wind')])
component('logger','Data Logger','Output',[p('resolution',.002,'s')],inputs=[('joints','joints')],outputs=[('record','record')])
component('scope','Engineering Scope','Output',inputs=[('record','record')])
for key,name,cat in [('current','Ocean Current','Environment'),('gnss','GNSS','Sensors'),('leo','LEO Satellite','Satellite'),('rf','RF Link','Output'),('ekf','EKF','Control'),('mpc','MPC','Control'),('fault','Fault Injector','Output')]:
    component(key,name,cat,available=False)


class Strict(BaseModel):
    model_config = ConfigDict(extra='forbid',allow_inf_nan=False)


class ComponentInstance(Strict):
    id: str
    type: str
    label: str
    parameters: dict[str,StrictFloat|StrictInt|StrictStr]
    position: tuple[float,float] = (0.,0.)


class Connection(Strict):
    source: str
    source_port: str
    target: str
    target_port: str


class ModelGraph(Strict):
    components: list[ComponentInstance]
    connections: list[Connection]

    def validate_graph(self):
        by_id = {c.id:c for c in self.components}
        if len(by_id)!=len(self.components): raise ValueError('Duplicate component ID')
        for c in self.components:
            if c.type not in REGISTRY: raise ValueError(f'Unknown component {c.type}')
            definition=REGISTRY[c.type]
            if not definition.available: raise ValueError(f'{definition.name} is unavailable in 0.4')
            if set(c.parameters)!={p.name for p in definition.parameters}: raise ValueError(f'{c.label}: parameter set mismatch')
            for spec in definition.parameters: spec.validate(c.parameters[spec.name])
        used=set()
        for edge in self.connections:
            if edge.source not in by_id or edge.target not in by_id: raise ValueError('Connection references missing node')
            a=next((p for p in REGISTRY[by_id[edge.source].type].ports if p.name==edge.source_port and p.direction=='out'),None)
            b=next((p for p in REGISTRY[by_id[edge.target].type].ports if p.name==edge.target_port and p.direction=='in'),None)
            if a is None or b is None or a.signal_type!=b.signal_type: raise ValueError('Incompatible connection ports')
            endpoint=(edge.target,edge.target_port)
            if endpoint in used: raise ValueError('Input already connected')
            used.add(endpoint)
        return self

    def connect(self, edge):
        self.connections.append(edge)
        try: self.validate_graph()
        except Exception:
            self.connections.pop(); raise

    def remove(self, node_id):
        self.components=[c for c in self.components if c.id!=node_id]
        self.connections=[e for e in self.connections if node_id not in (e.source,e.target)]


EDGES = [('ocean','wave','seakeeping','wave'),('hydro','coefficients','seakeeping','coefficients'),
    ('seakeeping','motion','vessel','motion'),('vessel','pose','mount','pose'),('mount','base','antenna','base'),
    ('az_motor','drive','antenna','az_drive'),('el_motor','drive','antenna','el_drive'),('wind','wind','antenna','wind'),
    ('antenna','joints','az_axis','joints'),('antenna','joints','el_axis','joints'),('antenna','joints','dish','joints'),
    ('antenna','joints','gearbox','joints'),('antenna','joints','imu','joints'),('antenna','joints','encoder','joints'),
    ('antenna','joints','current_sensor','joints'),('imu','measurement','pid','imu'),('encoder','measurement','pid','encoder'),
    ('satellite','target','pid','target'),('pid','command','az_motor','command'),('pid','command','el_motor','command'),
    ('pid','command','drive','command'),('antenna','joints','logger','joints'),('logger','record','scope','record')]


class Project(Strict):
    schema_version: Literal[1] = 1
    name: str = 'Hydrodynamic GEO Antenna Demo'
    graph: ModelGraph
    duration_s: float = Field(default=20,ge=.02,le=120)
    dt_s: Literal[.002] = .002
    scenario: Literal['hydrodynamic_demo'] = 'hydrodynamic_demo'
    plot_layout: list[str] = Field(default_factory=list)
    display: dict = Field(default_factory=lambda: {'camera':'Perspective','overlays':True})
    experiment_references: list[str] = Field(default_factory=list)
    experiment_overrides: dict[str,StrictFloat|StrictInt] = Field(default_factory=dict)
    engineering: AssemblyConfiguration | None = None
    asset_composition: AssetComposition | None = None

    def validate_project(self, executable=False):
        self.graph.validate_graph()
        if self.asset_composition is not None:
            from marine_sat_sim.components.catalog import assembly_for
            assembly=assembly_for(self)
            for identity,definition in self.asset_composition.component_bindings.items():
                if identity not in assembly.instances or assembly.instances[identity].definition_id!=definition:
                    raise ValueError('Asset composition must reference existing installed component identity/definition')
            if executable and (self.asset_composition.assets or self.asset_composition.component_bindings):
                from .modular import resolve_tracking
                resolve_tracking(self.asset_composition)
        if self.engineering is not None:
            from marine_sat_sim.components.service import validate_assembly
            validate_assembly(self,executable)
        if self.experiment_overrides:
            from marine_sat_sim.experiments.compiler import validate_overrides
            validate_overrides(self.experiment_overrides)
        for reference in self.experiment_references:
            from pathlib import PureWindowsPath, PurePosixPath
            if PureWindowsPath(reference).drive or PureWindowsPath(reference).root or '..' in PureWindowsPath(reference).parts or PurePosixPath(reference).is_absolute():
                raise ValueError('Experiment references must be relative and remain inside the project folder')
        if abs(self.duration_s/.02-round(self.duration_s/.02))>1e-8: raise ValueError('Duration must be a multiple of 0.02 s')
        if executable:
            types=[c.type for c in self.graph.components]
            expected={key for key,value in REGISTRY.items() if value.available}
            if len(types)!=len(expected) or set(types)!=expected: raise ValueError('0.4 backend requires exactly one of each template component. Restore template to run.')
            by_id={c.id:c.type for c in self.graph.components}
            actual={(by_id[e.source],e.source_port,by_id[e.target],e.target_port) for e in self.graph.connections}
            if actual!=set(EDGES): raise ValueError('Graph is not the supported 0.3 topology. Reconnect template ports before Run.')
        return self


def new_project():
    order=['ocean','hydro','seakeeping','vessel','mount','wind','az_motor','antenna','el_motor','dish',
           'satellite','pid','imu','encoder','current_sensor','drive','gearbox','az_axis','el_axis','logger','scope']
    components=[ComponentInstance(id=key,type=key,label=REGISTRY[key].name,
        parameters={p.name:p.value for p in REGISTRY[key].parameters},position=((i%5)*255.,(i//5)*175.)) for i,key in enumerate(order)]
    return Project(graph=ModelGraph(components=components,connections=[Connection(source=a,source_port=b,target=c,target_port=d) for a,b,c,d in EDGES]))


def save_project(project,path):
    project.validate_project()
    path=Path(path); path.parent.mkdir(parents=True,exist_ok=True)
    temporary=path.with_name(path.name+'.'+uuid.uuid4().hex+'.tmp')
    try:
        temporary.write_text(project.model_dump_json(indent=2),encoding='utf-8')
        os.replace(temporary,path)
    finally:
        if temporary.exists(): temporary.unlink()


def load_project(path):
    project=Project.model_validate_json(Path(path).read_text(encoding='utf-8'))
    return project.validate_project()


def parameter_snapshot(project):
    return {c.id:{p.name:{**asdict(p),'value':c.parameters[p.name],'type':type(p.value).__name__}
        for p in REGISTRY[c.type].parameters} for c in project.graph.components}

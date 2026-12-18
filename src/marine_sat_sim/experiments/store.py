"""Portable experiment folders; terminal records and raw payloads are append-only."""
import csv
import hashlib
import json
import os
import time
import tempfile
from pathlib import Path
from uuid import UUID
from .models import ExperimentDefinition, DatasetManifest, RunRecord, MetricResult, compile_runs, digest, uid, scientific_project


TERMINAL={'COMPLETED','FAILED','CANCELLED','INTERRUPTED'}
TRANSITIONS={'QUEUED':{'PREPARING','CANCELLED'},'PREPARING':{'RUNNING','FAILED','CANCELLED','INTERRUPTED'},
             'RUNNING':{'COMPLETED','FAILED','CANCELLED','INTERRUPTED'}}


def atomic_json(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    # Short unique temp names avoid unnecessary Windows path-length growth.
    handle=tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',prefix='.ms-',suffix='.tmp',dir=path.parent,delete=False)
    temp=Path(handle.name)
    try:
        with handle:json.dump(value,handle,indent=2,allow_nan=False)
        # Windows readers/sync clients can briefly deny replacement. The old
        # manifest remains valid until the atomic rename succeeds.
        for attempt in range(50):
            try:os.replace(temp,path);break
            except PermissionError:
                if attempt==49:raise
                time.sleep(.01)
    finally:
        if temp.exists():temp.unlink()


def file_hash(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class Store:
    def __init__(self,folder):
        self.folder=Path(folder).resolve()
        self.experiment=ExperimentDefinition.model_validate_json((self.folder/'experiment.json').read_text(encoding='utf-8'))
        manifest=DatasetManifest.model_validate_json((self.folder/'manifest.json').read_text(encoding='utf-8'))
        # Verify the persisted schema payload, not newly introduced optional
        # defaults; historical experiment hashes must survive model evolution.
        persisted=json.loads((self.folder/'experiment.json').read_text(encoding='utf-8'))
        if manifest.experiment_id!=self.experiment.id or manifest.definition_hash!=digest(persisted):
            raise ValueError('Experiment definition differs from frozen manifest; clone to revise')

    @classmethod
    def create(cls,parent,experiment,confirmed=False):
        experiment=ExperimentDefinition.model_validate_json(experiment.model_dump_json())
        runs=compile_runs(experiment,confirmed)
        UUID(experiment.id)
        folder=Path(parent)/experiment.id;folder.mkdir(parents=True,exist_ok=False)
        atomic_json(folder/'experiment.json',experiment.model_dump())
        atomic_json(folder/'manifest.json',DatasetManifest(experiment_id=experiment.id,definition_hash=digest(experiment.model_dump())).model_dump())
        store=cls(folder)
        for record in runs: store.add(record)
        return store

    def resolve(self,relative):
        path=(self.folder/relative).resolve()
        if not path.is_relative_to(self.folder): raise ValueError('Output path escapes experiment folder')
        return path

    def record_path(self,run_id):
        UUID(run_id)
        return self.resolve(f'runs/{run_id}/manifest.json')

    def records(self):
        return sorted([self.get(p.parent.name) for p in (self.folder/'runs').glob('*/manifest.json')],key=lambda r:(r.created_utc,r.label,r.run_id))

    def get(self,run_id):
        persisted=json.loads(self.record_path(run_id).read_text(encoding='utf-8'))
        record=RunRecord.model_validate(persisted)
        if record.run_id!=run_id or record.experiment_id!=self.experiment.id: raise ValueError('Run identity mismatch')
        if digest(scientific_project(persisted['project']))!=record.input_hash:raise ValueError('Run scientific input hash mismatch')
        if 'identities' in record.scientific_manifest:
            from marine_sat_sim.engineering.identity import project_identities, verify_identities
            verify_identities(record.scientific_manifest['identities'], project_identities(record.project,self.experiment))
        ocean=next(c for c in record.project.graph.components if c.type=='ocean')
        if ocean.parameters['seed']!=record.seed:raise ValueError('Manifest seed differs from executable project')
        return record

    def add(self,record,project_payload=None):
        if record.experiment_id!=self.experiment.id or record.status!='QUEUED': raise ValueError('New run must belong to experiment and be queued')
        path=self.record_path(record.run_id)
        path.parent.mkdir(parents=True,exist_ok=False)
        data=record.model_dump()
        if project_payload is not None:data['project']=project_payload
        atomic_json(path,data)

    def transition(self,record,status,**fields):
        old=self.get(record.run_id)
        if status not in TRANSITIONS.get(old.status,set()): raise ValueError(f'Invalid/immutable transition: {old.status} → {status}')
        allowed={'started_utc','ended_utc','files','file_hashes','error'}
        if set(fields)-allowed: raise ValueError('Cannot change scientific inputs during a run')
        data=json.loads(self.record_path(record.run_id).read_text(encoding='utf-8'));data.update(status=status,**fields)
        updated=RunRecord.model_validate(data);atomic_json(self.record_path(record.run_id),data)
        return updated

    def retry(self,run_id,reproduce=False):
        old=self.get(run_id)
        allowed={'COMPLETED'} if reproduce else {'FAILED','CANCELLED','INTERRUPTED'}
        if old.status not in allowed: raise ValueError('Explicit retry/reproduction requires appropriate terminal state')
        data=json.loads(self.record_path(run_id).read_text(encoding='utf-8'));data.update(run_id=uid(),label=old.label+('-REPRO' if reproduce else '-RETRY'),status='QUEUED',
            source_run_id=old.run_id,started_utc=None,ended_utc=None,error=None,files={},file_hashes={})
        record=RunRecord.model_validate(data);self.add(record,project_payload=data['project']);return record

    def verify(self,record):
        for key,value in record.file_hashes.items():
            if key not in record.files or file_hash(self.resolve(record.files[key]))!=value: raise ValueError(f'Raw artifact integrity failure: {key}')

    def rows(self,record):
        self.verify(record)
        with self.resolve(record.files['telemetry']).open(newline='',encoding='utf-8') as f:
            return [{k:True if v=='True' else False if v=='False' else float(v) for k,v in row.items()} for row in csv.DictReader(f)]

    def metrics(self,cached=None):
        result={}
        for r in self.records():
            if r.status!='COMPLETED': continue
            if cached is not None and r.run_id in cached:
                result[r.run_id]=cached[r.run_id];continue
            if file_hash(self.resolve(r.files['metrics']))!=r.file_hashes['metrics']:raise ValueError('Metric artifact integrity failure')
            result[r.run_id]=[MetricResult.model_validate(m) for m in json.loads(self.resolve(r.files['metrics']).read_text(encoding='utf-8'))]
        return result


class WriterLease:
    """OS advisory lock releases automatically on process death; no stale PID guesses."""
    def __init__(self,folder):self.path=Path(folder)/'.writer.lock';self.stream=None
    def __enter__(self):
        self.stream=self.path.open('a+b')
        self.stream.seek(0,2)
        if self.stream.tell()==0:self.stream.write(b'0');self.stream.flush()
        self.stream.seek(0)
        try:
            if os.name=='nt':
                import msvcrt
                msvcrt.locking(self.stream.fileno(),msvcrt.LK_NBLCK,1)
            else:
                import fcntl
                fcntl.flock(self.stream,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except OSError:
            self.stream.close();self.stream=None
            raise ValueError('Experiment is already running in another manager')
        return self
    def __exit__(self,*args):
        if self.stream:
            self.stream.seek(0)
            if os.name=='nt':
                import msvcrt
                msvcrt.locking(self.stream.fileno(),msvcrt.LK_UNLCK,1)
            self.stream.close();self.stream=None

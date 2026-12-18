"""One-worker queue; each physics run uses the existing isolated process service."""
import threading
import time
import traceback
import numpy as np
from .models import utc
from .store import Store, WriterLease, atomic_json, file_hash
from .metrics import evaluate
from marine_sat_sim.application.service import SimulationController


class BatchRunner:
    def __init__(self,store):
        self.store=store;self.thread=None;self.controller=None
        self.paused=threading.Event();self.cancelled=threading.Event()
        self.active_run_id=None;self.error=None;self.elapsed_s=0.;self.guard=threading.RLock()
    @property
    def active(self):return self.thread is not None and self.thread.is_alive()
    def start(self):
        with self.guard:
            if self.active:raise ValueError('Batch already active')
            self.lease=WriterLease(self.store.folder);self.lease.__enter__()
            self.paused.clear();self.cancelled.clear();self.error=None
            self.thread=threading.Thread(target=self._run,name='MarineSatBatch',daemon=False)
            try:self.thread.start()
            except Exception:self.lease.__exit__();raise
    def pause(self): self.paused.set()
    def resume(self): self.paused.clear()
    def cancel(self,active=False):
        with self.guard:
            self.cancelled.set();self.paused.clear()
            if active and self.controller:self.controller.stop()
    def _run(self):
        started=time.perf_counter()
        try:
            # Interrupted work is explicit, never silently retried. New retry keeps old record.
            for r in self.store.records():
                if r.status in ('PREPARING','RUNNING'):
                    self.store.transition(r,'INTERRUPTED',ended_utc=utc(),error='Previous writer ended before terminal manifest. Explicit retry required.')
            for record in self.store.records():
                if record.status!='QUEUED':continue
                while self.paused.is_set() and not self.cancelled.is_set():self.cancelled.wait(.05)
                with self.guard:
                    if self.cancelled.is_set():
                        self.store.transition(record,'CANCELLED',ended_utc=utc());continue
                    self.active_run_id=record.run_id
                    self.controller=SimulationController(self.store.record_path(record.run_id).parent/'payload')
                    record=self.store.transition(record,'PREPARING',started_utc=utc())
                    try:
                        self.controller.start(record.project)
                        record=self.store.transition(record,'RUNNING')
                    except Exception:
                        self.store.transition(record,'FAILED',ended_utc=utc(),error=traceback.format_exc());continue
                self.controller.thread.join()
                files={}
                folder=self.controller.run_folder
                for key,name in [('telemetry','results.csv'),('metadata','metadata.json'),('traceback','traceback.txt')]:
                    if folder and (folder/name).exists():files[key]=(folder/name).relative_to(self.store.folder).as_posix()
                status={'COMPLETED':'COMPLETED','ERROR':'FAILED','STOPPED':'CANCELLED'}[self.controller.state]
                error=self.controller.error
                if status=='COMPLETED':
                    try:
                        raw=record.model_copy(update={'files':files})
                        metrics=evaluate(self.store.rows(raw),self.store.experiment.metrics,self.store.experiment.analysis_window)
                        path=self.store.record_path(record.run_id).parent/'metrics.json'
                        atomic_json(path,[m.model_dump() for m in metrics]);files['metrics']=path.relative_to(self.store.folder).as_posix()
                    except Exception:status='FAILED';error=traceback.format_exc()
                hashes={k:file_hash(self.store.resolve(v)) for k,v in files.items()}
                self.store.transition(record,status,ended_utc=utc(),files=files,file_hashes=hashes,error=error)
                self.controller=None;self.active_run_id=None
        except Exception:
            self.error=traceback.format_exc()
            from .models import uid
            atomic_json(self.store.folder/('batch_error-'+uid()+'.json'),dict(error=self.error,active_run_id=self.active_run_id,utc=utc()))
        finally:
            # An I/O/manifest exception must not orphan a still-running child.
            if self.controller and self.controller.thread and self.controller.thread.is_alive():
                self.controller.stop();self.controller.thread.join()
            self.elapsed_s=time.perf_counter()-started
            self.active_run_id=None;self.controller=None;self.lease.__exit__()


def compare_reproduction(store,original_id,reproduced_id,atol=1e-14):
    a=store.get(original_id);b=store.get(reproduced_id)
    if a.status!='COMPLETED' or b.status!='COMPLETED':raise ValueError('Both runs must be completed')
    if a.input_hash!=b.input_hash:raise ValueError('Reproduction input hashes differ')
    left=store.rows(a);right=store.rows(b)
    if len(left)!=len(right) or set(left[0])!=set(right[0]):return dict(status='DIFFERENT',reason='Shape/columns differ')
    difference=max(abs(float(x[k])-float(y[k])) for x,y in zip(left,right) for k in x)
    return dict(status='IDENTICAL' if difference==0 else 'WITHIN TOLERANCE' if difference<=atol else 'DIFFERENT',
        maximum_absolute_difference=difference,absolute_tolerance=atol,original_run_id=a.run_id,reproduced_run_id=b.run_id,
        rows=len(left),channels=len(left[0]))

"""Thread-safe run lifecycle around the unchanged SimulationEngine.

Full-resolution engineering rows go to disk. UI polls a bounded telemetry bus;
render pacing never changes dt. No dependency on Qt, plotting or a display.
"""
import csv
import json
import platform
import subprocess
import threading
import time
import traceback
import uuid
import multiprocessing
import queue
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
import numpy as np
from scipy.io import savemat
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.hydrodynamics.fixture import oscillator_fixture
from marine_sat_sim.hydrodynamics.response import excitation
from marine_sat_sim.hydrodynamics.radiation import CumminsSolver
from marine_sat_sim.environment.waves.jonswap import JONSWAP,JONSWAPParameters
from marine_sat_sim.environment.wind.steady import SteadyWind
from marine_sat_sim.scenarios.hydrodynamic_demo import HydrodynamicDemo
from marine_sat_sim.satellite.geo import GEOSatellite,az_el
from .project import Project,parameter_snapshot

STATUS='SYNTHETIC HYDRODYNAMIC VERIFICATION ONLY / PHYSICAL VALIDATION PENDING'


def replay_wave_components(metadata):
    """Reconstruct the recorded deterministic realization, never an unrelated ocean."""
    wave=JONSWAP(JONSWAPParameters(**metadata['configuration']['waves']))
    return dict(omega=wave.omega.tolist(),amplitudes=wave.amplitudes.tolist(),phases=wave.phases.tolist(),direction_rad=wave.parameters.direction_rad)


def validated_wave_components(metadata):
    value=metadata.get('wave_components')
    if value is None:
        value=replay_wave_components(metadata) if metadata.get('configuration',{}).get('waves') else None
    if value is None:return None
    try:
        w,a,p=(np.asarray(value[key],float) for key in ['omega','amplitudes','phases'])
        direction=float(value['direction_rad'])
        if w.ndim!=1 or not 1<=len(w)<=4096 or a.shape!=w.shape or p.shape!=w.shape:raise ValueError('Wave component dimensions invalid')
        if not np.all(np.isfinite([w,a,p])) or not np.isfinite(direction) or np.any(w<=0) or np.any(a<0):raise ValueError('Wave components require finite positive frequency/nonnegative amplitude')
        return dict(omega=w.tolist(),amplitudes=a.tolist(),phases=p.tolist(),direction_rad=direction)
    except (KeyError,TypeError) as exc:raise ValueError('Invalid wave realization metadata') from exc


def build_scenario(project):
    project.validate_project(executable=True)
    values={c.type:c.parameters for c in project.graph.components}
    ocean=values['ocean']
    wave=JONSWAP(JONSWAPParameters(**{key:ocean[key] for key in ('hs_m','tp_s','gamma','bins','seed','direction_rad','omega_min','omega_max')}))
    if 'scenario.heading_rad' in project.experiment_overrides:
        data=wave.parameters.model_dump();data['direction_rad']=project.experiment_overrides['scenario.heading_rad']
        wave=JONSWAP(JONSWAPParameters(**data))
    dataset=oscillator_fixture()
    times=np.arange(round(project.duration_s/.02)+1)*.02
    tr=CumminsSolver(dataset,.02,12).run(excitation(dataset,wave,times))
    scenario_type=HydrodynamicDemo
    mode=None if project.asset_composition is None else project.asset_composition.execution_mode
    modular=mode in {'SYNTHETIC_HYDRO_GEO_REFERENCE','SYNTHETIC_HYDRO_SGP4_REFERENCE'}
    if modular:
        from marine_sat_sim.scenarios.modular_tracking import ModularTrackingDemo
        scenario_type=ModularTrackingDemo
    scenario=scenario_type(dataset,wave,tr,dt_s=project.dt_s,allow_synthetic_heading=bool(project.experiment_overrides.get('scenario.heading_rad')))
    scenario.wind=SteadyWind(speed_mps=values['wind']['speed'],direction_rad=values['wind']['direction'])
    scenario.satellite=GEOSatellite(longitude_rad=np.deg2rad(values['satellite']['longitude_deg']))
    if modular:
        from .modular import resolve_tracking,composition_summary
        scenario.satellite=resolve_tracking(project.asset_composition)
        if mode=='SYNTHETIC_HYDRO_GEO_REFERENCE' and values['satellite']['longitude_deg']!=scenario.satellite.longitude_deg:
            raise ValueError('Scenario longitude conflicts with registered satellite; change target asset explicitly')
        scenario.composition_snapshot=project.asset_composition.model_dump(mode='json')
        scenario.scientific_composition=composition_summary(project)
        scenario.tracking_tolerance_rad=np.deg2rad(1.)
    los,_=scenario.satellite.line_of_sight(scenario.latitude,scenario.longitude,scenario.altitude)
    scenario.target=az_el(los)
    scenario.initial_state[14],scenario.initial_state[17]=np.array(scenario.target)*10
    if project.engineering is not None:
        from marine_sat_sim.components.binding import apply_components
        apply_components(scenario,project)
    from .maneuvers import split as split_maneuver
    maneuver,system_overrides=split_maneuver(project.experiment_overrides)
    if system_overrides:
        from marine_sat_sim.experiments.compiler import apply_system_overrides
        apply_system_overrides(scenario,system_overrides)
        if 'scenario.wind_heading_rad' in system_overrides:
            scenario.wind=SteadyWind(speed_mps=values['wind']['speed'],direction_rad=system_overrides['scenario.wind_heading_rad'])
    if maneuver:
        # Additive explicit PRESCRIBED HEADING input (application/maneuvers.py); absent -> unchanged.
        from .maneuvers import apply_prescribed_heading
        apply_prescribed_heading(scenario,maneuver)
    return scenario


def unit_for(key):
    if key.startswith('satellite_los_'): return '1'
    if key.endswith('_hz'): return 'Hz'
    if key.endswith('_db'): return 'dB'
    if key.endswith('_id') or key.endswith('_event') or key.endswith('_count'): return '1'
    if key.endswith('_measurement'): return 'rad'
    for suffix,unit in [('_rad_s2','rad/s²'),('_rad_s','rad/s'),('_m_s2','m/s²'),('_m_s','m/s'),('_kg_m2','kg m²'),
        ('_rad','rad'),('_deg','deg'),('_mps','m/s'),('_Nm','N m'),('_A','A'),('_V','V'),('_W','W'),('_N','N'),('_J','J'),('_m','m'),('_s','s')]:
        if key.endswith(suffix): return unit
    return 'bool'


def group_for(key):
    if key.startswith(('wave','wind')): return 'environment'
    if key.startswith(('vessel','ship')): return 'vessel'
    if key.startswith('az_motor'): return 'motor_az'
    if key.startswith('el_motor'): return 'motor_el'
    if 'measurement' in key or key.startswith(('imu','encoder','sensor')): return 'sensors'
    if key.startswith(('command','controller')): return 'controller'
    if key.startswith(('pointing','satellite','target')): return 'satellite'
    if key.startswith('mount'): return 'mount'
    return 'antenna'


def telemetry(row):
    result={key:bool(v) if isinstance(v,(bool,np.bool_)) else float(v) for key,v in row.items()}
    for axis in ('az','el'):
        long='azimuth' if axis=='az' else 'elevation'
        result[f'controller_{axis}_error_rad']=result[f'command_target_{long}_rad']-result[f'encoder_{axis}_measurement']
        # Applied voltage remains available separately; command snapshot is explicitly held command.
    return result


def run_metadata(project):
    stamp=datetime.now(timezone.utc)
    try:
        commit=subprocess.run(['git','rev-parse','HEAD'],capture_output=True,text=True,timeout=2).stdout.strip() or None
    except (OSError,subprocess.TimeoutExpired): commit=None
    return dict(run_id='RUN-'+stamp.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8],timestamp_utc=stamp.isoformat(),
        project_name=project.name,scenario=project.scenario,application_version='0.4.0',physics_model_version='0.3.0',
        git_commit=commit,python=platform.python_version(),solver='Cummins Newmark .02 s + existing RK4 .002 s',
        component_assembly=project.engineering.model_dump(mode='json') if project.engineering is not None else None,
        dt_s=project.dt_s,duration_s=project.duration_s,parameter_snapshot=parameter_snapshot(project),
        project_snapshot=project.model_dump(),validation_status=STATUS,physical_validation=False,
        rf_status='RF MODEL NOT AVAILABLE',render_frame='X=north,Y=up,Z=east; metres',
        render_geometry='generic original engineering illustration, not calibrated hull geometry')


class TelemetryBus:
    def __init__(self):
        self.lock=threading.Lock(); self.rows=[]; self.events=deque(maxlen=200)
    def publish(self,row):
        with self.lock: self.rows.append(dict(row))
    def event(self,level,message):
        with self.lock: self.events.append((level,message))
    def view(self,max_points=1800):
        with self.lock:
            if not self.rows: return [],0
            stride=max(1,len(self.rows)//max_points)
            result=self.rows[::stride]
            if result[-1] is not self.rows[-1]: result=result+[self.rows[-1]]
            return result,len(self.rows)
    def all_rows(self):
        with self.lock: return list(self.rows)


class Cancelled(Exception): pass


class SimulationController:
    ACTIVE={'RUNNING','PAUSED','STOPPING'}
    def __init__(self,output_root):
        self.output_root=Path(output_root); self.state='READY'; self.bus=TelemetryBus()
        self.condition=threading.Condition(); self.thread=None; self.stop_requested=False
        self.speed=None; self.metadata=None; self.run_folder=None; self.error=None
        self._deadline=time.monotonic()
        self._stop_event=None;self._play_event=None;self._speed_value=None

    def set_speed(self,speed):
        if speed is not None and speed not in (.25,.5,1.,2.,5.,10.): raise ValueError('Unsupported presentation speed')
        with self.condition:
            self.speed=speed; self._deadline=time.monotonic(); self.condition.notify_all()
            if self._speed_value is not None:self._speed_value.value=0. if speed is None else speed

    def start(self,project):
        """Legacy entry. Imports to EngineeringConfiguration and uses the one compiler."""
        from marine_sat_sim.engineering.importer import import_project
        self.start_configuration(import_project(project))

    def start_configuration(self,config):
        if self.thread is not None and self.thread.is_alive(): raise ValueError('A run is already active')
        from marine_sat_sim.engineering.validation import assert_runnable
        assert_runnable(config)
        project=config.restored_project()
        self.bus=TelemetryBus(); self.error=None; self.stop_requested=False
        self.metadata=run_metadata(project); self.metadata.update(config.result_metadata())
        self.run_folder=self.output_root/self.metadata['run_id']
        self.state='RUNNING'; self._deadline=time.monotonic()
        try:
            context=multiprocessing.get_context('spawn')
            self._stop_event=context.Event();self._play_event=context.Event();self._play_event.set()
            self._speed_value=context.Value('d',0. if self.speed is None else self.speed)
            self.thread=threading.Thread(target=self._execute,args=(config,),name='MarineSatPhysics',daemon=False)
            self.thread.start()
        except Exception:
            self.state='ERROR';self.error=traceback.format_exc()
            raise

    def pause(self):
        with self.condition:
            if self.state!='RUNNING': raise ValueError('Pause requires RUNNING')
            self.state='PAUSED'; self.bus.event('INFO','Simulation paused')
            if self._play_event is not None:self._play_event.clear()
    def resume(self):
        with self.condition:
            if self.state!='PAUSED': raise ValueError('Resume requires PAUSED')
            self.state='RUNNING'; self._deadline=time.monotonic(); self.condition.notify_all()
            if self._play_event is not None:self._play_event.set()
    def stop(self):
        with self.condition:
            if self.state not in self.ACTIVE: return
            self.stop_requested=True; self.state='STOPPING'; self.condition.notify_all()
            if self._stop_event is not None:self._stop_event.set()
    def reset(self):
        if self.thread is not None and self.thread.is_alive(): raise ValueError('Stop the worker before Reset')
        self.state='READY'; self.bus=TelemetryBus(); self.error=None; self.metadata=None; self.run_folder=None

    def checkpoint(self,dt=0.):
        with self.condition:
            while self.state=='PAUSED' and not self.stop_requested: self.condition.wait(.1)
            if self.stop_requested: raise Cancelled()
            if self.speed is not None and dt:
                self._deadline+=dt/self.speed
                while self.state=='RUNNING' and not self.stop_requested:
                    delay=self._deadline-time.monotonic()
                    if delay<=0: break
                    self.condition.wait(min(delay,.05))
                while self.state=='PAUSED' and not self.stop_requested: self.condition.wait(.1)
                if self.stop_requested: raise Cancelled()

    def _execute(self,config):
        """Supervisor thread; CPU-bound Python physics has its own GIL/process.

        This prevents Qt wrapper calls and physics from starving one another.
        IPC batches contain ALL raw rows; only rendering is decimated.
        The worker receives EngineeringConfiguration and compiles once.
        """
        channel=None;process=None
        try:
            context=multiprocessing.get_context('spawn');channel=context.Queue()
            process=context.Process(target=_process_worker,args=(config.model_dump(mode='json'),self.metadata,str(self.run_folder),
                channel,self._stop_event,self._play_event,self._speed_value),name='MarineSatPhysicsProcess')
            process.start();received=False;stop_deadline=None
            while True:
                if self.stop_requested:
                    if stop_deadline is None:stop_deadline=time.monotonic()+10.
                    elif time.monotonic()>stop_deadline:
                        raise RuntimeError('Worker did not acknowledge Stop within 10 seconds; owned process terminated. Partial output is not a completed run.')
                try:kind,payload=channel.get(timeout=.1)
                except queue.Empty:
                    if not process.is_alive():break
                    continue
                if kind=='rows':
                    for row in payload:self.bus.publish(row)
                elif kind=='event':self.bus.event(*payload)
                elif kind=='metadata':self.metadata=payload
                elif kind=='done':
                    self.metadata,self.error,terminal=payload;received=True
                    # Keep ACTIVE until process exits, preventing Reset/start races.
                    break
            process.join(timeout=10.)
            if process.is_alive():raise RuntimeError('Worker completion cleanup timed out')
            if not received:raise RuntimeError(f'Physics process exited without completion (exit code {process.exitcode})')
            with self.condition:self.state=terminal
        except Exception:
            self.error=traceback.format_exc();self.state='ERROR';self.bus.event('ERROR',self.error.splitlines()[-1])
        finally:
            if process is not None and process.pid is not None and process.is_alive():
                process.terminate();process.join(timeout=5.)
            if channel is not None:channel.close()

    def _execute_local(self,project,scenario=None):
        start=time.monotonic(); terminal='COMPLETED'
        try:
            self.run_folder.mkdir(parents=True,exist_ok=False)
            self.bus.event('INFO','Preparing Cummins trajectory in isolated physics process')
            self.checkpoint()
            if scenario is None:
                raise RuntimeError('Scenario must come from ExperimentCompiler')
            self.checkpoint()
            self.metadata['configuration']=scenario.configuration()
            self.metadata['wave_components']=dict(omega=scenario.waves.omega.tolist(),amplitudes=scenario.waves.amplitudes.tolist(),
                phases=scenario.waves.phases.tolist(),direction_rad=scenario.waves.parameters.direction_rad)
            if hasattr(self,'_channel'):self._channel.put(('metadata',self.metadata))
            self._deadline=time.monotonic()
            controller=self
            with (self.run_folder/'results.csv').open('w',encoding='utf-8',newline='') as stream:
                writer=None
                class ObservedSystem:
                    initial_state=scenario.initial_state
                    derivatives=scenario.derivatives
                    project=scenario.project
                    def sample_and_control(self,tick,t,state):
                        controller.checkpoint(project.dt_s if tick else 0)
                        scenario.sample_and_control(tick,t,state)
                    def observe(self,t,state):
                        nonlocal writer
                        row=telemetry(scenario.observe(t,state))
                        row['controller_az_command_V']=float(scenario.commands[0]); row['controller_el_command_V']=float(scenario.commands[1])
                        if writer is None:
                            writer=csv.DictWriter(stream,fieldnames=list(row)); writer.writeheader()
                            controller.metadata['column_units']={k:unit_for(k) for k in row}
                        writer.writerow(row); controller.bus.publish(row)
                        return row
                SimulationEngine(project.dt_s,project.duration_s).run(ObservedSystem())
        except Cancelled:
            terminal='STOPPED'; self.bus.event('WARNING','Stopped; partial full-resolution data retained')
        except Exception:
            terminal='ERROR'; self.error=traceback.format_exc(); self.bus.event('ERROR',self.error.splitlines()[-1])
            if self.run_folder.exists(): (self.run_folder/'traceback.txt').write_text(self.error,encoding='utf-8')
        finally:
            self.metadata.update(run_state=terminal,elapsed_wall_s=time.monotonic()-start,samples=len(self.bus.all_rows()))
            from marine_sat_sim.experiments.performance import peak_resident_bytes
            self.metadata['process_peak_resident_bytes']=peak_resident_bytes()
            if self.run_folder.exists():
                (self.run_folder/'metadata.json').write_text(json.dumps(self.metadata,indent=2,allow_nan=False),encoding='utf-8')
                try:
                    from marine_sat_sim.parametric.runs import seal_legacy_run
                    seal_legacy_run(self.run_folder,project,self.metadata,locals().get('scenario'))
                except Exception:
                    terminal='ERROR';self.error=traceback.format_exc()
                    self.metadata['run_state']=terminal
                    self.bus.event('ERROR','Run evidence manifest could not be sealed')
                    (self.run_folder/'metadata.json').write_text(json.dumps(self.metadata,indent=2,allow_nan=False),encoding='utf-8')
            with self.condition: self.state=terminal
            self.bus.event('INFO',f'Run {terminal}: {self.metadata["samples"]} raw samples')


def export_csv(path,rows,metadata):
    if not rows: raise ValueError('No data to export')
    path=Path(path)
    with path.open('w',newline='',encoding='utf-8') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    path.with_suffix('.metadata.json').write_text(json.dumps(metadata,indent=2,allow_nan=False),encoding='utf-8')


def export_mat(path,rows,metadata):
    if not rows: raise ValueError('No data to export')
    values={'time':np.array([r['time_s'] for r in rows]),'metadata':{'json':json.dumps(metadata,allow_nan=False)}}
    for key in rows[0]:
        if key=='time_s': continue
        values.setdefault(group_for(key),{})[key]=np.array([r[key] for r in rows])
    savemat(str(path),values,long_field_names=True,do_compression=True)


def validation_evidence(path):
    try:
        value=json.loads(Path(path).read_text(encoding='utf-8'))
        return dict(available=True,evidence=value,scope='Saved baseline only; edited projects have NOT been numerically reverified',physical_validation=False)
    except (OSError,ValueError):
        return dict(available=False,message='Baseline evidence not available',physical_validation=False)


def _process_worker(config_data,metadata,folder,channel,stop_event,play_event,speed_value):
    class ProcessBus(TelemetryBus):
        def __init__(self):super().__init__();self.pending=[]
        def publish(self,row):
            super().publish(row);self.pending.append(row)
            if len(self.pending)>=25:self.flush()
        def flush(self):
            if self.pending:channel.put(('rows',self.pending));self.pending=[]
        def event(self,level,message):channel.put(('event',(level,message)))
    class ProcessController(SimulationController):
        def checkpoint(self,dt=0.):
            paused=False
            while not play_event.is_set() and not stop_event.is_set():play_event.wait(.05);paused=True
            if stop_event.is_set():raise Cancelled()
            if paused:self._deadline=time.monotonic()
            speed=speed_value.value
            if speed!=getattr(self,'_previous_speed',speed):self._deadline=time.monotonic()
            self._previous_speed=speed
            if speed and dt:
                self._deadline+=dt/speed
                while self._deadline>time.monotonic():
                    if stop_event.wait(min(.02,self._deadline-time.monotonic())):raise Cancelled()
                    if not play_event.is_set():self.checkpoint();break
    from marine_sat_sim.engineering.compiler import compile_scenario
    from marine_sat_sim.engineering.models import EngineeringConfiguration
    if not isinstance(config_data,dict) or config_data.get('configuration_type')!='ENGINEERING_CONFIGURATION':
        raise RuntimeError('Physics process accepts EngineeringConfiguration only')
    config=EngineeringConfiguration.model_validate(config_data)
    scenario=compile_scenario(config)
    project=config.restored_project()
    controller=ProcessController(Path(folder).parent);controller.metadata=metadata;controller.run_folder=Path(folder)
    controller.bus=ProcessBus();controller._channel=channel;controller.state='RUNNING'
    controller._execute_local(project,scenario=scenario);controller.bus.flush()
    channel.put(('done',(controller.metadata,controller.error,controller.state)))

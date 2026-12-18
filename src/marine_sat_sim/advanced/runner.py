"""ADVANCED ENGINEERING MODE — run entry points (GUI-process path and headless), non-core.

* AdvancedSimulationController(SimulationController): start_configuration(config, advanced=None). With advanced=None every
  call goes to the PARENT methods (HISTORICAL, byte-identical, tests T1). With a spec, _execute is a copy of the core
  supervisor loop (application/service.py SimulationController._execute) whose only difference is the process target
  _advanced_process_worker (the core target is a literal: DESIGN §9 C1).
* _advanced_process_worker: copy of service._process_worker + resolve/apply_advanced + advanced metadata.
* AdvancedProcessController._execute_local: copy of SimulationController._execute_local whose only differences are
  (i) the engine factory (core SimulationEngine or SubsteppedEngine), (ii) LEVEL B command columns in N m, (iii) metadata
  labels (rows stay numeric; DESIGN §9 C2), (iv) derivatives/project held as staticmethod (the advanced hooks are plain
  instance functions). It still calls the core seal_legacy_run.
* run_spec_advanced(spec, record, advanced_spec, base_project=None): headless twin of drive_design.experiment.run_spec.
Every copied core function is hashed in RUNNER_CORE_SOURCE_SHA256 (drift guard T2).

CONSTANTS
  | name                    | value  | status                                                                  |
  | STOP_ACK_S              | 10.    | copied from the core supervisor (application/service.py), unchanged      |
  | QUEUE_POLL_S            | .1     | copied from the core supervisor, unchanged                              |
  | JOIN_TIMEOUT_S          | 10.    | copied from the core supervisor, unchanged                              |
  | TERMINATE_JOIN_S        | 5.     | copied from the core supervisor, unchanged                              |
  | BUS_BATCH               | 25     | copied from service._process_worker ProcessBus, unchanged               |
"""
from __future__ import annotations
import csv
import json
import multiprocessing
import queue
import time
import traceback
from pathlib import Path
import numpy as np

from marine_sat_sim.application.service import SimulationController, TelemetryBus, Cancelled, unit_for
from .mode import AdvancedSpec, MODEL_MODE, AXES, resolve, solver_method
from .drivetrain import apply_advanced
from .engine import engine_for

THERMAL_PROXY_LABEL = 'THERMAL PROXY (RMS torque > T_cont; no thermal model)'   # user-facing meaning of the row key {axis}_thermal_exceeded (review S2-10)
STOP_ACK_S = 10.; QUEUE_POLL_S = .1; JOIN_TIMEOUT_S = 10.; TERMINATE_JOIN_S = 5.; BUS_BATCH = 25

RUNNER_CORE_SOURCE_SHA256 = {
    'application.service.SimulationController._execute': 'b22432cf0d3e72174a8bdbc3c15390867ea025f0ec3da39b3b9ae06a8a29fd02',
    'application.service.SimulationController._execute_local': '60cb7adb7c129c1c9fa37f84b33a48590b6f191be05717244a9cdaceeab373fe',
    'application.service._process_worker': '8b8f34d8e0b726024860bdc8c2982a48b9fc146b40b69726d1ea8bc20f03cf51',
    'application.service.telemetry': 'ed139bea626908c0cd17155d5bb8a7c651591ae6e1b84d903f6c62292aaf8c80',
}


def runner_source_sha256(qualname):
    import hashlib, importlib, inspect
    parts = qualname.split('.')
    module = importlib.import_module('marine_sat_sim.' + '.'.join(parts[:2]))
    obj = module
    for p in parts[2:]:
        obj = getattr(obj, p)
    return hashlib.sha256(inspect.getsource(obj).encode('utf-8')).hexdigest()


# ------------------------------------------------------------------------------------------------ metadata
def advanced_metadata(scenario, resolved, config=None, base_physics_identity=None):
    """Metadata block of an advanced run (model_mode, per-axis fidelity/integrator/drive, estimator/controller labels from
    the hooks, solver method) plus metadata['identities']['advanced'] (sealed by parametric.runs.seal_legacy_run)."""
    from .fingerprint import advanced_identity
    hooks = scenario._advanced_hooks
    meta = dict(model_mode=MODEL_MODE, solver=solver_method(resolved),
                advanced=dict(resolved.metadata(), estimator_label=hooks.estimator_label, controller_label=hooks.controller_label,
                              hook_labels=hooks.labels,
                              unmodelled_channels={a: 'current_A, voltage_V, electrical_power_W NOT MODELLED (LEVEL B; row columns are 0 placeholders)'
                                                   for a in AXES if resolved.axes[a].integrator == 'TORQUE'},
                              column_labels={f'{a}_thermal_exceeded': THERMAL_PROXY_LABEL for a in AXES if resolved.axes[a].integrator == 'TORQUE'},
                              per_axis={a: dict(fidelity=resolved.axes[a].level or 'HISTORICAL BINDING', integrator=resolved.axes[a].integrator,
                                                drive_model=resolved.axes[a].drive_model, dt_over_tau_e=resolved.axes[a].dt_over_tau_e)
                                        for a in AXES},
                              rotor_binding=scenario._advanced_binding,
                              legacy_fingerprint_note='legacy scientific_fingerprint is PROJECT-ONLY; compare identities.advanced.fingerprint'))
    lab = getattr(getattr(hooks, '_cmd', None), 'lab_metadata', None)
    if callable(lab):                       # Controller Lab run only: design outputs live here, outside the identity (DESIGN §6)
        meta['advanced']['controller_lab'] = lab()
    wind = getattr(scenario.wind, 'metadata', None) if resolved.spec.wind is not None else None
    if callable(wind):                      # wind override only: labels, citations, variance; configuration.wind holds the numbers (advanced/wind.py)
        meta['advanced']['wind'] = wind()
    meta['identity'] = advanced_identity(config, scenario, resolved, base_physics_identity=base_physics_identity)
    return meta


def merge_metadata(metadata, block):
    """GUI worker path: the advanced block into the run metadata, plus metadata['provenance'] (application/provenance.current(): software
    version, source tree hash; G-050). provenance is outside every identity: the effective identity reads configuration + its record keys only,
    the ADVANCED fingerprint is computed before (block['identity'])."""
    from marine_sat_sim.application.provenance import current
    metadata['model_mode'] = block['model_mode']
    metadata['solver'] = block['solver']
    metadata['advanced'] = block['advanced']
    identities = dict(metadata.get('identities') or {})
    identities['advanced'] = block['identity']
    metadata['identities'] = identities
    metadata['provenance'] = current()
    return metadata


def advanced_telemetry(row):
    """core telemetry() (rows are numeric only: bool or float)."""
    result = {key: bool(v) if isinstance(v, (bool, np.bool_)) else float(v) for key, v in row.items()}
    for axis in ('az', 'el'):
        long = 'azimuth' if axis == 'az' else 'elevation'
        result[f'controller_{axis}_error_rad'] = result[f'command_target_{long}_rad']-result[f'encoder_{axis}_measurement']
    return result


# ------------------------------------------------------------------------------------------------ GUI-process path
class AdvancedSimulationController(SimulationController):
    def __init__(self, output_root):
        super().__init__(output_root)
        self._advanced = None

    def start_configuration(self, config, advanced=None):
        if advanced is None:
            self._advanced = None
            return super().start_configuration(config)
        data = AdvancedSpec.model_validate(advanced).model_dump(mode='json')
        resolve(data, config.solver['dt_s'])                       # fail closed BEFORE a worker exists
        self._advanced = data
        return super().start_configuration(config)

    def _execute(self, config):
        if self._advanced is None:
            return super()._execute(config)
        channel = None; process = None
        try:
            context = multiprocessing.get_context('spawn'); channel = context.Queue()
            process = context.Process(target=_advanced_process_worker, args=(config.model_dump(mode='json'), self.metadata, str(self.run_folder),
                                      channel, self._stop_event, self._play_event, self._speed_value, self._advanced),
                                      name='MarineSatAdvancedPhysicsProcess')
            process.start(); received = False; stop_deadline = None
            while True:
                if self.stop_requested:
                    if stop_deadline is None: stop_deadline = time.monotonic()+STOP_ACK_S
                    elif time.monotonic() > stop_deadline:
                        raise RuntimeError('Worker did not acknowledge Stop within 10 seconds; owned process terminated. Partial output is not a completed run.')
                try: kind, payload = channel.get(timeout=QUEUE_POLL_S)
                except queue.Empty:
                    if not process.is_alive(): break
                    continue
                if kind == 'rows':
                    for row in payload: self.bus.publish(row)
                elif kind == 'event': self.bus.event(*payload)
                elif kind == 'metadata': self.metadata = payload
                elif kind == 'done':
                    self.metadata, self.error, terminal = payload; received = True
                    break
            process.join(timeout=JOIN_TIMEOUT_S)
            if process.is_alive(): raise RuntimeError('Worker completion cleanup timed out')
            if not received: raise RuntimeError(f'Physics process exited without completion (exit code {process.exitcode})')
            with self.condition: self.state = terminal
        except Exception:
            self.error = traceback.format_exc(); self.state = 'ERROR'; self.bus.event('ERROR', self.error.splitlines()[-1])
        finally:
            if process is not None and process.pid is not None and process.is_alive():
                process.terminate(); process.join(timeout=TERMINATE_JOIN_S)
            if channel is not None: channel.close()


class AdvancedProcessController(SimulationController):
    """Carries the resolved spec; _execute_local is the core copy with an engine factory (see module docstring)."""
    _resolved = None

    def _execute_local(self, project, scenario=None):
        start = time.monotonic(); terminal = 'COMPLETED'
        try:
            self.run_folder.mkdir(parents=True, exist_ok=False)
            self.bus.event('INFO', 'Preparing Cummins trajectory in isolated physics process (ADVANCED ENGINEERING MODE)')
            self.checkpoint()
            if scenario is None:
                raise RuntimeError('Scenario must come from ExperimentCompiler')
            self.checkpoint()
            self.metadata['configuration'] = scenario.configuration()
            self.metadata['wave_components'] = dict(omega=scenario.waves.omega.tolist(), amplitudes=scenario.waves.amplitudes.tolist(),
                                                    phases=scenario.waves.phases.tolist(), direction_rad=scenario.waves.parameters.direction_rad)
            if hasattr(self, '_channel'): self._channel.put(('metadata', self.metadata))
            self._deadline = time.monotonic()
            controller = self; resolved = self._resolved
            torque_axes = {a for a in AXES if resolved.axes[a].integrator == 'TORQUE'}
            with (self.run_folder/'results.csv').open('w', encoding='utf-8', newline='') as stream:
                writer = None

                class ObservedSystem:
                    initial_state = scenario.initial_state
                    derivatives = staticmethod(scenario.derivatives)     # staticmethod: the advanced hooks are plain
                    project = staticmethod(scenario.project)             # instance functions, not bound methods
                    _advanced_runtime = scenario._advanced_runtime

                    def sample_and_control(self, tick, t, state):
                        controller.checkpoint(project.dt_s if tick else 0)
                        scenario.sample_and_control(tick, t, state)

                    def observe(self, t, state):
                        nonlocal writer
                        row = advanced_telemetry(scenario.observe(t, state))
                        for k, a in enumerate(AXES):
                            unit = 'Nm' if a in torque_axes else 'V'
                            row.pop(f'controller_{a}_command_V', None); row.pop(f'controller_{a}_command_Nm', None)
                            row[f'controller_{a}_command_{unit}'] = float(scenario.commands[k])
                        if writer is None:
                            writer = csv.DictWriter(stream, fieldnames=list(row)); writer.writeheader()
                            controller.metadata['column_units'] = {k: unit_for(k) for k in row}
                        writer.writerow(row); controller.bus.publish(row)
                        return row
                engine_for(resolved, project.dt_s, project.duration_s, scenario._advanced_runtime).run(ObservedSystem())
        except Cancelled:
            terminal = 'STOPPED'; self.bus.event('WARNING', 'Stopped; partial full-resolution data retained')
        except Exception:
            terminal = 'ERROR'; self.error = traceback.format_exc(); self.bus.event('ERROR', self.error.splitlines()[-1])
            if self.run_folder.exists(): (self.run_folder/'traceback.txt').write_text(self.error, encoding='utf-8')
        finally:
            self.metadata.update(run_state=terminal, elapsed_wall_s=time.monotonic()-start, samples=len(self.bus.all_rows()))
            from marine_sat_sim.experiments.performance import peak_resident_bytes
            self.metadata['process_peak_resident_bytes'] = peak_resident_bytes()
            if self.run_folder.exists():
                (self.run_folder/'metadata.json').write_text(json.dumps(self.metadata, indent=2, allow_nan=False), encoding='utf-8')
                try:
                    from marine_sat_sim.parametric.runs import seal_legacy_run
                    seal_legacy_run(self.run_folder, project, self.metadata, locals().get('scenario'))
                except Exception:
                    terminal = 'ERROR'; self.error = traceback.format_exc()
                    self.metadata['run_state'] = terminal
                    self.bus.event('ERROR', 'Run evidence manifest could not be sealed')
                    (self.run_folder/'metadata.json').write_text(json.dumps(self.metadata, indent=2, allow_nan=False), encoding='utf-8')
            with self.condition: self.state = terminal
            self.bus.event('INFO', f'Run {terminal}: {self.metadata["samples"]} raw samples')


def _advanced_process_worker(config_data, metadata, folder, channel, stop_event, play_event, speed_value, advanced):
    class ProcessBus(TelemetryBus):
        def __init__(self): super().__init__(); self.pending = []
        def publish(self, row):
            super().publish(row); self.pending.append(row)
            if len(self.pending) >= BUS_BATCH: self.flush()
        def flush(self):
            if self.pending: channel.put(('rows', self.pending)); self.pending = []
        def event(self, level, message): channel.put(('event', (level, message)))

    class ProcessController(AdvancedProcessController):
        def checkpoint(self, dt=0.):
            paused = False
            while not play_event.is_set() and not stop_event.is_set(): play_event.wait(.05); paused = True
            if stop_event.is_set(): raise Cancelled()
            if paused: self._deadline = time.monotonic()
            speed = speed_value.value
            if speed != getattr(self, '_previous_speed', speed): self._deadline = time.monotonic()
            self._previous_speed = speed
            if speed and dt:
                self._deadline += dt/speed
                while self._deadline > time.monotonic():
                    if stop_event.wait(min(.02, self._deadline-time.monotonic())): raise Cancelled()
                    if not play_event.is_set(): self.checkpoint(); break
    from marine_sat_sim.engineering.compiler import compile_scenario
    from marine_sat_sim.engineering.models import EngineeringConfiguration
    if not isinstance(config_data, dict) or config_data.get('configuration_type') != 'ENGINEERING_CONFIGURATION':
        raise RuntimeError('Physics process accepts EngineeringConfiguration only')
    config = EngineeringConfiguration.model_validate(config_data)
    scenario = compile_scenario(config)
    project = config.restored_project()
    controller = ProcessController(Path(folder).parent); controller.metadata = metadata; controller.run_folder = Path(folder)
    controller.bus = ProcessBus(); controller._channel = channel; controller.state = 'RUNNING'
    try:
        resolved = resolve(advanced, config.solver['dt_s'])
        apply_advanced(scenario, resolved, config.solver['dt_s'])
        merge_metadata(controller.metadata, advanced_metadata(scenario, resolved, config))
    except Exception:
        controller.error = traceback.format_exc(); controller.metadata['run_state'] = 'ERROR'
        channel.put(('done', (controller.metadata, controller.error, 'ERROR'))); return
    controller._resolved = resolved
    controller._execute_local(project, scenario=scenario); controller.bus.flush()
    channel.put(('done', (controller.metadata, controller.error, controller.state)))


# ------------------------------------------------------------------------------------------------ headless
def run_spec_advanced(spec, record, advanced_spec, base_project=None):
    """Headless ADVANCED run of a drive_design scenario spec. Same project / scenario construction as
    drive_design.experiment.run_spec (project_for_spec -> build_scenario -> apply_to_scenario(record)), then apply_advanced and
    the resolved engine. Returns (rows, project, metadata)."""
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.drive_design.experiment import project_for_spec
    from marine_sat_sim.drive_design.apply import apply_to_scenario, configure
    from marine_sat_sim.engineering.importer import import_project
    p = project_for_spec(spec, record, base_project); scenario = build_scenario(p)
    if record:
        apply_to_scenario(scenario, record)
    resolved = resolve(advanced_spec if advanced_spec is not None else AdvancedSpec(), p.dt_s)
    apply_advanced(scenario, resolved, p.dt_s)
    try:
        config = configure(import_project(p), p)
    except Exception:                       # identity is additive; an import failure is labelled, never silently guessed
        config = None
    meta = advanced_metadata(scenario, resolved, config)
    meta['configuration'] = scenario.configuration()
    rows = engine_for(resolved, p.dt_s, p.duration_s, scenario._advanced_runtime).run(scenario)
    return rows, p, meta

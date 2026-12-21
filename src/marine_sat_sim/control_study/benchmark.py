"""Fair PID versus discrete-LQR runs on the existing hydrodynamic scenario.

The PID arm leaves ``scenario.controllers`` untouched. The LQR arm borrows the
existing ``sample_and_control`` so sensor sampling, target geometry, seeds, and
the plant derivative stay on the product path. Only the voltage command changes.

Outputs go under ``outputs/research_extension/control/`` unless a test passes
another directory. This module does not write golden CSVs.
"""
from dataclasses import dataclass
import json
from pathlib import Path
from marine_sat_sim.locations import workspace_root
import numpy as np
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.service import build_scenario, run_metadata
from marine_sat_sim.control.pid import PID
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.engineering.importer import import_project
from marine_sat_sim.parametric.models import digest
from marine_sat_sim.control_study.identity import (
    DISCRETE_LQR,
    EXISTING_PID,
    controller_version,
)
from marine_sat_sim.control_study.linearize import design_lqr
from marine_sat_sim.control_study.lqr import DiscreteLQRKalman
from marine_sat_sim.control_study.metrics import SERIES_COLUMNS, metrics_from_rows, motion_matches, series_sha256
from marine_sat_sim.control_study.product_fingerprint import assert_default_fingerprint_unchanged

CONTROLLERS = (EXISTING_PID, DISCRETE_LQR)


@dataclass(frozen=True)
class SeaCase:
    """One documented synthetic sea. Only Hs and Tp change; gamma, seed, and heading stay."""
    case_id: str
    hs_m: float
    tp_s: float
    provenance: str


CASES = (
    SeaCase('calm_reference', 0.3, 5.0,
            'Documented synthetic verification sea in docs/HYDRODYNAMIC_SEAKEEPING.md: (Hs, Tp) = (0.3 m, 5 s).'),
    SeaCase('moderate', 1.0, 7.0,
            'Default project ocean and the middle documented synthetic sea: (Hs, Tp) = (1 m, 7 s).'),
    SeaCase('higher', 2.0, 9.0,
            'Upper documented synthetic verification sea: (Hs, Tp) = (2 m, 9 s). Not an invented extreme.'),
)


def repo_root() -> Path:
    """Workspace root that contains ``src`` and ``outputs``."""
    return workspace_root()


def default_output_dir() -> Path:
    return repo_root() / 'outputs' / 'research_extension' / 'control'


def case_project(sea: SeaCase, duration_s: float):
    """Copy of ``new_project`` with one documented (Hs, Tp) pair."""
    project = new_project()
    project.duration_s = duration_s
    ocean = next(component for component in project.graph.components if component.type == 'ocean')
    ocean.parameters['hs_m'] = sea.hs_m
    ocean.parameters['tp_s'] = sea.tp_s
    project.validate_project(executable=True)
    return project


def _jsonable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    if isinstance(value, dict):
        return {str(key): _jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(item) for item in value]
    return value


def scenario_inputs(scenario, duration_s: float, dt_s: float) -> dict:
    """Scientific inputs of one run, with the controller block removed."""
    configuration = scenario.configuration()
    configuration.pop('pid', None)
    wave = scenario.waves
    return {
        'kind': 'research_extension_control_scenario_inputs',
        'duration_s': duration_s,
        'dt_s': dt_s,
        'solver': 'Cummins Newmark 0.02 s offline trajectory, SimulationEngine RK4 0.002 s antenna',
        'control_sample_s': 0.01,
        'configuration': _jsonable(configuration),
        'wave_realization': {
            'omega_rad_s': wave.omega.tolist(),
            'amplitudes_m': wave.amplitudes.tolist(),
            'phases_rad': wave.phases.tolist(),
            'direction_rad': float(wave.parameters.direction_rad),
            'hs_m': float(wave.parameters.hs_m),
            'tp_s': float(wave.parameters.tp_s),
            'gamma': float(wave.parameters.gamma),
            'seed': int(wave.parameters.seed),
            'bins': int(wave.parameters.bins),
        },
        'initial_state': scenario.initial_state.tolist(),
    }


@dataclass
class ControllerRun:
    """One executed arm. Identity fields come from the objects this run built."""
    rows: list
    design: object
    scenario_input_fingerprint: str
    run_id: str
    scientific_fingerprint: str
    configuration_hash: str
    controller_id: str
    controller_version: str
    controller_parameters: dict
    environment: dict


def _sea_record(scenario) -> dict:
    """Hs, Tp, gamma, and seed from the wave object on the built scenario."""
    parameters = scenario.waves.parameters
    return {
        'hs_m': parameters.hs_m,
        'tp_s': parameters.tp_s,
        'gamma': parameters.gamma,
        'seed': parameters.seed,
        'direction_rad': parameters.direction_rad,
    }


def _environment(project, scenario, product: dict, configuration) -> dict:
    """Solver from the imported project; satellite, wind, and sea from the built scenario."""
    from marine_sat_sim import __version__
    return {
        'solver': dict(configuration.solver),
        'satellite': scenario.satellite.model_dump(mode='json'),
        'wind': scenario.wind.model_dump(mode='json'),
        'sea': _sea_record(scenario),
        'software': {
            'package_version': __version__,
            'application_version': product['application_version'],
            'physics_model_version': product['physics_model_version'],
            'python': product['python'],
            'git_commit': product['git_commit'],
        },
    }


def _pid_parameters(scenario) -> dict:
    """Parameter dumps of the PID objects on this scenario. No handwritten gains."""
    if len(scenario.controllers) != 2 or any(not isinstance(item, PID) for item in scenario.controllers):
        raise RuntimeError('PID arm does not hold the two product PID objects')
    return {
        'azimuth': scenario.controllers[0].parameters.model_dump(mode='json'),
        'elevation': scenario.controllers[1].parameters.model_dump(mode='json'),
    }


def _log_commands(scenario) -> None:
    original = scenario.observe

    def observe(t, state):
        row = original(t, state)
        row['research_az_command_V'] = float(scenario.commands[0])
        row['research_el_command_V'] = float(scenario.commands[1])
        return row

    scenario.observe = observe


class _Probe:
    def __init__(self):
        self.called = False
        self.target = 0.0
        self.measured = 0.0

    def update(self, target, measured):
        self.called = True
        self.target = float(target)
        self.measured = float(measured)
        return 0.0


def _attach_lqr(scenario, law: DiscreteLQRKalman) -> None:
    """Reuse product sampling. Restore the PID objects so their state is never stepped."""
    probes = [_Probe(), _Probe()]
    saved = scenario.controllers
    original = scenario.sample_and_control

    def sample_and_control(tick, t, state):
        for probe in probes:
            probe.called = False
        scenario.controllers = probes
        try:
            original(tick, t, state)
        finally:
            scenario.controllers = saved
        if probes[0].called and probes[1].called:
            target = np.array([probes[0].target, probes[1].target])
            measured = np.array([probes[0].measured, probes[1].measured])
            scenario.commands[:] = law.command(target, measured)

    scenario.sample_and_control = sample_and_control


def run_controller(project, controller_id: str, design=None) -> ControllerRun:
    """Fresh scenario, so sensor seeds restart. Identity is taken from this build."""
    product = run_metadata(project)
    configuration = import_project(project)
    scenario = build_scenario(project)
    if np.linalg.norm(scenario.initial_state[:12]) > 1e-12:
        raise RuntimeError('Case initial vessel state is not the origin used for the LQR trim')
    input_fingerprint = digest(scenario_inputs(scenario, project.duration_s, project.dt_s))
    version = controller_version(controller_id)
    environment = _environment(project, scenario, product, configuration)
    _log_commands(scenario)
    if controller_id == EXISTING_PID:
        parameters = _pid_parameters(scenario)
        rows = SimulationEngine(project.dt_s, project.duration_s).run(scenario)
        if _pid_parameters(scenario) != parameters:
            raise RuntimeError('PID parameters changed during the run')
        return ControllerRun(
            rows, design, input_fingerprint, product['run_id'], configuration.scientific_fingerprint,
            configuration.configuration_hash, controller_id, version, parameters, environment)
    if controller_id != DISCRETE_LQR:
        raise ValueError(f'Unknown controller {controller_id}')
    if design is None:
        design = design_lqr(scenario)
    if not np.allclose(scenario.initial_state[[14, 17]], design.x_eq[[2, 5]], rtol=0, atol=1e-12):
        raise RuntimeError('Run initial pointing does not match the LQR trim')
    parameters = design.record()
    law = DiscreteLQRKalman(design, scenario.initial_state[12:])
    _attach_lqr(scenario, law)
    rows = SimulationEngine(project.dt_s, project.duration_s).run(scenario)
    for controller in scenario.controllers:
        if controller.integral != 0.0 or controller.previous is not None:
            raise RuntimeError('LQR arm stepped the product PID')
    return ControllerRun(
        rows, design, input_fingerprint, product['run_id'], configuration.scientific_fingerprint,
        configuration.configuration_hash, controller_id, version, parameters, environment)


def _write_series(path: Path, rows: list[dict]) -> None:
    import csv
    with path.open('w', encoding='utf-8', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(SERIES_COLUMNS))
        writer.writeheader()
        for row in rows:
            writer.writerow({name: format(float(row[name]), '.17g') for name in SERIES_COLUMNS})


def _dump(path: Path, payload: dict) -> None:
    path.write_text(json.dumps(payload, indent=2, sort_keys=True, allow_nan=False), encoding='utf-8')


def run_benchmark(*, output_dir: Path | None = None, duration_s: float = 20.0,
                  cases: tuple[SeaCase, ...] = CASES,
                  controllers: tuple[str, ...] = CONTROLLERS) -> dict:
    """Run the matrix and write metadata, series, and hashes. Returns the comparison record."""
    fingerprint = assert_default_fingerprint_unchanged()
    output = Path(output_dir) if output_dir is not None else default_output_dir()
    output.mkdir(parents=True, exist_ok=True)
    design_project = case_project(CASES[1], 0.02)
    design = design_lqr(build_scenario(design_project))
    _dump(output / 'linearization.json', design.record())
    runs = []
    by_case: dict[str, dict[str, list[dict]]] = {}
    for sea in cases:
        by_case[sea.case_id] = {}
        project = case_project(sea, duration_s)
        ocean = next(component.parameters for component in project.graph.components if component.type == 'ocean')
        input_fingerprint = None
        for controller_id in controllers:
            print(f'running {sea.case_id} {controller_id}', flush=True)
            executed = run_controller(project, controller_id, design)
            rows = executed.rows
            this_fingerprint = executed.scenario_input_fingerprint
            if input_fingerprint is None:
                input_fingerprint = this_fingerprint
            elif this_fingerprint != input_fingerprint:
                raise RuntimeError('Scenario input fingerprint changed inside one sea case')
            by_case[sea.case_id][controller_id] = rows
            metrics = metrics_from_rows(rows)
            result_hash = series_sha256(rows)
            record = {
                'case_id': sea.case_id,
                'run_id': executed.run_id,
                'controller_id': executed.controller_id,
                'controller_version': executed.controller_version,
                'provenance': sea.provenance,
                'hs_m': ocean['hs_m'],
                'tp_s': ocean['tp_s'],
                'gamma': ocean['gamma'],
                'wave_seed': ocean['seed'],
                'direction_rad': ocean['direction_rad'],
                'duration_s': duration_s,
                'dt_s': float(rows[1]['time_s'] - rows[0]['time_s']),
                'scientific_fingerprint': executed.scientific_fingerprint,
                'configuration_hash': executed.configuration_hash,
                'scenario_input_fingerprint': this_fingerprint,
                'default_project_scientific_fingerprint': fingerprint,
                'environment': executed.environment,
                'controller_parameters': executed.controller_parameters,
                'result_sha256': result_hash,
                'metrics': metrics,
            }
            folder = output / 'cases' / f'{sea.case_id}__{controller_id}'
            folder.mkdir(parents=True, exist_ok=True)
            _write_series(folder / 'series.csv', rows)
            _dump(folder / 'metadata.json', record)
            runs.append({
                'case_id': sea.case_id,
                'run_id': executed.run_id,
                'controller_id': executed.controller_id,
                'controller_version': executed.controller_version,
                'scientific_fingerprint': executed.scientific_fingerprint,
                'configuration_hash': executed.configuration_hash,
                'scenario_input_fingerprint': this_fingerprint,
                'result_sha256': result_hash,
                'metrics': metrics,
                'path': str(folder.relative_to(output)),
            })
            print(f'{sea.case_id} {controller_id} rms_rad={metrics["pointing_error_rad"]["rms"]:.6g} '
                  f'max_rad={metrics["pointing_error_rad"]["max_abs"]:.6g}', flush=True)
        if EXISTING_PID in by_case[sea.case_id] and DISCRETE_LQR in by_case[sea.case_id]:
            if not motion_matches(by_case[sea.case_id][EXISTING_PID], by_case[sea.case_id][DISCRETE_LQR]):
                raise RuntimeError(f'Vessel motion or wave record diverged for {sea.case_id}')
    comparison = {
        'comparison_policy': 'metrics only; no winner score and no universal best controller',
        'duration_s': duration_s,
        'default_project_scientific_fingerprint': fingerprint,
        'controllers': list(controllers),
        'cases': [sea.case_id for sea in cases],
        'runs': runs,
        'linearization': 'linearization.json',
        'shared_lqr_design': True,
    }
    _dump(output / 'comparison.json', comparison)
    _dump(output / 'manifest.json', {
        'package': 'marine_sat_sim.control_study',
        'default_project_scientific_fingerprint': fingerprint,
        'output_dir': str(output),
        'duration_s': duration_s,
        'cases': [{'case_id': sea.case_id, 'hs_m': sea.hs_m, 'tp_s': sea.tp_s, 'provenance': sea.provenance}
                  for sea in cases],
        'controllers': [
            {'controller_id': controller_id, 'controller_version': controller_version(controller_id)}
            for controller_id in controllers
        ],
        'note': 'Research extension only. The default product path remains the existing PID.',
    })
    return comparison


def main() -> None:
    run_benchmark()


if __name__ == '__main__':
    main()

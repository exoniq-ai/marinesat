"""Opt-in control study. The default project fingerprint is a fixed hex."""
import json
import numpy as np
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.control.pid import PID
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.control_study.benchmark import CASES, case_project, run_benchmark, run_controller
from marine_sat_sim.control_study.identity import (
    DISCRETE_LQR,
    DISCRETE_LQR_VERSION,
    EXISTING_PID,
    EXISTING_PID_VERSION,
)
from marine_sat_sim.control_study.linearize import POINTING_BRYSON_RAD, design_lqr
from marine_sat_sim.control_study.metrics import metrics_from_rows, motion_matches
from marine_sat_sim.control_study.product_fingerprint import (
    DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT,
    assert_default_fingerprint_unchanged,
)
from marine_sat_sim.engineering.importer import import_project


def test_default_project_scientific_fingerprint_is_unchanged():
    assert assert_default_fingerprint_unchanged() == DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT
    assert import_project(new_project()).scientific_fingerprint == DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT


def test_existing_pid_arm_matches_the_product_engine():
    project = new_project()
    project.duration_s = 0.2
    direct = SimulationEngine(project.dt_s, project.duration_s).run(build_scenario(project))
    researched = run_controller(project, EXISTING_PID)
    assert len(direct) == len(researched.rows)
    for left, right in zip(direct, researched.rows):
        for key, value in left.items():
            other = right[key]
            if isinstance(value, (float, np.floating, int)):
                assert float(other) == float(value)
            else:
                assert other == value


def test_lqr_uses_bryson_weights_and_stays_on_the_linear_model():
    scenario = build_scenario(case_project(CASES[1], 0.02))
    design = design_lqr(scenario)
    current = scenario.limit_parameters.current_limit_A
    speed = scenario.limit_parameters.speed_limit_rad_s
    voltage = scenario.axes[0].motor.parameters.voltage_limit_V
    ratio = scenario.plant.ratios[0]
    assert design.Q[0, 0] == 1.0 / current**2
    assert design.Q[1, 1] == 1.0 / speed**2
    assert design.Q[2, 2] == 1.0 / (ratio * POINTING_BRYSON_RAD)**2
    assert design.R_control[0, 0] == 1.0 / voltage**2
    assert design.closed_loop_spectral_radius < 1.0
    assert design.observer_spectral_radius < 1.0
    assert design.equilibrium_residual_norm < 1e-9
    assert np.any(np.real(design.open_loop_eigenvalues) > 0.0)
    assert design.command_lower == -24.0 and design.command_upper == 24.0
    again = design_lqr(build_scenario(case_project(CASES[1], 0.02)))
    assert np.allclose(design.K, again.K)


def test_lqr_arm_does_not_step_the_product_pid_and_shares_vessel_motion():
    project = case_project(CASES[1], 0.2)
    design = design_lqr(build_scenario(case_project(CASES[1], 0.02)))
    pid_run = run_controller(project, EXISTING_PID)
    lqr_run = run_controller(project, DISCRETE_LQR, design)
    pid_rows, lqr_rows = pid_run.rows, lqr_run.rows
    assert pid_run.scenario_input_fingerprint == lqr_run.scenario_input_fingerprint
    assert pid_run.controller_version == EXISTING_PID_VERSION
    assert lqr_run.controller_version == DISCRETE_LQR_VERSION
    assert pid_run.controller_parameters['azimuth'] == build_scenario(project).controllers[0].parameters.model_dump(mode='json')
    assert pid_run.controller_parameters['elevation'] == build_scenario(project).controllers[1].parameters.model_dump(mode='json')
    assert all(isinstance(controller, PID) for controller in build_scenario(project).controllers)
    assert motion_matches(pid_rows, lqr_rows)
    metrics = metrics_from_rows(lqr_rows)
    assert metrics['comparison_policy'].startswith('metrics only')
    assert 'winner' not in metrics
    commands = np.array(
        [row['research_az_command_V'] for row in lqr_rows] + [row['research_el_command_V'] for row in lqr_rows])
    assert np.all(np.abs(commands) <= 24.0 + 1e-12)
    assert np.all(np.isfinite(commands))


def test_short_matrix_writes_hashes_and_no_winner(tmp_path):
    comparison = run_benchmark(output_dir=tmp_path, duration_s=0.02, cases=(CASES[0],), controllers=(EXISTING_PID, DISCRETE_LQR))
    assert comparison['comparison_policy'].startswith('metrics only')
    assert 'winner' not in comparison
    assert (tmp_path / 'linearization.json').is_file()
    assert (tmp_path / 'comparison.json').is_file()
    fingerprints = {run['scenario_input_fingerprint'] for run in comparison['runs']}
    assert len(fingerprints) == 1
    assert comparison['runs'][0]['result_sha256'] != comparison['runs'][1]['result_sha256']
    assert comparison['default_project_scientific_fingerprint'] == DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT
    expected = import_project(case_project(CASES[0], 0.02))
    for run in comparison['runs']:
        assert run['run_id'].startswith('RUN-')
        assert run['scientific_fingerprint'] == expected.scientific_fingerprint
        assert run['configuration_hash'] == expected.configuration_hash
        assert run['scientific_fingerprint'] != run['scenario_input_fingerprint']
        assert run['configuration_hash'] != run['scientific_fingerprint']
        assert run['scientific_fingerprint'] != DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT
        metadata = json.loads((tmp_path / 'cases' / f'{run["case_id"]}__{run["controller_id"]}' / 'metadata.json').read_text(encoding='utf-8'))
        for key in ('run_id', 'configuration_hash', 'controller_version', 'scientific_fingerprint', 'environment'):
            assert key in metadata
        assert set(metadata['environment']) == {'solver', 'satellite', 'wind', 'sea', 'software'}
        assert metadata['controller_version'] == run['controller_version']
    pid_meta = json.loads((tmp_path / 'cases' / 'calm_reference__existing_pid' / 'metadata.json').read_text(encoding='utf-8'))
    live = build_scenario(case_project(CASES[0], 0.02))
    assert pid_meta['controller_parameters']['azimuth'] == live.controllers[0].parameters.model_dump(mode='json')
    assert pid_meta['controller_parameters']['elevation'] == live.controllers[1].parameters.model_dump(mode='json')
    assert pid_meta['controller_version'] == EXISTING_PID_VERSION


STORED_RESULT_HASHES = {
    ('calm_reference', 'existing_pid'): '3b2f7cf7fd2c3168608c79adbe1ede6d68a3c68b3f51b8b07c020a9a4ea0c132',
    ('calm_reference', 'discrete_lqr_kalman'): 'd94166089209a950fde1f0159b08f147c667beee961972b42e88b441e4e74a07',
    ('moderate', 'existing_pid'): '4997c3280e90bdf3b39784ebfb98771cb7fce22318aa81268b23c250ed0c2d45',
    ('moderate', 'discrete_lqr_kalman'): '14c775dbc28d161dc726e88adfa6a0ab163f9b6a0f927a6b8303ecec9c01fb43',
    ('higher', 'existing_pid'): '4bddc6d623ce03de0eb87fde9a9b71f9f4285a3a200111917e1764466c0a29de',
    ('higher', 'discrete_lqr_kalman'): 'dba567555fa4416128b9e46f76f5630f09273506d621cce1c60c197532f8de7d',
}


def test_stored_pid_parameters_match_the_product_pid_and_hashes_stay():
    """The 20 s study record, not a second integration."""
    from marine_sat_sim.control_study.benchmark import default_output_dir
    root = default_output_dir()
    live = build_scenario(case_project(CASES[1], 0.02))
    azimuth = live.controllers[0].parameters
    elevation = live.controllers[1].parameters
    assert (azimuth.kp, azimuth.ki, azimuth.kd, azimuth.lower, azimuth.upper, azimuth.sample_time_s) == (60, 12, 12, -24, 24, 0.01)
    assert (elevation.kp, elevation.ki, elevation.kd) == (60, 12, 12)
    assert assert_default_fingerprint_unchanged() == DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT
    for sea in CASES:
        expected = import_project(case_project(sea, 20.0))
        fingerprints = set()
        for controller_id, version in ((EXISTING_PID, EXISTING_PID_VERSION), (DISCRETE_LQR, DISCRETE_LQR_VERSION)):
            record = json.loads((root / 'cases' / f'{sea.case_id}__{controller_id}' / 'metadata.json').read_text(encoding='utf-8'))
            assert record['result_sha256'] == STORED_RESULT_HASHES[(sea.case_id, controller_id)]
            assert record['scientific_fingerprint'] == expected.scientific_fingerprint
            assert record['configuration_hash'] == expected.configuration_hash
            assert record['controller_version'] == version
            assert record['run_id'] == 'BLOCKED'
            software = record['environment']['software']
            assert software['application_version'] == 'BLOCKED'
            assert software['physics_model_version'] == 'BLOCKED'
            assert software['python'] == 'BLOCKED'
            assert software['git_commit'] == 'BLOCKED'
            assert software['package_version'] == '0.1.0.dev0'
            assert record['environment']['sea']['hs_m'] == sea.hs_m
            assert record['environment']['sea']['tp_s'] == sea.tp_s
            fingerprints.add(record['scientific_fingerprint'])
            if controller_id == EXISTING_PID:
                assert record['controller_parameters']['azimuth'] == azimuth.model_dump(mode='json')
                assert record['controller_parameters']['elevation'] == elevation.model_dump(mode='json')
        assert len(fingerprints) == 1

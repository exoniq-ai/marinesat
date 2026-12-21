"""Write a portable CSV/JSON package from an existing MarineSat results folder.

Does not call the solver. Does not import the GUI. MATLAB is not required to
export the package and is not a dependency of MarineSat Run.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import shutil
from pathlib import Path
from marine_sat_sim.locations import workspace_root

from marine_sat_sim.research_extension.discrete_pid import PIDGains, replay_held_commands
from marine_sat_sim.research_extension.linear_axis import closed_loop_step, reflected_plant

SCHEMA = 'marinesat.matlab_bridge.v1'
DEFAULT_RUN = Path('outputs/research_v1_final/operator_acceptance/runs/RUN-20261002-114519-17c688ee')
CONTROL_STRIDE = 5
STEP_REFERENCE_RAD = 0.05
STEP_DURATION_S = 0.5
PLANT_DT_S = 0.002
TOLERANCES = {
    'pointing_metric_abs_deg': 1e-9,
    'recorded_command_abs_V': 1e-9,
    'linear_step_load_angle_abs_rad': 1e-8,
    'linear_step_voltage_abs_V': 1e-8,
}


def repo_root() -> Path:
    return workspace_root()


def pointing_statistics(error_deg: list[float]) -> dict:
    """Unweighted sample RMS, max absolute value, and arithmetic mean."""
    if not error_deg:
        raise ValueError('Pointing-error column is empty')
    if any(value != value or abs(value) == float('inf') for value in error_deg):
        raise ValueError('Pointing error contains a non-finite value')
    count = len(error_deg)
    mean = sum(error_deg) / count
    rms = (sum(value * value for value in error_deg) / count) ** 0.5
    maximum = max(abs(value) for value in error_deg)
    return {
        'samples': count,
        'rms_pointing_error_deg': rms,
        'max_abs_pointing_error_deg': maximum,
        'mean_pointing_error_deg': mean,
        'weighting': 'unweighted sample statistics of pointing_error_deg; not time-weighted',
    }


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def _gains_from_configuration(pid: dict) -> PIDGains:
    if pid.get('angular') not in (False, 0):
        raise ValueError('This package transcribes the non-angular PID branch only')
    return PIDGains(
        kp=float(pid['kp']),
        ki=float(pid['ki']),
        kd=float(pid['kd']),
        sample_time_s=float(pid['sample_time_s']),
        derivative_filter_s=float(pid['derivative_filter_s']),
        lower_v=float(pid['lower']),
        upper_v=float(pid['upper']),
    )


def _control_rows(rows: list[dict]) -> list[dict]:
    selected = [row for index, row in enumerate(rows) if index % CONTROL_STRIDE == 0]
    if len(selected) < 2:
        raise ValueError('Not enough control samples')
    return selected


def _float_column(rows: list[dict], key: str) -> list[float]:
    return [float(row[key]) for row in rows]


def _library_replay_matches(samples: list[dict], gains: PIDGains, transcribed: dict[str, list[float]]) -> bool:
    """Confirm the transcription against the scientific PID class without editing it."""
    from marine_sat_sim.control.pid import PID, PIDParameters

    parameters = PIDParameters(
        kp=gains.kp,
        ki=gains.ki,
        kd=gains.kd,
        sample_time_s=gains.sample_time_s,
        lower=gains.lower_v,
        upper=gains.upper_v,
        derivative_filter_s=gains.derivative_filter_s,
        angular=False,
    )
    for axis, target_key, measured_key in (
        ('az', 'command_target_azimuth_rad', 'encoder_az_measurement'),
        ('el', 'command_target_elevation_rad', 'encoder_el_measurement'),
    ):
        controller = PID(parameters)
        for index, row in enumerate(samples):
            command = controller.update(float(row[target_key]), float(row[measured_key]))
            if command != transcribed[axis][index]:
                return False
    return True


def frame_notes() -> dict:
    """Frames as used by the stored hydrodynamic demo. Not a new convention."""
    return {
        'angles': 'Radians except columns whose names end in _deg. pointing_error_deg is the degree equivalent of pointing_error_rad.',
        'pointing_error': (
            'Unsigned angular separation, radians and degrees, between the actual boresight and the '
            'required line of sight after both are expressed in NED. Statistics below do not recompute '
            'that angle; they reduce the stored pointing_error_deg column.'
        ),
        'vessel_position_m': (
            'vessel_surge_m, vessel_sway_m, vessel_heave_m are state components 0:3. '
            'HydroMotion interprets those linear coordinates as NED metres (north, east, down) at heading zero. '
            'They are not body-frame positions. Positive vessel_heave_m is NED down.'
        ),
        'vessel_orientation_rad': (
            'vessel_roll_rad, vessel_pitch_rad, vessel_yaw_rad are intrinsic ZYX Euler angles in radians. '
            'The body-to-NED matrix used with them is Rz(yaw) Ry(pitch) Rx(roll).'
        ),
        'vessel_velocity': (
            'vessel_u_m_s, vessel_v_m_s, vessel_w_m_s are body-frame linear velocity in m/s. '
            'vessel_p_rad_s, vessel_q_rad_s, vessel_r_rad_s are body-frame angular velocity in rad/s.'
        ),
        'ship_euler_rad': (
            'ship_roll_rad, ship_pitch_rad, ship_yaw_rad are the same state Euler angles as the vessel_* orientation columns.'
        ),
        'antenna_joints_rad': (
            'antenna_azimuth_rad and antenna_elevation_rad are load-side joint angles in the pedestal frame, radians. '
            'Motor position columns are motor-shaft radians, gear ratio times the load angle.'
        ),
        'controller': (
            'command_target_*_rad and encoder_*_measurement are radians. '
            'controller_*_error_rad stored in the CSV is command target minus encoder measurement, not wrapped. '
            'controller_*_command_V is the held PID voltage in volts.'
        ),
        'hydrodynamic_coefficient_frame': (
            'The hydrodynamic dataset coordinate_frame is forward_starboard_down. '
            'That label belongs to the synthetic oscillator coefficients, which the run metadata describes as '
            'not hull data. It is not a claim that the visual mesh is a rigid-body ship.'
        ),
    }


def simscape_block() -> dict:
    return {
        'status': 'SIMSCAPE BLOCKED BY DATA',
        'model_built': False,
        'verified_ship_mass_inertia': False,
        'reason': (
            'The stored run marks rigid_body_parameter_source as synthetic. '
            'Its hydrodynamic metadata names the vessel NONE: six mathematical oscillators, '
            'with fixture mass diag(1, 1, 1, 20, 20, 20) and an explicit note of no hull interpretation. '
            'Antenna rigid-body entries in the same configuration are source synthetic, and component housing mass is not a verified ship mass. '
            'geometry_match_status is NOT_MATCHED. '
            'No mass or inertia was invented and no Simscape Multibody model was built. '
            'A driven replay of stored motion would not be independent hydrodynamic validation.'
        ),
    }


def export_package(run_dir: Path, out_dir: Path) -> Path:
    """Copy results.csv and write package metadata. Leaves the source run unchanged."""
    run_dir = run_dir.resolve()
    csv_path = run_dir / 'results.csv'
    metadata_path = run_dir / 'metadata.json'
    if not csv_path.is_file() or not metadata_path.is_file():
        raise FileNotFoundError(f'Stored run is missing results.csv or metadata.json: {run_dir}')
    metadata = json.loads(metadata_path.read_text(encoding='utf-8'))
    if metadata.get('run_state') != 'COMPLETED':
        raise ValueError(f'Stored run state is {metadata.get("run_state")!r}, not COMPLETED')
    with csv_path.open(encoding='utf-8', newline='') as stream:
        rows = list(csv.DictReader(stream))
    if not rows or 'pointing_error_deg' not in rows[0]:
        raise ValueError('Stored CSV has no pointing_error_deg column')
    configuration = metadata['configuration']
    pid_rows = configuration['pid']
    if pid_rows[0] != pid_rows[1]:
        raise ValueError('AZ and EL PID parameter records differ; the reference expects one documented law')
    gains = _gains_from_configuration(pid_rows[0])
    if not (gains.sample_time_s == 0.01 and float(metadata['dt_s']) == PLANT_DT_S):
        raise ValueError('Control stride of 5 rows assumes dt 0.002 s and PID sample time 0.01 s')
    samples = _control_rows(rows)
    transcribed = {}
    stored_commands = {}
    for axis, target_key, measured_key, command_key in (
        ('az', 'command_target_azimuth_rad', 'encoder_az_measurement', 'controller_az_command_V'),
        ('el', 'command_target_elevation_rad', 'encoder_el_measurement', 'controller_el_command_V'),
    ):
        transcribed[axis] = replay_held_commands(
            _float_column(samples, target_key),
            _float_column(samples, measured_key),
            gains,
        )
        stored_commands[axis] = _float_column(samples, command_key)
    if not _library_replay_matches(samples, gains, transcribed):
        raise RuntimeError('PID transcription does not match marine_sat_sim.control.pid on this CSV')
    pointing = pointing_statistics(_float_column(rows, 'pointing_error_deg'))
    pointing['duration_s'] = float(rows[-1]['time_s']) - float(rows[0]['time_s'])
    axes_out = []
    step = {}
    for label, axis in zip(('az', 'el'), configuration['axes'], strict=True):
        plant = reflected_plant(axis['motor'], axis['load'], axis['gearbox'])
        response = closed_loop_step(
            plant,
            gains,
            reference_rad=STEP_REFERENCE_RAD,
            duration_s=STEP_DURATION_S,
            plant_dt_s=PLANT_DT_S,
        )
        axes_out.append({
            'axis': label,
            'source': 'stored run configuration; provenance synthetic',
            'motor': axis['motor'],
            'load': axis['load'],
            'gearbox': axis['gearbox'],
            'linear_reference': {
                'inertia_motor_side_kg_m2': plant['inertia_motor_side_kg_m2'],
                'viscous_damping_motor_side_Nm_s': plant['viscous_damping_motor_side_Nm_s'],
                'continuous_A': plant['A'].tolist(),
                'continuous_B': plant['B'].reshape(-1).tolist(),
                'continuous_A_row_major': plant['A'].reshape(-1, order='C').tolist(),
                'continuous_B_column': plant['B'].reshape(-1, order='C').tolist(),
                'state': '[current_A, motor_speed_rad_s, motor_angle_rad]',
                'input': 'armature voltage V, held between PID updates',
                'load_angle': 'motor_angle_rad / gear_ratio',
                'omitted': plant['omitted'],
            },
        })
        step[label] = response
    out_dir.mkdir(parents=True, exist_ok=True)
    copied = out_dir / 'results.csv'
    if copied.resolve() != csv_path.resolve():
        shutil.copyfile(csv_path, copied)
    source_hash = _sha256(csv_path)
    if _sha256(copied) != source_hash:
        raise RuntimeError('Copied results.csv does not match the stored file')
    recorded_max_abs = {
        axis: max(abs(a - b) for a, b in zip(transcribed[axis], stored_commands[axis], strict=True))
        for axis in ('az', 'el')
    }
    package = {
        'schema': SCHEMA,
        'purpose': (
            'Offline numerical package for an independent MATLAB reduction of a stored MarineSat CSV. '
            'Not a solver rerun and not experimental validation.'
        ),
        'solver_rerun': False,
        'matlab_required_for_marinesat_run': False,
        'source_run_id': metadata.get('run_id'),
        'source_run_directory': str(run_dir),
        'source_results_sha256': source_hash,
        'run_state': metadata.get('run_state'),
        'timestamp_utc': metadata.get('timestamp_utc'),
        'scientific_fingerprint': metadata.get('scientific_fingerprint'),
        'configuration_hash': metadata.get('configuration_hash'),
        'geometry_match_status': metadata.get('geometry_match_status'),
        'solver': metadata.get('solver'),
        'dt_s': metadata.get('dt_s'),
        'duration_s': metadata.get('duration_s'),
        'samples': len(rows),
        'control_sample_stride_rows': CONTROL_STRIDE,
        'control_sample_time_s': gains.sample_time_s,
        'physical_validation': metadata.get('physical_validation'),
        'configuration_status': configuration.get('status'),
        'motion_adapter': configuration.get('motion_adapter'),
        'hydrodynamic_vessel_label': configuration.get('hydrodynamics', {}).get('metadata', {}).get('vessel'),
        'rigid_body_parameter_source': configuration.get('rigid_body_parameter_source'),
        'column_units': metadata.get('column_units'),
        'frames': frame_notes(),
        'pid': {
            'kp_V_per_rad': gains.kp,
            'ki_V_per_rad_s': gains.ki,
            'kd_V_s_per_rad': gains.kd,
            'sample_time_s': gains.sample_time_s,
            'derivative_filter_s': gains.derivative_filter_s,
            'lower_V': gains.lower_v,
            'upper_V': gains.upper_v,
            'angular_wrap': False,
            'law': 'derivative on measurement, conditional integration, output clip',
        },
        'axes': axes_out,
        'simscape': simscape_block(),
        'tolerances': TOLERANCES,
        'python_pointing': pointing,
        'python_recorded_command_max_abs_error_V': recorded_max_abs,
        'python_recorded_commands': {
            'time_s': _float_column(samples, 'time_s'),
            'az_voltage_V': transcribed['az'],
            'el_voltage_V': transcribed['el'],
        },
        'python_linear_step': {
            'reference_rad': STEP_REFERENCE_RAD,
            'duration_s': STEP_DURATION_S,
            'plant_dt_s': PLANT_DT_S,
            'note': (
                'Step of the linear reference only. Not a replay of the stored vessel run '
                'and not a comparison against sea trial or tank data.'
            ),
            'az': step['az'],
            'el': step['el'],
        },
    }
    (out_dir / 'package.json').write_text(json.dumps(package, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    return out_dir


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description='Export a stored MarineSat run for offline MATLAB cross-check')
    parser.add_argument('--run', type=Path, default=None)
    parser.add_argument('--out', type=Path, default=None)
    args = parser.parse_args(argv)
    root = repo_root()
    run_dir = args.run if args.run is not None else root / DEFAULT_RUN
    if not run_dir.is_absolute():
        run_dir = root / run_dir
    out_dir = args.out if args.out is not None else root / 'outputs' / 'research_extension' / 'matlab_bridge' / run_dir.name
    if not out_dir.is_absolute():
        out_dir = root / out_dir
    path = export_package(run_dir, out_dir)
    print(path)


if __name__ == '__main__':
    main()

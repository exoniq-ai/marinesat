"""Renderer-neutral frames derived from scientific rows. No second integration."""
import math

SCHEMA = 'marinesat.frame'
SCHEMA_VERSION = 2


def _optional_float(row: dict, key: str):
    if key not in row:
        return None
    value = float(row[key])
    if not math.isfinite(value):
        raise ValueError(f'Non-finite {key}')
    return value


def _require(row: dict, key: str) -> float:
    if key not in row:
        raise ValueError(f'Scientific row is missing {key}')
    value = float(row[key])
    if not math.isfinite(value):
        raise ValueError(f'Non-finite {key}')
    return value


def _first_present(row: dict, keys: tuple[str, ...]):
    for key in keys:
        if key in row:
            return _require(row, key)
    return None


def _vector(row: dict, keys: tuple[str, str, str]):
    if not all(key in row for key in keys):
        return None
    return [_require(row, key) for key in keys]


def frame_from_row(row: dict, sequence: int, scientific_fingerprint: str, configuration_hash: str) -> dict:
    """One frame. Body velocity stays body velocity."""
    if sequence < 0:
        raise ValueError('Frame sequence cannot be negative')
    los = _vector(row, ('satellite_los_north', 'satellite_los_east', 'satellite_los_down'))
    boresight = _vector(row, ('boresight_north', 'boresight_east', 'boresight_down'))
    visible = row.get('satellite_visible')
    if isinstance(visible, str):
        visible = visible == 'True'
    frame = {
        'schema': SCHEMA,
        'schema_version': SCHEMA_VERSION,
        'sequence': int(sequence),
        'simulation_time_s': _require(row, 'time_s'),
        'scientific_fingerprint': scientific_fingerprint,
        'configuration_hash': configuration_hash,
        'vessel': {
            'model_id': row.get('vessel_model_id', 'prescribed_linear_six_dof'),
            'hydro_model_id': row.get('hydro_model_id', 'analytic_exponential_oscillators'),
            'pose': {
                'position_ned_m': [_require(row, 'vessel_surge_m'), _require(row, 'vessel_sway_m'), _require(row, 'vessel_heave_m')],
                'orientation_rad': [_require(row, 'vessel_roll_rad'), _require(row, 'vessel_pitch_rad'), _require(row, 'vessel_yaw_rad')],
            },
            'motion': {
                'linear_velocity_body_m_s': [_require(row, 'vessel_u_m_s'), _require(row, 'vessel_v_m_s'), _require(row, 'vessel_w_m_s')],
                'angular_velocity_body_rad_s': [_require(row, 'vessel_p_rad_s'), _require(row, 'vessel_q_rad_s'), _require(row, 'vessel_r_rad_s')],
            },
        },
        'antenna': {
            'pedestal_position_body_m': None,
            'azimuth_rad': _require(row, 'antenna_azimuth_rad'),
            'elevation_rad': _require(row, 'antenna_elevation_rad'),
            'azimuth_rate_rad_s': _optional_float(row, 'az_motor_speed_rad_s'),
            'elevation_rate_rad_s': _optional_float(row, 'el_motor_speed_rad_s'),
            'drives': 'actual_plant',
        },
        'actuators': {
            'az': {
                'current_A': _optional_float(row, 'az_motor_current_A'),
                'speed_rad_s': _optional_float(row, 'az_motor_speed_rad_s'),
                'voltage_command_V': _first_present(row, ('controller_az_command_V', 'az_motor_voltage_V')),
            },
            'el': {
                'current_A': _optional_float(row, 'el_motor_current_A'),
                'speed_rad_s': _optional_float(row, 'el_motor_speed_rad_s'),
                'voltage_command_V': _first_present(row, ('controller_el_command_V', 'el_motor_voltage_V')),
            },
        },
        'sensors': {
            'imu_roll_rad': _optional_float(row, 'imu_roll_measurement'),
            'imu_pitch_rad': _optional_float(row, 'imu_pitch_measurement'),
            'imu_sample_time_s': _optional_float(row, 'sensor_sample_time_s'),
            'encoder_az_rad': _optional_float(row, 'encoder_az_measurement'),
            'encoder_el_rad': _optional_float(row, 'encoder_el_measurement'),
            'current_az_A': _optional_float(row, 'az_current_measurement_A'),
            'current_el_A': _optional_float(row, 'el_current_measurement_A'),
        },
        'controller': {
            'target_az_rad': _optional_float(row, 'command_target_azimuth_rad'),
            'target_el_rad': _optional_float(row, 'command_target_elevation_rad'),
        },
        'tracking': {
            'required_los_ned': los,
            'required_los_frame': 'NED' if los is not None else 'NOT_PRESENT_IN_SCIENTIFIC_ROW',
            'actual_boresight_ned': boresight,
            'actual_boresight_frame': 'NED' if boresight is not None else 'NOT_PRESENT_IN_SCIENTIFIC_ROW',
            'pointing_error_rad': _require(row, 'pointing_error_rad'),
            'satellite_visible': None if visible is None else bool(visible),
        },
        'satellite': {
            'id': row.get('satellite_id', 'ROW_DOES_NOT_NAME_SATELLITE'),
            'frame': 'ECEF_NOMINAL_GEO' if los is not None or 'target_azimuth_rad' in row else 'NONE',
            'position_m': None,
        },
        'environment': {
            'hs_m': _optional_float(row, 'ocean_hs_m'),
            'tp_s': _optional_float(row, 'ocean_tp_s'),
            'wave_direction_rad': _optional_float(row, 'ocean_heading_rad'),
            'wind_speed_m_s': _optional_float(row, 'wind_speed_mps'),
        },
        'rf': {
            'status': 'NOT_MODELED',
            'free_space_loss_db': None,
        },
    }
    return frame


def frames_from_rows(rows: list[dict], scientific_fingerprint: str, configuration_hash: str) -> list[dict]:
    """Replay derivation. Callers must not integrate to produce these frames."""
    frames = [frame_from_row(row, index, scientific_fingerprint, configuration_hash) for index, row in enumerate(rows)]
    if [frame['sequence'] for frame in frames] != list(range(len(frames))):
        raise ValueError('Frame sequence is not monotonic')
    return frames


def accept_live_frame(previous_sequence: int | None, frame: dict) -> bool:
    """Drop late or repeated frames. Does not integrate."""
    if frame.get('schema') != SCHEMA or frame.get('schema_version') != SCHEMA_VERSION:
        return False
    sequence = frame.get('sequence')
    if not isinstance(sequence, int) or sequence < 0:
        return False
    if previous_sequence is not None and sequence <= previous_sequence:
        return False
    return True

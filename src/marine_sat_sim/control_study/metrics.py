"""Pointing, current, and saturation summaries. No combined score."""
import hashlib
import numpy as np

SERIES_COLUMNS = (
    'time_s',
    'pointing_error_rad',
    'az_motor_current_A',
    'el_motor_current_A',
    'az_motor_voltage_V',
    'el_motor_voltage_V',
    'research_az_command_V',
    'research_el_command_V',
    'az_voltage_saturated',
    'el_voltage_saturated',
    'az_current_limit_active',
    'el_current_limit_active',
    'az_speed_limit_active',
    'el_speed_limit_active',
    'az_limit_hit',
    'el_limit_hit',
    'satellite_visible',
    'ship_roll_rad',
    'ship_pitch_rad',
    'ship_yaw_rad',
    'wave_elevation_m',
)

MOTION_COLUMNS = ('ship_roll_rad', 'ship_pitch_rad', 'ship_yaw_rad', 'wave_elevation_m')


def column(rows: list[dict], name: str) -> np.ndarray:
    """One series as float64. Booleans become 0/1."""
    return np.asarray([float(row[name]) for row in rows], dtype=np.float64)


def series_matrix(rows: list[dict]) -> np.ndarray:
    """Documented column order, little-endian float64, including time."""
    return np.column_stack([column(rows, name) for name in SERIES_COLUMNS])


def series_sha256(rows: list[dict]) -> str:
    """Hash the metric series actually stored, not a score derived from it."""
    payload = np.ascontiguousarray(series_matrix(rows), dtype='<f8')
    return hashlib.sha256(payload.tobytes()).hexdigest()


def _stats(values: np.ndarray) -> dict[str, float]:
    return {
        'rms': float(np.sqrt(np.mean(values**2))),
        'max_abs': float(np.max(np.abs(values))),
        'mean_abs': float(np.mean(np.abs(values))),
    }


def _occurrence(flags: np.ndarray) -> dict[str, float | int]:
    count = int(np.sum(flags > 0.5))
    return {'count': count, 'fraction': float(count / len(flags))}


def metrics_from_rows(rows: list[dict]) -> dict:
    """RMS, max-abs, and mean-abs pointing; motor current; saturation counts."""
    if len(rows) < 2:
        raise ValueError('Metric record needs at least two samples')
    pointing = column(rows, 'pointing_error_rad')
    if not np.all(np.isfinite(pointing)):
        raise ValueError('Nonfinite pointing error')
    command = np.maximum(
        np.abs(column(rows, 'research_az_command_V')),
        np.abs(column(rows, 'research_el_command_V')),
    )
    either_voltage = np.maximum(
        column(rows, 'az_voltage_saturated'), column(rows, 'el_voltage_saturated'))
    either_current = np.maximum(
        column(rows, 'az_current_limit_active'), column(rows, 'el_current_limit_active'))
    either_speed = np.maximum(
        column(rows, 'az_speed_limit_active'), column(rows, 'el_speed_limit_active'))
    return {
        'samples': len(rows),
        'duration_s': float(rows[-1]['time_s']),
        'pointing_error_rad': _stats(pointing),
        'pointing_error_deg': _stats(np.rad2deg(pointing)),
        'az_motor_current_A': _stats(column(rows, 'az_motor_current_A')),
        'el_motor_current_A': _stats(column(rows, 'el_motor_current_A')),
        'controller_command_at_rail': _occurrence(command >= 24.0 - 1e-9),
        'plant_voltage_saturated': _occurrence(either_voltage),
        'az_voltage_saturated': _occurrence(column(rows, 'az_voltage_saturated')),
        'el_voltage_saturated': _occurrence(column(rows, 'el_voltage_saturated')),
        'current_limit_active': _occurrence(either_current),
        'speed_limit_active': _occurrence(either_speed),
        'az_limit_hit': _occurrence(column(rows, 'az_limit_hit')),
        'el_limit_hit': _occurrence(column(rows, 'el_limit_hit')),
        'satellite_visible': _occurrence(column(rows, 'satellite_visible')),
        'comparison_policy': 'metrics only; no winner score and no universal best controller',
    }


def motion_matches(left: list[dict], right: list[dict]) -> bool:
    """One-way hydro motion and the wave record must be identical across controllers."""
    if len(left) != len(right):
        return False
    return all(np.array_equal(column(left, name), column(right, name)) for name in MOTION_COLUMNS)

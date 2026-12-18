"""Compare MATLAB cross-check JSON with the Python package. No solver call."""
from __future__ import annotations

import argparse
import json
from pathlib import Path


def _max_abs(left: list[float], right: list[float]) -> float:
    if len(left) != len(right) or not left:
        raise ValueError('Series lengths differ or are empty')
    return max(abs(float(a) - float(b)) for a, b in zip(left, right, strict=True))


def compare(package_dir: Path) -> dict:
    package_dir = package_dir.resolve()
    package = json.loads((package_dir / 'package.json').read_text(encoding='utf-8'))
    matlab = json.loads((package_dir / 'matlab_results.json').read_text(encoding='utf-8'))
    tolerances = package['tolerances']
    pointing_keys = (
        'rms_pointing_error_deg',
        'max_abs_pointing_error_deg',
        'mean_pointing_error_deg',
    )
    pointing_delta = {
        key: float(matlab['pointing'][key]) - float(package['python_pointing'][key])
        for key in pointing_keys
    }
    recorded = {}
    for axis, matlab_key, python_key in (
        ('az', 'az_voltage_V', 'az_voltage_V'),
        ('el', 'el_voltage_V', 'el_voltage_V'),
    ):
        recorded[axis] = {
            'matlab_minus_python_max_abs_V': _max_abs(matlab['recorded_commands'][matlab_key], package['python_recorded_commands'][python_key]),
            'matlab_minus_stored_max_abs_V': float(matlab['recorded_command_max_abs_error_V'][axis]),
            'python_minus_stored_max_abs_V': float(package['python_recorded_command_max_abs_error_V'][axis]),
        }
    step = {}
    for axis in ('az', 'el'):
        step[axis] = {
            'load_angle_max_abs_rad': _max_abs(
                matlab['linear_step'][axis]['load_angle_rad'],
                package['python_linear_step'][axis]['load_angle_rad'],
            ),
            'voltage_max_abs_V': _max_abs(
                matlab['linear_step'][axis]['voltage_V'],
                package['python_linear_step'][axis]['voltage_V'],
            ),
        }
    simulink = matlab.get('simulink') or {}
    simulink_delta = None
    if simulink.get('status') == 'completed':
        simulink_delta = {}
        for axis in ('az', 'el'):
            simulink_delta[axis] = {
                'load_angle_max_abs_rad': _max_abs(
                    simulink[axis]['load_angle_rad'],
                    matlab['linear_step'][axis]['load_angle_rad'],
                ),
                'voltage_max_abs_V': _max_abs(
                    simulink[axis]['voltage_V'],
                    matlab['linear_step'][axis]['voltage_V'],
                ),
            }
    pointing_pass = all(abs(value) <= tolerances['pointing_metric_abs_deg'] for value in pointing_delta.values())
    recorded_pass = all(
        item['matlab_minus_python_max_abs_V'] <= tolerances['recorded_command_abs_V']
        and item['matlab_minus_stored_max_abs_V'] <= tolerances['recorded_command_abs_V']
        for item in recorded.values()
    )
    step_pass = all(
        item['load_angle_max_abs_rad'] <= tolerances['linear_step_load_angle_abs_rad']
        and item['voltage_max_abs_V'] <= tolerances['linear_step_voltage_abs_V']
        for item in step.values()
    )
    result = {
        'schema': 'marinesat.matlab_crosscheck_deltas.v1',
        'claim': 'Numerical cross-check of one stored CSV and a documented linear reference. Not experimental validation.',
        'source_run_id': package.get('source_run_id'),
        'source_results_sha256': package.get('source_results_sha256'),
        'tolerances': tolerances,
        'pointing_matlab_minus_python_deg': pointing_delta,
        'pointing_pass': pointing_pass,
        'recorded_commands': recorded,
        'recorded_command_pass': recorded_pass,
        'linear_step_matlab_minus_python': step,
        'linear_step_pass': step_pass,
        'simulink_minus_matlab_script': simulink_delta,
        'simulink_status': simulink.get('status', 'not_reported'),
        'simscape_status': package.get('simscape', {}).get('status'),
        'c2d_vs_expm_max_abs': matlab.get('c2d_vs_expm_max_abs'),
    }
    (package_dir / 'crosscheck_deltas.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    return result


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description='Compare Python and MATLAB offline cross-check results')
    parser.add_argument('--package', type=Path, required=True)
    args = parser.parse_args(argv)
    result = compare(args.package)
    print(json.dumps({
        'pointing_pass': result['pointing_pass'],
        'recorded_command_pass': result['recorded_command_pass'],
        'linear_step_pass': result['linear_step_pass'],
        'simulink_status': result['simulink_status'],
        'simscape_status': result['simscape_status'],
        'pointing_matlab_minus_python_deg': result['pointing_matlab_minus_python_deg'],
        'recorded_commands': result['recorded_commands'],
        'linear_step_matlab_minus_python': result['linear_step_matlab_minus_python'],
        'simulink_minus_matlab_script': result['simulink_minus_matlab_script'],
        'c2d_vs_expm_max_abs': result['c2d_vs_expm_max_abs'],
    }, indent=2))


if __name__ == '__main__':
    main()

"""Stored-run report. The solver is not imported by the report writer."""
from pathlib import Path
import marine_sat_sim.engineering.report as report
from marine_sat_sim.engineering.report import compare_stored_runs, pointing_metrics, write_run_report


def _write(folder: Path, error: float, fingerprint: str):
    folder.mkdir()
    rows = [
        'time_s,pointing_error_deg,vessel_roll_rad,antenna_azimuth_rad,antenna_elevation_rad,target_azimuth_rad,target_elevation_rad,az_motor_current_A,el_motor_current_A,vessel_surge_m,vessel_sway_m,vessel_heave_m,vessel_pitch_rad,vessel_yaw_rad',
        f'0,0,0,0,0.2,0,0.2,0,0,0,0,0,0,0',
        f'1,{error},0,0.1,0.2,0,0.2,0,0,0,0,0,0,0',
    ]
    (folder / 'results.csv').write_text('\n'.join(rows) + '\n', encoding='utf-8')
    (folder / 'metadata.json').write_text(
        '{"run_id":"%s","scientific_fingerprint":"%s","configuration_hash":"abc","dt_s":0.002,"duration_s":1}' % (folder.name, fingerprint),
        encoding='utf-8')


def test_report_uses_stored_rows_only(tmp_path):
    assert 'SimulationEngine' not in Path(report.__file__).read_text(encoding='utf-8')
    _write(tmp_path / 'run', 2.0, 'finger')
    path = write_run_report(tmp_path / 'run')
    text = path.read_text(encoding='utf-8')
    assert 'NOT MATCHED' in text or 'NOT_MATCHED' in text or 'not the hydrodynamic model' in text
    assert 'solver was not run again' in text
    metrics = pointing_metrics([
        {'time_s': 0, 'pointing_error_deg': 0},
        {'time_s': 1, 'pointing_error_deg': 2},
    ])
    assert metrics['rms_pointing_error_deg'] == 2 ** 0.5


def test_comparison_has_no_winner_score(tmp_path):
    _write(tmp_path / 'a', 1.0, 'same')
    _write(tmp_path / 'b', 3.0, 'other')
    diff = compare_stored_runs(tmp_path / 'a', tmp_path / 'b')
    assert diff['fingerprints_equal'] is False
    assert diff['rms_pointing_error_difference_deg'] > 0
    assert 'winner' not in diff

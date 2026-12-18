"""Engineering report from a stored run. Does not call the solver."""
from __future__ import annotations
import json
from pathlib import Path
import numpy as np
from marine_sat_sim.application.replay import Replay
from marine_sat_sim.engineering.identity import compare_identities

CLAIM = (
    'Physics-based integrated simulation framework for marine satellite '
    'antenna pointing and stabilization under vessel motion.'
)
LIMITATIONS = (
    'Not a validated digital twin. Not a certified bridge trainer. '
    'The pictured hull is not the hydrodynamic model. Geometry match is NOT MATCHED. '
    'Executable hydrodynamics are the synthetic oscillator fixture. '
    'S175 is frequency-domain reference only. RF link closure is not claimed. '
    'No ship-trial validation is claimed.'
)


def pointing_metrics(rows: list[dict]) -> dict:
    if not rows or 'pointing_error_deg' not in rows[0]:
        raise ValueError('Stored rows do not contain pointing_error_deg')
    error = np.array([float(row['pointing_error_deg']) for row in rows], dtype=float)
    if not np.all(np.isfinite(error)):
        raise ValueError('Pointing error contains non-finite values')
    duration = float(rows[-1]['time_s']) - float(rows[0]['time_s'])
    return {
        'samples': int(len(rows)),
        'duration_s': duration,
        'rms_pointing_error_deg': float(np.sqrt(np.mean(error ** 2))),
        'max_pointing_error_deg': float(np.max(np.abs(error))),
        'mean_pointing_error_deg': float(np.mean(error)),
    }


def _read_metadata(folder: Path) -> dict:
    path = folder / 'metadata.json'
    if not path.is_file():
        raise FileNotFoundError('metadata.json is missing; the run record is incomplete')
    return json.loads(path.read_text(encoding='utf-8'))


def write_run_report(folder: Path) -> Path:
    """Write report.md beside a stored results.csv. Does not integrate the model."""
    folder = Path(folder)
    csv_path = folder / 'results.csv'
    if not csv_path.is_file():
        raise FileNotFoundError('results.csv is missing')
    rows = Replay.load(csv_path).rows
    metadata = _read_metadata(folder)
    metrics = pointing_metrics(rows)
    fingerprint = metadata.get('scientific_fingerprint') or metadata.get('result_metadata', {}).get('scientific_fingerprint', '—')
    config_hash = metadata.get('configuration_hash') or metadata.get('result_metadata', {}).get('configuration_hash', '—')
    lines = [
        '# MarineSat engineering run record',
        '',
        CLAIM,
        '',
        LIMITATIONS,
        '',
        f'- Run id: {metadata.get("run_id", folder.name)}',
        f'- Timestamp: {metadata.get("timestamp_utc", "—")}',
        f'- Legacy scientific fingerprint: {fingerprint}',
        f'- Physics identity: {metadata.get("identities", {}).get("physics_identity", "UNAVAILABLE (historical record)")}',
        f'- Identity schema/version: {metadata.get("identities", {}).get("schema", "legacy")}/{metadata.get("identities", {}).get("version", 1)}',
        f'- Configuration hash: {config_hash}',
        f'- Geometry match: {metadata.get("geometry_match_status", metadata.get("result_metadata", {}).get("geometry_match_status", "NOT MATCHED"))}',
        f'- Solver: {metadata.get("solver", "—")}',
        f'- dt: {metadata.get("dt_s", "—")} s',
        f'- Duration setting: {metadata.get("duration_s", "—")} s',
        f'- Samples: {metrics["samples"]}',
        f'- Recorded span: {metrics["duration_s"]:.3f} s',
        f'- RMS pointing error: {metrics["rms_pointing_error_deg"]:.4f} deg',
        f'- Maximum absolute pointing error: {metrics["max_pointing_error_deg"]:.4f} deg',
        f'- Mean pointing error: {metrics["mean_pointing_error_deg"]:.4f} deg',
        '',
        'This report was generated from the stored CSV and metadata. The solver was not run again.',
    ]
    path = folder / 'report.md'
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return path


def compare_stored_runs(baseline: Path, candidate: Path) -> dict:
    """Differences between two stored runs. No winner score."""
    left = _read_metadata(Path(baseline))
    right = _read_metadata(Path(candidate))
    left_rows = Replay.load(Path(baseline) / 'results.csv').rows
    right_rows = Replay.load(Path(candidate) / 'results.csv').rows
    a = pointing_metrics(left_rows)
    b = pointing_metrics(right_rows)
    from marine_sat_sim.components.bench import stored_configuration_differences
    differences=stored_configuration_differences(left,right)
    return {
        'configuration_differences': differences,
        'identity_comparison': compare_identities(left, right),
        'baseline_run_id': left.get('run_id'),
        'candidate_run_id': right.get('run_id'),
        'baseline_fingerprint': left.get('scientific_fingerprint'),
        'candidate_fingerprint': right.get('scientific_fingerprint'),
        'fingerprints_equal': left.get('scientific_fingerprint') == right.get('scientific_fingerprint'),
        'rms_pointing_error_difference_deg': b['rms_pointing_error_deg'] - a['rms_pointing_error_deg'],
        'max_pointing_error_difference_deg': b['max_pointing_error_deg'] - a['max_pointing_error_deg'],
        'baseline_metrics': a,
        'candidate_metrics': b,
    }

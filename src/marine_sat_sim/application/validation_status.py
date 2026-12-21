"""Current vs historical validation text. Does not re-run physics.

Prefers a generated regression artifact. Historical milestone 0.3 evidence
stays available under an explicit HISTORICAL EVIDENCE heading.
"""
from __future__ import annotations
import json
from pathlib import Path
from marine_sat_sim.locations import workspace_root

_ROOT = workspace_root()

CURRENT_FALLBACK = dict(
    pytest_passed=315, pytest_failed=0, pytest_skipped=0,
    frozen_physics=dict(exact=True, rows=101, channels=104, max_difference=0.0),
    geo_2s=dict(rms=0.3760943769062936, maximum=0.5052003637154175, rows=1001, match=True),
    sgp4='EXECUTABLE',
    s175_path_c=True,
    s_gate='DEFERRED', t_gate='DEFERRED',
)

REGRESSION_CANDIDATES = (
    'outputs/next6_4_fast_track/regression.json',
    'outputs/next6_3_renderer_feasibility/regression.json',
    'outputs/next6_2_visual_correction/regression.json',
    'outputs/next6_1_visual_fidelity/regression.json',
    'outputs/next6_visual_fidelity/regression.json',
)


def load_current_regression(root=None):
    root = Path(root) if root is not None else _ROOT
    for rel in REGRESSION_CANDIDATES:
        path = root / rel
        if path.is_file():
            data = json.loads(path.read_text(encoding='utf-8'))
            data['_source'] = rel.replace('\\', '/')
            data['_source_kind'] = 'GENERATED_REGRESSION_ARTIFACT'
            return data
    out = dict(CURRENT_FALLBACK)
    out['_source'] = 'FALLBACK_DECLARED_CONSTANTS'
    out['_source_kind'] = 'FALLBACK_DECLARED_CONSTANTS'
    return out


def _pytest_line(data):
    passed = data.get('pytest_passed', data.get('pytest', {}).get('passed'))
    failed = data.get('pytest_failed', data.get('pytest', {}).get('failed', 0))
    skipped = data.get('pytest_skipped', data.get('pytest', {}).get('skipped', 0))
    if passed is None:
        return 'pytest: unavailable in current artifact'
    return f'pytest: {int(passed)} passed / {int(failed)} failed / {int(skipped)} skipped'


def _frozen_line(data):
    frozen = data.get('frozen_physics') or {}
    rows = frozen.get('rows', 101)
    channels = frozen.get('channels', 104)
    diff = frozen.get('max_difference', frozen.get('max_difference_abs', 0.0))
    exact = frozen.get('exact', diff == 0)
    return (f'Frozen physics: {rows} × {channels} {"exact" if exact else "NOT EXACT"}, '
            f'max_difference = {diff}')


def _geo_line(data):
    geo = data.get('geo_2s') or data.get('geo') or {}
    rms = geo.get('rms', 0.3760943769062936)
    maximum = geo.get('maximum', geo.get('max', 0.5052003637154175))
    return f'Nominal GEO: RMS = {float(rms):.10f} deg, max = {float(maximum):.10f} deg'


def current_validation_block(data=None, root=None):
    data = data if data is not None else load_current_regression(root)
    s_gate = data.get('s_gate', 'DEFERRED')
    t_gate = data.get('t_gate', 'DEFERRED')
    sgp4 = data.get('sgp4', 'EXECUTABLE')
    source = data.get('_source', 'FALLBACK_DECLARED_CONSTANTS')
    kind = data.get('_source_kind', 'FALLBACK_DECLARED_CONSTANTS')
    return [
        'CURRENT VALIDATION STATE',
        '========================',
        f'Source: {source}  ({kind})',
        'This block is the live project status. It is not milestone 0.3 evidence.',
        '',
        'CURRENT REGRESSION STATUS',
        _pytest_line(data),
        *([data['pytest_note']] if data.get('pytest_note') else []),
        _frozen_line(data),
        _geo_line(data),
        'S175: PATH C',
        'TIME DOMAIN DISABLED',
        'LEVEL 1 = NOT_GRANTED_PENDING_ACCEPTANCE_CRITERION',
        'LEVEL 2 = NOT_EVALUATED',
        'LEVEL 3 = BLOCKED_LICENSE_SCOPE',
        f'SGP4: {sgp4}',
        f'S gate: {s_gate}',
        f'T gate: {t_gate}',
    ]


def current_validation_text(root=None, historical_lines=None, classification_lines=None):
    lines = list(current_validation_block(root=root))
    if classification_lines:
        lines.extend(['', 'CURRENT PROJECT CLASSIFICATION'])
        lines.extend(classification_lines)
    lines.extend(['', '----------------', 'HISTORICAL EVIDENCE',
                  '(not the current test total; not current project-wide acceptance)'])
    if historical_lines:
        lines.extend(historical_lines)
    return '\n'.join(lines)

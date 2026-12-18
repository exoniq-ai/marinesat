"""Atomic project install (red team 1, RT1-19 / RT1-25). MainWindow.install_project checks the incoming project with this before anything on
screen or in main changes: a file whose display settings the panels cannot read is refused with the key and the reason, and the open project,
the boxes, the strip and the display tick stay as they were.

The checks run the same reads the panels do on install (DRIVE DESIGN panel, ADVANCED panel, strip, HUD) on the incoming project, without
touching any widget. A value that cannot be shown exactly is refused rather than clamped or reinterpreted: the pointing requirement is a finite
number, 0 (NOT DEFINED) … REQUIREMENT_MAX_DEG, the range of its box, kept by the same rule as the box (gui/numbers.exact_problem): a finer value or one
below the smallest accepted value would read one thing in the box and another on the strip.

CHECKED_KEYS is every display key MainWindow.install_project reads; tests/test_redteam2.py records the reads of a real install and compares. TOLERANT_KEYS are
read by code that takes any value (application/presentation.display_settings and the like), so there is nothing to refuse. install_project also rolls back
what an unforeseen failure leaves half done.

CONSTANTS: none; REQUIREMENT_MAX_DEG and REQUIREMENT_MAX_DECIMALS are gui/drive_design's (the box).
"""
from __future__ import annotations

import math
from types import SimpleNamespace

from marine_sat_sim.application import run_manifest, run_verdict

REQUIRED_DRIVE_KEYS = ('label', 'design_margin', 'applied', 'az_motor', 'el_motor', 'gearbox', 'controller')
CONTROLLER_KEYS = ('kp', 'ki', 'kd', 'lower', 'upper')


def _fail(key, why):
    raise ValueError(f'Project file refused: {key} {why}. The open project is unchanged.')


def _requirement(display):
    from .drive_design import REQUIREMENT_MAX_DECIMALS, REQUIREMENT_MAX_DEG
    from .numbers import exact_problem
    value = display.get(run_manifest.REQUIREMENT_KEY)
    if value is None:
        return
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        _fail(run_manifest.REQUIREMENT_KEY, f'is {value!r}, a finite number is required (0 = NOT DEFINED)')
    if value < 0 or value > REQUIREMENT_MAX_DEG:
        _fail(run_manifest.REQUIREMENT_KEY, f'is {value:g}°, outside 0 … {REQUIREMENT_MAX_DEG:g}° (0 = NOT DEFINED)')
    problem = exact_problem(float(value), REQUIREMENT_MAX_DECIMALS)
    if problem:
        _fail(run_manifest.REQUIREMENT_KEY, f'cannot be shown exactly: {problem}')


def _number(key, value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        _fail(key, f'is {value!r}, a finite number is required')


def _camera(display):
    value = display.get('camera')
    if value is not None and not isinstance(value, str):
        _fail('camera', f'is {value!r}, a camera name (text) is required')


def _overlays(display):
    value = display.get('overlays', False)
    if not isinstance(value, bool):
        _fail('overlays', f'is {value!r}, true or false is required')


def _workspace_layout(display):
    value = display.get('workspace_layout')
    if value and (not isinstance(value, str) or not value.isascii()):
        _fail('workspace_layout', f'is {type(value).__name__}, the base64 text of a saved layout is required')


def _advanced(display):
    from marine_sat_sim.advanced.mode import AdvancedSpec
    raw = display.get(run_manifest.ADVANCED_KEY)
    if raw is None:
        return
    if not isinstance(raw, dict):
        _fail(run_manifest.ADVANCED_KEY, f'is {type(raw).__name__}, an object with mode and spec is required')
    mode = raw.get('mode', run_manifest.HISTORICAL)
    if mode not in (run_manifest.HISTORICAL, run_manifest.ADVANCED):
        _fail(f'{run_manifest.ADVANCED_KEY}.mode', f'is {mode!r}, HISTORICAL or ADVANCED is required')
    try:
        AdvancedSpec.model_validate(raw.get('spec') if raw.get('spec') is not None else {})
    except ValueError as exc:
        _fail(f'{run_manifest.ADVANCED_KEY}.spec', f'is invalid: {str(exc).splitlines()[0]} {" ".join(str(exc).splitlines()[1:2])}'.strip())


def _drive(project):
    from marine_sat_sim.drive_design import apply as da
    from . import drive_design as dd
    raw = (project.display or {}).get(da.KEY)
    if raw in (None, {}):
        return
    if not isinstance(raw, dict):
        _fail(da.KEY, f'is {type(raw).__name__}, a drive design record (object) is required')
    missing = [key for key in REQUIRED_DRIVE_KEYS if key not in raw]
    if missing:
        _fail(da.KEY, f'lacks {", ".join(missing)}')
    _number(f'{da.KEY}.design_margin', raw['design_margin'])
    if not isinstance(raw['controller'], dict):
        _fail(f'{da.KEY}.controller', f"is {raw['controller']!r}, an object with {', '.join(CONTROLLER_KEYS)} is required")
    for key in CONTROLLER_KEYS:
        _number(f'{da.KEY}.controller.{key}', raw['controller'].get(key))
    for key in ('label', 'applied', 'az_motor', 'el_motor', 'gearbox'):
        if not isinstance(raw[key], str):
            _fail(f'{da.KEY}.{key}', f'is {raw[key]!r}, text is required')
    try:
        dd.status_state(project); dd.active_text(project); da.role_overrides(raw)
    except Exception as exc:
        _fail(da.KEY, f'cannot be read ({type(exc).__name__}: {exc})')
    recorded = da.catalogue()[1][raw['gearbox']].ratio
    bound = run_manifest._shared_ratio(project, project.graph.components, project.experiment_overrides)
    if bound is None or not math.isclose(bound, recorded, rel_tol=1e-9):      # the record would be named and another ratio would run
        _fail(da.KEY, f"names gearbox {raw['gearbox']} with ratio {recorded:g}, but the project runs ratio {'UNKNOWN' if bound is None else format(bound, 'g')}")


def _last_run(project, current):
    from . import run_gate
    raw = (project.display or {}).get(run_gate.LAST_RUN_KEY)
    if raw is None:
        return
    if not isinstance(raw, dict):
        _fail(run_gate.LAST_RUN_KEY, f'is {type(raw).__name__}, a run record (object) is required')
    try:
        view = run_gate._last_run(SimpleNamespace(project=project))
        if not isinstance(view.get('manifest_id'), str) or not isinstance(view.get('run'), dict):
            raise ValueError('manifest_id (text) and run (object) are required')
        result = view.get('result')
        if isinstance(result, dict) and result.get('status') is not None:
            run_verdict.result_line(result); run_verdict.detail_text(result)
        run_gate.strip_model(run_gate.ActiveRun(), current, [], view)
    except Exception as exc:
        _fail(run_gate.LAST_RUN_KEY, f'cannot be read ({type(exc).__name__}: {exc})')


# Every display key install_project reads. Checked above, or read by code that accepts any value.
CHECKED_KEYS = frozenset((run_manifest.REQUIREMENT_KEY, run_manifest.ADVANCED_KEY, run_manifest.DRIVE_DESIGN_KEY, 'last_run_manifest', 'camera', 'overlays', 'workspace_layout'))
TOLERANT_KEYS = frozenset(('quality', 'show_hud', 'shadows', 'foam', 'world_axes', 'body_axes', 'pedestal_axes', 'boresight_visible', 'target_visible', 'wave_direction',
                           'wind_direction', 'mount_visible', 'radome_visible', 'satellite_marker', 'visual_draft_offset_m', 'visual_waterline_y', 'boot_stripe_band',
                           'visual_illustrated_speed_m_s', 'render_backend', 'particle_foam', 'wind_instrument', 'airflow_visible', 'ocean_life', 'audio_presentation'))


def check_display(project):
    """ValueError naming the key when the project's display settings cannot be installed; nothing is changed."""
    display = getattr(project, 'display', None)
    if not isinstance(display, dict):
        _fail('display', f'is {type(display).__name__}, an object is required')
    _requirement(display); _camera(display); _overlays(display); _workspace_layout(display); _advanced(display); _drive(project)
    try:
        current = run_manifest.build(project).to_dict()
    except Exception as exc:
        _fail('the run configuration', f'cannot be built ({type(exc).__name__}: {exc})')
    _last_run(project, current)

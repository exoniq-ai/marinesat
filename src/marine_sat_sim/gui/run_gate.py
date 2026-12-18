"""Single RUN gate, active-run state and the ACTIVE CONFIGURATION strip. GUI layer only: nothing here calls a solver.

GATE  MainWindow.confirm_pending(action) -> confirm(): every run path goes through MainWindow._start_science, which calls it once; the
      batch and BASELINE vs CANDIDATE starts call it too. A value typed in a widget but not applied is PENDING: the run would silently
      use the older configuration. With pending edits a modal offers APPLY AND RUN / RUN CURRENT ACTIVE CONFIGURATION (it lists what is
      ignored) / CANCEL. Without any, no dialog opens. Sources: wind and sea boxes, End [s], the inspector editors of main.py here;
      DRIVE DESIGN, ADVANCED and the component inspector through their pending_edits() -> list[str] and apply_pending() (see PANELS).
      Without apply_pending() APPLY AND RUN stays disabled and says why. A failed apply never runs: the reason is shown, the edits stay.
      A batch runs its frozen experiment definition, so nothing applied now can enter it: BATCH offers no apply.

      A value that is no value of its box ('143' in a 0 … 20 box, Enter not pressed) is named with its real parsing, cannot be applied and does not run. An action
      can add what the run will leave out although nothing is typed (notices): a Component Library run says which project choices it does not use, and a COMPARE or a
      catalog experiment started while the Component Library is the active configuration says that it runs the open project instead.

STATE main.active_run: NONE -> (Run) CAPTURED -> RUNNING -> COMPLETED | STOPPED | ERROR -> (Reset) NONE; load_replay -> REPLAY.
      The manifest is built once from the deep copy the worker runs and is not rebuilt during the run. finish() runs once, on the
      first tick that sees a terminal state: finalize + run_verdict + side file + project.display[LAST_RUN_KEY] (dirties the project).
      A Component Library run has its own life cycle: its worker ends it (library_finished), its result comes from its own run folder and finish() never
      touches it, because controller.state then belongs to an older run.

FILE  <parent of the run folder>/_run_manifests/<run_id>.json. seal_legacy_run hashes every file of the run folder, so the record
      stays outside it and results.csv / metadata.json / the evidence manifest do not change. No code scans this folder as a run:
      interactive runs are only reached by explicit path, and experiments/store.py globs runs/*/manifest.json, a name never used here.
      The display key does not reach a run either: engineering.importer.import_project drops display, and experiments.models
      .scientific_project and engineering.identity.project_physics_payload do not read it.

HUD   hud_view() is what the 3D view shows for the run on screen: requirement, drive and result from the manifest, never the project.
      A result with a failure class (application/failure_class) names it on the HUD and the strip; the strip's NEXT is run_verdict.shown_next_step,
      so a class the drive does not cause never sends the operator to FIND SUITABLE DRIVE. A replay and a .result.md judge a MET sealed before the
      failure-class gates by the rows of that run (run_verdict.stored_result / gated_result).

RUN IDENTITY  Every result, diagnosis and PASS belongs to one run: run_key() = (manifest_id, run_id). Whatever is derived from a run is taken off
      the screen when a new run starts, on Reset, New, Open and Replay (the panel's invalidate_run). A record is read back through _last_run /
      read_record: a result whose digest does not match reads NOT RECORDED, and a record whose side file is gone reads SIDE FILE MISSING, never
      ACTIVE = LAST RUN. export_record() is what every export writes about the run: from the manifest and the result, not from the project or a panel.

STRIP One toolbar row under the Conditions toolbar. build() runs on mark_dirty / install_project (coalesced), never from a tick; a slow
      timer only reads the pending widgets. The row replaces the page's info row, which moves into it (responsive.py keeps driving
      those labels), so the 3D view keeps its height at every level L0-L5.

CONSTANTS: presentation only; none feeds the solver, data or exports.
"""
from __future__ import annotations

import json
import math
from copy import deepcopy
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from typing import Callable

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (QComboBox, QDialog, QDialogButtonBox, QHBoxLayout, QLabel, QMessageBox, QPlainTextEdit, QSizePolicy, QToolBar,
                               QToolButton, QVBoxLayout, QWidget)

from marine_sat_sim.application import failure_class, run_manifest, run_verdict
from marine_sat_sim.application.run_manifest import NOT_DEFINED_LABEL, NOT_RECORDED, summary_line
from .numbers import parse_decimal
from .wind_status import applied_wind, is_pending

NONE, CAPTURED, RUNNING, COMPLETED, STOPPED, ERROR, REPLAY = 'NONE', 'CAPTURED', 'RUNNING', 'COMPLETED', 'STOPPED', 'ERROR', 'REPLAY'
TERMINAL = (COMPLETED, STOPPED, ERROR)
IN_PROGRESS = (CAPTURED, RUNNING)
MANIFEST_DIR = '_run_manifests'
LAST_RUN_KEY = 'last_run_manifest'
APPLY_AND_RUN, RUN_ACTIVE, CANCEL = 'APPLY AND RUN', 'RUN CURRENT ACTIVE CONFIGURATION', 'CANCEL'
ACTIVE_IS_LAST_RUN, NEW_RUN_NEEDED, RUN_IN_PROGRESS = 'ACTIVE = LAST RUN', 'NEW RUN NEEDED', 'RUN IN PROGRESS'
SIDE_FILE_MISSING = 'SIDE FILE MISSING'
DRIVE_NOT_RECORDED = 'DRIVE NOT RECORDED'
RECORD_ALTERED = 'RUN RECORD ALTERED'
RESULT_NOT_RECORDED = 'LAST RUN: RESULT NOT RECORDED'
NO_RESULT = dict(status=None)                 # a result nothing vouches for: reads NOT RECORDED on every surface
RUN_FROZEN = 'RUN FROZEN EXPERIMENT DEFINITION'
BATCH_NOTE = 'A batch runs its frozen experiment definition: nothing typed or applied now enters it.'
RUN_LIBRARY = 'RUN LIBRARY CONFIGURATION'
LIBRARY_NOTE = 'The Component Library runs its own configuration through the HISTORICAL path: nothing typed or applied in the toolbar now enters it. The requirement is the one of the open project.'
LIBRARY_HISTORICAL = 'LIBRARY RUNS THE HISTORICAL PATH — ADVANCED SELECTION NOT USED'
RUN_PROJECT = 'RUN THE OPEN PROJECT'
PROJECT_NOTE = 'The strip shows the Component Library as the active configuration; this action does not run it.'
APPLY_DESIGN_STEP = 'APPLY DESIGN'
ACTIONS = dict(BATCH=dict(can_apply=False, run=RUN_FROZEN, note=BATCH_NOTE),
               LIBRARY=dict(can_apply=False, run=RUN_LIBRARY, note=LIBRARY_NOTE))    # any other action: every button as named above
RECORD_KEYS = (run_manifest.REQUIREMENT_KEY, run_manifest.DRIVE_DESIGN_KEY, run_manifest.ADVANCED_KEY)

STRIP_HEIGHT_PX = 19          # = height the moved info row gave back at the compact levels (label 16 + spacing 3)
POLL_MS = 400                 # the strip follows typed, unapplied values at this cadence (widget reads only, no build)
INFO_BESIDE_RESULT_MIN_PX = 1700   # below this width a RESULT takes the info cell (the info text stays in the HUD and the tooltip)
STATUS_COLOUR = dict(ok='#65d69a', warn='#ffcf80', pending='#ffb74d', info='#65c4d4')
RESULT_COLOUR = {run_verdict.MET: '#65d69a', run_verdict.NOT_MET: '#ff8a80'}
RESULT_OTHER_COLOUR = '#ffcf80'
PREVIOUS_COLOUR = '#93aabc'
STRIP_QSS = '''
QToolBar#activeConfigToolbar {padding:0;spacing:0;border-bottom:1px solid #294355;}
QWidget#activeConfigStrip, QWidget#activeConfigStrip QLabel, QWidget#activeConfigStrip QWidget {background:#0b1b29;font-size:11px;}
QToolButton#activeConfigNext {padding:0 6px;border:1px solid #3b576c;border-radius:2px;background:#243c50;font-size:11px;font-weight:600;}
QToolButton#activeConfigNext:hover {background:#30536a;}
'''


@dataclass
class ActiveRun:
    state: str = NONE
    manifest: object = None        # RunManifest while running; dict once finalized or read from a side file; None = NOT RECORDED
    result: dict | None = None
    sidecar: Path | None = None
    ignored: tuple = ()            # pending edits the operator chose to leave out of this run
    previous: 'ActiveRun | None' = None
    library: bool = False          # a Component Library run: its samples are in the library window, not in the controller bus


@dataclass(frozen=True)
class Pending:
    source: str                    # short name shown on the strip
    text: str                      # full line shown by the gate
    apply: Callable | None = None  # None: this source cannot be applied from the gate


# ------------------------------------------------------------------------------------------------ side file
def sidecar_path(run_folder, run_id):
    """None when run_id cannot be a file name: a replay reads it from a file on disk, so it never builds a path outside the folder."""
    if not isinstance(run_id, str) or run_id in ('', '.', '..') or Path(run_id).name != run_id:
        return None
    return Path(run_folder).parent/MANIFEST_DIR/f'{run_id}.json'


# ------------------------------------------------------------------------------------------------ pending edits
def differs(typed, baseline):
    """Typed numbers are compared as numbers under the one decimal policy (gui/numbers): '1,5', '1.5' and '1.50' are the same value."""
    try:
        return not math.isclose(parse_decimal(typed), parse_decimal(baseline), rel_tol=1e-9, abs_tol=1e-12)
    except ValueError:
        return typed.strip() != baseline.strip()


def _typed(box):
    """(value, reason) of what a box holds now; reason = the text is no value of this box (gui/numbers.DecimalSpinBox.typed_state)."""
    state = getattr(box, 'typed_state', None)
    return state() if state is not None else (box.value(), None)


def _wind(main):
    conditions = getattr(getattr(main, 'motion', None), 'conditions', None)
    if conditions is None or not hasattr(conditions, 'wind_speed'):
        return []
    applied = applied_wind(main.project)
    (speed, speed_problem), (bearing, bearing_problem) = _typed(conditions.wind_speed), _typed(conditions.wind_from)
    if speed_problem or bearing_problem:
        reason = ' · '.join(text for text in (speed_problem, bearing_problem) if text)
        return [Pending('wind', f'wind: typed value refused, not applied and not run — {reason} · active {applied[0]:.1f} m/s FROM {applied[1]:.0f}°')]
    edited = (speed, bearing)
    if not is_pending(applied, edited):
        return []
    # The values are held here: each Conditions apply ends in sync_from_project, which rewrites every box of the toolbar from the project.
    return [Pending('wind', f'wind: typed {edited[0]:.1f} m/s FROM {edited[1] % 360.:.0f}° · active {applied[0]:.1f} m/s FROM {applied[1]:.0f}°',
                    partial(conditions.apply_wind, edited[0], edited[1]))]


def _choices(main):
    """A Sea or Heading choice the combo shows and the project does not have."""
    conditions = getattr(getattr(main, 'motion', None), 'conditions', None)
    if conditions is None or not hasattr(conditions, 'pending_choices'):
        return []
    return [Pending(source, text, apply) for source, text, apply in conditions.pending_choices()]


def _within_display(box, value):
    """A box shows a rounded value: only a difference it can show is an edit."""
    return abs(box.value() - float(value)) <= .5*10**-box.decimals()*(1 + 1e-9)


def _sea(main):
    conditions = getattr(getattr(main, 'motion', None), 'conditions', None)
    if conditions is None or not hasattr(conditions, 'hs'):
        return []
    ocean = next(c for c in main.project.graph.components if c.type == 'ocean').parameters
    problems = [reason for _, reason in (_typed(conditions.hs), _typed(conditions.tp)) if reason]
    if problems:
        return [Pending('sea', f"sea: typed value refused, not applied and not run — {' · '.join(problems)} · active Hs {float(ocean['hs_m']):g} m / Tp {float(ocean['tp_s']):g} s")]
    if _within_display(conditions.hs, ocean['hs_m']) and _within_display(conditions.tp, ocean['tp_s']):
        return []
    hs, tp = conditions.hs.value(), conditions.tp.value()
    def apply():                               # with a preset selected apply_sea would overwrite the typed values with the preset's
        conditions.hs.setValue(hs); conditions.tp.setValue(tp)
        conditions.sea.setCurrentIndex(conditions.sea.findData('CUSTOM')); conditions.apply_sea()
    return [Pending('sea', f"sea: typed Hs {hs:g} m / Tp {tp:g} s · active Hs {float(ocean['hs_m']):g} m / Tp {float(ocean['tp_s']):g} s", apply)]


def _requirement(main):
    """The requirement box applies on every keystroke: only a text that is no value of the box is pending, and it cannot be applied."""
    box = getattr(getattr(main, 'drive_design', None), 'requirement', None)
    if box is None:
        return []
    _, reason = _typed(box)
    return [Pending('requirement', f"requirement: typed value refused, not applied and not run — {reason}")] if reason else []


def _duration(main):
    """End [s] typed without Enter: a toolbar click takes no focus, so editingFinished never came. isModified() tells typing from a
    programmatic change of the project."""
    field = getattr(main, 'duration', None)
    if field is None or not field.isModified() or not differs(field.text(), str(main.project.duration_s)):
        return []
    def apply():                               # set_duration restores the field on a bad value: it must not read as applied
        typed = field.text(); main.set_duration()
        if differs(typed, str(main.project.duration_s)):
            raise ValueError(f'End [s] {typed!r} was not accepted')
    return [Pending('duration', f'duration: typed {field.text()} s · active {main.project.duration_s:g} s', apply)]


# Order = apply order. DRIVE DESIGN last: APPLY DESIGN reinstalls the project, which rebuilds the widgets the others read.
PANELS = (('inspector', 'components_workspace'), ('experiments', 'experiments'), ('viewport', 'viewport'), ('advanced', 'advanced_panel'), ('drive', 'drive_design'))


def _from_panel(source, panel):
    """A panel's own pending_edits(). An unreadable panel is reported, not skipped: the gate must not read it as 'nothing pending'."""
    try:
        texts = list(panel.pending_edits())
    except Exception as exc:
        return [Pending(source, f'{source}: pending state unreadable ({exc})')]
    return [Pending(source, text, getattr(panel, 'apply_pending', None)) for text in texts]


def track_inspector(main, label, editors, commit=None):
    """Called when the inspector shows a component. Editors are compared with the text they showed then, not with the parameter:
    Apply wind / Apply sea change a parameter under an open inspector, and that stale text is not an edit (applying it would undo them)."""
    main._inspector_edits = dict(label=label, editors=[(editor, editor.text()) for editor in editors], commit=commit)


def rebase_inspector(main):
    state = getattr(main, '_inspector_edits', None)
    if state:
        state['editors'] = [(editor, editor.text()) for editor, _ in state['editors']]


def inspector_changes(main):
    """'inspector: ...' for what is typed in the open inspector page and differs from what it showed."""
    state = getattr(main, '_inspector_edits', None)
    if not state:
        return []
    changed = []
    for editor, shown in state['editors']:
        try:
            if not editor.isReadOnly() and differs(editor.text(), shown):
                changed.append(f'{editor.objectName()} {shown} → {editor.text()}')
        except RuntimeError:           # the inspector page was replaced
            return []
    return [f"inspector: {state['label']} · {', '.join(changed)}"] if changed else []


def component_inspector_changes(main):
    """The component inspector (no commit of main.py): components_workspace.pending_edits reports it."""
    state = getattr(main, '_inspector_edits', None)
    return inspector_changes(main) if state and state['commit'] is None else []


def _inspector(main):
    """Editors main.py owns (commit set)."""
    state = getattr(main, '_inspector_edits', None)
    if not state or state['commit'] is None:
        return []
    return [Pending('inspector', text, state['commit']) for text in inspector_changes(main)]


def collect_pending(main):
    """Every typed, unapplied edit, in the order they are applied."""
    items = _wind(main) + _sea(main) + _choices(main) + _requirement(main) + _duration(main) + _inspector(main)
    for source, attribute in PANELS:
        panel = getattr(main, attribute, None)
        if panel is not None and hasattr(panel, 'pending_edits'):
            items += _from_panel(source, panel)
    return items


def pending_sources(main):
    return list(dict.fromkeys(item.source for item in collect_pending(main)))


def apply_all(main, items):
    """Apply each source once, in order. Returns the failure reason (the first failure stops the rest), or None."""
    done = []
    for item in items:
        if item.apply in done:
            continue
        done.append(item.apply)
        try:
            item.apply()
        except Exception as exc:
            return f'{item.source}: {exc}'
    left = collect_pending(main)
    return ('still pending: ' + ' · '.join(item.text for item in left)) if left else None


def _rules(main, action):
    """An action that runs the project is not the active configuration while the Component Library is: it says so, on its button too."""
    rules = ACTIONS.get(action, {})
    return dict(rules, can_apply=False, run=RUN_PROJECT, note=PROJECT_NOTE, project=True) if action in PROJECT_ACTIONS and library_dialog(main) is not None else rules


def ask(main, action, items):
    """Modal choice. Closing the dialog is CANCEL."""
    rules = _rules(main, action)
    can_apply = rules.get('can_apply', True)
    missing = [item for item in items if item.apply is None]
    lines = [f'• {item.text}' for item in items]
    run_text = rules.get('run', RUN_ACTIVE)
    head = f"THIS RUN USES THE OPEN PROJECT: {summary_line(run_manifest.build(main.project))}" if rules.get('project') else 'ACTIVE CONFIGURATION: ' + summary_line(active_manifest(main, action))
    text = head + f'\n\nIGNORED BY {run_text}:\n' + '\n'.join(lines)
    if rules.get('note'):
        text += '\n\n' + rules['note']
    if missing and can_apply:
        text += '\n\nNOT APPLICABLE FROM HERE (use the panel, or run the active configuration): ' + ', '.join(dict.fromkeys(item.source for item in missing))
    box = QMessageBox(main); box.setObjectName('pendingRunGate'); box.setWindowTitle(f'{action}: pending edits'); box.setIcon(QMessageBox.Icon.Warning)
    box.setText('Typed values are not applied. The active configuration does not contain them.')
    box.setInformativeText(text)
    apply_button = box.addButton(APPLY_AND_RUN, QMessageBox.ButtonRole.AcceptRole)
    active_button = box.addButton(run_text, QMessageBox.ButtonRole.ActionRole)
    cancel_button = box.addButton(CANCEL, QMessageBox.ButtonRole.RejectRole)
    apply_button.setEnabled(can_apply and not missing)
    box.setDefaultButton(apply_button if apply_button.isEnabled() else cancel_button); box.setEscapeButton(cancel_button)
    main.run_gate_dialog = box
    main._run_gate_open = True               # the modal takes the focus from End [s]: its editingFinished (main.set_duration) is no edit while this is open
    try:
        box.exec()
    finally:
        main._run_gate_open = False
    clicked = box.clickedButton()
    return APPLY_AND_RUN if clicked is apply_button else RUN_ACTIVE if clicked is active_button else CANCEL


def _acknowledge_cancel(main, action):
    """Feedback arms its RUN acknowledgement after the handler returns, and a previous COMPLETED state would read as its success."""
    def clear():
        feedback = getattr(getattr(main, 'motion', None), 'feedback', None)
        if feedback is not None:
            feedback.pending = None; feedback.show(f'{action} · CANCELLED · NOT STARTED', '#efc56a', 2600)
    QTimer.singleShot(0, clear)


def library_notices(main):
    """What a Component Library run leaves out of the open project, although nothing is typed: the MODE selection, the DRIVE DESIGN record, and an environment
    that differs from the one the library runs (a configuration loaded from a file brings its own)."""
    dialog = getattr(main, '_parametric_dialog', None)
    display = getattr(main.project, 'display', None) or {}
    out = []
    if run_manifest._stored_mode(display)[0] == run_manifest.ADVANCED:
        out.append(Pending('library', LIBRARY_HISTORICAL))
    record = display.get(run_manifest.DRIVE_DESIGN_KEY)
    if isinstance(record, dict) and record:
        out.append(Pending('library', f"DRIVE DESIGN record NOT USED BY THIS RUN: {record.get('label')} · the library runs its own components"))
    if dialog is not None:
        this_run = library_manifest(main, dialog.config)
        ran, here = run_manifest.conditions_label(this_run), run_manifest.conditions_label(run_manifest.build(main.project))
        if ran != here:
            out.append(Pending('library', f'environment: this run uses {ran} · the project holds {here}'))
        opened = run_manifest.requirement_label(run_manifest.build_library(dialog.config))
        if opened != run_manifest.requirement_label(this_run):
            out.append(Pending('library', f'requirement: this run is judged against {run_manifest.requirement_label(this_run)} of the open project · the library was opened at {opened}'))
    return out


def project_run_notices(what, main):
    """While the Component Library is the active configuration, what a run of the open project does not contain."""
    if library_dialog(main) is None:
        return []
    label = (getattr(getattr(main, 'active_config_strip', None), 'current', None) or {}).get('drive', {}).get('label') or 'its selection'
    return [Pending('library', f'{what} runs the open project: the Component Library drive is NOT USED: {label}')]


NOTICES = dict(LIBRARY=library_notices, COMPARE=partial(project_run_notices, 'BASELINE vs CANDIDATE'), EXPERIMENT=partial(project_run_notices, 'The installed / candidate experiment'))
PROJECT_ACTIONS = ('COMPARE', 'EXPERIMENT')


def confirm(main, action='RUN'):
    """True when the run may start. main._run_gate_ignored holds what the operator chose to leave out."""
    main._run_gate_ignored = ()
    notices = NOTICES.get(action)
    items = collect_pending(main) + (notices(main) if notices else [])
    if not items:
        return True
    choice = ask(main, action, items)
    if choice == CANCEL:
        main.message('INFO', f'{action} cancelled · pending edits kept · solver not started')
        _acknowledge_cancel(main, action)
        return False
    if choice == RUN_ACTIVE:
        main._run_gate_ignored = tuple(item.text for item in items)
        field = getattr(main, 'duration', None)
        if field is not None and any(item.source == 'duration' for item in items):     # a typed End left out of this run does not stay in the box:
            field.setText(str(main.project.duration_s)); field.setModified(False)      # its editingFinished would be refused as an edit of a running project
        main.message('WARNING', f"{_rules(main, action).get('run', RUN_ACTIVE)} · ignored: " + ' · '.join(main._run_gate_ignored))
        return True
    failure = apply_all(main, items)
    if failure:
        main.report_error('Pending edits could not be applied', ValueError(failure), 'The solver was not started. Correct the value and press Run again.')
        return False
    main.message('INFO', 'Pending edits applied: ' + ', '.join(dict.fromkeys(item.source for item in items)))
    return True


# ------------------------------------------------------------------------------------------------ active run
def _refresh(main):
    strip = getattr(main, 'active_config_strip', None)
    if strip is not None:                          # first: drive_run_note reads the configuration it builds
        strip.refresh(push=False)
    push_hud(main, force=True)


def push_hud(main, force=False):
    """The 3D view's run lines. A result whose configuration is no longer the active one reads PREVIOUS RUN there too (hud_view). While the Component Library
    is the active configuration the drive line is the library's, not the project's."""
    viewport = getattr(main, 'viewport', None)
    current = getattr(getattr(main, 'active_config_strip', None), 'current', None)
    line = run_manifest.library_drive_line(current) if library_dialog(main) is not None else None
    if hasattr(viewport, 'set_configuration_drive'):
        viewport.set_configuration_drive(line)
    panel = getattr(main, 'drive_design', None)
    if hasattr(panel, 'show_library_drive'):
        panel.show_library_drive(line)
    if hasattr(viewport, 'set_run_view'):
        view = hud_view(main.active_run, getattr(getattr(main, 'active_config_strip', None), 'current', None))
        view = view if view is None else dict(view, drive_note=drive_run_note(main))
        if force or view != getattr(main, '_hud_view_pushed', None):
            main._hud_view_pushed = view
            viewport.set_run_view(view)


def _invalidate(main, reason, new_run=False):
    """What was derived from the previous run stops being shown."""
    panel = getattr(main, 'drive_design', None)
    if hasattr(panel, 'invalidate_run'):
        panel.invalidate_run(reason, new_run=new_run)


def library_dialog(main):
    """The Component Library dialog while its configuration is the active one (Main Run / Save use it), else None."""
    dialog = getattr(main, '_parametric_dialog', None)
    return dialog if dialog is not None and getattr(dialog, 'authoritative', False) else None


def library_manifest(main, config):
    """The record of a library run started now: the library's components and scenario, the requirement of the open project."""
    return run_manifest.build_library(config, live_display=getattr(main.project, 'display', None))


def active_manifest(main, action='RUN'):
    """The configuration a run started now would use: the Component Library's while it is the active one, else the project's."""
    dialog = library_dialog(main) or (getattr(main, '_parametric_dialog', None) if action == 'LIBRARY' else None)    # the library's own Run button asks before it is authoritative
    return library_manifest(main, dialog.config) if dialog is not None else run_manifest.build(main.project)


def capture(main, project, manifest=None):
    """CAPTURED: the record of the copy the worker will run. A manifest that cannot be built leaves the run NOT RECORDED; it does not stop it."""
    try:
        manifest = run_manifest.build(project) if manifest is None else manifest
    except Exception as exc:
        manifest = None; main.message('WARNING', f'Run manifest {NOT_RECORDED}: {exc}')
    main.active_run = ActiveRun(CAPTURED, manifest, ignored=tuple(getattr(main, '_run_gate_ignored', ())), previous=main.active_run)
    _refresh(main)


def started(main):
    """Only now is controller.state this run's: a terminal state seen while CAPTURED belongs to the previous run."""
    if main.active_run.state == CAPTURED:
        main.active_run.state = RUNNING; main.active_run.previous = None
        _invalidate(main, 'NEW RUN', new_run=True)
    _refresh(main)


def start_failed(main):
    main.active_run = main.active_run.previous or ActiveRun()
    _refresh(main)


def _record_terminal(main, run, state, source=None):
    """source = (rows, metadata, run_folder) of a run that did not go through the controller (Component Library)."""
    controller = main.controller
    rows, metadata, folder = (controller.bus.all_rows(), dict(controller.metadata or {}), controller.run_folder) if source is None else source
    partners = partner_source(run.manifest, run_dirs(main, folder))
    stored = run_verdict.evaluate(rows, run.manifest, dict(run_state=state, partners=partners))
    run.result = run_verdict.display_result(stored, rows, run.manifest, partners)          # what the surfaces show; the record seals `stored`
    main.message('WARNING' if run.result['status'] == run_verdict.NOT_MET else 'INFO', run_verdict.result_line(run.result))
    if run.manifest is None:
        return
    final = run_manifest.finalize(run.manifest, dict(metadata, run_state=state), run_folder=folder)
    final.update(result=stored, ignored_pending=list(run.ignored))
    final = run_manifest.seal_result(final)
    main._shown_result = (_shown_key(final), run.result)     # _last_run shows it while the rows of this run are in memory
    path = None if folder is None else sidecar_path(folder, final['run']['run_id'])
    if path is not None:
        try:
            run_manifest.write_sidecar(dict(final, sidecar_path=str(path)), path)
            run.sidecar = final['sidecar_path'] = path.as_posix()
        except OSError as exc:
            main.message('WARNING', f'Run manifest side file not written: {exc}')
    run.manifest = final
    main.project.display[LAST_RUN_KEY] = final
    main.mark_dirty()


def finish(main):
    """Once per run, on the first tick that sees its terminal state. Never raises: a record problem must not stop the display tick."""
    run = getattr(main, 'active_run', None)
    if run is None or run.library or run.state != RUNNING or main.controller.state not in TERMINAL:     # a library run ends in library_finished: controller.state is an older run's
        return False
    run.state = main.controller.state
    try:
        _record_terminal(main, run, run.state)
    except Exception as exc:
        main.message('WARNING', f'Run record not completed: {exc}')
    _refresh(main)
    panel = getattr(main, 'drive_design', None)
    if hasattr(panel, 'show_run_status'):
        try:
            panel.show_run_status()
        except Exception as exc:
            main.message('WARNING', f'Drive status not refreshed: {exc}')
    return True


def library_started(main, config):
    """A Component Library run starts: the same capture / started steps as an interactive run, with the record of the library configuration. What the window
    still shows of an older run goes first."""
    clear_display = getattr(main, 'clear_run_display', None)
    if clear_display is not None:
        clear_display()
    try:
        capture(main, config.project, manifest=library_manifest(main, config))
    except Exception as exc:                       # like capture: a record that cannot be built leaves the run NOT RECORDED, it does not stop it
        main.message('WARNING', f'Run manifest {NOT_RECORDED}: {exc}')
        main.active_run = ActiveRun(CAPTURED, None, ignored=tuple(getattr(main, '_run_gate_ignored', ())), previous=main.active_run)
    main.active_run.library = True
    started(main)


def library_finished(main, folder, state):
    """The library run ended (done_run): its record and result are sealed like an interactive run's, from the run folder's own files. The side file
    is named by the run_id of the library's manifest.json and sits beside the run folder (never inside it: the library hashes every file there)."""
    run = main.active_run
    if not run.library or run.state != RUNNING:
        return
    rows, info = [], {}
    if folder is not None:
        folder = Path(folder)
        try:
            from marine_sat_sim.application.replay import Replay
            library_manifest = json.loads((folder/'manifest.json').read_text(encoding='utf-8'))
            metadata = json.loads((folder/'metadata.json').read_text(encoding='utf-8')) if (folder/'metadata.json').is_file() else {}
            info = dict(metadata, run_id=library_manifest.get('run_id'), timestamp_utc=library_manifest.get('timestamp_utc'),
                        identities=library_manifest.get('identities'))
            if state == COMPLETED:
                rows = Replay.load(folder/'results.csv').rows
        except Exception as exc:
            main.message('WARNING', f'Library run files not readable for the record: {exc}')
    run.state = state
    try:
        _record_terminal(main, run, state, (rows, info, folder))
    except Exception as exc:
        main.message('WARNING', f'Run record not completed: {exc}')
    _refresh(main)


def record_experiment(job):
    """Installed / candidate component experiment: one record per side beside its experiment folder, in _run_manifests (a batch owns its run folders). There is
    no requirement claim here: a transient software comparison. Returns the side files."""
    paths = []
    for store in job.stores:
        final = run_manifest.finalize(run_manifest.build(store.experiment.baseline.project, end_time=job.duration_s),
                                      dict(run_id=store.experiment.id, run_state=COMPLETED), run_folder=store.folder)
        path = sidecar_path(store.folder, store.experiment.id)
        paths.append(run_manifest.write_sidecar(dict(final, sidecar_path=str(path)), path))
    return paths


def clear(main):
    """Reset and every project install. The panel keeps its analysis only across its own APPLY DESIGN / REVERT."""
    main.active_run = ActiveRun()
    _invalidate(main, 'RESET OR PROJECT CHANGE')
    _refresh(main)


def run_id_of(path, metadata):
    """Run id of a replayed results file: its metadata's, else the manifest.json of its folder, where a Component Library run keeps it."""
    run_id = (metadata or {}).get('run_id')
    if run_id:
        return run_id
    try:
        data = json.loads((Path(path).parent/'manifest.json').read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None
    return data.get('run_id') if isinstance(data, dict) else None


def read_record(path, metadata):
    """(side file, its manifest dict) of the replayed run, or (None, None). A file of another run is not this run's record."""
    run_id = run_id_of(path, metadata)
    file = sidecar_path(Path(path).parent, run_id)
    data = None if file is None else run_manifest.read_sidecar(file)
    run = (data or {}).get('run')
    if data is None or not isinstance(run, dict) or run.get('run_id') != run_id:
        return None, None
    if 'result' in data and run_manifest.verified_result(data) is None:
        data = dict(data, result=NO_RESULT)
    problem = run_manifest.run_record_problem(data)
    return file, data if problem is None else dict(data, result=NO_RESULT, drive_problem=problem)


def record_problem(path, metadata):
    """Why a replay reads NOT RECORDED although a side file exists beside its run; None = there is none, or it is usable. The replay stays fail closed."""
    run_id = run_id_of(path, metadata)
    file = sidecar_path(Path(path).parent, run_id)
    if file is None or not file.is_file():
        return None
    try:
        raw = json.loads(file.read_text(encoding='utf-8'))
    except (OSError, ValueError) as exc:
        return f'{file.name} is not readable JSON ({type(exc).__name__})'
    if not isinstance(raw, dict):
        return f'{file.name} does not hold a run record (a JSON object is required)'
    if raw.get('schema') != run_manifest.SCHEMA:
        return f"{file.name} has schema {raw.get('schema')!r}, not {run_manifest.SCHEMA!r}"
    missing = [key for key in run_manifest.ID_FIELDS if key not in raw]
    if missing:
        return f"{file.name} lacks {', '.join(missing)}"
    if run_manifest.read_sidecar(file) is None:
        return f'{file.name} does not match its own manifest_id (edited or damaged)'
    run = raw.get('run')
    if not isinstance(run, dict):
        return f"{file.name} has \"run\" = {type(run).__name__}, the run block (an object) is missing"
    if run.get('run_id') != run_id:
        return f"{file.name} belongs to run {run.get('run_id')!r}, not {run_id!r}"
    return None


def overlay_record(project, record):
    """The replay's visual project gets the drive and the requirement of its side file. Without one it keeps none: the current project's
    would be shown as the run's."""
    _, data = record
    project.display = dict({key: value for key, value in project.display.items() if key not in RECORD_KEYS},
                           **deepcopy((data or {}).get('display_keys') or {}))


def replay_loaded(main, path, metadata, record=None):
    """REPLAY with the side file of that run, else NOT RECORDED."""
    file, data = read_record(path, metadata) if record is None else record
    rows = getattr(getattr(main, 'replay', None), 'rows', None)       # main sets the replay before this call: the rows re-check and classify the sealed result
    main.active_run = ActiveRun(REPLAY, data, None if data is None else
                                run_verdict.display_result(run_verdict.stored_result(data, run_manifest.verified_result(data)), rows, data,
                                                           partner_source(data, run_dirs(main, Path(path).parent))), file)
    _invalidate(main, 'REPLAY')
    _refresh(main)


def run_requirement_deg(main):
    """Requirement of the run on screen, else of the last run on record, from its manifest (0 = not defined or not recorded); None = neither exists. What the box holds
    now is no requirement of a run that ended."""
    run = getattr(main, 'active_run', None)
    if run is None:
        return None
    if run.state == NONE:
        last = _last_run(main)
        return None if last is None else _manifest_deg(last) or 0.
    return _manifest_deg(run.manifest) or 0.


def _manifest_view(manifest):
    return manifest.to_dict() if hasattr(manifest, 'to_dict') else manifest


def run_record(main):
    """Manifest dict of the run on screen, else of the last run stored in the project; None = NOT RECORDED."""
    run = getattr(main, 'active_run', None)
    if run is not None and run.state != NONE:
        return _manifest_view(run.manifest)
    return _last_run(main)


def run_key(main):
    """(manifest_id, run_id) of that run; None when no record exists. A run still going has no run_id in its record yet."""
    record = run_record(main)
    if not record:
        return None
    info = record.get('run')
    return record.get('manifest_id'), info.get('run_id') if isinstance(info, dict) else None


def run_result(main):
    """Result of that run, vouched for: the one held in memory or the digest-checked stored one; None = NOT RECORDED."""
    run = getattr(main, 'active_run', None)
    if run is not None and run.state != NONE:
        return run.result
    result = (_last_run(main) or {}).get('result')
    return result if isinstance(result, dict) and result.get('status') is not None else None


def export_record(main):
    """What an export states about the run its rows came from. NOT RECORDED is written out, never left blank."""
    record = run_record(main) or {}
    run = getattr(main, 'active_run', None)
    side_file = (run.sidecar if run is not None and run.state != NONE else None) or record.get('sidecar_path')
    out = dict(manifest_id=record.get('manifest_id') or NOT_RECORDED, requirement=run_manifest.requirement_label(record or None),
               result=run_result(main) or NOT_RECORDED, sidecar_path=str(side_file) if side_file else NOT_RECORDED)
    if record.get('core_metadata_note'):
        out['core_metadata_note'] = record['core_metadata_note']
    label = run_manifest.diagnostic_label(record or None)
    if label:
        out['diagnostic_label'] = label
    if run_manifest.research_aid_label(record or None):
        out['research_aid_label'] = run_manifest.research_aid_label(record)
    return out


def _manifest_deg(manifest):
    label = run_manifest.requirement_label(manifest)
    return None if label in (NOT_RECORDED, NOT_DEFINED_LABEL) else float(_manifest_view(manifest)['requirement']['deg'])


def result_colour(result):
    """A MET of a run without a sensor attitude is no green: amber, like every other non-verdict."""
    status = (result or {}).get('status')
    return RESULT_OTHER_COLOUR if (result or {}).get('diagnostic') or (result or {}).get('seal_note') else RESULT_COLOUR.get(status, RESULT_OTHER_COLOUR)


def drive_run_note(main):
    """What a finished run says about the active drive, for the drive status line; None while no completed run carries this configuration.
    SIZED (catalogue numbers fit a demand) and RUN VERIFIED (a completed run met the requirement) are different claims."""
    run = main.active_run
    if run.state in IN_PROGRESS:
        return None
    if run.state == REPLAY:
        record, result = _manifest_view(run.manifest), run.result
    else:
        record = _last_run(main); result = (record or {}).get('result')
        current = getattr(getattr(main, 'active_config_strip', None), 'current', None)
        if not record or not current or record.get('manifest_id') != current.get('manifest_id') or record.get('side_file_missing'):
            return None
    if not record or (record.get('run') or {}).get('status') != COMPLETED or not isinstance(result, dict) or result.get('status') is None:
        return None
    if result.get('diagnostic'):
        return f'NOT RUN VERIFIED · {run_verdict.DIAGNOSTIC_TEXT}'
    if result.get('seal_note'):
        return f"NOT RUN VERIFIED · {result['seal_note']}"
    if result['status'] == run_verdict.MET:
        return f"RUN VERIFIED: REQUIREMENT {result.get('requirement_label')} MET"
    if result['status'] == run_verdict.NOT_MET:
        return f"NOT RUN VERIFIED · RUN RESULT: REQUIREMENT {result.get('requirement_label')} NOT MET"
    return 'NOT RUN VERIFIED · RUN NOT EVALUATED'


def hud_view(run, current=None):
    """What the 3D view shows for the run on screen, from its record alone; None with no run on screen. current = the active configuration
    (strip): a finished run whose configuration is no longer the active one is a PREVIOUS RUN, named with the conditions it ran under, so its
    result does not stand next to a wind or sea that were applied after it."""
    if run.state == NONE:
        return None
    label = run_manifest.requirement_label(run.manifest)
    requirement = f'REQUIREMENT {label}' + ('' if label in (NOT_RECORDED, NOT_DEFINED_LABEL) else ' (USER)')
    finished = run.state in TERMINAL or run.state == REPLAY
    status = (run.result or {}).get('status')
    record = _manifest_view(run.manifest) or {}
    previous = bool(finished and run.state != REPLAY and current and record.get('manifest_id') and current.get('manifest_id') != record.get('manifest_id'))
    heading = f"PREVIOUS RUN RESULT ({run_manifest.conditions_label(record)})" if previous else 'RUN RESULT'
    return dict(requirement=requirement, requirement_deg=_manifest_deg(run.manifest), status=status, manifest_id=record.get('manifest_id'),
                result=run_verdict.result_line(run.result, heading, with_next=False, with_reason=False) if finished else None,
                colour=(PREVIOUS_COLOUR if previous else result_colour(run.result)) if finished else None, diagnostic=run_manifest.diagnostic_label(record or None), research=run_manifest.research_aid_label(record or None),
                drive_line=f'DRIVE {NOT_RECORDED}' if run.state == REPLAY and (run.manifest is None or record.get('drive_problem')) else run_manifest.library_drive_line(record or None))


def stored_rows(path):
    """Rows of a run's results.csv, parsed as application/replay.Replay.load parses them; None when the file is missing or not such a table."""
    import csv
    try:
        with Path(path).open(encoding='utf-8', newline='') as stream:
            rows = [{k: (v == 'True' if v in ('True', 'False') else float(v)) for k, v in row.items()} for row in csv.DictReader(stream)]
    except (OSError, TypeError, ValueError, csv.Error):
        return None
    return rows if rows and 'time_s' in rows[0] and 'pointing_error_deg' in rows[0] else None


def write_result_report(folder):
    """<run_id>.result.md beside the side file of that run folder: requirement and result from the manifest. report.md stays the core report,
    byte for byte. None without a side file."""
    folder = Path(folder)
    file, data = read_record(folder/'results.csv', dict(run_id=run_id_of(folder/'results.csv', None) or folder.name))
    if file is None:
        return None
    raw = run_manifest.read_sidecar(file)                 # a report of an old side file keeps its text, marked: only a digest that fails blanks it
    sealed = 'result_hash' in raw
    problem = data.get('drive_problem')                   # the record the screen does not believe vouches for no result in a file either
    body = NO_RESULT if problem else run_verdict.stored_result(raw, run_manifest.verified_result(raw) if sealed else raw.get('result'))     # unsealed: the same rules
    partners = partner_source(raw, run_dirs(None, folder))
    if run_verdict.rows_needed(body, raw) or (isinstance(body, dict) and body.get('status') == run_verdict.MET):     # judged and classified by the run's own rows
        body = run_verdict.display_result(body, stored_rows(folder/'results.csv'), raw, partners)
    elif run_verdict.partner_pending(body):
        body = run_verdict.display_result(body, None, raw, partners)
    path = file.with_suffix('.result.md')
    path.write_text('\n'.join((f"# Run result {data['run']['run_id']}", '', f'- Requirement: {run_manifest.requirement_label(data)}',
                               f'- Configuration: {summary_line(data)}',
                               *((f'- Estimator: AIDED_CF — {aid}',) if (aid := run_manifest.estimator_aid_label(data)) else ()),
                               *((f'- Estimator: {label}',) if (label := run_manifest.diagnostic_label(data)) and label != aid else ()),
                               *((f'- Estimator: SENSOR_AIDED_CF — {label}',) if (label := run_manifest.research_aid_label(data)) else ()),
                               *((f"- {data['core_metadata_note']}",) if data.get('core_metadata_note') else ()),
                               *(('- Result record: UNSEALED, no digest: nothing vouches for this result',) if not sealed and not problem else ()),
                               *((f'- Result record: {DRIVE_NOT_RECORDED} ({problem}): nothing vouches for this result',) if problem else ()),
                               f'- Manifest: {data["manifest_id"]}', '', run_verdict.detail_text(body), '')),
                    encoding='utf-8')
    return path


def stored_estimator_label(folder):
    """The estimator display wording stored with a run (hook label estimator_display_label of metadata.json; present for an AIDED_CF with
    the ideal aid: IDEAL TRUTH-DERIVED AID — DIAGNOSTIC / NOT A SENSOR), else None."""
    try:
        metadata = json.loads((Path(folder)/'metadata.json').read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None
    advanced = metadata.get('advanced') if isinstance(metadata, dict) else None
    labels = advanced.get('hook_labels') if isinstance(advanced, dict) else None
    text = labels.get('estimator_display_label') if isinstance(labels, dict) else None
    return text if isinstance(text, str) and text else None


def estimator_header(baseline, candidate):
    """Lines placed above the stored run comparison: the estimator display label of each run that has one ('' when neither has)."""
    rows = [f'  {name}: {text}' for name, text in (('baseline ', stored_estimator_label(baseline)), ('candidate', stored_estimator_label(candidate))) if text]
    return ('ESTIMATOR (display label)\n' + '\n'.join(rows) + '\n\n') if rows else ''


def append_estimator_aid(folder, report):
    """Adds the estimator display label to report.md of a run that has one (the core / ADVANCED report text itself is unchanged)."""
    text = stored_estimator_label(folder)
    if text:
        with open(report, 'a', encoding='utf-8') as fh:
            fh.write(f'\n- Estimator (display label): {text}\n')


def _side_file_missing(record):
    path = record.get('sidecar_path')
    try:
        return bool(path) and not Path(path).is_file()
    except (OSError, TypeError, ValueError):
        return True


def _last_run(main):
    """The run record of the project, as far as it can be trusted: its result only with a matching digest, and the state of its side file."""
    record = (getattr(getattr(main, 'project', None), 'display', None) or {}).get(LAST_RUN_KEY)
    if not isinstance(record, dict):
        return None
    view = dict(record, side_file_missing=_side_file_missing(record))
    if 'result' in record:
        view['result'] = NO_RESULT if run_manifest.verified_result(record) is None else run_verdict.stored_result(record, record['result'])
    problem = run_manifest.run_record_problem(record)
    if problem:                                    # the run keeps its identity; what it says about a drive and a result does not stand
        view.update(result=NO_RESULT, drive_problem=problem, record_altered=problem.startswith('manifest_id '))
    elif 'result' in record:
        view['result'] = shown_result(main, record, view['result'])
    return view


SHOWN_CACHE_MAX = 16          # presentation cache: displayed results of results files already read (one entry per file version and record)
_SHOWN = {}


def _shown_key(record):
    return record.get('manifest_id'), (record.get('run') or {}).get('run_id'), record.get('result_hash')


def _results_file(record):
    """results.csv of the record's run folder (run.run_folder), None when the record names no folder."""
    folder = (record.get('run') or {}).get('run_folder')
    try:
        return Path(folder)/'results.csv' if folder else None
    except (TypeError, ValueError):
        return None


def shown_result(main, record, result):
    """What the surfaces show for the result of a record (run_verdict.display_result) with the rows of that run when they are reachable: those of the run that
    ended in this session (finish keeps them), else its results.csv on disk, read once per file version; and with the IDEAL_UPPER_BOUND partners of the run
    folders (partners_for), read again only when a side file is added. No rows: the stored split, an ADVANCED MET sealed before the violation check named so."""
    pending = run_verdict.partner_pending(result)
    if not run_verdict.rows_needed(result, record) and not pending:
        return result
    key = _shown_key(record)
    kept = getattr(main, '_shown_result', None)
    if isinstance(kept, tuple) and kept[0] == key and not pending:
        return kept[1]
    dirs = run_dirs(main, _record_folder(record))
    partners, stamp = partner_source(record, dirs), _partner_stamp(dirs)
    path = None if pending else _results_file(record)
    try:
        stat = path.stat() if path is not None and path.is_file() else None
    except OSError:
        stat = None
    cache = (str(path), stat.st_mtime_ns if stat else None, stat.st_size if stat else None, key, stamp)
    if cache not in _SHOWN:
        if len(_SHOWN) >= SHOWN_CACHE_MAX:
            _SHOWN.pop(next(iter(_SHOWN)))
        _SHOWN[cache] = run_verdict.display_result(result, stored_rows(path) if stat else None, record, partners)
    return _SHOWN[cache]


# ------------------------------------------------------------------------------------------------ IDEAL_UPPER_BOUND partners (failure_class, DESIGN §4)
PARTNER_CACHE_MAX = 16
_PARTNERS = {}


def _record_folder(record):
    folder = ((_manifest_view(record) or {}).get('run') or {}).get('run_folder') if isinstance(_manifest_view(record), dict) else None
    return Path(folder) if folder else None


def run_dirs(main, folder=None):
    """Folders that hold this session's run folders: the parent of `folder` (a run folder), of the controller's last run and of a replayed run."""
    out = []
    for run_folder in (folder, getattr(getattr(main, 'controller', None), 'run_folder', None), getattr(main, 'replay_folder', None)):
        try:
            parent = Path(run_folder).parent if run_folder else None
        except (TypeError, ValueError):
            parent = None
        if parent is not None and parent not in out:
            out.append(parent)
    return out


def _manifest_dirs(search_dirs):
    out = []
    for folder in search_dirs or ():
        folder = Path(folder)
        side = folder if folder.name == MANIFEST_DIR else folder/MANIFEST_DIR
        if side.is_dir() and side not in out:
            out.append(side)
    return out


def _partner_stamp(search_dirs):
    """(folder, mtime) of every side-file folder: a side file written there changes it."""
    stamp = []
    for side in _manifest_dirs(search_dirs):
        try:
            stamp.append((str(side), side.stat().st_mtime_ns))
        except OSError:
            continue
    return tuple(stamp)


def partners_for(record, search_dirs):
    """IDEAL_UPPER_BOUND partner records of `record` among the run records (side files of MANIFEST_DIR) under `search_dirs` (folders holding run folders,
    or a MANIFEST_DIR itself): configuration equal except controller and estimator, same seeds (failure_class.partner_problem). Only an ADVANCED record can
    have one (the mode is compared): [] for any other. Unreadable, foreign or altered side files are skipped (run_manifest.read_sidecar); the seal and the
    result are checked by failure_class.find_partner. Read again only when a side-file folder changes."""
    data = _manifest_view(record)
    if not isinstance(data, dict) or data.get('model_mode') != run_manifest.ADVANCED:
        return []
    key = (data.get('manifest_id'), _partner_stamp(search_dirs))
    if key not in _PARTNERS:
        found = []
        for side in _manifest_dirs(search_dirs):
            for file in sorted(side.glob('*.json')):
                other = run_manifest.read_sidecar(file)
                if other is not None and failure_class.is_ideal_upper_bound(other) and failure_class.partner_problem(data, other) is None:
                    found.append(other)
        if len(_PARTNERS) >= PARTNER_CACHE_MAX:
            _PARTNERS.pop(next(iter(_PARTNERS)))
        _PARTNERS[key] = found
    return list(_PARTNERS[key])


def partner_source(record, search_dirs):
    """partners_for as a callable: read only when a servo loss needs a partner (run_verdict.display_result, failure_class.find_partner)."""
    return lambda: partners_for(record, search_dirs)


def project_warnings(main):
    """What an opened project holds and no run will use, or a record that does not vouch for itself: said once at install, each also stays on its own surface."""
    from marine_sat_sim.drive_design.apply import ignored_overrides
    ignored = ignored_overrides(main.project)
    if ignored:
        main.message('WARNING', f"{run_manifest.OVERRIDES_IGNORED}: {', '.join(ignored)}: the DRIVE DESIGN record binds these roles, so these values of the file do not reach a run")
    last = _last_run(main)
    if (last or {}).get('drive_problem'):
        word = RECORD_ALTERED if last.get('record_altered') else DRIVE_NOT_RECORDED
        main.message('WARNING', f"{word}: the record of run {(last.get('run') or {}).get('run_id')} disagrees with itself ({last['drive_problem']}): its result is not trusted")


# ------------------------------------------------------------------------------------------------ strip
def strip_model(run, current, pending, last):
    """What the strip shows; a pure function of the run state, the active configuration, the pending sources and the last run record."""
    model = dict(status=NEW_RUN_NEEDED, kind='warn', summary=summary_line(current), result=None, result_status=None, heading='RESULT', next_step=None)
    if run.state in IN_PROGRESS:
        return dict(model, status=RUN_IN_PROGRESS, kind='info', summary=summary_line(run.manifest))
    if run.state == REPLAY:
        return dict(model, status='REPLAY', kind='info', summary=summary_line(run.manifest), result=run.result or NO_RESULT,
                    result_status=(run.result or {}).get('status'))
    same = bool(last and current and last.get('manifest_id') == (current or {}).get('manifest_id'))
    completed = ((last or {}).get('run') or {}).get('status') == COMPLETED
    if pending:
        model.update(status='PENDING EDITS: ' + ', '.join(pending), kind='pending')
    elif (last or {}).get('drive_problem'):
        model.update(status=RECORD_ALTERED if last.get('record_altered') else DRIVE_NOT_RECORDED, kind='warn')
    elif (last or {}).get('side_file_missing'):
        model.update(status=SIDE_FILE_MISSING, kind='warn')
    elif same and completed and isinstance((last or {}).get('result'), dict) and last['result'].get('status') is None:
        model.update(status=RESULT_NOT_RECORDED, kind='warn')          # a run happened with this configuration, and nothing vouches for what it said
    elif same and completed:
        model.update(status=ACTIVE_IS_LAST_RUN, kind='ok')
    result = (last or {}).get('result')
    if isinstance(result, dict):
        model.update(result=result, result_status=result.get('status'), heading='RESULT' if same else 'PREVIOUS RUN',
                     next_step=run_verdict.shown_next_step(result) if same else None)      # a failure class not caused by the drive: its own step
    return model


class _ElidedLabel(QLabel):
    def __init__(self, name):
        super().__init__(); self.setObjectName(name); self.full_text = ''
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)

    def set_full_text(self, text, tooltip):
        self.full_text = text; self.setToolTip(tooltip); self._elide()

    def resizeEvent(self, event):
        super().resizeEvent(event); self._elide()

    def _elide(self):
        self.setText(self.fontMetrics().elidedText(self.full_text, Qt.TextElideMode.ElideRight, max(1, self.width())))


class ActiveConfigStrip(QWidget):
    def __init__(self, main):
        super().__init__(); self.main = main; self.setObjectName('activeConfigStrip')
        self.current = None; self.pending = []; self.model = {}; self.info_cell = None; self._colours = {}
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.row = QHBoxLayout(self); self.row.setContentsMargins(6, 0, 6, 0); self.row.setSpacing(10)
        self.status = QLabel(); self.status.setObjectName('activeConfigStatus')
        self.summary = _ElidedLabel('activeConfigSummary'); self.result = _ElidedLabel('activeConfigResult')
        self.tag = QLabel(); self.tag.setObjectName('activeConfigTag'); self.tag.hide()          # a label no elision may cut (RESEARCH / SYNTHETIC AID)
        self.next = QToolButton(); self.next.setObjectName('activeConfigNext'); self.next.setCursor(Qt.CursorShape.PointingHandCursor)
        self.next.clicked.connect(lambda: main.safe(self.open_next)); self.next.hide()
        self.row.addWidget(self.status); self.row.addWidget(self.tag); self.row.addWidget(self.summary, 5); self.row.addWidget(self.result, 6); self.row.addWidget(self.next)
        self._build_timer = QTimer(self); self._build_timer.setSingleShot(True); self._build_timer.setInterval(0); self._build_timer.timeout.connect(self.refresh)
        self._poll_timer = QTimer(self); self._poll_timer.setInterval(POLL_MS); self._poll_timer.timeout.connect(self.poll); self._poll_timer.start()

    # ---------------------------------------------------------------- public
    def schedule(self):
        """Coalesced refresh: one mark_dirty burst costs one build()."""
        self._build_timer.start()

    def refresh(self, push=True):
        self._build_timer.stop()
        if self.main.active_run.state not in IN_PROGRESS:
            self.current = self._build(); self.pending = self._read_pending()
        self.render()
        if push and self.main.active_run.state not in IN_PROGRESS:
            push_hud(self.main)

    def poll(self):
        """Typed values change no project field, so they reach no mark_dirty. Reads widgets only."""
        if self.main.active_run.state in IN_PROGRESS:
            return
        sources = self._read_pending()
        if sources != self.pending:
            self.pending = sources; self.render()

    def adopt_info(self, box, labels):
        """Moves the page's info row here. responsive.py keeps driving these labels (visibility, text, elide)."""
        cell = QWidget(); cell.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
        row = QHBoxLayout(cell); row.setContentsMargins(0, 0, 0, 0); row.setSpacing(0)
        for label in labels:
            box.removeWidget(label); label.setWordWrap(False); label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
            row.addWidget(label)
        self.row.addWidget(cell, 3); self.info_cell = cell; self.info_text = labels[0]

    # ---------------------------------------------------------------- render
    def _read_pending(self):
        """A display problem stops the polling, not the application. The gate reads the same sources and refuses on its own."""
        try:
            return pending_sources(self.main)
        except Exception as exc:
            self.main.message('WARNING', f'Pending edits unreadable: {exc}'); self._poll_timer.stop()
            return self.pending

    def _build(self):
        try:
            return active_manifest(self.main).to_dict()
        except Exception as exc:
            self.main.message('WARNING', f'Active configuration unreadable: {exc}')
            return None

    def _colour(self, label, colour, bold=False):
        if self._colours.get(label) != (colour, bold):
            self._colours[label] = (colour, bold)
            label.setStyleSheet(f"color:{colour};" + ('font-weight:600;' if bold else ''))

    def render(self):
        model = self.model = strip_model(self.main.active_run, self.current, self.pending, _last_run(self.main))
        follow = getattr(getattr(self.main, 'drive_design', None), 'next_after_find', None)
        if follow is not None:
            model['next_step'] = follow(model)
        tag = self._research_tag(model)
        self.tag.setText(tag or ''); self.tag.setVisible(bool(tag)); self._colour(self.tag, STATUS_COLOUR['warn'], True)
        self.status.setText(model['status'])
        self._colour(self.status, STATUS_COLOUR[model['kind']], True)
        hint = 'Click: full run manifest, run folder and side file'
        self.status.setToolTip(hint); self.summary.set_full_text(model['summary'], f"{model['summary']}\n{hint}")
        self.summary.setMaximumWidth(self.summary.fontMetrics().horizontalAdvance(model['summary']) + 8)      # the room left goes to the result
        result = model['result']
        if model['status'] == RUN_IN_PROGRESS or result is None:
            self.result.set_full_text('', ''); self.result.hide()
        else:
            self.result.set_full_text(run_verdict.result_line(result, model['heading'], with_next=False), run_verdict.detail_text(result))
            self.result.show()
            colour = PREVIOUS_COLOUR if model['heading'] != 'RESULT' else result_colour(result)
            self._colour(self.result, colour, True)
        self.next.setVisible(bool(model['next_step']))
        self.next.setText(f"NEXT: {model['next_step']}" if model['next_step'] else '')
        self._fit_info()

    def _research_tag(self, model):
        """The label of the run on screen, else of the result shown, else of the active configuration."""
        run = self.main.active_run
        record = _manifest_view(run.manifest) if run.state in IN_PROGRESS or run.state == REPLAY else self.current
        return run_manifest.research_aid_label(record or None) or (model.get('result') or {}).get('research_aid')

    def _fit_info(self):
        if self.info_cell is not None:
            self.info_cell.setVisible(self.result.isHidden() or self.width() >= INFO_BESIDE_RESULT_MIN_PX)
            self.info_text.setToolTip(self.info_text.text())

    def resizeEvent(self, event):
        super().resizeEvent(event); self._fit_info()

    def mousePressEvent(self, event):
        event.accept()

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton and self.rect().contains(event.position().toPoint()):
            self.main.safe(lambda: show_manifest(self.main))

    def open_next(self):
        step = self.model.get('next_step')
        if step == run_verdict.REVIEW_ESTIMATOR:
            self.main.advanced_dock.show(); self.main.advanced_dock.raise_()
            panel = getattr(self.main, 'advanced_panel', None)
            if hasattr(panel, 'review_estimator'):
                panel.review_estimator()               # the estimator choice in view and focused; HISTORICAL mode says what to switch
        elif step in failure_class.LAB_NEXT_STEPS:     # controller, ideal upper bound, numerics, travel, wind validity: the ADVANCED panel holds them
            self.main.advanced_dock.show(); self.main.advanced_dock.raise_()
        elif step in (run_verdict.EVALUATE_ADVANCED, run_verdict.SELECT_AXIS_MOTOR):
            self.main.advanced_dock.show(); self.main.advanced_dock.raise_()
            panel = getattr(self.main, 'advanced_panel', None)
            target = panel.findChild(QComboBox, 'azMotorAdv' if step == run_verdict.SELECT_AXIS_MOTOR else 'advancedModeToggle') if panel is not None else None
            if target is not None:
                target.setFocus()
        elif step == run_verdict.RUN_LONGER:
            self.main.duration.setFocus(); self.main.duration.selectAll()
        elif step == APPLY_DESIGN_STEP:
            self.main.show_bottom_panel(self.main.drive_dock); self.main.drive_design.apply_button.setFocus()
        else:
            self.main.show_bottom_panel(self.main.drive_dock)


def manifest_text(main):
    """Every recorded field, the run folder and the side file. NOT RECORDED is written out, never left blank."""
    run = main.active_run; strip = main.active_config_strip
    record = run.manifest.to_dict() if hasattr(run.manifest, 'to_dict') else run.manifest
    if record is None and run.state != REPLAY:
        record = _last_run(main)
    info = (record or {}).get('run') or {}
    sidecar = run.sidecar or (record or {}).get('sidecar_path')
    if (record or {}).get('side_file_missing'):
        sidecar = f'{sidecar} — {SIDE_FILE_MISSING}'
    lines = [f'ACTIVE RUN STATE: {run.state}', f'ACTIVE CONFIGURATION: {summary_line(strip.current)}',
             f"manifest_id: {(strip.current or {}).get('manifest_id', NOT_RECORDED)}", '',
             f'RUN RECORD: {summary_line(record)}', f"RUN FOLDER: {info.get('run_folder') or NOT_RECORDED}", f'SIDE FILE: {sidecar or NOT_RECORDED}']
    if (record or {}).get('ignored_pending'):
        lines.append('IGNORED AT RUN: ' + ' · '.join(record['ignored_pending']))
    if (record or {}).get('drive_problem'):
        lines.append(f"{DRIVE_NOT_RECORDED}: {record['drive_problem']} · the result of this record is not trusted")
    if (record or {}).get('core_metadata_note'):
        lines.append(record['core_metadata_note'])
    resolved = ((record or {}).get('run') or {}).get('resolved')
    if resolved:
        lines += [f"RAN {axis.upper()}: current limit {run_manifest.UNKNOWN if resolved[axis]['current_limit_A'] is None else resolved[axis]['current_limit_A']} A · Kt {resolved[axis]['kt_Nm_A']} N m/A · i {resolved[axis]['ratio']} · "
                  f"voltage limit {resolved[axis]['voltage_limit_V']} V · gains {resolved[axis]['controller_gains']}" for axis in ('az', 'el')]
        lines.append(f"REQUEST AT BUILD (drive.controller_gains): {(record.get('drive') or {}).get('controller_gains')}")
    if isinstance((record or {}).get('result'), dict):            # the result every other surface shows (display_result of the run on screen), never the bare seal
        lines += ['', run_verdict.detail_text(record['result'] if run.state == NONE else run.result if run.result is not None else NO_RESULT)]
    lines += ['', 'RUN RECORD, ALL FIELDS', NOT_RECORDED if record is None else json.dumps(record, indent=2, ensure_ascii=False, sort_keys=True)]
    if strip.current and (record or {}).get('manifest_id') != strip.current.get('manifest_id'):
        lines += ['', 'ACTIVE CONFIGURATION, ALL FIELDS', json.dumps(strip.current, indent=2, ensure_ascii=False, sort_keys=True)]
    return '\n'.join(lines)


def show_manifest(main):
    dialog = getattr(main, 'manifest_dialog', None)
    if dialog is None:
        dialog = main.manifest_dialog = QDialog(main); dialog.setObjectName('runManifestDialog'); dialog.setWindowTitle('Active configuration · run manifest')
        dialog.resize(760, 520); layout = QVBoxLayout(dialog)
        dialog.text = QPlainTextEdit(); dialog.text.setReadOnly(True); dialog.text.setObjectName('runManifestText'); layout.addWidget(dialog.text)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close); buttons.rejected.connect(dialog.close); layout.addWidget(buttons)
    dialog.text.setPlainText(manifest_text(main))
    dialog.show(); dialog.raise_()
    return dialog


def configure(main):
    """After configure_motion (Conditions toolbar) and configure_responsive (the labels of the info row). Row order: workspace.reorder
    appends a toolbar outside DEFAULT_ORDER after conditionsToolbar, on its own row."""
    toolbar = QToolBar('Active configuration', main); toolbar.setObjectName('activeConfigToolbar')
    toolbar.setMovable(False); toolbar.setFloatable(False); toolbar.setFixedHeight(STRIP_HEIGHT_PX); toolbar.setStyleSheet(STRIP_QSS)
    strip = ActiveConfigStrip(main); toolbar.addWidget(strip)
    main.addToolBarBreak(); main.addToolBar(toolbar)
    responsive = getattr(main, 'responsive', None)
    if responsive is not None:
        strip.adopt_info(responsive.box, (responsive.info, responsive.line))
    main.active_config_strip = strip; main.active_config_toolbar = toolbar
    strip.refresh()
    return strip

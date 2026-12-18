"""Central component-workflow state machine (UI ONLY).

Every enabled/disabled decision of the catalog / comparison / installation controls is derived
here from one explicit context, so no widget silently greys another one out. The decision also
carries the reason for every disabled control (shown as tooltip and status line).

States
    NO_SELECTION          no candidate card selected for the target
    INSTALLED_SELECTED    the selected card is the installed component
    CANDIDATE_SELECTED    an executable candidate is selected, compatibility being evaluated
    COMPATIBILITY_UNKNOWN the compatibility evaluation did not produce a verdict
    COMPATIBLE            candidate compatible (incl. conditionally) with the target slot
    INCOMPATIBLE          candidate fails the slot checks
    REFERENCE_ONLY        real product without executable binding (or synthetic reference fixture)
    MODEL_BOUND           real-world verified product with an executable binding, compatible
    INSTALL_READY         install is possible now (COMPATIBLE / MODEL_BOUND and not locked)
    INSTALLING            installation sequence running (transaction open)
    INSTALLED / CANCELLED / ERROR   outcome of the latest installation transaction
"""
from __future__ import annotations
from dataclasses import dataclass, field

STATES = ('NO_SELECTION', 'INSTALLED_SELECTED', 'CANDIDATE_SELECTED', 'COMPATIBILITY_UNKNOWN', 'COMPATIBLE',
          'INCOMPATIBLE', 'REFERENCE_ONLY', 'MODEL_BOUND', 'INSTALL_READY', 'INSTALLING', 'INSTALLED', 'CANCELLED', 'ERROR')
CONTROLS = ('PIN_CANDIDATE_A', 'COMPARE_AB', 'CHECK_COMPATIBILITY', 'INSTALL', 'UNDO_LAST', 'REDO_LAST',
            'SAVE_CONFIGURATION', 'CANCEL_ROLLBACK', 'ADD_CUSTOM_COMPONENT', 'RUN_EXPERIMENT')
CUSTOM_CATEGORIES = ('MOTOR', 'ENCODER', 'IMU', 'CURRENT SENSOR')
EXPERIMENT_TARGETS = ('az_motor', 'el_motor', 'gearbox', 'encoder', 'imu', 'current_sensor')

R_SELECT = 'Select a candidate first.'
R_LOCKED = 'Installation is locked while simulation / replay is running.'
R_INSTALLING = 'Installation in progress — finish or cancel it first.'
R_READONLY = 'Replay configuration is read-only.'


@dataclass
class Context:
    target_id: str | None = None
    target_category: str | None = None
    installed_id: str | None = None
    candidate_id: str | None = None          # executable or synthetic definition id, None for a reference record
    candidate_executable: bool = False
    candidate_real: bool = False             # REAL-WORLD VERIFIED and MODEL-BOUND
    capability: str = ''                     # text for a non-executable definition
    compatibility: str | None = None         # COMPATIBLE / CONDITIONALLY COMPATIBLE / INCOMPATIBLE / UNKNOWN ...
    compatibility_reasons: tuple = ()
    reference: bool = False                  # a real product record without executable binding is selected
    reference_label: str = ''
    reference_missing: tuple = ()
    locked: bool = False
    lock_reason: str = R_LOCKED
    read_only: bool = False
    installing: bool = False
    outcome: str | None = None               # INSTALLED / CANCELLED / ERROR (latest transaction)
    outcome_text: str = ''
    can_undo: bool = False
    can_redo: bool = False
    pinned_id: str | None = None
    dirty: bool = True
    busy: bool = False


@dataclass
class Decision:
    state: str
    summary: str
    controls: dict = field(default_factory=dict)   # name -> (enabled, reason)

    def enabled(self, name):
        return self.controls[name][0]

    def reason(self, name):
        return self.controls[name][1]


def evaluate(c: Context) -> Decision:
    """Pure function: context -> state + per-control enablement with reasons."""
    d = {}
    selected = bool(c.candidate_id) or c.reference
    is_installed = bool(c.candidate_id) and c.candidate_id == c.installed_id
    compatible = c.compatibility in ('COMPATIBLE', 'CONDITIONALLY COMPATIBLE')
    editable = not c.locked and not c.read_only and not c.installing
    edit_block = (R_INSTALLING if c.installing else c.lock_reason if c.locked else R_READONLY if c.read_only else '')

    # ----- state
    if c.installing:
        state = 'INSTALLING'
    elif not selected:
        state = 'NO_SELECTION'
    elif c.reference:
        state = 'REFERENCE_ONLY'
    elif is_installed:
        state = 'INSTALLED_SELECTED'
    elif not c.candidate_executable:
        state = 'REFERENCE_ONLY'
    elif c.compatibility is None or c.compatibility not in ('COMPATIBLE', 'CONDITIONALLY COMPATIBLE', 'INCOMPATIBLE'):
        state = 'COMPATIBILITY_UNKNOWN'
    elif not compatible:
        state = 'INCOMPATIBLE'
    elif editable:
        state = 'INSTALL_READY'
    elif c.candidate_real:
        state = 'MODEL_BOUND'
    else:
        state = 'COMPATIBLE'
    if c.outcome and state in ('INSTALLED_SELECTED', 'NO_SELECTION') and not c.installing:
        state = c.outcome                      # transient outcome shown until the next selection change

    # ----- PIN / COMPARE (read-only comparisons of definitions)
    if c.reference:
        d['PIN_CANDIDATE_A'] = (False, 'Reference-only product: no executable parameter set to pin for A/B comparison.')
    elif not c.candidate_id:
        d['PIN_CANDIDATE_A'] = (False, R_SELECT)
    else:
        d['PIN_CANDIDATE_A'] = (True, 'Pin this candidate as A, then select another candidate for B.')
    if not c.pinned_id:
        d['COMPARE_AB'] = (False, 'Pin candidate A first.')
    elif c.reference or not c.candidate_id:
        d['COMPARE_AB'] = (False, 'Select an executable candidate B (a reference-only product has no parameter set).')
    elif c.pinned_id == c.candidate_id:
        d['COMPARE_AB'] = (False, 'Candidate B is the pinned candidate A — select a different card.')
    else:
        d['COMPARE_AB'] = (True, 'Read-only parameter comparison of A and B (installs nothing).')

    # ----- CHECK COMPATIBILITY (always available for a selection, read-only)
    if not selected:
        d['CHECK_COMPATIBILITY'] = (False, R_SELECT)
    elif c.reference:
        d['CHECK_COMPATIBILITY'] = (True, 'Shows the model-binding report: which executable inputs the datasheet verifies and which are missing.')
    else:
        d['CHECK_COMPATIBILITY'] = (True, 'Role / interfaces / parameters / model / limits of the candidate against the target slot.')

    # ----- INSTALL
    if c.installing:
        d['INSTALL'] = (False, R_INSTALLING)
    elif not selected:
        d['INSTALL'] = (False, R_SELECT)
    elif c.reference:
        missing = ', '.join(c.reference_missing) if c.reference_missing else 'see CHECK COMPATIBILITY'
        d['INSTALL'] = (False, f'Reference-only component cannot be installed ({c.reference_label}). Required model parameters are missing: {missing}.')
    elif is_installed:
        d['INSTALL'] = (False, 'This is the installed component. Select another candidate to replace it.')
    elif not c.candidate_executable:
        d['INSTALL'] = (False, 'Reference-only component cannot be installed: ' + (c.capability or 'model not executable') + '.')
    elif c.compatibility is None or state == 'COMPATIBILITY_UNKNOWN':
        d['INSTALL'] = (False, 'Compatibility has not been checked — the slot evaluation returned no verdict.')
    elif not compatible:
        d['INSTALL'] = (False, 'Component is incompatible with the current target: ' + ('; '.join(c.compatibility_reasons[:3]) or c.compatibility) + '.')
    elif not editable:
        d['INSTALL'] = (False, edit_block)
    else:
        d['INSTALL'] = (True, ('MODEL-BOUND real product · ' if c.candidate_real else '') + 'Replace the installed component (transactional, animated installation).')

    # ----- UNDO / REDO
    if not editable:
        d['UNDO_LAST'] = (False, edit_block); d['REDO_LAST'] = (False, edit_block)
    else:
        d['UNDO_LAST'] = (c.can_undo, 'Reverse the latest component change.' if c.can_undo else 'No component change to undo.')
        d['REDO_LAST'] = (c.can_redo, 'Re-apply the reversed change.' if c.can_redo else 'Nothing to redo — the latest change is applied.')

    # ----- SAVE
    if c.busy:
        d['SAVE_CONFIGURATION'] = (False, 'Wait for the running simulation / replay to stop before saving.')
    elif c.installing:
        d['SAVE_CONFIGURATION'] = (False, R_INSTALLING)
    else:
        d['SAVE_CONFIGURATION'] = (True, 'Save the project (installed components, provenance and layout).' + ('' if c.dirty else ' No unsaved change.'))

    # ----- CANCEL / ROLLBACK
    if c.installing:
        d['CANCEL_ROLLBACK'] = (True, 'Abort the installation; the original configuration is retained.')
    elif selected and not is_installed:
        d['CANCEL_ROLLBACK'] = (True, 'Discard the candidate selection and return to the installed component.')
    else:
        d['CANCEL_ROLLBACK'] = (False, 'Nothing to cancel — the installed component is selected.')

    # ----- ADD CUSTOM
    if not editable:
        d['ADD_CUSTOM_COMPONENT'] = (False, edit_block)
    elif c.target_category not in CUSTOM_CATEGORIES:
        d['ADD_CUSTOM_COMPONENT'] = (False, 'Custom editor supports motors, encoders, IMUs and current sensors (target: %s).' % (c.target_category or '—'))
    else:
        d['ADD_CUSTOM_COMPONENT'] = (True, 'Create a USER PROVIDED variant from the installed template.')

    # ----- EXPERIMENT
    if not editable:
        d['RUN_EXPERIMENT'] = (False, edit_block)
    elif not selected or c.reference or not c.candidate_executable:
        d['RUN_EXPERIMENT'] = (False, 'Select an executable candidate (reference-only products cannot be simulated).')
    elif is_installed:
        d['RUN_EXPERIMENT'] = (False, 'Candidate is the installed component — select a different candidate.')
    elif c.target_id not in EXPERIMENT_TARGETS:
        d['RUN_EXPERIMENT'] = (False, 'Installed/candidate experiments run for motors, gearbox, encoder, IMU and current sensor.')
    elif c.compatibility != 'COMPATIBLE':
        d['RUN_EXPERIMENT'] = (False, 'Candidate must be fully COMPATIBLE for a same-seed experiment.')
    else:
        d['RUN_EXPERIMENT'] = (True, 'Same wave seeds: installed vs candidate; no automatic installation.')

    summary = {
        'NO_SELECTION': 'Select a candidate card for ' + (c.target_id or 'the target') + '.',
        'INSTALLED_SELECTED': 'Installed component selected · pick another card to replace it.',
        'CANDIDATE_SELECTED': 'Candidate selected · evaluating compatibility.',
        'COMPATIBILITY_UNKNOWN': 'Compatibility unknown · run CHECK COMPATIBILITY.',
        'COMPATIBLE': 'Compatible candidate · ' + (edit_block or ''),
        'INCOMPATIBLE': 'Incompatible with ' + (c.target_id or 'target') + ': ' + ('; '.join(c.compatibility_reasons[:2]) or ''),
        'REFERENCE_ONLY': 'REFERENCE ONLY · NOT INSTALLABLE · ' + (d['INSTALL'][1] if selected else ''),
        'MODEL_BOUND': 'Model-bound real product · ' + (edit_block or ''),
        'INSTALL_READY': ('MODEL-BOUND real product ready to install.' if c.candidate_real else 'Candidate ready to install.')
                         + (' Conditionally compatible — acknowledgement required.' if c.compatibility == 'CONDITIONALLY COMPATIBLE' else ''),
        'INSTALLING': 'Installation in progress · Skip / Finish or Cancel / Rollback.',
        'INSTALLED': 'INSTALLED · ' + (c.outcome_text or 'configuration committed'),
        'CANCELLED': 'CANCELLED · original configuration retained.',
        'ERROR': 'ERROR · ' + (c.outcome_text or 'installation aborted; original configuration retained'),
    }[state]
    return Decision(state, summary, d)


def matrix():
    """WHEN ENABLED / WHEN DISABLED / WHY DISABLED per control (documentation + test fixture)."""
    return {
        'PIN_CANDIDATE_A': ('an executable/synthetic candidate card is selected', 'no selection or a reference-only product', 'nothing with a parameter set to pin'),
        'COMPARE_AB': ('A pinned and a different executable candidate selected', 'no pin, same card, or reference-only B', 'needs two parameter sets'),
        'CHECK_COMPATIBILITY': ('any card selected (reference cards show the binding report)', 'no selection', R_SELECT),
        'INSTALL': ('compatible executable candidate ≠ installed, not locked, no installation running',
                    'no selection / installed card / reference-only / incompatible / unknown / locked / installing', 'reason shown in tooltip and status line'),
        'UNDO_LAST': ('component history present, latest change applied, editable', 'empty history, reversed state, locked', 'nothing to undo or locked'),
        'REDO_LAST': ('latest change reversed, editable', 'latest change applied, locked', 'nothing to redo or locked'),
        'SAVE_CONFIGURATION': ('idle', 'simulation/replay running or installing', 'wait for idle'),
        'CANCEL_ROLLBACK': ('installing, or a non-installed candidate / reference selected', 'installed component selected', 'nothing to cancel'),
        'ADD_CUSTOM_COMPONENT': ('target is motor / encoder / IMU / current sensor and editable', 'other target category or locked', 'custom editor scope'),
        'RUN_EXPERIMENT': ('fully COMPATIBLE executable candidate ≠ installed for an executable role, editable', 'otherwise', 'same-seed experiment scope'),
    }

"""DRIVE DESIGN panel: torque budget of the last run, FIND SUITABLE DRIVE ranking, explicit APPLY DESIGN /
REVERT, BASELINE vs CANDIDATE comparison and experiment export. Engineering layer only; the scientific
baseline stays reproducible. Nothing is installed automatically.

One run per analysis: last_eval, demands, ranking, per_axis, the budget text and the per-axis RUN WITH THIS DRIVETRAIN line belong to analysed_run
(manifest_id, run_id). A new run, Reset, New, Open and Replay end that binding (invalidate_run, called by gui/run_gate), so the demand envelope spans
one run; FIND analyses the last run itself or says why it cannot. A sizing PASS is a catalogue statement about that demand: SIZED, never RUN VERIFIED.

A run whose failure class (application/failure_class) the drive does not cause (CONTROL, ESTIMATOR, KINEMATIC, NUMERIC, MODEL-VALIDITY, VISIBILITY) still gets
its ranking, but FIND says why the drive is not the cause and selects nothing; a class whose cause is not established (TRAVEL, SERVO NOT SEPARATED, UNKNOWN)
is named beside the selection.

A ranking belongs to its design margin too (ranking_margin): when the box moves it no longer answers the box, APPLY DESIGN refuses it, and the record and the
files carry the margin the sizing was made at. Every surface sizes with the sourced gearbox values (@resolved): the capacity formula is drive_design.sizing.continuous_capacity,
RATED is the binding number and SIMULATED stands beside it."""
from __future__ import annotations
import datetime as _dt
import functools
import threading
from pathlib import Path

from PySide6.QtCore import Qt, Signal, QObject
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton, QComboBox, QFileDialog, QTableWidget,
                               QTableWidgetItem, QTextEdit, QGroupBox, QScrollArea, QAbstractItemView)

from marine_sat_sim.drive_design import apply as da
from marine_sat_sim.drive_design.products import library_candidates, binding_values, with_user_bus, USER_BUS_STATUS
from marine_sat_sim.drive_design.sizing import rank, DESIGN_MARGINS, RESULT_ORDER, per_axis_best, sizing_label, PER_AXIS_LABELS, NO_PER_AXIS, NOT_VERIFIED_BY_RUN
from marine_sat_sim.drive_design.sizing import DEFAULT_CRITERIA, DEFAULT_RANK_BY, MARGIN_NAMES, RANK_KEYS, SIZING_CRITERIA, margin_text, rank_value
from marine_sat_sim.drive_design.demand import envelope
from marine_sat_sim.drive_design.experiment import evaluate_run, compare, spec_from_project, export_rows, metadata, export_experiment, ComparisonCancelled, cancel_comparison
from marine_sat_sim.drive_design import run_context as rc
from marine_sat_sim.application import failure_class as fcm, run_verdict as rv
from marine_sat_sim.application.run_manifest import ADVANCED as ADVANCED_MODE, LIBRARY, NOT_RECORDED, conditions_label, requirement_text, research_aid_label
from marine_sat_sim.drive_design import mechanical_fit as mf
from . import advanced as adv
from .numbers import DecimalSpinBox, announce

WIND_LABEL = 'SYNTHETIC ANTENNA WIND-LOAD MODEL · SOFTWARE-VERIFIED · PHYSICAL VALIDATION PENDING'
RESULT_COLOUR = {'PASS': '#65d69a', 'MARGINAL': '#ffcf80', 'FAIL': '#ff8a80', 'UNVERIFIED': '#9fb3c0'}
FIT_UNKNOWN_COLOUR = '#ffcf80'    # amber: a sizing PASS whose mechanical fit nobody checked is no green result (presentation)
STATE_COLOUR = {'UNVERIFIED': '#ffb74d', 'FAIL': '#ff8a80', 'MODIFIED': '#ffb74d'}       # amber / red text of the ACTIVE DRIVE line (presentation)
CANDIDATE_TEXT = 'CANDIDATE — NOT APPLIED (APPLY DESIGN)'
NO_CANDIDATE_VERIFIED = 'NO CANDIDATE VERIFIED (mechanical fit UNKNOWN on every candidate, no run with this drive; the order below is the sizing rank)'
NOT_RUN_WITH_THIS_DRIVETRAIN = 'NOT RUN WITH THIS DRIVETRAIN'
SIZED_ONLY = 'SIZED, NOT RUN VERIFIED'
HISTORICAL_PATH = 'HISTORICAL PATH'
ADVANCED_NOT_USED = 'ADVANCED SELECTION NOT USED BY THIS COMPARISON'
REQUIREMENT_MAX_DEG = 30.            # range of the box; a project file outside it is refused at load (gui/project_check)
REQUIREMENT_MIN_DECIMALS = 2      # shown at least
REQUIREMENT_MAX_DECIMALS = 6      # kept exactly; the smallest non-zero requirement is therefore 0.000001°, anything finer is refused (box and project file)
COMPARISON_CANCELLED = 'COMPARISON CANCELLED — no result'
RESULT_COLUMN = 11                # 'Result': what the operator reads. Column 1 keeps the bare sizing word (the ranking data), hidden
CAPABILITY_COLUMN = 12            # drive_design.capability state of motor and gearbox with the first reason (appended: earlier column indices unchanged)


def rank_label(key):
    """'torque margin' | … | 'worst gating margin' for a sizing.RANK_KEYS entry."""
    return f'{MARGIN_NAMES[key]} margin' if key in MARGIN_NAMES else 'worst gating margin'


def pair_label(best):
    """sizing_label of a best_pair set: ASSUMED-DEPENDENT when either axis row is."""
    return sizing_label(best['result'], best['az']['mechanical_fit'], None, (best['az'].get('assumed_dependent') or []) + (best['el'].get('assumed_dependent') or []))


def pair_margins(row, rank_by):
    """'torque margin 1.35' (+ the rank key's value when it is another margin) of one axis row of a best_pair set."""
    text = f"torque margin {margin_text(row, 'torque_margin')}"
    if rank_by == 'torque_margin':
        return text
    return text + (f' · {rank_label(rank_by)} {rank_value(row, rank_by):.2f}' if rank_by == 'worst' else f' · {rank_label(rank_by)} {margin_text(row, rank_by)}')


def capability_text(e):
    """'MOTOR EXECUTABLE · GEARBOX MODEL-BOUND — GEARBOX MODEL-BOUND: <first reason>' of a ranking row (sizing.evaluate carries the capability states)."""
    reasons = e.get('capability_reasons') or []
    return f"MOTOR {e.get('motor_capability') or 'UNKNOWN'} · GEARBOX {e.get('gearbox_capability') or 'UNKNOWN'}" + (f' — {reasons[0]}' if reasons else '')


def resolved(fn):
    """The GUI sizes and evaluates with the sourced gearbox rows of component_bindings.json (products.binding_values); the simulation does not."""
    @functools.wraps(fn)
    def wrapper(*args, **kwargs):
        with binding_values():
            return fn(*args, **kwargs)
    return wrapper


def run_resolved(fn):
    """@resolved on a window that reports runs (gui/run_gate): one capacity on every surface of a run. A host with no run identity is the ran=None path: it reads the catalogue as it stands."""
    @functools.wraps(fn)
    def wrapper(self, *args, **kwargs):
        if getattr(self.main, 'active_run', None) is None:
            return fn(self, *args, **kwargs)
        with binding_values():
            return fn(self, *args, **kwargs)
    return wrapper


@resolved
def status_line(project, run_note=None):
    """One-line HUD text of the active drive for the viewport, e.g.
    'DRIVE UNVERIFIED · gearbox torque rating UNKNOWN · capacity 7.35 N m (current-limited)'. run_note: gui/run_gate.drive_run_note."""
    return da.sized_wording(da.hud_status(project, run_note))


@resolved
def status_state(project):
    """'BASELINE' | 'MODIFIED' | 'VERIFIED' | 'UNVERIFIED' | 'FAIL' of the active drive (colour key for the HUD line)."""
    record = da.active_record(project)
    if record:
        return da.record_verification(record)['state']
    return 'MODIFIED' if da.modified_drive(project) else 'BASELINE'


@resolved
def active_text(project, run_note=None):
    """The ACTIVE DRIVE text. It reads every field of a design record the panel shows: gui/project_check runs it on a file before anything is installed."""
    record = da.active_record(project); cap = da.capacity(project)
    if record:
        bus = da.bus_note(record)
        return (f"ACTIVE DRIVE: {record['label']}\n{da.record_status(record)} · design margin {record['design_margin']:.2f} · continuous capacity AZ {cap['az_available_Nm']:.1f} / EL {cap['el_available_Nm']:.1f} N m · applied {record['applied']}"
                f"\n{status_line(project, run_note)}\n{da.mechanical_fit_line(record)}\n{DriveDesignPanel._attachment_line(project)}" + (f'\n{bus}' if bus else '')
                + _ignored_note(project))
    changed = da.modified_drive(project)
    if changed:
        return (f"ACTIVE DRIVE: {changed['label']} · NOT THE BASELINE: the installed parts run · continuous capacity AZ {cap['az_available_Nm']:.2f} / EL {cap['el_available_Nm']:.2f} N m · "
                f"AZ {changed['axes']['az']['id']} · EL {changed['axes']['el']['id']} · {changed['gearbox']}" + _pid_note(project))
    return f'ACTIVE DRIVE: BASELINE / SYNTHETIC RESEARCH CONFIGURATION (3 A × Kt 0.2 N m/A × i 10 ≈ {cap["az_available_Nm"]:.0f} N m continuous per axis, 24 V, lossless gear) — reproducible evidence, not a design requirement' + _pid_note(project)


def _pid_note(project):
    """A drive without a record runs the fixture PID unless experiment overrides change it: the gains are part of what is active."""
    keys = da.pid_overrides(project)
    return f" · {da.PID_OVERRIDDEN} ({', '.join(keys)})" if keys else ''


def _ignored_note(project):
    """Overrides a file holds beside a record: they do not reach the run, and the record line alone would not say it."""
    ignored = da.ignored_overrides(project)
    return f"\n{da.OVERRIDES_IGNORED}: {', '.join(ignored)}: the DRIVE DESIGN record binds these roles, so these values do not reach a run" if ignored else ''


class _Worker(QObject):
    done = Signal(object)
    failed = Signal(str)
    cancelled = Signal(str)


class DriveDesignPanel(QWidget):
    def __init__(self, main):
        super().__init__(); self.main = main; self.demands = []; self.ranking = None; self.best_set = None; self.last_eval = None; self.comparison = None
        self._demand_keys = {}          # id(rows) -> index in self.demands: the envelope counts RUNS, not button presses (D-11)
        self._run_record = None         # drive-design record active when the analysed rows were produced (set by analyse_last_run / main)
        self._run_rows_id = None
        self._run_requirement = None    # pointing requirement (display) at run start: the criterion the HUD used for those rows
        self.analysed_run = None        # (manifest_id, run_id): the run last_eval, demands, ranking, per_axis and the budget text belong to
        self._keep_analysis = False     # True during this panel's own APPLY DESIGN / REVERT
        self._library_line = None       # the drive line of the Component Library while it is the active configuration (gui/run_gate.push_hud)
        self._worker = None; self._thread = None
        root = QVBoxLayout(self); root.setContentsMargins(6, 6, 6, 6); root.setSpacing(6)
        self.active = QLabel(); self.active.setObjectName('driveActive'); self.active.setWordWrap(True); root.addWidget(self.active)
        model = QLabel(WIND_LABEL); model.setObjectName('windModelLabel'); model.setWordWrap(True); root.addWidget(model)
        row = QHBoxLayout()
        row.addWidget(QLabel('DESIGN MARGIN'))
        self.margin = QComboBox(); self.margin.setObjectName('designMargin')
        for m in DESIGN_MARGINS:
            self.margin.addItem(f'{m:.2f} ×', m)
        self.ranking_margin = None      # the DESIGN MARGIN self.ranking was made at
        self.analysis_margin = None     # the DESIGN MARGIN last_eval was made at
        self.margin.setCurrentIndex(1); self.margin.currentIndexChanged.connect(lambda _i: self._margin_moved()); self.margin.setToolTip('DESIGN MARGIN = PASS threshold on every margin (available / required tracking peak): PASS if ≥ margin, MARGINAL if ≥ 1, FAIL if < 1. '
                                                               'An engineering choice, not a measured safety factor; the start-up peak (t < 0.3 s, ASSUMED window) is reported but not sized against.')
        row.addWidget(self.margin)
        row.addWidget(QLabel('SIZING CRITERIA'))
        self.criteria = QComboBox(); self.criteria.setObjectName('sizingCriteria')
        for name, spec in SIZING_CRITERIA.items():
            self.criteria.addItem(name, name); self.criteria.setItemData(self.criteria.count() - 1, spec['text'], Qt.ItemDataRole.ToolTipRole)
        self.criteria.setCurrentIndex(self.criteria.findData(DEFAULT_CRITERIA)); self.criteria.setToolTip('Decision criteria of every ranking row (drive_design.sizing.SIZING_CRITERIA)')
        self.criteria.currentIndexChanged.connect(lambda _i: self._margin_moved()); row.addWidget(self.criteria)
        row.addWidget(QLabel('RANK BY'))
        self.rank_by = QComboBox(); self.rank_by.setObjectName('rankBy')
        for key in RANK_KEYS:
            self.rank_by.addItem(rank_label(key), key)
        self.rank_by.setCurrentIndex(self.rank_by.findData(DEFAULT_RANK_BY)); self.rank_by.setToolTip('Order inside a result class, highest first; the pair recommendation uses the smaller of AZ and EL')
        self.rank_by.currentIndexChanged.connect(lambda _i: self._margin_moved()); row.addWidget(self.rank_by)
        self.ranking_criteria = None    # (criteria, rank_by) self.ranking was made with
        row.addWidget(QLabel('POINTING ERROR REQUIREMENT'))
        self.requirement = DecimalSpinBox(empty_hint='type 0 for NOT DEFINED', exact_decimals=REQUIREMENT_MAX_DECIMALS, shown_decimals=REQUIREMENT_MIN_DECIMALS)
        self.requirement.setObjectName('pointingRequirement'); self.requirement.setRange(0., REQUIREMENT_MAX_DEG)
        self.requirement.setSingleStep(.25); self.requirement.setSuffix(' °'); self.requirement.setSpecialValueText('NOT DEFINED')
        self.requirement.setToolTip(f'User-defined pointing error requirement (deg). 0 = NOT DEFINED: numerical performance only, no PASS claim. Kept exactly as typed, up to {REQUIREMENT_MAX_DECIMALS} decimals: the smallest value is {10.**-REQUIREMENT_MAX_DECIMALS:.6f}°, a finer one is refused.')
        self.requirement.valueChanged.connect(lambda v: main.safe(lambda: self.set_requirement(v)))
        announce(main, self.requirement, 'POINTING ERROR REQUIREMENT')
        row.addWidget(self.requirement); row.addStretch(); root.addLayout(row)
        bus_row = QHBoxLayout(); bus_row.addWidget(QLabel('USER BUS VOLTAGE'))
        self.user_bus = DecimalSpinBox(); self.user_bus.setObjectName('userBusVoltage'); self.user_bus.setRange(0., 5000.); self.user_bus.setDecimals(1)
        self.user_bus.setSuffix(' V'); self.user_bus.setSpecialValueText('NOT SET (library bus stays ASSUMED)')
        self.user_bus.setToolTip('Bus voltage you enter for the FIND SUITABLE DRIVE ranking of motors whose library bus is ASSUMED (products.with_user_bus: provenance USER). '
                                 'It sizes the ranking only; APPLY DESIGN and runs keep the library bus until it is bound there.')
        self.user_bus.valueChanged.connect(lambda _v: self._user_bus_moved()); bus_row.addWidget(self.user_bus)
        self.user_bus_label = QLabel(); self.user_bus_label.setObjectName('userBusProvenance'); self.user_bus_label.setWordWrap(True)
        bus_row.addWidget(self.user_bus_label, 1); root.addLayout(bus_row); self._user_bus_moved()
        buttons = QHBoxLayout()
        self.analyse = QPushButton('ANALYSE LAST RUN'); self.analyse.setObjectName('analyseRun'); self.analyse.clicked.connect(lambda: main.safe(self.analyse_last_run))
        self.find = QPushButton('FIND SUITABLE DRIVE'); self.find.setObjectName('findDrive'); self.find.clicked.connect(lambda: main.safe(self.find_drive))
        self.apply_button = QPushButton('APPLY DESIGN'); self.apply_button.setObjectName('applyDesign'); self.apply_button.clicked.connect(lambda: main.safe(self.apply_design))
        self.revert = QPushButton('REVERT TO BASELINE'); self.revert.setObjectName('revertDesign'); self.revert.clicked.connect(lambda: main.safe(self.revert_design))
        self.compare_button = QPushButton('COMPARE BASELINE vs CANDIDATE'); self.compare_button.setObjectName('compareDesign'); self.compare_button.clicked.connect(lambda: main.safe(self.compare_designs))
        self.export_button = QPushButton('EXPORT EXPERIMENT'); self.export_button.setObjectName('exportExperiment'); self.export_button.clicked.connect(lambda: main.safe(self.export))
        self.cancel_compare_button = QPushButton('CANCEL COMPARISON'); self.cancel_compare_button.setObjectName('cancelComparison')     # G-058: visible only while comparing
        self.cancel_compare_button.setToolTip('Stops BASELINE vs CANDIDATE at its next solver tick: a cancelled comparison has no result, no partial rows are shown')
        self.cancel_compare_button.clicked.connect(lambda: main.safe(self.cancel)); self.cancel_compare_button.hide()
        for b in (self.analyse, self.find, self.apply_button, self.revert, self.compare_button, self.cancel_compare_button, self.export_button):
            buttons.addWidget(b)
        root.addLayout(buttons)
        per = QHBoxLayout()
        self.per_axis_label = QLabel(); self.per_axis_label.setObjectName('perAxisResult'); self.per_axis_label.setWordWrap(True)
        self.apply_per_axis_button = QPushButton('APPLY PER-AXIS (ADVANCED)'); self.apply_per_axis_button.setObjectName('applyPerAxis')
        self.apply_per_axis_button.clicked.connect(lambda: main.safe(self.apply_per_axis))
        per.addWidget(self.per_axis_label, 1); per.addWidget(self.apply_per_axis_button); root.addLayout(per)
        self.per_axis = None
        sel = QHBoxLayout()
        self.az_motor = QComboBox(); self.el_motor = QComboBox(); self.gearbox = QComboBox()
        for box, name in ((self.az_motor, 'azMotorChoice'), (self.el_motor, 'elMotorChoice'), (self.gearbox, 'gearboxChoice')):
            box.setObjectName(name); box.setMinimumWidth(220)
        motors, gearboxes = library_candidates()
        for m in motors:
            if m.executable:
                self.az_motor.addItem(f'{m.manufacturer} {m.model}', m.id); self.el_motor.addItem(f'{m.manufacturer} {m.model}', m.id)
        for g in gearboxes:                      # the fixture gear too: with the baseline active the box shows the baseline, not a product nobody selected
            if g.executable:
                self.gearbox.addItem(f'{g.manufacturer} {g.model} (i={g.ratio:g})', g.id)
        sel.addWidget(QLabel('AZ motor')); sel.addWidget(self.az_motor); sel.addWidget(QLabel('EL motor')); sel.addWidget(self.el_motor)
        sel.addWidget(QLabel('Gearbox (shared ratio)')); sel.addWidget(self.gearbox)
        self.candidate = QLabel(CANDIDATE_TEXT); self.candidate.setObjectName('driveCandidate'); self.candidate.setStyleSheet('color: #ffb74d; font-weight: bold;')
        self.candidate.hide(); sel.addWidget(self.candidate); sel.addStretch(); root.addLayout(sel)
        self._baseline_boxes = self._box_ids()    # the selection that stands for the baseline drive while no record is applied
        self._synced_boxes = self._baseline_boxes  # the boxes as sync_from_project left them: the reference while no record is applied
        for box in self._boxes():
            box.currentIndexChanged.connect(lambda _i: self._show_candidate())
        self.table = QTableWidget(0, CAPABILITY_COLUMN + 1); self.table.setObjectName('driveRanking')
        self.table.setHorizontalHeaderLabels(['Axis', 'Sizing result', 'Motor', 'Gearbox', 'Ratio', 'Required tracking peak (N m) [×margin]', 'Available cont. (N m)', 'Torque margin (avail/required)', 'Speed margin', 'Current margin', 'Notes', 'Result',
                                              'Capability (motor · gearbox)'])
        self.table.horizontalHeader().moveSection(RESULT_COLUMN, 1); self.table.setColumnHidden(1, True)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows); self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.cellClicked.connect(self._pick_row); self.table.setMinimumHeight(140); root.addWidget(self.table, 2)
        self.budget = QTextEdit(); self.budget.setObjectName('torqueBudget'); self.budget.setReadOnly(True); self.budget.setMinimumHeight(120); root.addWidget(self.budget, 2)
        self.sync_from_project()
        self._show_per_axis()

    # ---------------------------------------------------------------- state
    @resolved
    def sync_from_project(self):
        p = self.main.project; record = da.active_record(p)
        req = float((p.display or {}).get('pointing_requirement_deg') or 0.)
        self.requirement.blockSignals(True)
        self.requirement.setValue(req); self.requirement.blockSignals(False)
        self._show_active()
        # The boxes return to the active drive: a FIND selection that was never applied does not become the reference by a sync (APPLY PER-AXIS, New,
        # Open, REVERT). With no record applied the active drive is the baseline, shown as the boxes' default selection.
        for box, key, default in zip(self._boxes(), ('az_motor', 'el_motor', 'gearbox'), self._baseline_boxes):
            idx = box.findData(record[key] if record else default)
            if idx >= 0: box.setCurrentIndex(idx)
        changed = da.modified_drive(p)
        gear = bool(changed) and (changed['ratio'] != da.BASELINE_GEARBOX.ratio or changed['gearbox'] != da.BASELINE_GEARBOX_DEFINITION)
        self._set_enabled(self.revert, record is not None or gear, f"{changed['label']}: REVERT changes the record and the gear, this drive differs in its motors. Use Undo or Install in the component catalog"
                          if changed else 'no drive design is applied (baseline fixture active)')
        self._synced_boxes = self._box_ids(); self._show_candidate()

    @resolved
    def _show_active(self):
        """The ACTIVE DRIVE text. No box and no requirement here: it also runs when a run ends. While the Component Library is the active configuration a Run uses
        its drive, so that is what this line names."""
        p = self.main.project
        if self._library_line:
            self.active.setProperty('driveState', 'MODIFIED'); self.active.setStyleSheet(f"color: {STATE_COLOUR['MODIFIED']}; font-weight: bold;")
            self.active.setText(f'ACTIVE DRIVE: {self._library_line} · the Component Library is the active configuration: Run uses this drive, not the drive of the project')
            return
        state = status_state(p)
        self.active.setProperty('driveState', state)
        self.active.setStyleSheet(f'color: {STATE_COLOUR[state]}; font-weight: bold;' if state in STATE_COLOUR else '')
        self.active.setText(active_text(p, self._run_note()))
        stored = adv.stored(p)['spec']
        if any((stored.get(a) or {}).get('motor') or (stored.get(a) or {}).get('gear') for a in ('az', 'el')):
            self.active.setText(self.active.text() + '\n' + self._per_axis_selection_line(p))

    def _run_note(self):
        from . import run_gate
        return run_gate.drive_run_note(self.main) if getattr(self.main, 'active_run', None) is not None else None

    def show_library_drive(self, line):
        """gui/run_gate.push_hud: the library's drive line, None when the Component Library is not the active configuration."""
        if line != self._library_line:
            self._library_line = line; self._show_active()

    def show_run_status(self):
        """A run ended: the drive line and the per-axis line now have a run to speak about."""
        self._show_active(); self._show_per_axis()

    # ---------------------------------------------------------------- run binding
    def run_key(self):
        from . import run_gate
        return run_gate.run_key(self.main)

    def _bound(self):
        """True while last_eval belongs to the run on screen (or the last run on record)."""
        return self.last_eval is not None and self.analysed_run == self.run_key()

    def invalidate_run(self, reason, new_run=False):
        """What was derived from a run does not outlive its place on screen. new_run: main reported the drive and the requirement of the run now
        starting (set_run_record) just before this call, so those stay."""
        if self._keep_analysis:
            return
        shown = bool(self.demands) or self.last_eval is not None or self.ranking is not None or self.per_axis is not None or self.comparison is not None
        self.demands = []; self._demand_keys = {}; self.last_eval = None; self.ranking = None; self.best_set = None; self.per_axis = None; self.comparison = None; self.analysed_run = None
        self.ranking_margin = None; self.analysis_margin = None; self.ranking_criteria = None
        if not new_run:
            self._run_record = None; self._run_rows_id = None; self._run_requirement = None
        self.table.setRowCount(0)
        if shown:
            self.budget.setPlainText(f'NO ANALYSIS ON SCREEN · {reason}: the previous analysis, ranking and comparison belonged to another run. ANALYSE LAST RUN or FIND SUITABLE DRIVE works from the run on record.')
        self._show_per_axis()

    # ---------------------------------------------------------------- design margin of the ranking
    def margin_changed(self):
        """True while the box holds another margin than the ranking on screen was made at."""
        return self.ranking is not None and self.ranking_margin is not None and float(self.margin.currentData()) != self.ranking_margin

    def margin_text(self):
        return f'MARGIN CHANGED: RUN FIND AT {float(self.margin.currentData()):.2f} (the ranking on screen was made at {self.ranking_margin:.2f})'

    def sizing_settings(self):
        """(criteria, rank_by) the boxes hold now (drive_design.sizing.SIZING_CRITERIA / RANK_KEYS)."""
        return self.criteria.currentData(), self.rank_by.currentData()

    def criteria_changed(self):
        """True while the boxes hold other sizing criteria or another rank key than the ranking on screen was made with."""
        return self.ranking is not None and self.ranking_criteria is not None and self.sizing_settings() != self.ranking_criteria

    def criteria_text(self):
        criteria, rank_by = self.sizing_settings()
        made = self.ranking_criteria or (None, None)
        return (f'SIZING CRITERIA CHANGED: RUN FIND WITH {criteria}, RANKED BY {rank_label(rank_by)} '
                f'(the ranking on screen was made with {made[0]}, ranked by {rank_label(made[1]) if made[1] else "UNKNOWN"})')

    def _user_bus_moved(self):
        volts = self.user_bus.value()
        if volts > 0:
            from marine_sat_sim.drive_design.capability import capability
            motors, _ = self._candidates()
            sample = next((m for m in motors if m.status.get('V_bus') == USER_BUS_STATUS), None)
            prov = capability(sample)['fields']['V_bus']['provenance'] if sample is not None else 'n/a'
            self.user_bus_label.setText(f'BUS {volts:g} V · provenance {prov} (applied to motors with an ASSUMED library bus)')
        else:
            self.user_bus_label.setText('BUS: library value, ASSUMED where the datasheet gives none')
        if self.ranking is not None:
            self._margin_moved()

    def _candidates(self):
        """library_candidates with the USER bus voltage applied to every motor whose library bus is ASSUMED (capability still decides from drive_design.capability)."""
        motors, gearboxes = library_candidates(); volts = self.user_bus.value()
        if volts > 0:
            motors = [with_user_bus(m, volts) if 'ASSUMED' in str(m.status.get('V_bus')) else m for m in motors]
        return motors, gearboxes

    def _margin_moved(self):
        if self.margin_changed():
            self.main.message('WARNING', self.margin_text())
        if self.criteria_changed():
            self.main.message('WARNING', self.criteria_text())
        strip = getattr(self.main, 'active_config_strip', None)
        if strip is not None:
            strip.schedule()                     # NEXT follows: a ranking at another margin answers nothing yet

    def report_margin(self, record):
        """(margin, source) a file states: what the sizing of this run was made at, never what the box holds now."""
        if self.ranking is not None and self.ranking_margin is not None and self._bound():
            return self.ranking_margin, 'FIND SUITABLE DRIVE ranking of this run'
        if self.analysis_margin is not None and self._bound():
            return self.analysis_margin, 'ANALYSE LAST RUN of this run'
        if (record or {}).get('design_margin') is not None:
            return record['design_margin'], 'design record of this run (APPLY DESIGN)'
        return None, 'NO ANALYSIS OF THIS RUN (ANALYSE LAST RUN or FIND SUITABLE DRIVE)'

    # ---------------------------------------------------------------- pending selection (gui/run_gate)
    def _boxes(self):
        return self.az_motor, self.el_motor, self.gearbox

    def _box_ids(self):
        return tuple(box.currentData() for box in self._boxes())

    def _expected_boxes(self):
        """The boxes matching the applied record. An item the boxes cannot show, or no record at all, keeps the value last synced."""
        record = da.active_record(self.main.project)
        return tuple(record[key] if record and box.findData(record[key]) >= 0 else value
                     for box, key, value in zip(self._boxes(), ('az_motor', 'el_motor', 'gearbox'), self._synced_boxes))

    def _show_candidate(self):
        self.candidate.setVisible(self._box_ids() != self._expected_boxes())

    def pending_edits(self):
        if self._box_ids() == self._expected_boxes():
            return []
        record = da.active_record(self.main.project)
        names = ' · '.join(box.currentText() for box in self._boxes())
        return [f"drive: selected {names} · active {record['label'] if record else 'baseline drive'}"]

    def apply_pending(self):
        self.apply_design()

    def set_editable(self, editable, reason):
        """main.set_locked: the requirement and the drive of a run or a replay on screen are fixed."""
        self._set_enabled(self.requirement, editable, reason); self._set_enabled(self.apply_button, editable, reason)

    def _require_editable(self):
        check = getattr(self.main, 'require_editable', None)
        if check is not None:
            check()

    @staticmethod
    def _set_enabled(widget, enabled, reason):
        """Every disabled control says why (A6-11)."""
        if not widget.toolTip().startswith('Disabled: '):
            widget.setProperty('enabledTip', widget.toolTip())           # remember the normal tooltip once
        widget.setEnabled(bool(enabled))
        widget.setToolTip((widget.property('enabledTip') or '') if enabled else f'Disabled: {reason}')

    def busy(self):
        """True while the BASELINE vs CANDIDATE comparison thread is alive (for main.py to query, A6-19)."""
        return bool(self._thread is not None and self._thread.is_alive())

    def set_run_record(self, record):
        """Hook for main (run start): the drive-design record active when the rows now in data_model were produced, and the
        pointing requirement the HUD judges those rows against (project.display at run start)."""
        self._run_record = record; self._run_rows_id = None
        self._run_requirement = (getattr(self.main.project, 'display', None) or {}).get('pointing_requirement_deg') or 0.

    def set_requirement(self, value):
        p = self.main.project
        try:
            self._require_editable()
        except ValueError:                        # the box must not keep a value the project refused
            self.requirement.blockSignals(True); self.requirement.setValue(float((p.display or {}).get('pointing_requirement_deg') or 0.))
            self.requirement.blockSignals(False)
            raise
        display = dict(p.display)
        if value > 0: display['pointing_requirement_deg'] = float(value)
        else: display.pop('pointing_requirement_deg', None)
        p.display = display; self.main.mark_dirty(); self.main.viewport.install_components(p)
        self.main.message('INFO', f'POINTING ERROR REQUIREMENT {"NOT DEFINED (numerical performance only)" if value <= 0 else f"{requirement_text(value)}° (user-defined; tracking lock judged against it)"}')

    def _recorded_rows(self):
        """Authoritative recorded samples: the loaded replay or the telemetry bus of the last run. The Telemetry
        table model is display-only and refreshed lazily, so it is used only as a last resort."""
        replay = getattr(self.main, 'replay', None); bus = getattr(getattr(self.main, 'controller', None), 'bus', None)
        rows = list(replay.rows) if replay is not None and getattr(replay, 'rows', None) else []
        if not rows and bus is not None and hasattr(bus, 'all_rows'):
            rows = list(bus.all_rows() or [])
        if not rows:
            rows = list(getattr(self.main.data_model, 'rows', []) or [])
        return rows

    def _run_metadata(self):
        """Metadata of the run whose rows are analysed: the loaded replay's, else the controller's last run (model_mode,
        advanced per-axis drivetrain / estimator labels written by AdvancedSimulationController). {} when unknown."""
        replay = getattr(self.main, 'replay', None)
        if replay is not None and getattr(replay, 'rows', None):
            return dict(getattr(replay, 'metadata', None) or {})
        return dict(getattr(getattr(self.main, 'controller', None), 'metadata', None) or {})

    def _refuse_library_run(self, what):
        """Whatever door the run came through: Run, Replay, or the record of the last run after Reset or Reopen. Its parts are no catalogue specs and may differ per axis, so
        nothing here can evaluate them; the project drive must not stand in for them."""
        from . import run_gate
        run = getattr(self.main, 'active_run', None)
        record = run_gate.run_record(self.main) if run is not None else None
        if getattr(run, 'library', False) or ((record or {}).get('drive') or {}).get('source') == LIBRARY:
            raise ValueError(f'{what}: the last run is a Component Library run; its samples stay with the Component Library (its window, its run folder). This panel works from a run of the main Run button.')

    def _rows(self):
        self._refuse_library_run('ANALYSE LAST RUN')
        rows = self._recorded_rows()
        if not rows and self.run_key():
            raise ValueError('ANALYSE LAST RUN: the samples of the last run are no longer on screen (Reset, a project change, APPLY DESIGN and REVERT take them off). Press Run, then ANALYSE LAST RUN.')
        if not rows:
            raise ValueError('No completed run in this session: press Run first, then ANALYSE LAST RUN.')
        return rows

    def _showing_replay(self):
        replay = getattr(self.main, 'replay', None)
        return replay is not None and bool(getattr(replay, 'rows', None))

    def _run_project(self):
        """Project the shown rows belong to: a replay's own, carrying the drive and the requirement of its side file (gui/run_gate.overlay_record), else
        the open project."""
        return (getattr(self.main, 'component_replay_project', None) or self.main.project) if self._showing_replay() else self.main.project

    def _run_drive(self):
        """The drive of the run on screen, from its manifest alone (run_context.drive_of_run). UNRECORDED: no manifest names it. None: there is no run to name: a host that
        reports no runs, or nothing on record at all."""
        from . import run_gate
        if getattr(self.main, 'active_run', None) is None:
            return None
        manifest = run_gate.run_record(self.main)
        if manifest is None and not self._recorded_rows():
            return None
        return rc.drive_of_run(manifest) or rc.UNRECORDED

    def _drive_unknown(self, ran, rows):
        """No manifest names the drive of these rows. ADVANCED metadata names an axis with its own selection; run_context refuses an axis that has none."""
        return ran is rc.UNRECORDED and not rc.is_advanced_run(self._run_metadata(), rows)

    # ---------------------------------------------------------------- actions
    @run_resolved
    def analyse_last_run(self):
        rows = self._rows(); ran = self._run_drive()
        if self._drive_unknown(ran, rows):
            raise ValueError('ANALYSE LAST RUN: DRIVE NOT RECORDED. No run record names the drive that produced these samples, and the open project\'s drive would be evaluated in its place. Replay a run that has its side file, or run again.')
        p = self._run_project(); record = da.active_record(p) if ran is None else ran['record']
        self.analysis_margin = float(self.margin.currentData())
        key = id(rows[0]) if rows else id(rows)      # data_model.rows is replaced per run; its first row object identifies the run
        if self._run_rows_id is None:
            self._run_rows_id = key
        elif self._run_rows_id != key:
            self._run_record = None; self._run_rows_id = key     # new rows since the stored record: unknown unless main calls set_run_record
            self._run_requirement = None
        meta = self._run_metadata()
        try:      # HISTORICAL run: the unchanged evaluate_run; ADVANCED run: the per-axis drivetrain that ran (run metadata)
            ev = rc.evaluate_for_run(rows, p, record, meta, float(self.margin.currentData()), pointing_requirement_deg=self._criterion(), ran=ran)
        except rc.AdvancedRunRefused as exc:
            self.last_eval = None
            raise ValueError(f'ANALYSE LAST RUN REFUSED (ADVANCED ENGINEERING MODE run): {exc}') from exc
        ev['run_result'] = self._run_result(rows); ev['verdict'] = rv.merged_verdict(ev['verdict'], ev['run_result'])    # one diagnosis on screen
        ev['run_drive'] = ran is not None
        self.last_eval = ev; self.analysed_run = self.run_key()
        if key in self._demand_keys:
            self.demands[self._demand_keys[key]] = ev['demand']
        else:
            self._demand_keys[key] = len(self.demands); self.demands.append(ev['demand'])
        drive = ev['evaluated_drive']['label']; warn = []
        if ev.get('ratio_warning'):
            warn.append(ev['ratio_warning'])
        if ran is None and self._run_record is not None and (self._run_record or {}).get('label') != (record or {}).get('label'):
            warn.append(f"rows were produced with drive '{(self._run_record or {}).get('label', 'BASELINE / SYNTHETIC RESEARCH CONFIGURATION')}' but the project now has '{drive}': run again")
        advanced = ev['run_context']['advanced_engineering_mode']
        text = [f"ROWS FROM: gear ratio {ev['ratio']:g} ({ev['ratio_source']}); evaluated against "
                + ('the drivetrain that ran: ' if advanced else 'the drive of the run record: ' if ran is not None else 'the installed drive: ') + drive
                + (' · WARNING: ' + ' · '.join(warn) if warn else ''),
                ' · '.join(rc.context_lines(ev['run_context'])),
                'CAPACITY · ' + (rc.capacity_text(ev['capacity']) if advanced else da.capacity_labels(p, ran)),
                'RUN MANIFEST · ' + (self._run_manifest_id() or 'NOT RECORDED') + self._run_id_text(), ''] + self.verdict_lines(ev) + ['']
        for note in ev.get('notes') or ([rc.damping_note()] if rc.uses_fixture_motor(record) else []):
            text.append('NOTE: ' + note)
        for axis in ('az', 'el'):
            for label, value in ev['budget'][axis]:
                text.append(f'{label:70s} {value}' if value else f'\n{label}')
        text.append(f"\nAnalytic wind-torque bound of the fixture at the run wind speed — {ev['wind_bound']['status']}: " + f"{ev['wind_bound']['torque_bound_Nm']:.1f} N m ({ev['wind_bound']['formula']})")
        t = ev['tracking']; crit = ev['verdict']['requirement_deg']
        invalid = (ev['run_result'] or {}).get('numerically_invalid'); tag = f' ({rv.INVALID_SOLUTION}: {invalid}, NO EVIDENCE)' if invalid else ''
        text.append(f"\nTRACKING{tag} (numbers; criterion {'user-defined ' + format(crit, 'g') + '°' if crit else 'NOT DEFINED'}): "
                    f"pointing error RMS {t['pointing_error_rms_deg']:.3f}° / peak {t['pointing_error_peak_deg']:.3f}° · AZ error RMS {t['az_tracking_error_rms_deg']:.3f}° · EL error RMS {t['el_tracking_error_rms_deg']:.3f}° · "
                    f"current peak {t['current_peak_A']:.2f} A / RMS {t['current_rms_A']:.2f} A · torque peak {t['motor_torque_peak_Nm']:.2f} N m (motor) · speed peak {t['motor_speed_peak_rad_s']:.2f} rad/s · "
                    f"saturated {100*t['saturation_fraction']:.1f} % ({t['saturation_duration_s']:.2f} s, {t['saturation_events']} event(s)) · travel-limit events {t['travel_limit_events']}")
        failure = (ev['run_result'] or {}).get('failure_class')
        if isinstance(failure, dict):           # the class of the run's loss; the sizing words below are about the demand, not a run verification
            text.append('\n' + '\n'.join(fcm.detail_lines(failure)))
        sizing_only = f" (SIZING OF THE DEMAND ONLY — RUN RESULT: {(ev['run_result'] or {}).get('status') or NOT_RECORDED})" if isinstance(failure, dict) else ''
        text.append(f"\nWHY TRACKING FAILED / WHY THIS DESIGN WORKS{tag}{sizing_only}:\n" + ev['why'])
        self.budget.setPlainText('\n'.join(text))
        verdict = ev['verdict']
        self.main.message('WARNING' if (warn or verdict['met'] is False) else 'INFO', f"{verdict['headline']} · Drive sizing analysed the last run ({len(rows)} samples, ratio {ev['ratio']:g} from {ev['ratio_source'].split(' (')[0]}, drive: {drive}); demand envelope now covers {len(self.demands)} run(s)"
                          + (' · ' + ' · '.join(warn) if warn else ''))

    def _run_manifest_id(self):
        """manifest_id of the run on screen, else of the last completed run stored in the project (the record every panel reads)."""
        from . import run_gate
        return (run_gate.run_record(self.main) or {}).get('manifest_id')

    def _run_id_text(self):
        key = self.run_key()
        return f' · RUN {key[1]}' if key and key[1] else ''

    def _run_result(self, rows):
        """The result recorded when the run ended; without one, the same evaluation of the analysed rows. Rows of a run still going
        are a partial run: they can show a violation, never MET."""
        run = getattr(self.main, 'active_run', None)
        recorded = getattr(run, 'result', None)
        if recorded is not None:
            return recorded
        if getattr(run, 'state', None) == 'REPLAY':       # a replay's verdict is its record, or NOT RECORDED: never today's requirement
            return rv.evaluate(rows, None)
        running = getattr(run, 'state', None) in ('CAPTURED', 'RUNNING')
        paused = getattr(getattr(self.main, 'controller', None), 'state', None) == 'PAUSED'
        from . import run_gate
        record = rv.requirement_record(self._criterion())
        ran = run_gate.run_record(self.main)                  # the run these rows belong to: its mode and identity find an IDEAL_UPPER_BOUND partner
        partners = run_gate.partner_source(ran, run_gate.run_dirs(self.main, run_gate._record_folder(ran) if ran else None)) if ran else None
        result = rv.evaluate(rows, record, dict(run_state=('PAUSED' if paused else 'RUNNING') if running else rv.COMPLETED))
        shown = ran if ran and run_gate.run_manifest.requirement_label(ran) == run_gate.run_manifest.requirement_label(record) else record
        return rv.display_result(result, rows, shown, partners)        # the class of a servo loss from these rows: FIND does not stand as its remedy

    def _criterion(self):
        """Criterion for the analysed rows: the manifest of the run on screen or of the last run on record, else the requirement at run start when main
        reported the run (set_run_record), else the current display value (what the HUD shows now). 0 = NOT DEFINED."""
        from .run_gate import run_requirement_deg
        recorded = run_requirement_deg(self.main)
        if recorded is not None:
            return recorded
        if self._run_requirement is not None:
            return float(self._run_requirement)
        return float((self.main.project.display or {}).get('pointing_requirement_deg') or 0.)

    @staticmethod
    def verdict_lines(ev):
        """Headline block of ANALYSE LAST RUN (§15 / §19): verdict, engineering reason, WHY (first causal events)."""
        v = ev['verdict']; parts = v['headline'].split(' · ')
        lines = [parts[0]] + ['  ' + x for x in parts[1:]]
        if v.get('engineering_reason'):
            lines.append('  ' + v['engineering_reason'])
        if ev.get('run_result'):
            lines.append(rv.result_line(ev['run_result']))
        lines.append('WHY:')
        lines += ['  ' + w for w in v['why']]
        status = ev.get('drive_status')
        if status:
            lines.append(('DRIVE OF THE RUN: ' if ev.get('run_drive') else 'INSTALLED DRIVE: ') + status)
        if v.get('met_rule') and v.get('requirement_deg'):      # without a requirement there is no rule to judge MET by (and no MET on screen)
            lines.append(v['met_rule'])
        return lines

    @run_resolved
    def find_drive(self):
        """Sizes for the last run. A run not analysed yet is analysed here; when that is impossible the reason is the outcome, not an old demand."""
        from . import run_gate
        if getattr(getattr(self.main, 'active_run', None), 'state', None) in run_gate.IN_PROGRESS:
            raise ValueError('FIND SUITABLE DRIVE: a run is in progress and its demand is not known yet. Wait for its end.')
        if not self.demands or self.run_key() != self.analysed_run:
            self.analyse_last_run()
        rows = self._recorded_rows()
        if self.last_eval and not rows:
            raise ValueError('FIND SUITABLE DRIVE: the samples of this run are no longer on screen (APPLY DESIGN and REVERT take them off). Press Run, then FIND SUITABLE DRIVE.')
        problem = self.last_eval and rv.demand_problem(self.last_eval.get('run_result'), rows, run_gate.run_record(self.main))
        if problem and problem.startswith(rv.NUMERICALLY_INVALID):
            self._stop_find(problem, rv.invalid_next_step(run_gate.run_record(self.main))); return
        if problem and problem.startswith(rv.WINDOW_SHORTER):
            self._stop_find(problem); return
        if problem:
            raise ValueError(f'FIND SUITABLE DRIVE: no demand to size for: {problem}. {rv.RUN_LONGER}.')
        self._find_drive()

    def _stop_find(self, problem, step=rv.RUN_LONGER):
        """A run that reached its End and gives no demand (window rule, numerically invalid solution): the reason is the outcome. Nothing is ranked or selected from it."""
        self.ranking = None; self.ranking_margin = None; self.ranking_criteria = None; self.best_set = None; self.per_axis = None; self.table.setRowCount(0); self._show_per_axis()
        run = f' · RUN {self.analysed_run[1]}' if self.analysed_run and self.analysed_run[1] else ''
        text = f'FIND SUITABLE DRIVE STOPPED · nothing ranked, nothing selected{run} · DEMAND FROM A RUN NOT EVALUATED: {problem} · {step}'
        self.budget.setPlainText(text); self.main.message('WARNING', text)

    def _demand_source(self):
        """Which run the sizing answers, how far that run can carry it, and the label of its attitude source."""
        from . import run_gate
        result = (self.last_eval or {}).get('run_result') or {}
        text = (f' · DEMAND FROM RUN {self.analysed_run[1]}' if self.analysed_run and self.analysed_run[1] else '')
        aid = research_aid_label(run_gate.run_record(self.main)) if self.analysed_run else None
        return text + (f" · DEMAND FROM A RUN NOT EVALUATED: {result.get('primary_reason')}" if result.get('status') == rv.NOT_EVALUATED else '') + (f' · {aid}' if aid else '')

    @resolved
    def _find_drive(self):
        env = envelope(self.demands); motors, gearboxes = self._candidates(); margin = float(self.margin.currentData())
        criteria, rank_by = self.sizing_settings()
        self.ranking = rank(motors, gearboxes, env, margin, criteria=criteria, rank_by=rank_by)
        self.ranking_margin = margin; self.ranking_criteria = (criteria, rank_by); self.table.setRowCount(0)
        for axis in ('az', 'el'):
            for e in self.ranking[axis]:
                r = self.table.rowCount(); self.table.insertRow(r)
                fmt = lambda v, d=2: 'UNKNOWN' if v is None else f'{v:.{d}f}'
                # the visible Result word stays the locked one (tests/test_redteam2.py RT2); ASSUMED-DEPENDENT shows in the margin cells (margin_text), Notes and the tooltip
                shown = sizing_label(e['result'], e['mechanical_fit'], e.get('numerically_valid_historical'))
                cells = [axis.upper(), e['result'] + ('' if e['executable'] else ' (not executable)'), e['motor_name'], e['gearbox_name'], f"{e['ratio']:g}",
                         fmt(e['required_with_margin_Nm'], 1), fmt(e['available_continuous_Nm'], 1), margin_text(e, 'torque_margin'), margin_text(e, 'speed_margin'),
                         margin_text(e, 'current_margin'), '; '.join(e['reasons'] + e['unknown']) + f" · mechanical fit {e['mechanical_fit']}",
                         shown + ('' if e['executable'] else ' (not executable)'), capability_text(e)]
                for c, value in enumerate(cells):
                    item = QTableWidgetItem(value); item.setData(Qt.ItemDataRole.UserRole, (axis, e['motor'], e['gearbox']))
                    if c == 1: item.setForeground(QColor('#000000')); item.setBackground(QColor(RESULT_COLOUR.get(e['result'], '#ffffff')))
                    if c == RESULT_COLUMN:
                        item.setForeground(QColor('#000000')); item.setBackground(QColor(FIT_UNKNOWN_COLOUR if shown != e['result'] and 'UNKNOWN' in shown else RESULT_COLOUR.get(e['result'], '#ffffff')))
                    self.table.setItem(r, c, item)
                self.table.item(r, 1).setToolTip(e['result'] + ': ' + ('; '.join(e['reasons'] + e['unknown']) or e['margin_definition']))
                self.table.item(r, RESULT_COLUMN).setToolTip(sizing_label(e['result'], e['mechanical_fit'], e.get('numerically_valid_historical'), e.get('assumed_dependent'))
                                                             + '\n' + self.table.item(r, 1).toolTip())
                self.table.item(r, CAPABILITY_COLUMN).setToolTip('\n'.join(e.get('capability_reasons') or ['EXECUTABLE: no capability reason on either part']))
        self.table.resizeColumnsToContents()
        best = self.best_pair(self.ranking, rank_by)
        self.best_set = best
        failure = self.run_failure_class()
        note = fcm.drive_note(failure)                 # a class the drive does not cause: the ranking sizes the demand, it is offered as no remedy
        offered = best and (failure is None or failure.get('drive_cause') is True)     # a drive is offered only where a drive is the established cause
        if offered:
            for axis, box in (('az', self.az_motor), ('el', self.el_motor)):
                idx = box.findData(best[axis]['motor'])
                if idx >= 0: box.setCurrentIndex(idx)
            idx = self.gearbox.findData(best['gearbox'])
            if idx >= 0: self.gearbox.setCurrentIndex(idx)
            summary = (f"{pair_label(best)} set, {SIZED_ONLY} (same gearbox for both axes; best = highest min(AZ, EL) {rank_label(rank_by)}): "
                       f"AZ {best['az']['motor_name']} ({pair_margins(best['az'], rank_by)}) · EL {best['el']['motor_name']} ({pair_margins(best['el'], rank_by)}) · {best['az']['gearbox_name']}"
                       + ('' if best['result'] == 'PASS' else f" · NO executable PASS set at design margin {margin:.2f}: this is the best MARGINAL set (every margin ≥ 1 but below the design margin)"))
        elif best:
            summary = (f"NOTHING SELECTED (selection boxes unchanged): the ranking sizes the demand of this run and is no remedy for it · top of the sizing rank: "
                       f"AZ {best['az']['motor_name']} · EL {best['el']['motor_name']} · {best['az']['gearbox_name']} ({pair_label(best)}, {SIZED_ONLY})")
        else:
            summary = f'no executable PASS or MARGINAL pair-consistent set at design margin {margin:.2f} (selection boxes unchanged)'
        record = da.active_record(self.main.project)
        if best and record and (record['az_motor'], record['el_motor'], record['gearbox']) == (best['az']['motor'], best['el']['motor'], best['gearbox']):
            summary = 'THE ACTIVE DRIVE IS ALREADY THE BEST SIZED SET: another FIND changes nothing · ' + summary
        failing = self.installed_failure()
        if failing and not offered and best:
            summary = failing + ' · ' + summary
        elif failing:
            verified = bool(best) and all(best[a]['mechanical_fit'] == 'VERIFIED' for a in ('az', 'el'))
            found = (f"AZ {best['az']['motor_name']} · EL {best['el']['motor_name']} · {best['az']['gearbox_name']} "
                     f"({sizing_label(best['result'], best['az']['mechanical_fit'])}, torque margin AZ {margin_text(best['az'], 'torque_margin')} / EL {margin_text(best['el'], 'torque_margin')}) — selected in the boxes; "
                     'APPLY DESIGN installs it, then Run again') if best else None
            # with no verified candidate the 'best verified' slot stays empty: what follows is named by what it is, the top of the sizing rank
            summary = (failing + ' → ' + (f'NO VERIFIED CONFIGURATION in the library at design margin {margin:.2f}' if not best
                                          else f'{SIZED_ONLY} — BEST VERIFIED CONFIGURATION: {found}' if verified
                                          else f'{NO_CANDIDATE_VERIFIED} · {SIZED_ONLY} — BEST VERIFIED CONFIGURATION: AZ NONE · EL NONE · TOP OF THE SIZING RANK: {found}') + ' · ' + summary)
        if note:
            summary = f"{note} · NEXT {fcm.next_of(failure)} · " + summary
        summary += f' · SIZING CRITERIA {criteria} · RANKED BY {rank_label(rank_by)}'
        self.per_axis = per_axis_best(self.ranking, rank_by); self._show_per_axis()
        self.main.message('WARNING' if failing or note else 'INFO', 'FIND SUITABLE DRIVE · recommendation only, nothing installed · ' + summary + self._demand_source())
        strip = getattr(self.main, 'active_config_strip', None)
        if strip is not None:
            strip.schedule()                     # the NEXT button follows what FIND found

    def run_failure_class(self):
        """The failure class of the analysed run (application/failure_class), None when it carries none or the analysis belongs to another run."""
        if not self._bound():
            return None
        failure = ((self.last_eval or {}).get('run_result') or {}).get('failure_class')
        return failure if isinstance(failure, dict) else None

    def next_after_find(self, model):
        """NEXT once FIND has answered this run: the selected drive is the next step, and a drive that is already the best set is no reason to press FIND again:
        the step goes to the dominant cause of the loss."""
        step = model.get('next_step')
        if step != rv.FIND_DRIVE or self.ranking is None or not self._bound() or self.margin_changed() or self.criteria_changed():
            return step
        from . import run_gate
        if self.pending_edits():
            return run_gate.APPLY_DESIGN_STEP
        best = self.best_set
        if best and (best['az']['motor'], best['el']['motor'], best['gearbox']) != self._expected_boxes():
            return step                          # the boxes went back: the found drive is neither selected nor active
        dominant = ((model.get('result') or {}).get('decomposition') or {}).get('dominant')
        return rv.REVIEW_ESTIMATOR if dominant == 'command' else rv.NO_BETTER_DRIVE

    # ---------------------------------------------------------------- per-axis (ADVANCED ONLY) and attachment
    @staticmethod
    def _attachment_line(project):
        am, em, g = da.installed_specs(project); fit = mf.project_assessment(project, am, em, g)
        return 'ATTACHMENT · ' + mf.project_label(fit['el'] if fit['el']['unknown'] else fit['az'])

    def _by_run(self, drive=None):
        """What the last completed run says about the drive on this line ({axis: (motor, gearbox)}, None = no selection of a part). A run counts only if
        it ran that drive and carries the manifest of the current configuration: a row the run never used reads NOT RUN WITH THIS DRIVETRAIN."""
        from . import run_gate
        from marine_sat_sim.application import run_manifest
        last = run_gate._last_run(self.main)
        if not last or ((last.get('run') or {}).get('status')) != run_gate.COMPLETED or last.get('side_file_missing'):
            return NOT_VERIFIED_BY_RUN
        for axis, parts in (drive or {}).items():
            if any(part is not None and part != ran for part, ran in zip(parts, run_manifest.axis_drive(last, axis))):
                return NOT_RUN_WITH_THIS_DRIVETRAIN
        try:
            current = run_manifest.build(self.main.project).manifest_id
        except Exception:
            return NOT_VERIFIED_BY_RUN
        if last.get('manifest_id') != current:
            return NOT_VERIFIED_BY_RUN
        result = last.get('result') or {}
        text = 'RUN WITH THIS DRIVETRAIN: ' + str(result.get('status') or run_manifest.NOT_RECORDED)
        return f'{text} · {rv.DIAGNOSTIC_TEXT}' if result.get('diagnostic') else text

    def _per_axis_selection_line(self, project):
        stored = adv.stored(project); parts = []; drive = {}
        for axis in ('az', 'el'):
            block = stored['spec'].get(axis) or {}
            motor = (block.get('motor') or {}).get('record_id') or 'historical binding'
            gear = (block.get('gear') or {}).get('record_id') or ('USER ratio' if block.get('gear') else 'historical binding')
            parts.append(f'{axis.upper()} {motor} + {gear}')
            drive[axis] = ((block.get('motor') or {}).get('record_id'), (block.get('gear') or {}).get('record_id'))
        mode = 'ADVANCED mode' if stored['mode'] == adv.ADVANCED else 'HISTORICAL mode: this selection is stored but NOT used by Run'
        return 'ADVANCED PER-AXIS SELECTION · ' + ' · '.join(parts) + f' · {mode} · ' + ' · '.join(PER_AXIS_LABELS) + ' · ' + self._by_run(drive)

    def _show_per_axis(self):
        best = self.per_axis; head = 'PER-AXIS (ADVANCED ONLY) · '
        if best is None:
            text = head + 'FIND SUITABLE DRIVE first: per-axis recommendation (no shared-gearbox constraint)'
        elif not any(best.values()):
            text = head + NO_PER_AXIS + ' · ' + ' · '.join(PER_AXIS_LABELS) + ' · ' + NOT_VERIFIED_BY_RUN + self._demand_source()
        else:
            parts = [f"{axis.upper()} " + (f"{row['motor_name']} + {row['gearbox_name']} (i={row['ratio']:g}, {sizing_label(row['result'], row.get('mechanical_fit', 'UNKNOWN'), None, row.get('assumed_dependent'))}, torque margin {margin_text(row, 'torque_margin')})"
                                          if row else NO_PER_AXIS) for axis, row in best.items()]
            drive = {axis: (row['motor'], row['gearbox']) for axis, row in best.items() if row}
            text = head + ' · '.join(parts) + ' · ' + ' · '.join(PER_AXIS_LABELS) + ' · ' + self._by_run(drive) + self._demand_source()
        self.per_axis_label.setText(text)
        self._set_enabled(self.apply_per_axis_button, bool(best and any(best.values())),
                          'FIND SUITABLE DRIVE found no verified per-axis drive' if best is not None else 'run FIND SUITABLE DRIVE first')

    def apply_per_axis(self):
        """Writes the per-axis recommendation into the ADVANCED panel's spec (project.display['advanced_mode']) and selects ADVANCED mode.
        No role override, the DRIVE DESIGN record (one shared gearbox) and the HISTORICAL path are untouched."""
        self.main.require_editable()
        best = self.per_axis
        if not best or not any(best.values()):
            raise ValueError(NO_PER_AXIS + ': run FIND SUITABLE DRIVE first')
        project = self.main.project; previous = adv.stored(project)['spec']; spec = adv._spec_json(previous)
        for axis, row in best.items():
            if row:
                spec[axis] = dict(spec[axis], motor=dict(record_id=row['motor'], fidelity='AUTO'), gear=dict(record_id=row['gearbox']))
        spec = adv.merge_unedited(previous, spec)
        spec, designed = adv.default_design_on_drive_change(previous, spec, da.active_record(project))
        adv.store(project, adv.ADVANCED, spec); self.main.mark_dirty()
        panel = getattr(self.main, 'advanced_panel', None)
        if panel is not None:
            panel.sync_from_project()
        self.sync_from_project(); self._show_per_axis()
        refusal = adv.run_block_reason(project)
        dock = getattr(self.main, 'advanced_dock', None)
        if refusal and dock is not None:           # the field the refusal names must be on screen, not behind another tab
            dock.show(); dock.raise_()
        self.main.message('WARNING' if refusal else 'INFO',
                          'PER-AXIS APPLIED to ADVANCED ENGINEERING MODE (mode set to ADVANCED) · ' + self._per_axis_selection_line(project)
                          + (f' · gains designed for: {", ".join(a.upper() for a in designed)}' if designed else '') + (f' · {refusal}' if refusal else ''))

    @resolved
    def installed_failure(self):
        """Why the INSTALLED drive fails the analysed run (evidence: verdict + evaluation + record verification), or None."""
        ev = self.last_eval; record = da.active_record(self.main.project); bits = []
        analysed = ((ev or {}).get('evaluated_drive') or {}).get('label')
        name = 'INSTALLED DRIVE' if analysed in (None, (record or {}).get('label') or da.drive_name(self.main.project)) else 'DRIVE OF THE ANALYSED RUN'      # what ran is not always what is installed now
        if ev:
            v = ev.get('verdict') or {}
            if v.get('met') is False and v.get('primary') in ('current', 'voltage', 'travel'):
                bits.append(f"TRACKING REQUIREMENT NOT MET · LIMITING AXIS {(v.get('limiting_axis') or '').upper()} · {v.get('primary_text')}")
            failure = (ev.get('run_result') or {}).get('failure_class')
            if isinstance(failure, dict) and failure.get('drive_cause') is True and failure.get('name') not in (fcm.CURRENT, fcm.VOLTAGE):   # those two are the verdict's own
                bits.append(f"RUN RESULT {rv.NOT_MET.replace('_', ' ')} · {failure.get('reason')}")
            fails = [f"{a.upper()} margin {e['torque_margin']:.2f}" for a, e in ev['evaluation'].items() if e['result'] == 'FAIL' and e['torque_margin'] is not None]
            if fails:
                bits.append(f'{name} FAILS (' + ', '.join(fails) + ')')
        if record:
            check = da.record_verification(record)
            if not check['verified']:
                bits.append(f"INSTALLED DRIVE {check['state']} (" + '; '.join(check['short']) + ')')
        return ' · '.join(bits) or None

    def ranked_for(self, az_motor, el_motor, gearbox):
        """FIND SUITABLE DRIVE results of this exact pair ({'az': result, 'el': result}) or None when it was never ranked."""
        if not self.ranking:
            return None
        out = {}
        for axis, motor in (('az', az_motor), ('el', el_motor)):
            row = next((e for e in self.ranking[axis] if e['motor'] == motor and e['gearbox'] == gearbox), None)
            if row is None:
                return None
            out[axis] = row['result']
        return out

    @staticmethod
    def best_pair(ranking, rank_by=DEFAULT_RANK_BY):
        """Pair-consistent recommendation (D-10): the same real gearbox for both axes, executable rows only, no row the simulation cannot reach
        (`simulation_reachable` False: a STANDARD-criteria row whose continuous capacity is below the tracking peak would saturate in the run); best = the
        highest min(AZ, EL) sizing.rank_value(row, rank_by) (default the torque margin) among PASS/PASS sets, else among sets whose worse axis is MARGINAL
        (named as such); None when neither exists. Returns {'az': row, 'el': row, 'gearbox': id, 'result': 'PASS'|'MARGINAL'}."""
        by_gear = {}
        for axis in ('az', 'el'):
            for e in ranking[axis]:
                if not e['executable'] or e['gearbox'] == 'synthetic.baseline.gearbox' or e['result'] not in ('PASS', 'MARGINAL') or e.get('simulation_reachable') is False:
                    continue
                by_gear.setdefault(e['gearbox'], {'az': [], 'el': []})[axis].append(e)
        candidates = []
        for gear, rows in by_gear.items():
            if not rows['az'] or not rows['el']:
                continue
            for a in rows['az']:
                for el in rows['el']:
                    worst = max((a['result'], el['result']), key=lambda r: RESULT_ORDER[r])
                    candidates.append((RESULT_ORDER[worst], -min(rank_value(a, rank_by), rank_value(el, rank_by)), dict(az=a, el=el, gearbox=gear, result=worst)))
        if not candidates:
            return None
        candidates.sort(key=lambda c: (c[0], c[1]))
        return candidates[0][2]

    def _library_may_close(self, action):
        """APPLY DESIGN and REVERT reinstall the project, which closes the Component Library: its unsaved configuration is asked about first."""
        ask = getattr(self.main, 'confirm_library_close', None)
        return ask is None or ask(action)

    @resolved
    def apply_design(self):
        self.main.require_editable()
        if self.margin_changed():
            raise ValueError(self.margin_text())
        if self.criteria_changed():
            raise ValueError(self.criteria_text())
        if not self._library_may_close('APPLY DESIGN'):
            return
        inertia = None
        if self.last_eval:                                  # recorded effective inertia of the analysed run for the controller design (labelled source)
            j = [self.last_eval['demand'][a].get('effective_inertia_kg_m2') for a in ('az', 'el')]
            inertia = tuple(j) if all(v for v in j) else None
        az, el, gb = self.az_motor.currentData(), self.el_motor.currentData(), self.gearbox.currentData()
        ranked = self.ranked_for(az, el, gb)
        record = da.design_record(az, el, gb, float(self.margin.currentData()), self.main.project.display.get('pointing_requirement_deg'),
                                  source='APPLY DESIGN (user)', effective_inertia=inertia, ranked=ranked, sized_for=self._sized_for(ranked))
        criteria, rank_by = self.ranking_criteria if ranked and self.ranking_criteria else self.sizing_settings()
        record['sizing'] = dict(criteria=criteria, rank_by=rank_by, criteria_text=SIZING_CRITERIA[criteria]['text'],      # outside the manifest hash (display_keys copy)
                                source='FIND SUITABLE DRIVE ranking of this pair' if ranked else 'boxes at APPLY DESIGN (this pair was not ranked)')
        project = self._with_gearbox(self.main.project, record['gearbox'])      # real model-bound gearbox through the normal catalog path
        da.apply_to_project(project, record); project.validate_project()
        self._install(project); self.main.mark_dirty(); self.sync_from_project()
        c = record['controller']; unverified = not record['verification']['verified']
        self.main.message('WARNING' if unverified else 'INFO', f"DESIGN APPLIED · {record['label']} · {record['status']} · next run uses the role overrides (AZ/EL motor electrical parameters + PID kp {c['kp']:.1f} / ki {c['ki']:.1f} / kd {c['kd']:.2f} V/rad: {c['status']}) and gearbox ratio {da.catalogue()[1][record['gearbox']].ratio:g}")

    def _sized_for(self, ranked):
        """The run whose demand this ranking answered, for the record: a sizing word later says which demand it is about. None without a ranking of this pair."""
        from . import run_gate
        if not ranked or not self.analysed_run or self.analysed_run != self.run_key():
            return None
        return dict(run_id=self.analysed_run[1], conditions=conditions_label(run_gate.run_record(self.main)))

    def _install(self, project):
        """APPLY DESIGN / REVERT reinstall the project, which takes the rows off the screen. The advice that led here stays, bound to the run it came from."""
        self._keep_analysis = True
        try:
            self.main.install_project(project, self.main.project_path)
        finally:
            self._keep_analysis = False

    def _with_gearbox(self, project, gearbox_id):
        from marine_sat_sim.application.component_extension import real_definitions
        from marine_sat_sim.components.service import replace
        defs = real_definitions(); target = next((d for d in defs.values() if gearbox_id.replace('reference.', '') in d.id), None)
        types = {c.type: c.id for c in project.graph.components}
        if target is None or 'gearbox' not in types:
            return project
        from marine_sat_sim.components.catalog import assembly_for
        if assembly_for(project).instances[types['gearbox']].definition_id == target.id:
            return project
        return replace(project, types['gearbox'], target, 'DRIVE DESIGN gearbox', acknowledge=True)

    def revert_design(self):
        self.main.require_editable()
        if not self._library_may_close('REVERT TO BASELINE'):
            return
        project = da.true_baseline(self.main.project); project.validate_project()
        self._install(project); self.main.mark_dirty(); self.sync_from_project()
        left = da.modified_drive(self.main.project)
        if left:
            self.main.message('WARNING', f"REVERT: record and gear are back at the baseline, the drive is still {left['label']}: an installed motor stays until it is changed in the component catalog (Undo or Install)")
        else:
            self.main.message('INFO', 'REVERTED TO BASELINE / SYNTHETIC RESEARCH CONFIGURATION')

    def compare_designs(self):
        if self.busy():
            raise ValueError('A BASELINE vs CANDIDATE comparison is still running.')
        confirm = getattr(self.main, 'confirm_pending', None)
        if confirm is not None and not confirm('COMPARE'):        # the comparison starts from the project: typed values are not in it
            return
        record = da.active_record(self.main.project)
        if not record:
            raise ValueError('APPLY DESIGN first: the comparison runs BASELINE and the applied CANDIDATE on the same scenario.')
        spec = spec_from_project(self.main.project, float(self.main.project.duration_s)); margin = float(self.margin.currentData())   # same End as the active run, so its window can be evaluated; spec carries a deep copy of the USER's project (D-12)
        spec['baseline_project'] = da.true_baseline(self.main.project)                                # the first column runs the baseline gear, not the record's
        path = HISTORICAL_PATH if adv.stored(self.main.project)['mode'] != adv.ADVANCED else f'{HISTORICAL_PATH} — {ADVANCED_NOT_USED}'     # compare() runs run_spec only
        worker = _Worker(); self._worker = worker
        worker.done.connect(self._show_comparison); worker.failed.connect(self._comparison_failed); worker.cancelled.connect(self._comparison_cancelled)
        self._set_enabled(self.compare_button, False, 'a BASELINE vs CANDIDATE comparison is running (two headless runs); CANCEL COMPARISON stops it')
        self.compare_button.setText('COMPARING … (two headless runs)'); self.cancel_compare_button.setText('CANCEL COMPARISON'); self.cancel_compare_button.setEnabled(True); self.cancel_compare_button.show()
        def work():
            try:
                with binding_values():               # thread-local: the worker reports with the values of every other surface
                    result = compare(spec, record, margin)
                worker.done.emit(dict(result, run_path=path))
            except ComparisonCancelled as exc: worker.cancelled.emit(str(exc))       # no result: nothing of the cancelled runs reaches the panel
            except Exception as exc: worker.failed.emit(repr(exc))
        self._thread = threading.Thread(target=work, name='MarineSatDriveCompare', daemon=True); self._thread.start()
        self.main.message('INFO', f"BASELINE vs CANDIDATE started [{path}]: {spec['sea']} sea, wind {spec['wind_speed']:.1f} m/s FROM {spec['wind_from_deg']:.0f}°, {spec['duration_s']:g} s, the sea, wind, maneuver, target and experiment overrides of this project; both runs start from a copy of THIS project (installed components carried over; the first column runs the baseline gear)")

    def _comparison_ended(self):
        self._set_enabled(self.compare_button, True, ''); self.compare_button.setText('COMPARE BASELINE vs CANDIDATE'); self.cancel_compare_button.hide()

    def cancel(self):
        """CANCEL COMPARISON (also main.closeEvent): the comparison stops at its next solver tick and ends without a result."""
        if not self.busy():
            raise ValueError('No DRIVE DESIGN comparison is running')
        request = getattr(self.main, 'cancel_drive_comparison', None)
        if callable(request):
            request()
        elif not cancel_comparison():
            raise ValueError('No DRIVE DESIGN comparison is running')
        self.cancel_compare_button.setEnabled(False); self.cancel_compare_button.setText('CANCELLING …')

    def _comparison_cancelled(self, message):
        """A cancelled comparison is no result: the previous comparison leaves the screen too, so nothing on it can be read as this one's."""
        self._comparison_ended(); self.comparison = None
        self.budget.setPlainText(f'{COMPARISON_CANCELLED} · BASELINE vs CANDIDATE stopped before its end; nothing of its runs is shown or exported')
        self.main.message('WARNING', COMPARISON_CANCELLED)

    def _comparison_failed(self, message):
        self._comparison_ended()
        self.main.message('ERROR', 'Comparison failed: ' + message)

    def _show_comparison(self, comparison):
        self.comparison = comparison; self._comparison_ended()
        columns = comparison.get('columns') or {}
        names = {side: (columns.get(side) or {}).get('name') or side.upper() for side in ('baseline', 'candidate')}
        lines = [f"BASELINE vs CANDIDATE · {comparison.get('run_path') or HISTORICAL_PATH} · {comparison['spec']['sea']} · wind {comparison['spec']['wind_speed']:.1f} m/s FROM {comparison['spec']['wind_from_deg']:.0f}° · {comparison['spec']['duration_s']:g} s · base: {comparison.get('project_base', '')}"]
        for side in ('baseline', 'candidate'):
            column = columns.get(side)
            if column:
                lines.append(f"{names[side]}: {column['drive']} · i {column['ratio']:g} · {column['model_mode']} · {column['estimator']} · RUN MANIFEST {column['manifest_id'][:12]} · {column['run_verdict']}")
        lines.append(f"{'metric':52s} {names['baseline'][:24]:>24s} {names['candidate'][:12]:>12s}")
        window = {side: (((columns.get(side) or {}).get('record') or {}).get('result') or {}).get('rms_deg') for side in ('baseline', 'candidate')}
        for k, b, c in comparison['table']:
            if k != 'pointing_error_rms_deg':
                lines.append(f'{k:52s} {b:24.3f} {c:12.3f}'); continue
            lines.append(f"{'pointing_error_rms_deg (whole run, start-up included)':52s} {b:24.3f} {c:12.3f}")
            if None not in window.values():              # the RMS of the RESULT lines above: another window, so another number
                lines.append(f"{'pointing_error_rms_deg (tracking window, RESULT)':52s} {window['baseline']:24.3f} {window['candidate']:12.3f}")
        for side in ('baseline', 'candidate'):
            invalid = (((columns.get(side) or {}).get('record') or {}).get('result') or {}).get('numerically_invalid')
            if invalid:
                lines.append(f'{names[side]} COLUMN: {rv.INVALID_SOLUTION}: {invalid}. Its numbers are no evidence.')
        lines.append(f"\n{names['baseline']} — " + comparison['baseline']['why'].replace('\n', '\n  '))
        lines.append(f"\n{names['candidate']} — " + comparison['candidate']['why'].replace('\n', '\n  '))
        self.budget.setPlainText('\n'.join(lines)); self.main.message('INFO', f"BASELINE vs CANDIDATE comparison ready, {comparison.get('run_path') or HISTORICAL_PATH} (see DRIVE DESIGN panel)")

    @run_resolved
    def export(self):
        """Everything said about the run comes from its manifest and result, never from what the project or a panel holds now. No run on record: nothing to say."""
        from . import run_gate
        self._refuse_library_run('EXPORT EXPERIMENT REFUSED')
        rows = self._recorded_rows(); run_meta = self._run_metadata(); ran = self._run_drive()
        if ran is None and getattr(self.main, 'active_run', None) is not None:
            raise ValueError('EXPORT EXPERIMENT REFUSED: NO RUN ON RECORD. An experiment file states a run: press Run first.')
        if self._drive_unknown(ran, rows):
            raise ValueError('EXPORT EXPERIMENT REFUSED: DRIVE NOT RECORDED. No run record names the drive of this run, so the experiment would carry the wrong drive. Export CSV / MAT keeps the samples.')
        manifest = run_gate.run_record(self.main)
        if (manifest or {}).get('model_mode') == ADVANCED_MODE and not run_meta.get('advanced') and not rc.is_advanced_run(run_meta, rows):
            raise ValueError('EXPORT EXPERIMENT REFUSED (ADVANCED ENGINEERING MODE run): the per-axis drivetrain of this run left the screen with its metadata. Replay its results.csv, then EXPORT EXPERIMENT.')
        p = rc.run_view_project(self._run_project(), manifest) if manifest else self._run_project()
        record = da.active_record(p) if ran is None else ran['record']
        spec = spec_from_project(p, float(p.duration_s))
        recorded_from = ((manifest or {}).get('environment') or {}).get('wind', {}).get('from_deg')
        if recorded_from is not None:
            spec['wind_from_deg'] = float(recorded_from)
        if rc.is_advanced_run(run_meta, rows):          # refuse BEFORE writing anything when the drivetrain that ran is unknown
            try:
                rc.advanced_drivetrain(run_meta, record, rows, project=p, ran=ran)
            except rc.AdvancedRunRefused as exc:
                raise ValueError(f'EXPORT EXPERIMENT REFUSED (ADVANCED ENGINEERING MODE run): {exc}') from exc
        root = self._export_root()
        if root is None:
            self.main.message('INFO', 'EXPORT EXPERIMENT cancelled · no folder chosen · nothing written'); return None
        folder = root/('drive_design_'+_dt.datetime.now().strftime('%Y%m%d_%H%M%S')); folder.mkdir(parents=True, exist_ok=True)
        written = []
        if rows:
            export_rows(folder/'last_run_drive_channels.csv', rows, p, spec, run_metadata=run_meta, ran=ran); written.append('last_run_drive_channels.csv')
        import json
        margin, margin_source = self.report_margin(record)
        meta = metadata(spec, p, record, margin, pointing_requirement_deg=self._criterion(), run_metadata=run_meta, ran=ran)
        meta['design_margin_source'] = margin_source
        if ran is not None and ran['az'] is not None and not rc.is_advanced_run(run_meta, rows):
            meta['capacity'] = da.capacity_labels(p, ran)
        stated = run_gate.export_record(self.main); key = self.run_key()
        bound = self.last_eval if self._bound() else None
        result = run_gate.run_result(self.main) or (bound or {}).get('run_result')
        meta.update(run_manifest_id=self._run_manifest_id(), run_id=key[1] if key else None, requirement=stated['requirement'], run_result=result,
                    sidecar_path=stated['sidecar_path'], run_result_status=(result or {}).get('status') or stated['result'])
        meta.update({k: stated[k] for k in ('core_metadata_note', 'diagnostic_label', 'research_aid_label') if k in stated})
        if ((manifest or {}).get('conditions') or {}).get('ignored_overrides'):
            meta['ignored_overrides'] = manifest['conditions']['ignored_overrides']
        box = float((self.main.project.display or {}).get('pointing_requirement_deg') or 0.)
        if manifest and box != float(self._criterion()):                # one requirement belongs to the run: the box of today stands apart, named as what it is
            meta['current_project_requirement_not_used_by_this_run'] = box or 'NOT DEFINED'
        if manifest and not manifest.get('conditions'):                 # a record older than the field: the project's values of today are not this run's
            meta['heading'] = NOT_RECORDED; meta['target'] = dict(type='GEO', longitude_deg=NOT_RECORDED)
            meta['sea']['gamma'] = NOT_RECORDED; meta['scenario'] = dict(meta['scenario'], ocean=NOT_RECORDED, satellite_longitude_deg=NOT_RECORDED, overrides=NOT_RECORDED)
        if bound and bound.get('verdict'):
            meta['tracking_verdict'] = dict(bound['verdict'])
        else:
            meta['tracking_verdict'] = None; meta['tracking_verdict_status'] = 'NOT ANALYSED FOR THIS RUN (ANALYSE LAST RUN)'
        (folder/'experiment_metadata.json').write_text(json.dumps(meta, indent=2, default=str), encoding='utf-8'); written.append('experiment_metadata.json')
        if self.comparison:
            export_experiment(folder/'comparison', self.comparison); written.append('comparison/')
        self.main.message('INFO', f"EXPORT EXPERIMENT · {folder} · {', '.join(written)}")
        return folder

    def _export_root(self):
        """Beside the project, else beside the run folder (a run folder holds what its manifest hashes, nothing is added to it), else where the operator says.
        Never a folder relative to the working directory."""
        project_path = getattr(self.main, 'project_path', None)
        if project_path:
            return Path(project_path).parent/'drive_design'
        shown = getattr(self.main, 'shown_run_folder', None)
        run_folder = shown() if shown else getattr(self.main.controller, 'run_folder', None)
        if run_folder:
            return Path(run_folder).parent/'drive_design'
        chosen = QFileDialog.getExistingDirectory(self, 'EXPORT EXPERIMENT: folder for the experiment files')
        return Path(chosen) if chosen else None

    def _pick_row(self, row, col):
        data = self.table.item(row, 0).data(Qt.ItemDataRole.UserRole)
        if not data: return
        axis, motor, gearbox = data
        box = self.az_motor if axis == 'az' else self.el_motor
        for b, key in ((box, motor), (self.gearbox, gearbox)):
            idx = b.findData(key)
            if idx >= 0: b.setCurrentIndex(idx)

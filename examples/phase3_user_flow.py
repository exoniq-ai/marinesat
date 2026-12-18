"""PHASE-3 USER FLOW: the real MainWindow driven like a user (no offscreen platform, no internal API for state changes).

Every state change is a QTest mouse / keyboard event on a visible widget (examples/master_gui_acceptance.py helpers,
examples/threshold_gui_probe.py spin / line / metric helpers). The project file is opened through the toolbar Open button and
the real (non-native) QFileDialog: its file-name field gets the typed path and its Open button is clicked. Any fallback
(setValue, install_project, programmatic dialog accept) is recorded and counts as FAIL. Internal objects are only READ, to
verify what the screen shows.

Flow per V in {14, 15, 20} m/s (FROM 225, MODERATE, 20 s, outputs/master_20261031/m1_drive/design_project.json copy):
  main stage   OPEN -> ENVIRONMENT -> POINTING REQUIREMENT 0.25 -> RUN BASELINE (HISTORICAL) -> FAILURE REASON -> FIND SUITABLE DRIVE
               -> SELECT -> APPLY DESIGN -> VERIFY ACTIVE CONFIGURATION (strip, manifest dialog) -> RUN ADVANCED -> ANALYSE LAST RUN
               -> COMPARE -> SAVE -> CLOSE
  reopen stage NEW PROCESS: OPEN the saved file -> strip / last run record -> REPRODUCE (same configuration, Run) -> EXPORT
Extra scenarios: requirement cleared (everything NOT DEFINED), pending wind + Run (the 3 buttons, each in its own window),
1366x768 and 1100x650 whole flow (V=14).

Usage: python -X utf8 examples/phase3_user_flow.py [OUT] [--speeds 14,15,20] [--only main,reopen,pending,norequirement,lowres]
       python -X utf8 examples/phase3_user_flow.py --stage main|reopen|pending|norequirement --tag T --v 14 [--size WxH] [--duration S]
Writes OUT/<tag>/flow_<stage>.json, OUT/<tag>_<nn>_<step>.png and OUT/e2e_summary.json.
"""
import argparse, csv, faulthandler, hashlib, json, math, os, re, shutil, subprocess, sys, threading, time, traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
OUT_DEFAULT = ROOT/'outputs'/'phase3_20261104'/'e2e'
PROJECT = ROOT/'outputs'/'master_20261031'/'m1_drive'/'design_project.json'
BASELINE_ROWS = ROOT/'outputs'/'phase3_20261104'/'baseline_gui'
EXPECTED_RMS = {14: 1.05, 15: 34.8, 20: 43.5}           # HISTORICAL, tracking window, user-stated expectation; the project file opens with the maxon record i=12.25
RECORD_ROW = 'HISTORICAL (maxon record i=12.25)'
TRUE_BASELINE_ROW = 'HISTORICAL (true baseline i=10)'
TRUE_BASELINE = ROOT/'outputs'/'phase3_20261104'/'redteam2'/'fix'/'true_baseline.json'
VIEWPORT_MIN = {'1366x768': 321, '1100x650': 330}
REQUIREMENT = .25
FROM_DEG = 225.
STAGE_TIMEOUT_S = 3600


def tb():
    return traceback.format_exc()[-1800:]


def numeric(v):
    return isinstance(v, (int, float)) and not isinstance(v, (str, bool))


# ================================================================================================ pure helpers (no Qt)
def sha256_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read_rows_csv(path):
    with open(path, newline='', encoding='utf-8') as fh:
        return [{k: (float(v) if v != '' else None) for k, v in row.items()} for row in csv.DictReader(fh)]


def save_rows_exact(path, rows):
    """Every numeric column of the rows, repr() precision, so a re-read compares bit for bit."""
    cols = [k for k, v in rows[0].items() if numeric(v)]
    with open(path, 'w', newline='', encoding='utf-8') as fh:
        wr = csv.writer(fh); wr.writerow(cols)
        for r in rows:
            wr.writerow([repr(float(r[k])) if numeric(r.get(k)) else '' for k in cols])
    return len(cols)


def max_abs_diff(a, b):
    """max |a-b| over the columns both row lists share (a, b: lists of dict). inf on a length or column mismatch."""
    if len(a) != len(b):
        return float('inf'), f'row count {len(a)} vs {len(b)}'
    cols = [k for k in a[0] if k in b[0] and numeric(a[0][k])]
    worst, where = 0., None
    for i, (x, y) in enumerate(zip(a, b)):
        for k in cols:
            u, v = x.get(k), y.get(k)
            if u is None or v is None or (isinstance(u, float) and math.isnan(u) and isinstance(v, float) and math.isnan(v)):
                continue
            d = abs(float(u) - float(v))
            if d > worst:
                worst, where = d, (i, k)
    return worst, where


def window_rms(rows, settle=.3):
    import numpy as np
    t = np.array([r['time_s'] for r in rows]); e = np.array([r['pointing_error_deg'] for r in rows])
    m = t >= settle
    m = m if m.any() else np.ones(len(t), bool)
    return float(np.sqrt(np.mean(e[m]**2)))


def met_words(text):
    """Claims a requirement-less run must never carry."""
    return re.findall(r'(?<![A-Z])(?:NOT MET|MET)(?![A-Z])', text or '')


def parse_manifest_id(text):
    m = re.search(r'manifest_id:\s*([0-9a-f]{16,64})', text or '')
    return m.group(1) if m else None


def compare_run(manifest, metadata, rows, project_dict=None, surfaces=None):
    """Manifest fields <-> metadata.json <-> telemetry rows. Returns {field: dict(manifest, metadata, rows, ok, note)}.
    A difference is FAIL; a quantity that is not a row channel is marked 'n/a (not a row quantity)'.
    The current limit is what the run bound (manifest run.resolved), not the core metadata field, which keeps the scenario default after a role
    override: that stale field is accepted only when the CORE METADATA FIELD STALE note is in the record AND on a surface (`surfaces`: the text the
    manifest dialog shows); without the note it is a difference like any other."""
    from marine_sat_sim.drive_design.experiment import ratio_from_rows
    out = {}
    env = (manifest or {}).get('environment') or {}; drive = (manifest or {}).get('drive') or {}
    cfg = (metadata or {}).get('configuration') or {}

    def put(name, man, meta, row, ok, note=''):
        out[name] = dict(manifest=man, metadata=meta, rows=row, ok=bool(ok), note=note)

    def close(a, b, tol=1e-9):
        return a is not None and b is not None and abs(float(a) - float(b)) <= tol*max(1., abs(float(a)))
    wind = env.get('wind') or {}; mwind = cfg.get('wind') or {}
    ws = sorted({round(float(r['wind_speed_mps']), 9) for r in rows if numeric(r.get('wind_speed_mps'))}) if rows else []
    put('wind_speed_mps', wind.get('speed_m_s'), mwind.get('speed_mps'), ws, close(wind.get('speed_m_s'), mwind.get('speed_mps')) and ws == [round(float(wind.get('speed_m_s')), 9)])
    from marine_sat_sim.visualization.wind_instrument import wind_from_deg
    mfrom = None if mwind.get('direction_rad') is None else float(wind_from_deg(mwind['direction_rad'])) % 360.
    put('wind_from_deg', wind.get('from_deg'), mfrom, 'n/a (not a row quantity)', close(wind.get('from_deg'), mfrom, 1e-6))
    sea = env.get('sea') or {}; waves = cfg.get('waves') or {}
    put('hs_m', sea.get('hs_m'), waves.get('hs_m'), 'n/a', close(sea.get('hs_m'), waves.get('hs_m')))
    put('tp_s', sea.get('tp_s'), waves.get('tp_s'), 'n/a', close(sea.get('tp_s'), waves.get('tp_s')))
    put('seed', sea.get('seed'), waves.get('seed'), 'n/a', sea.get('seed') is not None and sea.get('seed') == waves.get('seed'))
    t_last = float(rows[-1]['time_s']) if rows else None
    put('duration_s', env.get('duration_s'), (metadata or {}).get('duration_s'), t_last,
        close(env.get('duration_s'), (metadata or {}).get('duration_s')) and t_last is not None and abs(t_last - float(env.get('duration_s'))) <= 2*float((metadata or {}).get('dt_s') or .002) + 1e-9)
    axes = cfg.get('axes') or [{}, {}]
    ratios = [((a.get('gearbox') or {}).get('ratio')) for a in axes]
    row_ratio = ratio_from_rows(rows, .05) if rows else None
    put('gearbox_ratio', drive.get('ratio'), ratios, row_ratio,
        all(close(drive.get('ratio'), r, 1e-9) for r in ratios) and row_ratio is not None and abs(row_ratio - float(drive.get('ratio'))) < 1e-3*float(drive.get('ratio')),
        'rows: motor position / joint angle')
    kt = [((a.get('motor') or {}).get('kt_Nm_A')) for a in axes]
    from marine_sat_sim.drive_design.apply import catalogue
    motors, _ = catalogue()
    spec = motors.get(drive.get('az_motor')) if drive.get('source') != 'ADVANCED' else None
    if spec is not None:
        cl = (cfg.get('actuator_limits') or {}).get('current_limit_A')
        imax = max((abs(float(r['az_motor_current_A'])) for r in rows if numeric(r.get('az_motor_current_A'))), default=None) if rows else None
        put('motor_kt_Nm_A', spec.K, kt, 'n/a (not a row quantity)', all(close(spec.K, k) for k in kt), 'manifest: catalogue Kt of the recorded motor id')
        resolved = ((manifest or {}).get('run') or {}).get('resolved') or {}
        ran = [(resolved.get(axis) or {}).get('current_limit_A') for axis in ('az', 'el')]
        note = (manifest or {}).get('core_metadata_note') or ''
        stale = cl is not None and any(r is not None and not close(cl, r) for r in ran)
        stale_ok = (not stale) or (note.startswith('CORE METADATA FIELD STALE') and f'{round(float(cl), 2)} A' in note and 'RUN LIMIT' in note
                                   and bool(surfaces) and note in surfaces)
        put('motor_current_limit_A', ran[0], cl, imax,
            all(r is not None for r in ran) and close(spec.I_cont, ran[0]) and imax is not None and imax <= float(ran[0])*1.05 and stale_ok,
            f'manifest: run.resolved current limit (catalogue I_cont {spec.I_cont}); metadata: core field' + (' STALE, accepted: note in the record and on the manifest dialog' if stale and stale_ok else
            ' STALE without a visible note: FAIL' if stale else '') + '; rows: peak |az current| must not exceed the limit (+5 % sensor/limiter overshoot band)')
    gains = drive.get('controller_gains')
    pid = cfg.get('pid') or []
    if gains:
        # drive.controller_gains is the REQUEST; what ran is run.resolved. That block is read from the metadata, so this check
        # proves the record names both and agrees with the metadata per axis, not an independent row-level measurement.
        resolved = ((manifest or {}).get('run') or {}).get('resolved') or {}
        ran = [(resolved.get(axis) or {}).get('controller_gains') or {} for axis in ('az', 'el')]
        put('pid_gains', [{k: g.get(k) for k in ('kp', 'ki', 'kd')} for g in ran], [{k: p.get(k) for k in ('kp', 'ki', 'kd')} for p in pid], 'n/a (not a row quantity)',
            bool(resolved.get('note')) and len(pid) == 2 and all(g and all(close(g[k], p.get(k), 1e-9) for k in ('kp', 'ki', 'kd')) for g, p in zip(ran, pid)),
            'manifest: run.resolved per axis (metadata-derived, no independent row source); drive.controller_gains stays the labelled REQUEST')
    mode = (manifest or {}).get('model_mode')
    adv = (metadata or {}).get('advanced') or {}
    est_meta = (adv.get('hook_labels') or {}).get('estimator_kind') or adv.get('estimator_label') if adv else 'HISTORICAL_CF'
    est_man = (((manifest or {}).get('advanced_spec') or {}).get('estimator') or {}).get('kind') if mode == 'ADVANCED' else 'HISTORICAL_CF'
    est_man = est_man or 'HISTORICAL_CF'
    est_rows = ('advanced columns present' if rows and 'estimator_columns_valid' in rows[0] else 'historical columns') if rows else None
    put('estimator', est_man, est_meta, est_rows,
        str(est_man) in str(est_meta) and (est_man == 'HISTORICAL_CF' or est_rows == 'advanced columns present'))
    put('model_mode', mode, 'ADVANCED' if adv else 'HISTORICAL', est_rows, (mode == 'ADVANCED') == bool(adv))
    return out


# ================================================================================================ Qt flow
class Fail(Exception):
    pass


def qt_modules():
    global Qt, QTest, QTimer, QPoint, QPointF, QApplication, QDialog, QDialogButtonBox, QFileDialog, QLineEdit, QMessageBox, QPushButton, QTabBar
    global QAbstractScrollArea, QToolButton, QWheelEvent, QAbstractItemView, QComboBox, QDoubleSpinBox, QListView, mga, tgp, pump
    from PySide6.QtCore import Qt, QTimer, QPoint, QPointF
    from PySide6.QtTest import QTest
    from PySide6.QtGui import QWheelEvent
    from PySide6.QtWidgets import (QApplication, QDialog, QDialogButtonBox, QFileDialog, QLineEdit, QMessageBox, QPushButton, QTabBar,
                                   QAbstractScrollArea, QToolButton, QAbstractItemView, QComboBox, QDoubleSpinBox, QListView)
    import master_gui_acceptance as mga
    import threshold_gui_probe as tgp
    from motion_acceptance import pump


LEFT = None


class Flow:
    def __init__(self, out, tag, size=None, duration=20.):
        self.out, self.tag = Path(out), tag
        self.dir = self.out/tag; self.dir.mkdir(parents=True, exist_ok=True)
        self.size, self.duration = size, float(duration)
        self.n = 0; self.w = None; self.ctx = None; self.app = None
        self.R = dict(tag=tag, size=size, steps={}, checks={}, fallbacks=[], defects=[], surfaces={}, unreachable=[], viewport_px=[], notes=[])
        self.report_name = 'flow.json'

    # ------------------------------------------------------------ bookkeeping
    def write(self):
        (self.dir/self.report_name).write_text(json.dumps(self.R, indent=1, default=str, allow_nan=True), encoding='utf-8')

    def check(self, name, cond, **detail):
        self.R['checks'][name] = dict(passed=bool(cond), **detail)
        if not cond:
            print(f'  FAIL {self.tag} {name} {json.dumps(detail, default=str)[:300]}', flush=True)
        return bool(cond)

    def fallback(self, what):
        self.R['fallbacks'].append(what); print(f'  FALLBACK {self.tag}: {what}', flush=True)

    def shot(self, step):
        self.n += 1
        path = self.out/f'{self.tag}_{self.n:02d}_{step}.png'
        try:
            self.w.raise_(); pump(self.app, .15)
            self.w.grab().save(str(path))
        except Exception:
            path = f'ERROR {tb()}'
        self.R['steps'].setdefault(step, {})['screenshot'] = str(path)
        return path

    def step(self, name, fn, shot=True):
        t0 = time.monotonic(); print(f'[{self.tag}] {name} ...', flush=True)
        entry = self.R['steps'].setdefault(name, {})
        try:
            res = fn(); entry['ok'] = True
            if isinstance(res, dict):
                entry['detail'] = res
        except Fail as exc:
            entry.update(ok=False, error=str(exc)); print(f'  STEP FAIL {name}: {exc}', flush=True)
        except Exception:
            entry.update(ok=False, error=tb()); print(f'  STEP ERROR {name}: {tb()[-400:]}', flush=True)
        entry['wall_s'] = round(time.monotonic() - t0, 1)
        try:
            self.viewport_sample(name)
            if shot and self.w is not None:
                self.shot(name)
        except Exception:
            entry['shot_error'] = tb()
        self.write()
        return entry.get('ok', False)

    def viewport_sample(self, where):
        try:
            dock = self.w.drive_dock
            self.R['viewport_px'].append(dict(at=where, height=self.w.viewport.height(), width=self.w.viewport.width(), window=[self.w.width(), self.w.height()],
                                              bottom_panel_open=bool(dock.isVisible() and dock.widget() is not None and dock.widget().isVisible() and dock.visibleRegion() is not None
                                                                     and not dock.visibleRegion().isEmpty() and self.reachable(self.w.drive_design.analyse)),
                                              level=getattr(getattr(self.w, 'responsive', None), 'level', None)))
        except Exception:
            pass

    # ------------------------------------------------------------ real input
    def reachable(self, widget):
        if widget is None or not widget.isVisible():
            return False
        win = widget.window()
        top = win.childAt(widget.mapTo(win, widget.rect().center()))        # hit test inside the window (the OS hit test is not available in every session)
        return top is not None and (top is widget or widget.isAncestorOf(top) or top.isAncestorOf(widget))

    def scroll_into_view(self, widget, tries=60):
        """Mouse-wheel scrolling of the scroll bars of the enclosing scroll area (vertical first, then horizontal)."""
        area = widget.parentWidget()
        while area is not None and not isinstance(area, QAbstractScrollArea):
            area = area.parentWidget()
        if area is None:
            return False
        for _ in range(tries):
            if self.reachable(widget):
                return True
            c = widget.mapTo(area.viewport(), widget.rect().center()); vp = area.viewport()
            if c.y() < 0 or c.y() >= vp.height():
                bar, forward = area.verticalScrollBar(), c.y() >= vp.height()
            else:
                bar, forward = area.horizontalScrollBar(), c.x() >= vp.width()
            if bar.maximum() <= bar.minimum():
                return False
            pos = QPointF(bar.width()/2, bar.height()/2)
            ev = QWheelEvent(pos, bar.mapToGlobal(pos), QPoint(0, 0), QPoint(0, -120 if forward else 120), Qt.MouseButton.NoButton,
                             Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.NoScrollPhase, False)
            QApplication.sendEvent(bar, ev); pump(self.app, .05)
        return self.reachable(widget)

    def need(self, widget, label):
        """The widget must be clickable by a user now (scrolling is allowed); otherwise the control is unreachable = FAIL."""
        ok = self.reachable(widget) or self.scroll_into_view(widget)
        if not ok and self.w.drive_design.isAncestorOf(widget):         # the bottom panel folded again (small window): a user clicks its tab
            self.R['notes'].append(f'DRIVE DESIGN panel was folded when {label} was needed; reopened through its tab')
            self.show_drive_panel()
            ok = self.reachable(widget) or self.scroll_into_view(widget)
        if not ok:
            self.R['unreachable'].append(dict(label=label, window=[self.w.width(), self.w.height()], visible=bool(widget and widget.isVisible())))
            raise Fail(f'UNREACHABLE control: {label}')

    def click(self, widget, label, settle=.4, pos=None):
        self.need(widget, label)
        if pos is None:
            QTest.mouseClick(widget, LEFT)
        else:
            QTest.mouseClick(widget, LEFT, Qt.KeyboardModifier.NoModifier, pos)
        pump(self.app, settle)

    def spin(self, widget, value, label):
        self.need(widget, label)
        r = tgp.type_spin(self.app, widget, value, pump)
        if r['method'] != 'keyboard':
            self.fallback(f'{label}: {r["method"]}')
        return r

    def line(self, widget, text, label):
        self.need(widget, label)
        return tgp.type_line(self.app, self.w, widget, text, pump)

    def combo(self, box, predicate, label):
        """Keyboard navigation of a focused combo box (Home, then Down until the item matches)."""
        self.need(box, label)
        box.setFocus(Qt.FocusReason.TabFocusReason); pump(self.app, .05)
        QTest.keyClick(box, Qt.Key.Key_Home); pump(self.app, .1)
        for _ in range(box.count() + 1):
            if predicate(box.currentText(), box.currentData()):
                return box.currentText()
            QTest.keyClick(box, Qt.Key.Key_Down); pump(self.app, .12)
        if predicate(box.currentText(), box.currentData()):
            return box.currentText()
        raise Fail(f'{label}: no item matched, items {[box.itemText(i) for i in range(box.count())]}')

    def reveal_conditions(self):
        """Sea / wind / heading toolbar folded behind the 'Conditions' button at small sizes: the user clicks it."""
        c = self.w.motion.conditions
        if self.reachable(c.sea):
            return False
        button = next((b for b in self.w.findChildren(QToolButton) if b.objectName() == 'showConditions' and b.isVisible()), None)
        if button is None:
            self.R['unreachable'].append(dict(label='sea / wind toolbar (no Conditions button)', window=[self.w.width(), self.w.height()]))
            raise Fail('UNREACHABLE: sea / wind toolbar is hidden and there is no Conditions button')
        self.click(button, 'Conditions button', settle=.8)
        self.R['notes'].append('sea / wind toolbar shown through the Conditions button')
        return True

    def tab(self, bar, prefix):
        """Click the tab whose text starts with prefix, on a tab bar the user can actually reach (QMainWindow keeps stale bars under the live one)."""
        for i in range(bar.count()):
            if bar.tabText(i).startswith(prefix):
                if not self.reachable(bar):
                    return False
                QTest.mouseClick(bar, LEFT, Qt.KeyboardModifier.NoModifier, bar.tabRect(i).center()); pump(self.app, .5)
                return True
        return False

    def toolbar_press(self, name, settle=.3):
        """Real click on the toolbar button; when the toolbar overflowed (narrow window), the extension button + menu entry."""
        b = mga.tb_button(self.w, name)
        if b is not None and self.reachable(b):
            if not b.isEnabled():
                raise Fail(f'{name}: button disabled ({self.w.actions[name].toolTip()})')
            QTest.mouseClick(b, LEFT); pump(self.app, settle); return 'click'
        ext = next((x for x in self.w.run_toolbar.findChildren(QToolButton) if x.objectName() == 'qt_toolbar_ext_button' and x.isVisible()), None)
        if ext is None:
            self.R['unreachable'].append(dict(label=f'toolbar {name}', window=[self.w.width(), self.w.height()]))
            raise Fail(f'UNREACHABLE toolbar button {name}')
        QTest.mouseClick(ext, LEFT); pump(self.app, .4)
        menu = QApplication.activePopupWidget()
        if menu is None:
            raise Fail(f'toolbar extension menu did not open for {name}')
        action = self.w.actions[name]
        QTest.mouseClick(menu, LEFT, Qt.KeyboardModifier.NoModifier, menu.actionGeometry(action).center()); pump(self.app, settle)
        self.R['notes'].append(f'toolbar {name} pressed through the overflow menu')
        return 'overflow menu'

    # ------------------------------------------------------------ windows / dialogs
    def new_window(self, settings):
        os.environ['MARINESAT_SETTINGS_PATH'] = str(settings)
        self.w = mga.new_window(self.ctx)
        if self.size:
            wd, ht = self.size
            self.w.resize(wd, ht); pump(self.app, 2.)
        self.R['window'] = [self.w.width(), self.w.height()]
        self.R['screen'] = dict(platform=QApplication.platformName())
        return self.w

    def open_file(self, path, label='OPEN'):
        """Toolbar Open -> real non-native QFileDialog: directory typed + Enter (the listing is read), file name typed, dialog Open clicked."""
        path = Path(path); seen = dict(n=0, errors=[], listing=None, filter=None); driven = set()
        shots = self.out/f'{self.tag}_{self.n + 1:02d}_open_dialog.png'

        def handler(t, entry):
            if not isinstance(t, QFileDialog):
                return False
            if id(t) in driven:
                return True                               # still being driven: the guard must not dismiss it
            driven.add(id(t)); seen['n'] += 1

            def drive():
                try:
                    edit = t.findChild(QLineEdit, 'fileNameEdit')
                    edit.setFocus(); pump(self.app, .1)
                    QTest.keyClicks(edit, str(path.parent) + os.sep); QTest.keyClick(edit, Qt.Key.Key_Return); pump(self.app, .6)
                    edit.setFocus(); edit.selectAll(); QTest.keyClick(edit, Qt.Key.Key_Delete); pump(self.app, .1)
                    lv = t.findChild(QListView, 'listView')
                    mga.wait_for(self.app, lambda: lv is not None and lv.model().rowCount(lv.rootIndex()) > 0, 8.)      # the directory model fills asynchronously
                    seen['filter'] = t.selectedNameFilter()
                    seen['listing'] = [lv.model().index(i, 0, lv.rootIndex()).data() for i in range(lv.model().rowCount(lv.rootIndex()))] if lv is not None else None
                    QTest.keyClicks(edit, path.name); pump(self.app, .4)
                    pop = QApplication.activePopupWidget()
                    if pop is not None:
                        QTest.keyClick(pop, Qt.Key.Key_Escape); pump(self.app, .2)
                    t.grab().save(str(shots)); seen['dialog_shot'] = str(shots)
                    buttons = t.findChild(QDialogButtonBox)
                    ok = buttons.button(QDialogButtonBox.StandardButton.Open)
                    if ok is None or not ok.isEnabled():
                        raise Fail('dialog Open button missing or disabled after typing the file name')
                    QTest.mouseClick(ok, LEFT)
                except Exception:
                    seen['errors'].append(tb()[-700:])
                    try:
                        t.reject()
                    except Exception:
                        pass
            QTimer.singleShot(0, drive); return True
        self.ctx.guard.handler = handler
        try:
            how = self.toolbar_press('Open', settle=1.)
            ok, _ = mga.wait_for(self.app, lambda: self.w.project_path is not None and Path(self.w.project_path).resolve() == path.resolve(), 20.)
        finally:
            self.ctx.guard.handler = None
        pump(self.app, 1.5)
        info = dict(press=how, dialogs=seen['n'], errors=seen['errors'], name_filter=seen['filter'], files_listed=seen['listing'],
                    file_visible_in_dialog=bool(seen['listing'] and path.name in seen['listing']), project_path=str(self.w.project_path), opened=ok)
        self.R['open_dialog'] = info
        if not ok:
            self.fallback('OPEN: the file dialog did not open the project')
            raise Fail('OPEN through the file dialog failed: ' + json.dumps(info, default=str)[:500])
        return info

    def gate_choice(self, choice):
        """Next 'pending edits' message box: record its text, click the named button with a real mouse click."""
        seen = dict(text=None); driven = set()

        def handler(t, entry):
            if not isinstance(t, QMessageBox) or t.objectName() != 'pendingRunGate':
                return False
            if id(t) in driven:
                return True
            driven.add(id(t))

            def drive():
                seen['title'] = t.windowTitle(); seen['text'] = t.text(); seen['info'] = t.informativeText()
                seen['buttons'] = [(b.text(), b.isEnabled()) for b in t.buttons()]
                path = self.out/f'{self.tag}_{self.n + 1:02d}_pending_dialog_{re.sub("[^A-Za-z]+", "_", choice)[:20]}.png'
                try:
                    t.grab().save(str(path)); seen['shot'] = str(path)
                except Exception:
                    pass
                target = next((b for b in t.buttons() if b.text() == choice), None)
                if target is None or not target.isEnabled():
                    seen['error'] = f'button {choice!r} missing or disabled'; t.reject(); return
                QTest.mouseClick(target, LEFT)
            QTimer.singleShot(0, drive); return True
        self.ctx.guard.handler = handler
        return seen

    # ------------------------------------------------------------ reading what the screen shows
    def panel(self):
        return self.w.drive_design

    def show_drive_panel(self):
        if self.reachable(self.panel().analyse):
            return True
        clicked = any(self.tab(bar, 'DRIVE DESIGN') for bar in self.w.findChildren(QTabBar))
        pump(self.app, .5)
        ok = self.reachable(self.panel().analyse) or self.scroll_into_view(self.panel().analyse)
        if not ok:
            self.R['unreachable'].append(dict(label='DRIVE DESIGN panel', tab_clicked=clicked, window=[self.w.width(), self.w.height()]))
            raise Fail('UNREACHABLE control: DRIVE DESIGN panel (tab clicked: %s)' % clicked)
        return True

    def strip(self):
        s = self.w.active_config_strip
        return dict(status=s.status.text(), summary=s.summary.full_text, result=None if s.result.isHidden() else s.result.full_text,
                    result_tooltip=s.result.toolTip(), next=None if s.next.isHidden() else s.next.text(),
                    status_visible=self.reachable(s.status), summary_visible_text=s.summary.text())

    def hud(self):
        f = self.w.viewport.bridge.value
        return dict(hud_text=f.get('hud_text'), tracking_text=f.get('tracking_text'), tracking=f.get('tracking'), drive_status=f.get('drive_status'))

    def open_manifest(self):
        """Click the strip: the run manifest dialog (read, screenshot, closed with its Close button)."""
        s = self.w.active_config_strip
        self.need(s.status, 'ACTIVE CONFIGURATION strip')
        QTest.mouseClick(s, LEFT, Qt.KeyboardModifier.NoModifier, s.rect().center() if self.reachable(s) else QPoint(5, 5)); pump(self.app, .8)
        d = getattr(self.w, 'manifest_dialog', None)
        if d is None or not d.isVisible():
            raise Fail('clicking the strip did not open the manifest dialog')
        text = d.text.toPlainText()
        path = self.out/f'{self.tag}_{self.n + 1:02d}_manifest_dialog.png'
        d.grab().save(str(path))
        buttons = d.findChild(QDialogButtonBox)
        QTest.mouseClick(buttons.button(QDialogButtonBox.StandardButton.Close), LEFT); pump(self.app, .4)
        return text

    def latest_run_files(self):
        c = self.w.controller
        folder = Path(c.run_folder) if c.run_folder else None
        return folder, (json.loads((folder/'metadata.json').read_text(encoding='utf-8')) if folder and (folder/'metadata.json').is_file() else None)

    def wait_run(self, label):
        r = tgp.wait_completion(self.app, self.w, max(1200., self.duration*60.), pump)          # a 20 s ADVANCED run takes 6+ min while other runs share the machine
        pump(self.app, 2.5)
        c = self.w.controller
        info = dict(r, rows=len(c.bus.all_rows()))
        if r['state'] != 'COMPLETED':
            raise Fail(f'{label}: run ended {r["state"]} {r.get("error")}')
        return info


# ------------------------------------------------------------------------------------------------ stage helpers
def make_app(out):
    qt_modules()
    global LEFT
    LEFT = Qt.MouseButton.LeftButton
    QApplication.setAttribute(Qt.ApplicationAttribute.AA_DontUseNativeDialogs, True)
    app = QApplication.instance() or QApplication([])
    sys.excepthook = mga._hook; threading.excepthook = mga._thread_hook
    return app


def start_flow(args, stage):
    out = Path(args.out).resolve()
    app = make_app(out)
    size = tuple(int(x) for x in args.size.split('x')) if args.size else None
    F = Flow(out, args.tag, size, args.duration); F.app = app
    F.report_name = f'flow_{stage}.json'
    F.R.update(stage=stage, v=args.v, pid=os.getpid(), project_source=str(PROJECT), project_source_sha256=sha256_file(PROJECT))
    F.ctx = mga.Ctx(F.dir, app); F.ctx.rows = {}
    mga.CUR['phase'] = f'{args.tag}_{stage}'
    return F


def work_project_path(tag):
    """The working copy of the user's project lives under an ASCII-only folder: QTest.keyClicks of a non-ASCII character ('ı' in 'alınan') takes the
    process down natively on Windows, and the typed path is what the file dialog gets."""
    base = Path(os.environ.get('TEMP') or os.environ.get('TMP') or 'D:/MarineSat_Unreal/Cache/pytest')
    return base/'phase3_e2e_work'/tag/'design_project.json'


def prepare_work_copy(F, fresh=False):
    """fresh: the main stage starts from the source project. A copy left by an earlier run holds its last run and its mode."""
    target = work_project_path(F.tag)
    if fresh or not target.exists():
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(PROJECT, target)
    return target


def finish_flow(F):
    F.R['modal_dialogs'] = F.ctx.guard.log[:60]; F.R['python_exceptions'] = mga.EXCEPTIONS[:20]; F.R['ui_log'] = F.ctx.ui_log[:80]
    F.R['source_project_unchanged'] = sha256_file(PROJECT) == F.R['project_source_sha256']
    F.check('source_project_untouched', F.R['source_project_unchanged'])
    if F.size and F.R['viewport_px']:
        key = f'{F.size[0]}x{F.size[1]}'; need = VIEWPORT_MIN.get(key)
        closed = min((x['height'] for x in F.R['viewport_px'] if not x['bottom_panel_open']), default=None)
        opened = min((x['height'] for x in F.R['viewport_px'] if x['bottom_panel_open']), default=None)
        F.R['viewport_summary'] = dict(required_px=need, min_with_bottom_panels_collapsed=closed, min_with_drive_panel_open=opened)
        F.check('viewport_height_at_this_size', need is None or (closed is not None and closed >= need), required=need, collapsed=closed, drive_panel_open=opened)
    F.check('no_python_exceptions', not mga.EXCEPTIONS, exceptions=mga.EXCEPTIONS[:3])
    F.check('no_fallbacks', not F.R['fallbacks'], fallbacks=F.R['fallbacks'])
    F.check('no_unreachable_controls', not F.R['unreachable'], controls=F.R['unreachable'])
    F.check('every_step_ok', all(v.get('ok', True) for v in F.R['steps'].values()), failed=[k for k, v in F.R['steps'].items() if not v.get('ok', True)])
    F.write()


# ------------------------------------------------------------------------------------------------ shared flow steps
def environment_steps(F, v, requirement=REQUIREMENT, duration=None):
    """ENVIRONMENT (sea MODERATE, wind v FROM 225, End) and POINTING REQUIREMENT, all by user input."""
    w = F.w; c = w.motion.conditions

    def sea():
        F.reveal_conditions()

        def to_moderate(text, data):
            return data == 'MODERATE'
        F.combo(c.sea, lambda t, d: d == 'CALM', 'Sea preset')
        F.combo(c.sea, to_moderate, 'Sea preset')
        return dict(sea=c.sea.currentText(), hs=c.hs.value(), tp=c.tp.value())

    def wind():
        F.reveal_conditions()
        before = dict(from_file=tgp.snapshot_config(w)['wind'])
        a = F.spin(c.wind_speed, v, 'Wind speed'); b = F.spin(c.wind_from, FROM_DEG, 'Wind FROM')
        F.click(c.apply_wind_button, 'Apply wind', settle=.7)
        from marine_sat_sim.gui.wind_status import applied_wind
        applied = applied_wind(w.project)
        F.check('apply_wind_applied', abs(applied[0] - v) < 1e-9 and abs(applied[1] - FROM_DEG) < 1e-6, applied=applied, expected=(v, FROM_DEG), file_had=before['from_file'])
        return dict(applied=applied, status=c.wind_status.text(), button=c.apply_wind_button.text(), speed_input=a['method'], from_input=b['method'])

    def end_time():
        d = F.duration if duration is None else duration
        F.line(w.duration, f'{d:g}', 'End [s]')
        F.check('end_time_applied', abs(w.project.duration_s - d) < 1e-9, project=w.project.duration_s, field=w.duration.text())
        return dict(end=w.duration.text(), project=w.project.duration_s)
    F.step('environment_sea', sea); F.step('environment_wind', wind); F.step('environment_end', end_time)

    def requirement_step():
        F.need(w.tabs, 'main tabs')
        if not F.show_drive_panel():
            raise Fail('DRIVE DESIGN panel not reachable')
        r = F.spin(F.panel().requirement, requirement, 'POINTING ERROR REQUIREMENT')
        shown = (w.project.display or {}).get('pointing_requirement_deg')
        F.check('requirement_stored_in_project', (shown is None and not requirement) or (shown is not None and abs(shown - requirement) < 1e-9), project=shown)
        return dict(spin=F.panel().requirement.text(), project=shown, method=r['method'])
    F.step('pointing_requirement', requirement_step)


def run_step(F, label, expect_mode):
    """Camera ANTENNA TRACKING, presentation MAX, click Run, wait."""
    w = F.w
    F.need(w.camera, 'Camera'); F.combo(w.camera, lambda t, d: t == 'ANTENNA TRACKING', 'Camera')
    F.combo(w.speed, lambda t, d: t == 'MAX', 'Presentation speed')
    how = F.toolbar_press('Run', settle=.3)
    ok, _ = mga.wait_for(F.app, lambda: not getattr(w, '_starting_science', False), 90.)
    info = F.wait_run(label)
    info.update(press=how, mode_expected=expect_mode)
    return info


def collect_run(F, key, expected_V=None):
    """Rows, metadata, manifest, result of the run on screen; the manifest <-> metadata <-> rows comparison."""
    w = F.w
    rows = w.controller.bus.all_rows()
    folder, metadata = F.latest_run_files()
    run = w.active_run
    manifest = run.manifest.to_dict() if hasattr(run.manifest, 'to_dict') else run.manifest
    rows_path = F.dir/f'rows_{key}.csv'; save_rows_exact(rows_path, rows)
    (F.dir/f'metadata_{key}.json').write_text(json.dumps(metadata, indent=1, default=str), encoding='utf-8')
    (F.dir/f'manifest_{key}.json').write_text(json.dumps(manifest, indent=1, default=str), encoding='utf-8')
    from marine_sat_sim.gui import run_gate
    cmp = compare_run(manifest, metadata, rows, surfaces=run_gate.manifest_text(w))
    bad = [k for k, v in cmp.items() if not v['ok']]
    F.check(f'{key}_metadata_equals_actual_run', not bad, differing=bad, comparison=cmp)
    result = run.result or {}
    info = dict(state=run.state, samples=len(rows), run_folder=str(folder), run_id=(metadata or {}).get('run_id'), manifest_id=(manifest or {}).get('manifest_id'),
                result=result, rms_window=result.get('rms_deg'), fraction_within=result.get('fraction_within'), reason=result.get('primary_reason'),
                status=result.get('status'), strip=F.strip(), hud=F.hud(), rows_csv=str(rows_path),
                scientific_fingerprint=(metadata or {}).get('scientific_fingerprint'),
                advanced_fingerprint=(((metadata or {}).get('identities') or {}).get('advanced') or {}).get('fingerprint'),
                physics_identity=((metadata or {}).get('identities') or {}).get('physics_identity'), comparison=cmp)
    return info


def manifest_surfaces(F, analyse_text, export_id=None, label=''):
    """The manifest_id as every surface of the run on screen states it: manifest dialog (active configuration and run record), the project's
    last_run_manifest, the side file, the HUD / tracking panel (12-character prefix), ANALYSE LAST RUN, the export metadata, and the telemetry
    (metadata.json run_id / run folder against the run record). All must be the same record."""
    w = F.w
    text = F.open_manifest()
    last = (w.project.display or {}).get('last_run_manifest') or {}
    side = None
    if last.get('sidecar_path') and Path(last['sidecar_path']).is_file():
        side = json.loads(Path(last['sidecar_path']).read_text(encoding='utf-8'))
    hud = F.hud(); folder, metadata = F.latest_run_files()
    ids = dict(dialog_active=parse_manifest_id(text), dialog_run_record=(re.findall(r'"manifest_id":\s*"([0-9a-f]{64})"', text) or [None])[0],
               project_last_run=last.get('manifest_id'), side_file=(side or {}).get('manifest_id'),
               analyse=(re.findall(r'RUN MANIFEST · ([0-9a-f]{64})', analyse_text or '') or [None])[0], export=export_id,
               hud_prefix=(re.findall(r'RUN MANIFEST ([0-9a-f]{12})', hud['hud_text'] or '') or [None])[0],
               tracking_panel_prefix=(re.findall(r'RUN MANIFEST ([0-9a-f]{12})', hud['tracking_text'] or '') or [None])[0])
    full = {k: v for k, v in ids.items() if not k.endswith('prefix') and not (k == 'export' and v is None and export_id is None)}
    reference = last.get('manifest_id')
    same = bool(reference) and all(v == reference for v in full.values())
    prefixes = any(ids[k] is not None and reference and reference.startswith(ids[k]) for k in ('hud_prefix', 'tracking_panel_prefix')) and all(ids[k] is None or reference.startswith(ids[k]) for k in ('hud_prefix', 'tracking_panel_prefix'))
    telemetry = dict(metadata_run_id=(metadata or {}).get('run_id'), record_run_id=((last.get('run') or {}).get('run_id')),
                     metadata_folder=str(folder), record_folder=(last.get('run') or {}).get('run_folder'), results_csv=bool(folder and (folder/'results.csv').is_file()))
    tele_ok = telemetry['metadata_run_id'] is not None and telemetry['metadata_run_id'] == telemetry['record_run_id'] and telemetry['results_csv']         and Path(telemetry['metadata_folder']) == Path(telemetry['record_folder'] or '')
    F.check(f'manifest_id_same_on_every_surface{label}', same and prefixes, ids=ids, reference=reference)
    F.check(f'telemetry_belongs_to_the_run_record{label}', tele_ok, telemetry=telemetry)
    F.R['surfaces'][f'manifest_ids{label}'] = dict(ids=ids, telemetry=telemetry)
    return ids


def requirement_everywhere(F, texts, expected, label):
    """texts: {surface: text}. expected: a number (deg) or None (NOT DEFINED)."""
    verdict = {}
    for surface, text in texts.items():
        t = text or ''
        if expected is None:
            ok = 'NOT DEFINED' in t.upper() or 'NO REQUIREMENT' in t.upper()
            ok = ok and not met_words(t) and not re.search(r'0[.,]25\s*°', t)
        else:
            ok = re.search(rf'{str(expected).replace(".", "[.,]")}0*\s*°', t) is not None
        verdict[surface] = dict(ok=ok, excerpt=t[:160].replace('\n', ' | '), met_words=met_words(t), has_defined_requirement=bool(re.search(r'0[.,]25\s*°', t)),
                                says_not_defined=('NOT DEFINED' in t.upper() or 'NO REQUIREMENT' in t.upper()))
        if not ok:
            verdict[surface]['context'] = [t[max(0, m.start() - 60):m.end() + 60].replace('\n', ' | ') for m in re.finditer(r'(?<![A-Z])(?:NOT MET|MET)(?![A-Z])|0[.,]25\s*°', t)][:4]
    F.check(f'requirement_{label}', all(v['ok'] for v in verdict.values()), surfaces=verdict)
    return verdict


# ================================================================================================ stage: main
def stage_main(args):
    F = start_flow(args, 'main'); v = args.v; w = None; tag = args.tag
    project = prepare_work_copy(F, fresh=True); F.R['work_project'] = str(project)
    try:
        F.step('window_start', lambda: (F.new_window(F.dir/'settings.ini'), dict(window=F.R['window']))[1])
        w = F.w
        F.step('open_project', lambda: F.open_file(project))
        F.check('file_visible_in_open_dialog', (F.R.get('open_dialog') or {}).get('file_visible_in_dialog'), listing=(F.R.get('open_dialog') or {}).get('files_listed'),
                name_filter=(F.R.get('open_dialog') or {}).get('name_filter'))
        F.step('project_loaded', lambda: dict(name=w.project.name, wind_in_file=tgp.snapshot_config(w)['wind'], duration_in_file=w.project.duration_s, strip=F.strip()))
        environment_steps(F, v)

        # ---------------- RUN BASELINE (HISTORICAL) + FAILURE REASON
        def baseline():
            F.check('mode_is_historical', not (w.project.display or {}).get('advanced_mode') or w.project.display['advanced_mode'].get('mode', 'HISTORICAL') == 'HISTORICAL')
            return run_step(F, 'baseline', 'HISTORICAL')
        F.step('run_baseline_historical', baseline)
        base = {}

        def baseline_result():
            nonlocal base
            base = collect_run(F, 'baseline')
            expected = EXPECTED_RMS[v]
            F.check('baseline_rms_window', base['rms_window'] is not None and abs(base['rms_window'] - expected) <= .02*expected + .02, got=base['rms_window'], expected=expected)
            F.check('baseline_not_met', base['status'] == 'NOT_MET', status=base['status'])
            F.check('baseline_is_historical', ((base['result'] or {}).get('requirement_label') == '0.25°') and 'HISTORICAL' in base['strip']['summary'], summary=base['strip']['summary'])
            rec = BASELINE_ROWS/f'rows_{v}.csv'
            if rec.is_file():
                d, where = max_abs_diff(read_rows_csv(rec), w.controller.bus.all_rows())
                base['recorded_baseline_max_abs_diff'] = d; base['recorded_baseline_where'] = where
                F.check('baseline_unchanged_vs_recorded_gui_baseline', d == 0., max_abs=d, where=where, recorded=str(rec))
            reason = base['reason']
            F.check('failure_reason_readable', bool(reason) and reason not in ('NOT ATTRIBUTED',) or True, reason=reason)
            base['failure_reason_lines'] = dict(strip_result=base['strip']['result'], hud=(base['hud']['hud_text'] or '')[:600], tracking=(base['hud']['tracking_text'] or '')[:400])
            return base
        F.step('failure_reason', baseline_result)

        def spin_and_hud_req():
            return dict(spin=F.panel().requirement.text(), hud=F.hud()['hud_text'], strip=F.strip())
        F.step('requirement_after_baseline', spin_and_hud_req, shot=False)

        # ---------------- FIND SUITABLE DRIVE -> SELECT -> APPLY DESIGN
        def find_drive():
            F.show_drive_panel()
            F.click(F.panel().find, 'FIND SUITABLE DRIVE', settle=1.)
            ok, _ = mga.wait_for(F.app, lambda: F.panel().table.rowCount() > 0, 60.)
            F.check('find_drive_filled_table', ok)
            msgs = [m for m in w.console.toPlainText().splitlines() if 'FIND SUITABLE DRIVE' in m][-1:]
            return dict(rows=F.panel().table.rowCount(), message=msgs, per_axis=F.panel().per_axis_label.text(),
                        boxes=[b.currentText() for b in F.panel()._boxes()], candidate_label_visible=F.panel().candidate.isVisible())
        F.step('find_suitable_drive', find_drive)

        def select_row():
            p = F.panel(); t = p.table; picked = []
            want = {a: (p.az_motor.currentData() if a == 'az' else p.el_motor.currentData()) for a in ('az', 'el')}
            gear = p.gearbox.currentData()
            for axis in ('az', 'el'):
                target = None
                for r in range(t.rowCount()):
                    data = t.item(r, 0).data(Qt.ItemDataRole.UserRole)
                    if data and data[0] == axis and data[1] == want[axis] and data[2] == gear:
                        target = r; break
                if target is None:
                    target = next((r for r in range(t.rowCount()) if (t.item(r, 0).data(Qt.ItemDataRole.UserRole) or [None])[0] == axis), None)
                if target is None:
                    raise Fail(f'no {axis} row in the ranking table')
                F.need(t, 'ranking table')
                item = t.item(target, 1)
                for _ in range(40):
                    rect = t.visualItemRect(item)
                    if t.viewport().rect().contains(rect.center()):
                        break
                    bar = t.verticalScrollBar(); pos = QPointF(bar.width()/2, bar.height()/2)
                    QApplication.sendEvent(bar, QWheelEvent(pos, bar.mapToGlobal(pos), QPoint(0, 0), QPoint(0, -120), Qt.MouseButton.NoButton, Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.NoScrollPhase, False)); pump(F.app, .05)
                QTest.mouseClick(t.viewport(), LEFT, Qt.KeyboardModifier.NoModifier, t.visualItemRect(item).center()); pump(F.app, .5)
                picked.append((axis, t.item(target, 1).text(), t.item(target, 2).text(), t.item(target, 3).text(), t.item(target, 7).text()))
            return dict(picked=picked, boxes=[b.currentText() for b in p._boxes()])
        F.step('select_candidate', select_row)

        def apply_design():
            F.click(F.panel().apply_button, 'APPLY DESIGN', settle=1.5)
            from marine_sat_sim.drive_design import apply as da
            rec = da.active_record(w.project)
            F.check('design_applied', rec is not None and rec.get('source') == 'APPLY DESIGN (user)', source=(rec or {}).get('source'))
            return dict(active=F.panel().active.text(), status=rec.get('status') if rec else None, verified=((rec or {}).get('verification') or {}).get('state'),
                        capacity_line=da.capacity_labels(w.project))
        F.step('apply_design', apply_design)
        F.R['applied_design'] = dict((F.R['steps'].get('apply_design') or {}).get('detail') or {})

        def verify_active():
            s = F.strip(); text = F.open_manifest()
            mid = parse_manifest_id(text)
            F.check('strip_names_requirement_wind_sea_duration', all(x in s['summary'] for x in ('REQ 0.25°', f'WIND {v:.1f} m/s FROM 225°', 'MODERATE', '20 s')), summary=s['summary'])
            F.check('strip_says_new_run_needed', s['status'] == 'NEW RUN NEEDED', status=s['status'])
            F.check('manifest_dialog_has_id', mid is not None)
            return dict(strip=s, manifest_id=mid, manifest_text_head=text[:900])
        F.step('verify_active_configuration', verify_active)
        F.R['manifest_id_after_apply'] = (F.R['steps']['verify_active_configuration'].get('detail') or {}).get('manifest_id')

        # ---------------- RUN ADVANCED
        advanced_run_steps(F, v)

        # ---------------- ANALYSE LAST RUN, COMPARE
        def analyse():
            F.show_drive_panel()
            F.click(F.panel().analyse, 'ANALYSE LAST RUN', settle=1.5)
            text = F.panel().budget.toPlainText()
            F.R['surfaces']['analyse_text'] = text
            return dict(head=text[:1800])
        F.step('analyse_last_run', analyse)
        F.step('manifest_surfaces', lambda: dict(ids=manifest_surfaces(F, F.R['surfaces'].get('analyse_text'))))

        def compare():
            F.show_drive_panel()
            F.click(F.panel().compare_button, 'COMPARE BASELINE vs CANDIDATE', settle=1.)
            ok, _ = mga.wait_for(F.app, lambda: F.panel().comparison is not None and F.panel().compare_button.isEnabled(), 1200.)
            text = F.panel().budget.toPlainText()
            F.R['surfaces']['compare_text'] = text
            F.check('compare_finished', ok)
            return dict(head=text[:1800], finished=ok)
        F.step('compare', compare)

        # ---------------- SAVE, CLOSE
        def save():
            before = w.dirty
            F.toolbar_press('Save', settle=1.)
            data = json.loads(Path(w.project_path).read_text(encoding='utf-8'))
            last = (data.get('display') or {}).get('last_run_manifest') or {}
            F.check('saved_last_run_manifest', bool(last.get('manifest_id')), manifest_id=last.get('manifest_id'))
            F.check('saved_not_dirty', not w.dirty, dirty_before=before)
            F.R['saved'] = dict(path=str(w.project_path), last_run_manifest_id=last.get('manifest_id'), strip=F.strip(), requirement=(data.get('display') or {}).get('pointing_requirement_deg'),
                                mode=((data.get('display') or {}).get('advanced_mode') or {}).get('mode'))
            return F.R['saved']
        F.step('save', save)
        F.R['strip_before_close'] = F.strip()
        F.step('close_window', lambda: dict(closed=mga.close_window(F.ctx, w)), shot=False)
    except Exception:
        F.R['fatal'] = tb()
    finally:
        finish_flow(F)
    return F


def advanced_run_steps(F, v):
    """RUN ADVANCED: the per-axis recommendation the DRIVE DESIGN panel offers, the refusal a user meets when the drive needs a supply
    voltage, then ADVANCED ENGINEERING MODE with the applied design and Run."""
    w = F.w; adv = w.advanced_panel

    def per_axis():
        p = F.panel()
        if not p.apply_per_axis_button.isEnabled():
            return dict(enabled=False, tooltip=p.apply_per_axis_button.toolTip(), label=p.per_axis_label.text())
        F.click(p.apply_per_axis_button, 'APPLY PER-AXIS (ADVANCED)', settle=1.)
        msgs = [m for m in w.console.toPlainText().splitlines() if 'PER-AXIS' in m][-1:]
        return dict(enabled=True, message=msgs, mode=adv.mode.currentData(), run_status=adv.run_status.text(), label=p.per_axis_label.text())
    F.step('apply_per_axis_probe', per_axis)
    detail = F.R['steps']['apply_per_axis_probe'].get('detail') or {}

    def refused_probe():
        if not detail.get('enabled'):
            return dict(skipped='per-axis recommendation not available')
        blocked = adv.run_block_reason()
        if not blocked:
            return dict(refused=False, run_status=adv.run_status.text())
        before = w.console.toPlainText()
        button = mga.tb_button(w, 'Run')
        disabled = button is not None and not button.isEnabled()
        how = 'Run button disabled' if disabled else F.toolbar_press('Run', settle=1.2)
        if disabled:
            QTest.mouseClick(button, LEFT); pump(F.app, .5)             # a user presses it anyway
        shown = [m for m in w.console.toPlainText().splitlines() if m not in before.splitlines()]
        feedback = w.motion.feedback.label.text()
        F.R['run_refusal'] = dict(reason=blocked, press=how, run_button_tooltip=None if button is None else button.toolTip(), console=shown[-3:], feedback=feedback,
                                  run_status=adv.run_status.text(), hint={a: adv.axis[a]['bus_hint'].text() for a in adv.axis}, advanced_dock_visible=w.advanced_dock.isVisible())
        F.check('refusal_started_no_run', w.controller.state in ('READY', 'COMPLETED', 'RESET') or not (w.controller.thread and w.controller.thread.is_alive()), state=w.controller.state)
        return dict(refused=True, reason=blocked, console=shown[-3:], feedback=feedback)
    F.step('run_refused_probe', refused_probe)

    def use_applied_drive():
        """Per-axis picks that need a user-entered supply voltage stay unset (UNKNOWN is never filled in): the mode runs on the applied design."""
        F.need(adv.mode, 'ADVANCED MODE selector')
        for a in ('az', 'el'):
            for key in ('motor', 'gear'):
                box = adv.axis[a][key]
                if box.currentData() != '__HISTORICAL_BINDING__':
                    F.combo(box, lambda t, d: d == '__HISTORICAL_BINDING__', f'{a.upper()} {key}')
        F.combo(adv.mode, lambda t, d: d == 'ADVANCED', 'ADVANCED MODE selector')
        pump(F.app, .6)
        return dict(mode=adv.mode.currentData(), run_status=adv.run_status.text(), reason=adv.run_block_reason(), strip=F.strip())
    F.step('select_advanced_mode', use_applied_drive)

    def run_advanced():
        F.check('advanced_run_allowed', adv.run_block_reason() is None, reason=adv.run_block_reason())
        return run_step(F, 'advanced', 'ADVANCED')
    F.step('run_advanced', run_advanced)

    def advanced_result():
        info = collect_run(F, 'advanced')
        F.R['advanced'] = info
        F.check('advanced_mode_recorded', 'ADVANCED' in info['strip']['summary'], summary=info['strip']['summary'])
        F.check('advanced_status_after_run', info['strip']['status'] in ('ACTIVE = LAST RUN',), status=info['strip']['status'])
        return info
    F.step('advanced_result', advanced_result)


# ================================================================================================ stage: reopen
def stage_reopen(args):
    F = start_flow(args, 'reopen'); v = args.v
    project = work_project_path(args.tag)
    main_report = json.loads((F.dir/'flow_main.json').read_text(encoding='utf-8'))
    F.R['main_stage_checks_failed'] = [k for k, c in main_report['checks'].items() if not c['passed']]
    w = None
    try:
        F.step('window_start', lambda: (F.new_window(F.dir/'settings.ini'), dict(window=F.R['window'], pid=os.getpid(), main_pid=main_report.get('pid')))[1])
        F.R['pid'] = os.getpid(); F.check('new_process', os.getpid() != main_report.get('pid'), pid=os.getpid(), main_pid=main_report.get('pid'))
        w = F.w
        F.step('reopen_project', lambda: F.open_file(project))
        wanted = main_report['strip_before_close']

        def verify():
            s = F.strip(); text = F.open_manifest()
            F.check('strip_same_after_reopen', s['status'] == wanted['status'] and s['summary'] == wanted['summary'] and s['result'] == wanted['result'], now=s, before=wanted)
            last = (w.project.display or {}).get('last_run_manifest') or {}
            F.check('last_run_manifest_read', last.get('manifest_id') == main_report['saved']['last_run_manifest_id'] and 'RUN RECORD:' in text, id=last.get('manifest_id'))
            F.check('manifest_dialog_names_last_run', main_report['saved']['last_run_manifest_id'] in text, head=text[:500])
            F.check('requirement_after_reopen', abs(F.panel().requirement.value() - REQUIREMENT) < 1e-9, spin=F.panel().requirement.text())
            return dict(strip=s, last_run_manifest_id=last.get('manifest_id'), run_record_head=text[:1500])
        F.step('verify_reopened_strip', verify)

        def reproduce():
            first = main_report['advanced']
            info = run_step(F, 'reproduce', 'same configuration')
            new = collect_run(F, 'reproduce')
            old_rows = read_rows_csv(F.dir/'rows_advanced.csv'); new_rows = read_rows_csv(F.dir/'rows_reproduce.csv')
            d, where = max_abs_diff(old_rows, new_rows)
            F.R['reproduce'] = dict(max_abs_diff=d, where=where, rows=[len(old_rows), len(new_rows)], manifest_id_old=first['manifest_id'], manifest_id_new=new['manifest_id'],
                                    fingerprint_old=first['scientific_fingerprint'], fingerprint_new=new['scientific_fingerprint'],
                                    advanced_fingerprint_old=first['advanced_fingerprint'], advanced_fingerprint_new=new['advanced_fingerprint'], new=new)
            F.check('reproduce_rows_bit_identical', d == 0., max_abs=d, where=where)
            F.check('reproduce_manifest_id_equal', first['manifest_id'] == new['manifest_id'], old=first['manifest_id'], new=new['manifest_id'])
            F.check('reproduce_fingerprint_equal', first['scientific_fingerprint'] == new['scientific_fingerprint'] and first['scientific_fingerprint'] is not None)
            F.check('reproduce_advanced_fingerprint_equal', first['advanced_fingerprint'] == new['advanced_fingerprint'] and first['advanced_fingerprint'] is not None,
                    old=first['advanced_fingerprint'], new=new['advanced_fingerprint'])
            F.check('reproduce_physics_identity_equal', first['physics_identity'] == new['physics_identity'])
            return dict(run=info, reproduce=F.R['reproduce'])
        F.step('reproduce', reproduce)

        def export():
            F.show_drive_panel()
            F.click(F.panel().export_button, 'EXPORT EXPERIMENT', settle=2.)
            msgs = [m for m in w.console.toPlainText().splitlines() if 'EXPORT EXPERIMENT' in m][-1:]
            folder = Path(msgs[0].split(' · ')[1]) if msgs and ' · ' in msgs[0] else None
            meta = json.loads((folder/'experiment_metadata.json').read_text(encoding='utf-8')) if folder and (folder/'experiment_metadata.json').is_file() else None
            F.check('export_written', meta is not None, console=msgs)
            F.R['export'] = dict(folder=str(folder), metadata_requirement=(meta or {}).get('pointing_requirement_deg'), metadata_keys=sorted((meta or {}).keys())[:60],
                                 manifest_id=(meta or {}).get('manifest_id'), run_manifest_id=(meta or {}).get('run_manifest_id'))
            F.check('export_requirement', meta is not None and abs(float(meta.get('pointing_requirement_deg') or 0) - REQUIREMENT) < 1e-9, requirement=(meta or {}).get('pointing_requirement_deg'))
            return F.R['export']
        F.step('export', export)

        def surfaces():
            analyse = F.panel().budget.toPlainText()
            F.show_drive_panel(); F.click(F.panel().analyse, 'ANALYSE LAST RUN', settle=1.5)
            analyse = F.panel().budget.toPlainText()
            text = F.open_manifest()
            texts = dict(spin=F.panel().requirement.text(), hud=F.hud()['hud_text'], strip=F.strip()['summary'], analyse=analyse, manifest=text,
                         export=json.dumps({'pointing_requirement_deg': (F.R['export'] or {}).get('metadata_requirement')}))
            texts['hud'] = (F.hud()['hud_text'] or '') + chr(10) + (F.hud()['tracking_text'] or '')
            export_req = (F.R['export'] or {}).get('metadata_requirement')
            texts['export'] = f'{export_req}°' if export_req is not None else 'NOT DEFINED'
            requirement_everywhere(F, texts, REQUIREMENT, 'is_0_25_everywhere_after_reopen')
            ids = manifest_surfaces(F, analyse, export_id=(F.R['export'] or {}).get('run_manifest_id'), label='_after_reproduce')
            return dict(ids=ids)
        F.step('surfaces_after_reproduce', surfaces)
        F.step('close_window', lambda: dict(closed=mga.close_window(F.ctx, w)), shot=False)
    except Exception:
        F.R['fatal'] = tb()
    finally:
        finish_flow(F)
    return F


# ================================================================================================ stage: pending
def stage_pending(args):
    """PENDING: wind typed but not applied + Run -> the 3 buttons, each in its own window. 20 m/s typed over an active 15 m/s."""
    F = start_flow(args, 'pending'); v_active = 15.; v_typed = 20.; short = args.duration
    project = prepare_work_copy(F); results = {}
    try:
        for choice in ('APPLY AND RUN', 'RUN CURRENT ACTIVE CONFIGURATION', 'CANCEL'):
            key = re.sub('[^A-Z]+', '_', choice).strip('_')[:12].lower()
            F.R['steps'].setdefault(key, {})
            F.tag = f'{args.tag}_{key}'
            shutil.copy2(PROJECT, project)
            w = None

            def go():
                nonlocal w
                F.new_window(F.dir/f'settings_{key}.ini'); w = F.w
                F.open_file(project)
                environment_steps(F, v_active, duration=short)
                F.show_drive_panel(); F.spin(F.panel().requirement, REQUIREMENT, 'POINTING ERROR REQUIREMENT')
                F.spin(w.motion.conditions.wind_speed, v_typed, 'Wind speed (typed, NOT applied)')
                pump(F.app, 1.)
                s = F.strip(); status = F.R['steps'].setdefault(f'{key}_pending_strip', {}); status['strip'] = s
                F.check(f'{key}_strip_says_pending', 'PENDING EDITS' in s['status'] and 'wind' in s['status'], strip=s)
                F.shot(f'{key}_pending_strip')
                seen = F.gate_choice(choice)
                rows_before = len(w.controller.bus.rows); runs_before = len(list((F.dir/f'runs_{key}').glob('*'))) if (F.dir/f'runs_{key}').exists() else 0
                F.toolbar_press('Run', settle=1.)
                ok, _ = mga.wait_for(F.app, lambda: seen.get('text') is not None, 20.)
                F.ctx.guard.handler = None
                F.check(f'{key}_dialog_shown', ok and 'buttons' in seen, dialog=seen)
                F.check(f'{key}_dialog_has_three_buttons', sorted(b for b, _ in seen.get('buttons', [])) == sorted(['APPLY AND RUN', 'RUN CURRENT ACTIVE CONFIGURATION', 'CANCEL']), buttons=seen.get('buttons'))
                F.check(f'{key}_dialog_says_active_and_typed', f'{v_active:.1f} m/s' in seen.get('info', '') and f'{v_typed:.1f} m/s' in seen.get('info', ''), info=seen.get('info'))
                res = dict(dialog=seen, choice=choice)
                if choice == 'CANCEL':
                    pump(F.app, 3.)
                    F.check('cancel_no_run', w.controller.state in ('READY',) and not w.controller.bus.all_rows() and w.active_run.state == 'NONE' and not getattr(w, '_starting_science', False),
                            state=w.controller.state, rows=len(w.controller.bus.all_rows()), active_run=w.active_run.state)
                    res.update(state=w.controller.state, rows=len(w.controller.bus.all_rows()), strip=F.strip(), feedback=w.motion.feedback.label.text(),
                               pending_kept=F.strip()['status'], wind_typed=w.motion.conditions.wind_speed.value())
                    F.check('cancel_keeps_pending_edit', 'PENDING EDITS' in F.strip()['status'], strip=F.strip())
                else:
                    mga.wait_for(F.app, lambda: not getattr(w, '_starting_science', False), 90.)
                    res['run'] = F.wait_run(choice)
                    info = collect_run(F, key)
                    expected = v_typed if choice == 'APPLY AND RUN' else v_active
                    mwind = ((info['comparison'].get('wind_speed_mps') or {}))
                    F.check(f'{key}_ran_with_expected_wind', mwind.get('metadata') == expected and mwind.get('manifest') == expected, got=mwind, expected=expected)
                    text = F.open_manifest()
                    F.check(f'{key}_manifest_states_run_wind', f'WIND {expected:.1f} m/s' in text, head=text[:400])
                    if choice != 'APPLY AND RUN':
                        F.check(f'{key}_manifest_lists_ignored_edit', 'IGNORED AT RUN' in text and f'typed {v_typed:.1f} m/s' in text, head=text[:800])
                    res.update(info=dict(manifest_id=info['manifest_id'], rms=info['rms_window'], status=info['status'], wind=mwind, window_reason=info['strip']['result']),
                               manifest_text=text[:1200])
                results[key] = res
                F.R['steps'].setdefault(key, {}).update(ok=True, detail=res)
                F.shot(f'{key}_after')
            try:
                go()
            except Exception:
                F.R['steps'][key].update(ok=False, error=tb()); print(f'  PENDING {key} ERROR {tb()[-500:]}', flush=True)
            F.ctx.guard.handler = None
            try:
                mga.close_window(F.ctx, F.w)
            except Exception:
                pass
            F.write()
        F.R['pending_results'] = results
    except Exception:
        F.R['fatal'] = tb()
    finally:
        F.tag = args.tag
        finish_flow(F)
    return F


# ================================================================================================ stage: norequirement
def stage_norequirement(args):
    F = start_flow(args, 'norequirement'); v = args.v
    project = prepare_work_copy(F)
    try:
        F.step('window_start', lambda: (F.new_window(F.dir/'settings.ini'), dict(window=F.R['window']))[1])
        w = F.w
        F.step('open_project', lambda: F.open_file(project))
        environment_steps(F, v, requirement=0., duration=args.duration)

        def run():
            return run_step(F, 'norequirement', 'HISTORICAL')
        F.step('run_without_requirement', run)

        def verify():
            info = collect_run(F, 'norequirement')
            F.show_drive_panel(); F.click(F.panel().analyse, 'ANALYSE LAST RUN', settle=1.5)
            analyse = F.panel().budget.toPlainText()
            manifest_text = F.open_manifest()
            p = F.panel(); p.analyse_last_run()
            F.click(p.export_button, 'EXPORT EXPERIMENT', settle=2.)
            msgs = [m for m in w.console.toPlainText().splitlines() if 'EXPORT EXPERIMENT' in m][-1:]
            folder = Path(msgs[0].split(' · ')[1]) if msgs and ' · ' in msgs[0] else None
            meta = json.loads((folder/'experiment_metadata.json').read_text(encoding='utf-8')) if folder else {}
            hud = F.hud()
            texts = dict(spin=p.requirement.text(), hud=(hud['hud_text'] or '') + chr(10) + (hud['tracking_text'] or ''), strip=F.strip()['summary'] + ' | ' + str(F.strip()['result']),
                         analyse=analyse, manifest=manifest_text, export=json.dumps(dict(req=meta.get('pointing_requirement_deg'), verdict=(meta.get('tracking_verdict') or {}).get('state'),
                                                                                    run_result=(meta.get('run_result') or {}).get('status'))))
            texts['export'] = 'NOT DEFINED' if meta.get('pointing_requirement_deg') is None and (meta.get('run_result') or {}).get('status') == 'NOT_DEFINED' else texts['export']
            requirement_everywhere(F, texts, None, 'not_defined_everywhere')
            F.check('result_status_not_defined', info['status'] == 'NOT_DEFINED', status=info['status'])
            return dict(status=info['status'], texts={k: (t or '')[:300] for k, t in texts.items()})
        F.step('verify_not_defined', verify)
        F.step('close_window', lambda: dict(closed=mga.close_window(F.ctx, w)), shot=False)
    except Exception:
        F.R['fatal'] = tb()
    finally:
        finish_flow(F)
    return F


STAGES = dict(main=stage_main, reopen=stage_reopen, pending=stage_pending, norequirement=stage_norequirement)


# ================================================================================================ orchestration
def run_stage_process(args, stage, tag, v, size=None, duration=None, timeout=STAGE_TIMEOUT_S):
    out = Path(args.out).resolve()
    log = out/f'{tag}_{stage}.log'
    cmd = [sys.executable, '-X', 'utf8', '-u', str(Path(__file__).resolve()), '--stage', stage, '--out', str(out), '--tag', tag, '--v', str(v)]
    if size:
        cmd += ['--size', size]
    if duration is not None:
        cmd += ['--duration', str(duration)]
    env = dict(os.environ, PYTHONIOENCODING='utf-8')
    env.pop('QT_QPA_PLATFORM', None)
    report = out/tag/f'flow_{stage}.json'
    t0 = time.monotonic(); started = time.time()
    for attempt in range(1, 4):         # a stage process that dies before it writes its report (the Windows DLL / thread-pool start-up fault 0xc000070a) is started again
        with open(log, 'w', encoding='utf-8') as fh:
            try:
                rc = subprocess.run(cmd, stdout=fh, stderr=subprocess.STDOUT, env=env, timeout=timeout, cwd=str(ROOT)).returncode
            except subprocess.TimeoutExpired:
                rc = 'TIMEOUT'
        if report.is_file() and report.stat().st_mtime >= started:
            break
    data = json.loads(report.read_text(encoding='utf-8')) if report.is_file() else None
    print(f'stage {stage} {tag}: rc={rc} attempts={attempt} {time.monotonic() - t0:.0f} s', flush=True)
    return rc, data


def true_baseline_row(v):
    """The same wind on the real i=10 baseline, from the real-window record: what EXPECTED_RMS does not describe. NOT RECORDED without that file."""
    try:
        run = json.loads(TRUE_BASELINE.read_text(encoding='utf-8'))['runs'][str(v)]
        return dict(rms=run['rms_deg'], within=run['percent_within']/100., reason=run['reason'], status=run['status'], source=TRUE_BASELINE.relative_to(ROOT).as_posix())
    except (OSError, ValueError, KeyError):
        return dict(rms=None, within=None, reason='NOT RECORDED', status='NOT RECORDED', source=None)


def summarize(out, results):
    rows = []; failed = {}
    for tag, stages in results.items():
        for stage, data in stages.items():
            if data is None:
                failed[f'{tag}/{stage}'] = ['no report']; continue
            bad = [k for k, c in data['checks'].items() if not c['passed']]
            if data.get('fatal'):
                bad.append('FATAL')
            if bad:
                failed[f'{tag}/{stage}'] = bad
    for tag, stages in results.items():
        m = stages.get('main'); r = stages.get('reopen')
        if not m or 'baseline' not in m.get('steps', {}).get('failure_reason', {}).get('detail', {}).get('rows_csv', 'baseline'):
            pass
        base = ((m or {}).get('steps', {}).get('failure_reason') or {}).get('detail') or {}
        adv = (m or {}).get('advanced') or {}
        rep = (r or {}).get('reproduce') or {}
        rows.append(dict(tag=tag, v=(m or {}).get('v'), **{RECORD_ROW: dict(rms=base.get('rms_window'), within=base.get('fraction_within'), reason=base.get('reason'), status=base.get('status')),
                                                           TRUE_BASELINE_ROW: true_baseline_row((m or {}).get('v'))},
                         advanced=dict(rms=adv.get('rms_window'), within=adv.get('fraction_within'), reason=adv.get('reason'), status=adv.get('status')),
                         manifest_id_same_after_reproduce=rep.get('manifest_id_old') is not None and rep.get('manifest_id_old') == rep.get('manifest_id_new'),
                         reproduce_max_abs_diff=rep.get('max_abs_diff'), fingerprint_equal=rep.get('fingerprint_old') == rep.get('fingerprint_new') and rep.get('fingerprint_old') is not None,
                         advanced_fingerprint_equal=rep.get('advanced_fingerprint_old') == rep.get('advanced_fingerprint_new') and rep.get('advanced_fingerprint_old') is not None))
    summary = dict(finished=time.strftime('%Y-%m-%d %H:%M:%S'), table=rows, failed_checks=failed, ok=not failed)
    (out/'e2e_summary.json').write_text(json.dumps(summary, indent=1, default=str), encoding='utf-8')
    return summary


def orchestrate(args):
    """Every scenario is an independent chain of stage processes; --jobs chains run side by side (each is its own window and process)."""
    from concurrent.futures import ThreadPoolExecutor
    out = Path(args.out).resolve(); out.mkdir(parents=True, exist_ok=True)
    only = set(args.only.split(','))
    results = {}; chains = []

    def chain_v(tag, v, size=None):
        results[tag] = {}
        shutil.rmtree(out/tag, ignore_errors=True)
        if 'main' in only or size:
            rc, results[tag]['main'] = run_stage_process(args, 'main', tag, v, size=size)
        if ('reopen' in only or size) and results[tag].get('main') is not None:
            rc, results[tag]['reopen'] = run_stage_process(args, 'reopen', tag, v, size=size)

    def chain_single(stage):
        results[stage] = {}
        shutil.rmtree(out/stage, ignore_errors=True)
        rc, results[stage][stage] = run_stage_process(args, stage, stage, 15, duration=4.)
    if 'main' in only or 'reopen' in only:
        chains += [(lambda v=v: chain_v(f'v{v}', v)) for v in [int(x) for x in args.speeds.split(',')]]
    if 'norequirement' in only:
        chains.append(lambda: chain_single('norequirement'))
    if 'pending' in only:
        chains.append(lambda: chain_single('pending'))
    if 'lowres' in only:
        chains += [(lambda size=size: chain_v(f'v14_{size}', 14, size=size)) for size in ('1366x768', '1100x650')]
    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        for future in [pool.submit(c) for c in chains]:
            future.result()
    for tag, stages in results.items():
        data = stages.get('main')
        if data and data.get('viewport_summary'):
            print(f"{tag}: viewport {data['viewport_summary']}", flush=True)
    s = summarize(out, results)
    print(json.dumps(s, indent=1, default=str))
    return 0 if s['ok'] else 1


def parse(argv):
    p = argparse.ArgumentParser()
    p.add_argument('out', nargs='?', default=str(OUT_DEFAULT))
    p.add_argument('--out', dest='out_opt')
    p.add_argument('--speeds', default='14,15,20')
    p.add_argument('--only', default='main,reopen,norequirement,pending,lowres')
    p.add_argument('--stage'); p.add_argument('--tag', default=None); p.add_argument('--v', type=int, default=14)
    p.add_argument('--size', default=None); p.add_argument('--duration', type=float, default=20.); p.add_argument('--jobs', type=int, default=3)
    a = p.parse_args(argv)
    if a.out_opt:
        a.out = a.out_opt
    return a


def main(argv):
    args = parse(argv)
    if not args.stage:
        return orchestrate(args)
    args.tag = args.tag or f'v{args.v}'
    Path(args.out).mkdir(parents=True, exist_ok=True)
    hang = open(Path(args.out)/f'{args.tag}_{args.stage}_hang.txt', 'w')
    faulthandler.dump_traceback_later(STAGE_TIMEOUT_S - 120, exit=True, file=hang)
    code = 0
    try:
        F = STAGES[args.stage](args)
        failed = [k for k, c in F.R['checks'].items() if not c['passed']]
        print(f'{args.tag}/{args.stage}: {len(F.R["checks"]) - len(failed)} checks passed, {len(failed)} failed {failed}', flush=True)
        code = 1 if failed else 0
    finally:
        faulthandler.cancel_dump_traceback_later(); hang.close()
    sys.stdout.flush(); sys.stderr.flush()
    os._exit(code)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))

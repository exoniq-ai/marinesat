"""USER-OBSERVED 14 -> 15 m/s TRACKING-LOSS THRESHOLD: real-GUI reproduction + GUI/headless parity (measurement only).

Usage:
  python -X utf8 examples/threshold_gui_probe.py OUT PROJECT_PATH [speeds=13,14,14.5,15,16,20] [duration_s=20]
                                                 [direction=225] [requirement=0.25]
Positional or key=value arguments after PROJECT_PATH are accepted (speeds comma-separated, m/s; direction = wind FROM, deg;
requirement = POINTING ERROR REQUIREMENT, deg).

Per wind speed, from a CLEAN MainWindow (fresh settings file in OUT):
  1. open PROJECT_PATH through the toolbar Open button (same QAction as File > Open) with the non-native QFileDialog driven
     (name filter widened, selectFile, accept); fallback main.install_project(load_project(path), path). The method is recorded.
  2. POINTING ERROR REQUIREMENT spin box (DRIVE DESIGN panel, objectName 'pointingRequirement'): keyboard input.
  3. End [s] line edit: keyboard input + Return.
  4. Conditions toolbar wind speed / FROM spin boxes: keyboard input, then a real mouse click on 'Apply wind'.
  5. Camera ANTENNA TRACKING, real mouse click on the Run toolbar button, wait for completion (timeout duration*12+60 s).
  The serialized project at Run press is saved to OUT/config_<speed>.json (the authoritative configuration); the
  EngineeringConfiguration the GUI actually started is hashed. After completion: metrics from controller.bus.all_rows(),
  lock fraction with service_sequence.tracking_readout and the viewport's own tracking_policy, HUD / tracking text,
  screenshots, OUT/rows_<speed>.csv.
Parity: every config_<speed>.json is re-run headlessly (import_project -> drive_design.apply.configure ->
SimulationController.start_configuration, the GUI's compile path) and the rows are compared value by value.
Writes OUT/threshold_gui.json (rewritten after every step). Every step is wrapped; every wait has a timeout; modal dialogs
are recorded and dismissed by master_gui_acceptance.ModalGuard; faulthandler aborts a hung process.
"""
import csv, faulthandler, hashlib, json, math, os, sys, threading, time, traceback, multiprocessing
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
DEFAULTS = dict(speeds='13,14,14.5,15,16,20', duration_s='20', direction='225', requirement='0.25')
USER_SOURCE = 'USER-DEFINED POINTING ERROR REQUIREMENT'   # label viewport.install_components() writes into tracking_policy


# ---------------------------------------------------------------- small helpers (no Qt)
def tb():
    return traceback.format_exc()[-2000:]


def sha(text):
    return hashlib.sha256(text.encode('utf-8')).hexdigest()


def tag_of(speed):
    return f'{speed:g}'


def numeric(v):
    return isinstance(v, (int, float)) and not isinstance(v, str)


def as_float(v):
    return float(v) if numeric(v) else None


def write_report(out, report):
    try:
        (out/'threshold_gui.json').write_text(json.dumps(report, indent=2, default=str, allow_nan=True), encoding='utf-8')
    except Exception:
        sys.stderr.write('report write failed\n' + tb())


def save_rows_csv(path, rows):
    if not rows:
        return 0
    cols = [k for k, v in rows[0].items() if numeric(v)]
    with open(path, 'w', newline='', encoding='utf-8') as fh:
        wr = csv.writer(fh); wr.writerow(cols)
        for r in rows:
            wr.writerow([repr(float(r[k])) if k in r and numeric(r[k]) else '' for k in cols])
    return len(cols)


def dict_diff(a, b, prefix='', out=None, limit=60):
    """Paths whose values differ between two JSON-like structures (configuration digest across speeds)."""
    out = [] if out is None else out
    if len(out) >= limit:
        return out
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b), key=str):
            if k not in a or k not in b:
                out.append(f'{prefix}/{k} (only in {"second" if k not in a else "first"})')
            else:
                dict_diff(a[k], b[k], f'{prefix}/{k}', out, limit)
    elif isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        for i, (x, y) in enumerate(zip(a, b)):
            dict_diff(x, y, f'{prefix}[{i}]', out, limit)
    elif a != b:
        out.append(f'{prefix}: {str(a)[:80]} -> {str(b)[:80]}')
    return out


def policy_for(project_display, configuration):
    """Re-derivation of the viewport policy (gui/viewport.py install_components + metadata), for the headless rows:
    recorded configuration policy, overridden by the user POINTING ERROR REQUIREMENT when one is set."""
    import numpy as np
    policy = dict((configuration or {}).get('tracking_availability_policy', {}) or {})
    requirement = (project_display or {}).get('pointing_requirement_deg')
    if requirement:
        policy['pointing_tolerance_rad'] = float(np.radians(float(requirement))); policy['criterion_source'] = USER_SOURCE
    return policy


def metrics(rows, requirement, policy):
    """Pointing / lock / saturation statistics from the authoritative rows."""
    import numpy as np
    from marine_sat_sim.visualization.service_sequence import tracking_readout
    if not rows:
        return dict(samples=0)
    t = np.array([float(r.get('time_s', np.nan)) for r in rows])
    err = np.array([float(r['pointing_error_deg']) if numeric(r.get('pointing_error_deg')) else np.nan for r in rows])
    finite = err[np.isfinite(err)]
    m = dict(samples=len(rows), t_first=float(t[0]), t_last=float(t[-1]), nonfinite_error_samples=int(len(err) - len(finite)))
    if len(finite):
        m.update(error_rms_deg=float(np.sqrt(np.mean(finite**2))), error_p95_deg=float(np.percentile(finite, 95)),
                 error_max_deg=float(finite.max()), error_max_t=float(t[int(np.nanargmax(err))]), error_mean_deg=float(finite.mean()),
                 error_final_deg=float(err[-1]))
    if requirement:
        within = np.isfinite(err) & (err <= float(requirement))
        m['fraction_error_le_requirement'] = float(within.mean())
        out_idx = np.flatnonzero(~within)
        m['first_exceed_t'] = float(t[out_idx[0]]) if len(out_idx) else None
    readouts = [tracking_readout(r, policy) for r in rows]
    locked = np.array([bool(x.get('locked')) for x in readouts])
    m['fraction_locked_panel_criterion'] = float(locked.mean())
    unl = np.flatnonzero(~locked)
    m['first_unlock_t'] = float(t[unl[0]]) if len(unl) else None
    m['locked_all_samples'] = bool(locked.all())
    m['locked_final_sample'] = bool(locked[-1])
    states = {}
    for x in readouts:
        states[x.get('state')] = states.get(x.get('state'), 0) + 1
    m['readout_states'] = states
    m['readout_tolerance_deg'] = readouts[-1].get('tolerance'); m['readout_tolerance_source'] = readouts[-1].get('tolerance_source')
    reasons = {}
    for x in readouts:
        if x.get('reason'):
            key = x['reason'].split(' · WIND TORQUE')[0]
            reasons[key] = reasons.get(key, 0) + 1
    m['unlock_reasons'] = reasons

    def flag(name):
        return np.array([bool(r.get(name)) for r in rows])
    sat_any = np.zeros(len(rows), bool)
    for ax in ('az', 'el'):
        cur, volt, lim = flag(f'{ax}_current_limit_active'), flag(f'{ax}_voltage_saturated'), flag(f'{ax}_limit_hit')
        sat_any |= cur | volt
        rising = int(np.sum(lim[1:] & ~lim[:-1]) + (1 if lim[0] else 0))
        m[f'{ax}_current_limit_fraction'] = float(cur.mean()); m[f'{ax}_voltage_saturated_fraction'] = float(volt.mean())
        m[f'{ax}_travel_limit_events'] = rising; m[f'{ax}_travel_limit_fraction'] = float(lim.mean())
        for col, key in ((f'{ax}_motor_current_A', 'current_A'), (f'{ax}_wind_torque_Nm', 'wind_torque_Nm'),
                         (f'{ax}_motor_torque_Nm', 'motor_torque_Nm'), (f'{ax}_motor_voltage_V', 'voltage_V')):
            v = np.array([float(r[col]) for r in rows if numeric(r.get(col))])
            if len(v):
                m[f'{ax}_{key}'] = dict(mean=float(v.mean()), rms=float(np.sqrt(np.mean(v**2))), max_abs=float(np.abs(v).max()), final=float(v[-1]))
    m['saturation_fraction_any_axis'] = float(sat_any.mean())
    sat_idx = np.flatnonzero(sat_any)
    m['first_saturation_t'] = float(t[sat_idx[0]]) if len(sat_idx) else None
    ws = np.array([float(r['wind_speed_mps']) for r in rows if numeric(r.get('wind_speed_mps'))])
    if len(ws):
        m['wind_speed_mps'] = dict(mean=float(ws.mean()), min=float(ws.min()), max=float(ws.max()))
    return m


def compare_rows(a, b):
    """Value-by-value comparison of two row lists (GUI vs headless)."""
    import numpy as np
    r = dict(rows_gui=len(a), rows_headless=len(b))
    if not a or not b:
        r.update(identical=False, note='no rows on one side'); return r
    ca, cb = list(a[0]), list(b[0])
    r['columns_equal'] = set(ca) == set(cb); r['column_order_equal'] = ca == cb
    r['only_gui'] = sorted(set(ca) - set(cb)); r['only_headless'] = sorted(set(cb) - set(ca))
    common = [k for k in ca if k in set(cb)]
    n = min(len(a), len(b)); max_abs = 0.; first = None; per_col = {}
    for i in range(n):
        ra, rb = a[i], b[i]
        for k in common:
            x, y = ra.get(k), rb.get(k)
            if x == y or (isinstance(x, float) and isinstance(y, float) and math.isnan(x) and math.isnan(y)):
                continue
            if numeric(x) and numeric(y):
                d = abs(float(x) - float(y)); d = d if math.isfinite(d) else float('inf')
            else:
                d = float('inf')
            max_abs = max(max_abs, d); per_col[k] = max(per_col.get(k, 0.), d)
            if first is None:
                first = dict(index=i, column=k, time_s=ra.get('time_s'), gui=x, headless=y)
    r.update(compared_rows=n, max_abs_diff=max_abs, first_difference=first,
             worst_columns=dict(sorted(per_col.items(), key=lambda kv: -kv[1])[:10]),
             identical=bool(first is None and len(a) == len(b) and r['columns_equal']))
    return r


# ---------------------------------------------------------------- headless (no GUI) run of a saved configuration
def headless_run(out, config_path, duration):
    from marine_sat_sim.application.project import Project
    from marine_sat_sim.application.service import SimulationController
    from marine_sat_sim.engineering.importer import import_project
    from marine_sat_sim.drive_design.apply import configure
    text = Path(config_path).read_text(encoding='utf-8')
    project = Project.model_validate_json(text)
    res = dict(config_sha256=sha(text), reserialized_identical=(project.model_dump_json() == text))
    config = configure(import_project(project), project)       # same calls as MainWindow._start_science.work()
    res.update(configuration_hash=config.configuration_hash, scientific_fingerprint=config.scientific_fingerprint)
    controller = SimulationController(Path(out)/'headless_runs')
    controller.set_speed(None)                                  # unthrottled; presentation pacing only, no physics effect
    controller.start_configuration(config)
    timeout = duration*12. + 60.; t0 = time.monotonic()
    while controller.thread is not None and controller.thread.is_alive() and time.monotonic() - t0 < timeout:
        time.sleep(.2)
    if controller.thread is not None and controller.thread.is_alive():
        controller.stop(); controller.thread.join(20.); res['timed_out'] = True
    res.update(state=controller.state, wall_s=round(time.monotonic() - t0, 2), error=(controller.error or '')[-1200:] or None,
               run_folder=str(controller.run_folder) if controller.run_folder else None)
    rows = controller.bus.all_rows()
    configuration = (controller.metadata or {}).get('configuration', {})
    res['policy'] = policy_for(project.display, configuration)
    return res, rows, project


# ---------------------------------------------------------------- GUI pieces (Qt imported lazily)
def type_spin(app, spin, value, pump):
    """Keyboard input into a QDoubleSpinBox (locale decimal separator); setValue only as a recorded fallback."""
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    text = spin.locale().toString(float(value), 'f', spin.decimals())
    tol = 0.5*10**(-spin.decimals())
    try:
        spin.setFocus(Qt.FocusReason.OtherFocusReason); pump(app, .05)
        QTest.keyClick(spin, Qt.Key.Key_A, Qt.KeyboardModifier.ControlModifier); spin.selectAll()
        QTest.keyClicks(spin, text); QTest.keyClick(spin, Qt.Key.Key_Return); pump(app, .25)
    except Exception:
        pass
    if abs(spin.value() - float(value)) <= tol:
        return dict(method='keyboard', typed=text, value=spin.value())
    got = spin.value(); spin.setValue(float(value)); pump(app, .2)
    return dict(method='setValue fallback (keyboard gave %r)' % got, typed=text, value=spin.value())


def type_line(app, w, edit, text, pump):
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    try:
        edit.setFocus(Qt.FocusReason.OtherFocusReason); pump(app, .05); edit.selectAll()
        QTest.keyClicks(edit, text); QTest.keyClick(edit, Qt.Key.Key_Return); pump(app, .3)
    except Exception:
        pass
    return edit.text()


def open_project(ctx, w, path, R):
    """Toolbar Open (QAction shared with File > Open) + driven non-native QFileDialog; fallback install_project."""
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QFileDialog
    import master_gui_acceptance as mga
    from motion_acceptance import pump
    from marine_sat_sim.application.project import load_project
    seen = dict(dialogs=0, drive_errors=[])

    def handler(t, entry):
        if not isinstance(t, QFileDialog):
            return False                          # e.g. 'Unsaved project' -> guard presses Discard
        seen['dialogs'] += 1
        if seen['dialogs'] > 3:
            return False                          # give up: guard rejects the dialog, fallback below

        def drive():
            try:
                t.setNameFilter('All files (*)'); t.setDirectory(str(path.parent)); t.selectFile(str(path)); t.accept()
            except Exception:
                seen['drive_errors'].append(tb()[-600:])
                try:
                    t.reject()
                except Exception:
                    pass
        QTimer.singleShot(0, drive); return True
    ctx.guard.handler = handler
    try:
        method = mga.press(ctx.app, w, 'Open', settle=1.)
        ok, _ = mga.wait_for(ctx.app, lambda: w.project_path is not None and Path(w.project_path).resolve() == path.resolve(), 15.)
    except Exception:
        ok = False; method = 'ERROR ' + tb()[-400:]
    finally:
        ctx.guard.handler = None
    R['open'] = dict(press=method, dialogs_seen=seen['dialogs'], drive_errors=seen['drive_errors'])
    if ok:
        R['open']['method'] = 'FILE_OPEN_DIALOG (toolbar Open = File>Open QAction; non-native QFileDialog selectFile+accept)'
    else:
        w.install_project(load_project(path), path); pump(ctx.app, 1.)
        R['open']['method'] = 'FALLBACK main.install_project(load_project(path), path)'
    R['open']['project_path'] = str(w.project_path)
    R['open']['project_name'] = w.project.name


def snapshot_config(w):
    """Everything the GUI shows / holds as the active configuration at Run press."""
    from marine_sat_sim.drive_design import apply as da
    p = w.project; comps = {c.type: dict(c.parameters) for c in p.graph.components}
    c = w.motion.conditions; frame = w.viewport.bridge.value
    s = {}
    for key, fn in (
        ('sea', lambda: dict(ocean=comps.get('ocean'), preset=c.sea.currentText(), hs_spin=c.hs.value(), tp_spin=c.tp.value())),
        ('wind', lambda: dict(component=comps.get('wind'), override_wind_heading_rad=p.experiment_overrides.get('scenario.wind_heading_rad'),
                              speed_spin=c.wind_speed.value(), from_spin=c.wind_from.value(), status=c.wind_status.text())),
        ('heading_maneuver', lambda: dict(maneuver=c.maneuver.currentText(), summary=c.summary.text(), vessel=comps.get('vessel'),
                                          overrides=dict(p.experiment_overrides))),
        ('target', lambda: dict(satellite={k: v for k, v in comps.items() if 'sat' in k or 'orbit' in k or 'target' in k})),
        ('pointing_criterion', lambda: dict(display_requirement_deg=p.display.get('pointing_requirement_deg'),
                                            spin=w.drive_design.requirement.value(), spin_text=w.drive_design.requirement.text(),
                                            viewport_policy=dict(getattr(w.viewport, 'tracking_policy', {}) or {}),
                                            tracking_panel_text=frame.get('tracking_text'), tracking=frame.get('tracking'))),
        ('drive', lambda: dict(record={k: v for k, v in (da.active_record(p) or {}).items() if k not in ('controller',)},
                               controller={k: v for k, v in ((da.active_record(p) or {}).get('controller') or {}).items()
                                           if k in ('kp', 'ki', 'kd', 'lower', 'upper', 'status', 'derivative_filter_s', 'sample_time_s')},
                               capacity=da.capacity(p), gearbox_ratio_override=p.experiment_overrides.get('gearbox.ratio'),
                               panel_active=w.drive_design.active.text())),
        ('mode', lambda: dict(mode='HISTORICAL', estimator='HISTORICAL (GUI start path import_project -> drive_design.apply.configure; '
                              'no ADVANCED ENGINEERING MODE spec in the project)', advanced_in_project='advanced' in p.model_dump_json().lower(),
                              imu_component=comps.get('imu'), pid_component=comps.get('pid'), gearbox_component=comps.get('gearbox'),
                              az_motor_component=comps.get('az_motor'), el_motor_component=comps.get('el_motor'))),
        ('run', lambda: dict(duration_s=p.duration_s, dt_s=p.dt_s, end_field=w.duration.text(), presentation_speed=w.speed.currentText(),
                             camera=w.camera.currentText(), project_path=str(w.project_path), scenario=p.scenario)),
    ):
        try:
            s[key] = fn()
        except Exception:
            s[key] = dict(error=tb()[-600:])
    return s


def wait_completion(app, w, timeout, pump):
    c = w.controller; t0 = time.monotonic(); started = False; reason = 'timeout'
    while time.monotonic() - t0 < timeout:
        pump(app, .25)
        alive = bool(c.thread and c.thread.is_alive()); starting = bool(getattr(w, '_starting_science', False))
        if c.state in c.ACTIVE or alive:
            started = True
        if started and c.state not in c.ACTIVE and not alive:
            reason = 'terminal'; break
        if not started and not starting and c.state in ('READY', 'ERROR') and time.monotonic() - t0 > 20.:
            reason = 'did not start'; break
    if reason == 'timeout' and c.state in c.ACTIVE:
        c.stop(); t1 = time.monotonic()
        while (c.state in c.ACTIVE or (c.thread and c.thread.is_alive())) and time.monotonic() - t1 < 25.:
            pump(app, .25)
    return dict(reason=reason, state=c.state, wall_s=round(time.monotonic() - t0, 2), error=(c.error or '')[-1500:] or None)


def gui_speed(ctx, out, project_path, speed, args, report):
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    import master_gui_acceptance as mga
    import pro_acceptance as pa
    from motion_acceptance import pump
    app = ctx.app; tag = tag_of(speed); R = dict(speed_mps=speed, steps={}); report['speeds'][tag] = R
    mga.CUR['phase'] = f'speed_{tag}'; log0, guard0, exc0 = len(ctx.ui_log), len(ctx.guard.log), len(mga.EXCEPTIONS)
    settings = out/f'settings_{tag}.ini'
    if settings.exists():
        settings.unlink()
    os.environ['MARINESAT_SETTINGS_PATH'] = str(settings)
    w = None

    def step(name, fn):
        try:
            R['steps'][name] = fn() or 'ok'
        except Exception:
            R['steps'][name] = 'ERROR ' + tb()
        write_report(out, report)
    try:
        w = mga.new_window(ctx); R['ui_errors_start'] = w.motion.feedback.errors
        step('open', lambda: open_project(ctx, w, project_path, R))
        step('show_drive_panel', lambda: (w.drive_dock.show(), w.drive_dock.raise_(), pump(app, .4)) and None)
        step('requirement', lambda: dict(type_spin(app, w.drive_design.requirement, args['requirement'], pump),
                                         objectName=w.drive_design.requirement.objectName(),
                                         display_after=w.project.display.get('pointing_requirement_deg')))

        def duration():
            text = type_line(app, w, w.duration, f'{args["duration_s"]:g}', pump)
            if abs(w.project.duration_s - args['duration_s']) > 1e-12:
                w.duration.setText(f'{args["duration_s"]:g}'); w.set_duration(); pump(app, .2)
                return dict(method='setText+set_duration fallback', field=text, project=w.project.duration_s)
            return dict(method='keyboard', field=text, project=w.project.duration_s)
        step('duration', duration)

        def wind():
            c = w.motion.conditions
            a = type_spin(app, c.wind_speed, speed, pump); b = type_spin(app, c.wind_from, args['direction'], pump)
            before = int(w.motion.feedback.errors)
            QTest.mouseClick(c.apply_wind_button, Qt.MouseButton.LeftButton); pump(app, .6)
            wc = next(x for x in w.project.graph.components if x.type == 'wind').parameters
            return dict(speed_input=a, from_input=b, click='QTest.mouseClick Apply wind', button_text=c.apply_wind_button.text(),
                        enabled=c.apply_wind_button.isEnabled(), status=c.wind_status.text(), errors=int(w.motion.feedback.errors) - before,
                        project_wind_speed=wc.get('speed'), override=w.project.experiment_overrides.get('scenario.wind_heading_rad'),
                        applied_ok=abs(float(wc.get('speed', -1)) - speed) < 1e-9)
        step('wind', wind)

        def camera():
            w.tabs.setCurrentIndex(2); w.camera.setCurrentText('ANTENNA TRACKING'); pump(app, 1.)
            return dict(camera=w.camera.currentText())
        step('camera', camera)
        R['config_at_run'] = snapshot_config(w)
        text = w.project.model_dump_json()
        (out/f'config_{tag}.json').write_text(text, encoding='utf-8')
        R['config_file'] = str(out/f'config_{tag}.json'); R['config_sha256'] = sha(text)
        w.raise_(); w.activateWindow(); pump(app, .2)
        R['run_press'] = mga.press(app, w, 'Run', settle=.2)
        ok, _ = mga.wait_for(app, lambda: not getattr(w, '_starting_science', False), 60.)
        cfg = getattr(w, 'engineering_configuration', None)
        if cfg is not None:
            try:
                R['gui_configuration'] = dict(configuration_hash=cfg.configuration_hash, scientific_fingerprint=cfg.scientific_fingerprint)
                (out/f'engineering_config_{tag}.json').write_text(cfg.model_dump_json(), encoding='utf-8')
            except Exception:
                R['gui_configuration'] = dict(error=tb()[-600:])
        R['completion'] = wait_completion(app, w, args['duration_s']*12. + 60., pump)
        pump(app, 2.)                                                        # last tick: present the final row + metadata()
        rows = w.controller.bus.all_rows(); frame = w.viewport.bridge.value
        policy = dict(getattr(w.viewport, 'tracking_policy', {}) or {})
        configuration = (w.controller.metadata or {}).get('configuration', {}) or {}
        R['gui_policy'] = policy
        R['policy_rederived'] = policy_for(w.project.display, configuration)
        R['policy_matches_rederivation'] = R['policy_rederived'] == policy
        R['config_from_run_metadata'] = {k: configuration.get(k) for k in ('waves', 'wind', 'satellite', 'initial_state', 'pid', 'imu',
                                                                            'feed_forward', 'actuator_limits', 'wind_load_model', 'radome_drag',
                                                                            'tracking_availability_policy', 'fidelity_level', 'model_version')}
        R['run_folder'] = str(w.controller.run_folder) if w.controller.run_folder else None
        try:
            (out/f'run_metadata_{tag}.json').write_text(json.dumps(w.controller.metadata, indent=1, default=str), encoding='utf-8')
        except Exception:
            pass
        R['metrics'] = metrics(rows, args['requirement'], policy)
        R['csv_columns'] = save_rows_csv(out/f'rows_{tag}.csv', rows)
        tr = frame.get('tracking') or {}
        R['final_display'] = dict(tracking_text=frame.get('tracking_text'), tracking=tr, hud=frame.get('hud'), hud_text=frame.get('hud_text'),
                                  target_hud=frame.get('target_hud'), mode=frame.get('mode'), heartbeat=w.motion.heartbeat.label.text(),
                                  feedback=w.motion.feedback.label.text(), clock=w.clock.text(), shown_t=w.motion.loop.last_t)
        R['final_display_vs_rows'] = dict(panel_locked=tr.get('locked'), rows_last_locked=R['metrics'].get('locked_final_sample'),
                                          panel_error=tr.get('error'), rows_last_error=R['metrics'].get('error_final_deg'))
        R['screenshot_window'] = mga.shotw(w, out/f'window_{tag}.png')
        try:
            pa.shot(w, out/f'viewport_{tag}.png'); R['screenshot_viewport'] = str(out/f'viewport_{tag}.png')
        except Exception:
            R['screenshot_viewport'] = 'ERROR ' + tb()[-300:]
        ctx.rows[tag] = rows
    except Exception:
        R['error'] = tb()
    finally:
        try:
            if w is not None:
                R['ui_errors_end'] = w.motion.feedback.errors
                R['window_closed'] = mga.close_window(ctx, w)
        except Exception:
            R['close_error'] = tb()[-1200:]
        R['ui_log'] = ctx.ui_log[log0:][:60]; R['modal_log'] = ctx.guard.log[guard0:][:40]; R['exceptions'] = mga.EXCEPTIONS[exc0:][:20]
        write_report(out, report)


# ---------------------------------------------------------------- main
def parse(argv):
    if len(argv) < 2:
        raise SystemExit(__doc__)
    out, project = Path(argv[0]).resolve(), Path(argv[1]).resolve()
    vals = dict(DEFAULTS); order = ['speeds', 'duration_s', 'direction', 'requirement']; pos = 0
    for a in argv[2:]:
        if '=' in a:
            k, v = a.split('=', 1); vals[k.strip()] = v.strip()
        else:
            vals[order[pos]] = a; pos += 1
    return out, project, dict(speeds=[float(x) for x in str(vals['speeds']).split(',') if x.strip()],
                              duration_s=float(vals['duration_s']), direction=float(vals['direction']), requirement=float(vals['requirement']))


def main(argv):
    out, project_path, args = parse(argv)
    out.mkdir(parents=True, exist_ok=False)
    report = dict(started=time.strftime('%Y-%m-%d %H:%M:%S'), out=str(out), project=str(project_path), args=args,
                  python=sys.version.split()[0], speeds={}, parity={})
    write_report(out, report)
    budget = sum(args['duration_s']*24. + 300. for _ in args['speeds']) + 600.
    hang = open(out/'hang_traceback.txt', 'w'); faulthandler.dump_traceback_later(budget, exit=True, file=hang)
    report['hang_budget_s'] = budget
    try:
        from PySide6.QtCore import Qt
        from PySide6.QtWidgets import QApplication
        import master_gui_acceptance as mga
        QApplication.setAttribute(Qt.ApplicationAttribute.AA_DontUseNativeDialogs, True)
        app = QApplication.instance() or QApplication([])
        sys.excepthook = mga._hook; threading.excepthook = mga._thread_hook
        ctx = mga.Ctx(out, app); ctx.rows = {}
        try:
            import PySide6
            report['pyside6'] = PySide6.__version__
        except Exception:
            pass
        if not project_path.is_file():
            report['error'] = f'project not found: {project_path}'
        else:
            for speed in args['speeds']:
                print(f'GUI {speed:g} m/s ...', flush=True)
                gui_speed(ctx, out, project_path, speed, args, report)
                m = report['speeds'][tag_of(speed)].get('metrics', {})
                print(f'  locked {m.get("fraction_locked_panel_criterion")} rms {m.get("error_rms_deg")} max {m.get("error_max_deg")}', flush=True)
        # ---------------- parity (GUI windows closed; same process; no MainWindow)
        mga.CUR['phase'] = 'parity'
        first_cfg = None
        for speed in args['speeds']:
            tag = tag_of(speed); cfg_path = out/f'config_{tag}.json'; P = dict(); report['parity'][tag] = P
            try:
                if not cfg_path.is_file():
                    P['error'] = 'no saved GUI configuration'; continue
                data = json.loads(cfg_path.read_text(encoding='utf-8'))
                if first_cfg is None:
                    first_cfg = (tag, data)
                else:
                    P['config_diff_vs_' + first_cfg[0]] = dict_diff(first_cfg[1], data)
                print(f'headless {tag} m/s ...', flush=True)
                res, rows, project = headless_run(out, cfg_path, args['duration_s'])
                P['headless'] = res
                g = report['speeds'].get(tag, {})
                gc = g.get('gui_configuration') or {}
                P['configuration_hash_equal'] = gc.get('configuration_hash') == res.get('configuration_hash') if gc else None
                P['scientific_fingerprint_equal'] = gc.get('scientific_fingerprint') == res.get('scientific_fingerprint') if gc else None
                P['policy_equal'] = (g.get('gui_policy') == res['policy']) if 'gui_policy' in g else None
                P['headless_metrics'] = metrics(rows, args['requirement'], res['policy'])
                save_rows_csv(out/f'rows_headless_{tag}.csv', rows)
                P['rows'] = compare_rows(ctx.rows.get(tag) or [], rows)
            except Exception:
                P['error'] = tb()
            write_report(out, report)
        # ---------------- summary
        summ = dict(criterion=f'service_sequence.tracking_readout with the viewport tracking_policy (user requirement {args["requirement"]} deg)')
        table = []
        for speed in args['speeds']:
            tag = tag_of(speed); g = report['speeds'].get(tag, {}); m = g.get('metrics', {}); P = report['parity'].get(tag, {})
            table.append(dict(speed=speed, open=(g.get('open') or {}).get('method', '')[:20], completed=(g.get('completion') or {}).get('state'),
                              samples=m.get('samples'), locked_all=m.get('locked_all_samples'), fraction_locked=m.get('fraction_locked_panel_criterion'),
                              first_unlock_t=m.get('first_unlock_t'), rms=m.get('error_rms_deg'), p95=m.get('error_p95_deg'), max=m.get('error_max_deg'),
                              saturation=m.get('saturation_fraction_any_axis'), final_panel=((g.get('final_display') or {}).get('tracking') or {}).get('state'),
                              parity_identical=(P.get('rows') or {}).get('identical'), parity_max_abs=(P.get('rows') or {}).get('max_abs_diff')))
        summ['table'] = table
        summ['kept_lock_all_samples'] = [r['speed'] for r in table if r['locked_all']]
        summ['lost_lock'] = [r['speed'] for r in table if r['locked_all'] is False]
        summ['parity_all_identical'] = all(r['parity_identical'] for r in table) if table else None
        kept = sorted(summ['kept_lock_all_samples']); lost = sorted(summ['lost_lock'])
        summ['threshold_bracket_mps'] = [max([s for s in kept if not lost or s < min(lost)], default=None), min(lost, default=None)]
        summ['ui_errors'] = len([e for e in ctx.ui_log if e.get('kind') == 'report_error'])
        summ['python_exceptions'] = len(mga.EXCEPTIONS); summ['modal_dialogs'] = len(ctx.guard.log)
        report['summary'] = summ
    except Exception:
        report['fatal'] = tb()
    finally:
        report['finished'] = time.strftime('%Y-%m-%d %H:%M:%S')
        report['threads_at_end'] = sorted(t.name for t in threading.enumerate())
        write_report(out, report)
        faulthandler.cancel_dump_traceback_later(); hang.close()
    print(json.dumps(report.get('summary', {}).get('table', report.get('fatal', '')), default=str, indent=1), flush=True)
    if any(t is not threading.main_thread() and not t.daemon and t.is_alive() for t in threading.enumerate()):
        os._exit(0)


if __name__ == '__main__':
    multiprocessing.freeze_support()
    main(sys.argv[1:])

"""PHASE-2 RED TEAM (Agent 13) — REAL-GUI falsification probe of the 14 -> 15 m/s threshold explanation (measurement only).

Usage (Windows, project root, PySide6 present; a visible desktop session is fine, offscreen is not required):
  python -X utf8 examples/redteam_phase2.py OUT PROJECT_PATH [seed=N] [duration_s=20] [requirement=0.25]
                                            [speeds=14,15] [adv_speed=15] [skip_advanced=0]
  OUT must not exist. seed (int) drives the randomized wind direction near 225 deg (225 + U(+-5) deg, |offset| >= 0.5 deg); when
  omitted it is drawn from os.urandom and RECORDED in OUT/redteam_gui.json.

Cases (each from a CLEAN MainWindow with a fresh QSettings INI in OUT, project opened through the real toolbar Open):
  H_225_<V>   HISTORICAL, wind FROM exactly 225 deg, V in speeds
  H_rnd_<V>   HISTORICAL, wind FROM the randomized direction, V in speeds
  A_225_<V>   ADVANCED ENGINEERING MODE set through the gui/advanced.py AdvancedModePanel widgets (mode ADVANCED, AIDED_CF,
              AZ+EL motor Kollmorgen KBMS-35X01-A with supply U_ll = drive_design.products.SUPPLY_VAC_ASSUMED (ASSUMED 480 Vac),
              gear Neugart PLE080 i=5), V = adv_speed
Per case: POINTING ERROR REQUIREMENT (keyboard), End [s] (keyboard), wind speed / FROM (keyboard) + mouse click 'Apply wind',
real mouse click on the Run toolbar button, wait (timeout), then: pointing RMS / p95 / max, lock fraction with the viewport's own
tracking policy (service_sequence.tracking_readout), HUD text incl. the DRIVE status line, the ADVANCED HUD lines, a real mouse
click on DRIVE DESIGN 'ANALYSE LAST RUN' and its headline / engineering reason / WHY text, the evaluated drive and ratio source,
screenshots (window, viewport, drive-design dock, advanced dock).
For the ADVANCED case the ANALYSE LAST RUN result is also recomputed headlessly against the drive that ACTUALLY ran (KBMS+PLE080
record) to expose any attribution against the wrong drive (red-team check: the panel evaluates the DRIVE DESIGN record).
Parity: every serialized project at Run press (OUT/config_<case>.json) is re-run headlessly through the GUI's compile path
(import_project -> drive_design.apply.configure -> SimulationController / AdvancedSimulationController(advanced=spec)) and the
rows are compared value by value.
Robustness: every step wrapped; every wait has a timeout; modal dialogs dismissed (master_gui_acceptance.ModalGuard);
faulthandler dumps tracebacks and exits on a hang; the JSON report is rewritten after every step.
Nothing in src/ is changed; no physics parameter is set by this script except the user-visible scenario inputs listed above.
"""
import faulthandler, json, math, os, random, sys, threading, time, traceback, multiprocessing
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
SRC = HERE.parent / 'src'
if SRC.is_dir() and str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))
DEFAULTS = dict(seed='', duration_s='20', requirement='0.25', speeds='14,15', adv_speed='15', skip_advanced='0')
KBMS = 'reference.kollmorgen.kbms-35x01-a'
PLE080 = 'reference.neugart.ple080-i-5'


def tb():
    return traceback.format_exc()[-2500:]


def write_report(out, report):
    try:
        (out/'redteam_gui.json').write_text(json.dumps(report, indent=2, default=str, allow_nan=True), encoding='utf-8')
    except Exception:
        sys.stderr.write('report write failed\n' + tb())


# ---------------------------------------------------------------- ADVANCED panel (gui/advanced.py widgets)
def expected_advanced_spec():
    from marine_sat_sim.drive_design.products import SUPPLY_VAC_ASSUMED
    ax = dict(motor=dict(record_id=KBMS), drive=dict(supply_line_line_rms_V=float(SUPPLY_VAC_ASSUMED)), gear=dict(record_id=PLE080))
    return dict(estimator=dict(kind='AIDED_CF'), az=dict(ax), el=dict(ax))


def configure_advanced(app, w, pump):
    """Select ADVANCED + AIDED_CF + KBMS/PLE080 per axis through the panel widgets (each change goes through the panel's own
    _changed -> store path). Falls back to gui.advanced.store + sync_from_project (recorded) if the widgets do not yield the spec."""
    from marine_sat_sim.gui import advanced as ga
    from marine_sat_sim.drive_design.products import SUPPLY_VAC_ASSUMED
    panel = w.advanced_panel; res = dict(method='panel widgets')
    try:
        w.advanced_dock.show(); w.advanced_dock.raise_(); pump(app, .3)
    except Exception:
        res['dock_error'] = tb()[-400:]

    def pick(box, data):
        idx = box.findData(data)
        if idx < 0:
            raise ValueError(f'{box.objectName()}: item {data!r} not found')
        box.setCurrentIndex(idx); pump(app, .1)
    try:
        pick(panel.mode, ga.ADVANCED); pick(panel.estimator, 'AIDED_CF')
        for a in ('az', 'el'):
            x = panel.axis[a]
            pick(x['motor'], KBMS); pick(x['bus_mode'], 'U_ll')
            x['bus_value'].setValue(float(SUPPLY_VAC_ASSUMED)); pump(app, .1)
            pick(x['gear'], PLE080)
        pump(app, .5)
    except Exception:
        res['widget_error'] = tb()[-800:]
    st = ga.stored(w.project); exp = ga.AdvancedSpec.model_validate(expected_advanced_spec()).model_dump(mode='json')
    def core(spec):
        # estimator kind + per-axis motor / drive / gear. The controller is excluded on purpose: since the D5 fix the panel
        # switches an axis whose drive changed to a design request (DESIGNED FOR SELECTED DRIVE), which is the GUI behaviour under test.
        spec = spec or {}
        return dict(estimator=(spec.get('estimator') or {}).get('kind'),
                    **{a: {k: (spec.get(a) or {}).get(k) for k in ('motor', 'drive', 'gear')} for a in ('az', 'el')})
    ok = st['mode'] == ga.ADVANCED and core(st['spec']) == core(exp)
    res['controller_from_panel'] = {a: ((st.get('spec') or {}).get(a) or {}).get('controller') for a in ('az', 'el')}
    if not ok:
        res['widget_spec'] = st; res['method'] = 'FALLBACK gui.advanced.store + panel.sync_from_project'
        ga.store(w.project, ga.ADVANCED, exp); panel.sync_from_project(); pump(app, .5)
        st = ga.stored(w.project); ok = st['mode'] == ga.ADVANCED and core(st['spec']) == core(exp)
    def safe(fn):
        try:
            return fn()
        except Exception as exc:
            return f'UNAVAILABLE {exc!r}'
    res.update(spec_ok=ok, stored=st, run_block_reason=safe(panel.run_block_reason), run_status=safe(panel.run_status.text),
               banner_shown=safe(lambda: not panel.banner.isHidden()), estimator_warning=safe(panel.estimator_warning.text),
               resolve_summary=safe(lambda: panel.summary.toPlainText()[:4000]))
    return res


# ---------------------------------------------------------------- ANALYSE LAST RUN (real click) + HUD
def analyse_last_run(app, w, pump, out, tag):
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    r = {}
    try:
        w.drive_dock.show(); w.drive_dock.raise_(); pump(app, .3)
        b = w.drive_design.analyse; r['button_enabled'] = b.isEnabled()
        QTest.mouseClick(b, Qt.MouseButton.LeftButton); pump(app, 1.5)
        text = w.drive_design.budget.toPlainText(); r['panel_text_head'] = text[:6000]
        lines = text.splitlines()
        r['headline'] = next((x for x in lines if x.startswith('TRACKING REQUIREMENT')), None)
        ev = w.drive_design.last_eval or {}
        v = ev.get('verdict') or {}
        r['verdict'] = {k: v.get(k) for k in ('headline', 'state', 'met', 'requirement_deg', 'fraction_within', 'limiting_axis', 'primary',
                                              'primary_text', 'counts', 'unexplained', 'samples_in_scope', 'engineering_reason', 'first_limit_event',
                                              'why', 'estimator_columns', 'criterion_source')}
        r['evaluated_drive'] = ev.get('evaluated_drive'); r['ratio'] = ev.get('ratio'); r['ratio_source'] = ev.get('ratio_source')
        r['ratio_warning'] = ev.get('ratio_warning'); r['drive_status'] = ev.get('drive_status')
        r['evaluation'] = {a: {k: (ev.get('evaluation') or {}).get(a, {}).get(k) for k in ('result', 'required_peak_Nm', 'available_continuous_Nm',
                                                                                          'torque_margin', 'current_margin', 'motor_name', 'gearbox_name')}
                           for a in ('az', 'el')}
        r['why_text'] = ev.get('why')
        r['feedback'] = w.motion.feedback.label.text()
        try:
            w.drive_dock.grab().save(str(out/f'drive_design_{tag}.png')); r['screenshot'] = str(out/f'drive_design_{tag}.png')
        except Exception:
            r['screenshot'] = 'ERROR ' + tb()[-300:]
    except Exception:
        r['error'] = tb()
    return r


def frame_pacing(ts):
    """Frame-interval statistics of the rendered frames during the run (afterRendering timestamps, perf_counter s)."""
    if len(ts) < 3:
        return dict(frames=len(ts))
    d = sorted((b - a)*1000. for a, b in zip(ts[:-1], ts[1:]))
    q = lambda p: d[min(len(d) - 1, int(p*(len(d) - 1)))]
    span = ts[-1] - ts[0]
    return dict(frames=len(ts), span_s=round(span, 3), mean_fps=round((len(ts) - 1)/span, 2) if span > 0 else None,
                interval_ms=dict(p50=round(q(.5), 2), p95=round(q(.95), 2), p99=round(q(.99), 2), max=round(d[-1], 2)),
                frames_over_33ms=sum(1 for x in d if x > 33.3), frames_over_50ms=sum(1 for x in d if x > 50.), frames_over_100ms=sum(1 for x in d if x > 100.))


def hud_snapshot(w):
    frame = w.viewport.bridge.value
    return dict(hud=frame.get('hud'), hud_text=frame.get('hud_text'), drive_status=frame.get('drive_status'), drive_state=frame.get('drive_state'),
                viewport_drive_status_line=getattr(w.viewport, 'drive_status_line', None), advanced_mode=frame.get('advanced_mode'),
                advanced_alert=frame.get('advanced_alert'), tracking_text=frame.get('tracking_text'), tracking=frame.get('tracking'),
                drive_panel_active=w.drive_design.active.text(), heartbeat=w.motion.heartbeat.label.text(), feedback=w.motion.feedback.label.text())


def recompute_against_actual_drive(rows, project, requirement):
    """Headless evaluate_run of the ADVANCED rows against the drive that actually ran (KBMS + PLE080 record)."""
    from marine_sat_sim.drive_design.experiment import evaluate_run
    from marine_sat_sim.drive_design import apply as da
    rec = da.design_record(KBMS, KBMS, PLE080, 1.25, requirement, source='RED TEAM actual ADVANCED drivetrain')
    ev = evaluate_run(rows, project, rec, 1.25, pointing_requirement_deg=requirement)
    v = ev['verdict']
    return dict(headline=v['headline'], primary=v['primary'], engineering_reason=v['engineering_reason'], ratio=ev['ratio'],
                evaluation={a: {k: ev['evaluation'][a].get(k) for k in ('result', 'required_peak_Nm', 'available_continuous_Nm', 'torque_margin')}
                            for a in ('az', 'el')})


# ---------------------------------------------------------------- one GUI case
def gui_case(ctx, out, project_path, case, args, report):
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    import master_gui_acceptance as mga
    import pro_acceptance as pa
    import threshold_gui_probe as tgp
    from motion_acceptance import pump
    app = ctx.app; tag = case['tag']; R = dict(case=case, steps={}); report['cases'][tag] = R
    mga.CUR['phase'] = tag; log0, guard0, exc0 = len(ctx.ui_log), len(ctx.guard.log), len(mga.EXCEPTIONS)
    settings = out/f'settings_{tag}.ini'
    if settings.exists():
        settings.unlink()
    os.environ['MARINESAT_SETTINGS_PATH'] = str(settings); R['settings_ini'] = str(settings)
    w = None

    def step(name, fn):
        try:
            R['steps'][name] = fn() or 'ok'
        except Exception:
            R['steps'][name] = 'ERROR ' + tb()
        write_report(out, report)
    try:
        w = mga.new_window(ctx)
        R['clean_launch'] = dict(project_name_before_open=w.project.name, project_path_before_open=str(w.project_path),
                                 advanced_mode_before_open=__import__('marine_sat_sim.gui.advanced', fromlist=['stored']).stored(w.project)['mode'])
        step('open', lambda: tgp.open_project(ctx, w, project_path, R))
        step('show_drive_panel', lambda: (w.drive_dock.show(), w.drive_dock.raise_(), pump(app, .4)) and None)
        step('requirement', lambda: dict(tgp.type_spin(app, w.drive_design.requirement, args['requirement'], pump),
                                         display_after=w.project.display.get('pointing_requirement_deg')))

        def duration():
            text = tgp.type_line(app, w, w.duration, f'{args["duration_s"]:g}', pump)
            if abs(w.project.duration_s - args['duration_s']) > 1e-12:
                w.duration.setText(f'{args["duration_s"]:g}'); w.set_duration(); pump(app, .2)
                return dict(method='setText+set_duration fallback', field=text, project=w.project.duration_s)
            return dict(method='keyboard', field=text, project=w.project.duration_s)
        step('duration', duration)

        def wind():
            c = w.motion.conditions
            a = tgp.type_spin(app, c.wind_speed, case['V'], pump); b = tgp.type_spin(app, c.wind_from, case['frm'], pump)
            QTest.mouseClick(c.apply_wind_button, Qt.MouseButton.LeftButton); pump(app, .6)
            wc = next(x for x in w.project.graph.components if x.type == 'wind').parameters
            from marine_sat_sim.visualization.wind_instrument import wind_from_deg
            toward = w.project.experiment_overrides.get('scenario.wind_heading_rad', wc.get('direction'))
            got_from = wind_from_deg(toward)
            return dict(speed_input=a, from_input=b, status=c.wind_status.text(), project_wind_speed=wc.get('speed'),
                        override=w.project.experiment_overrides.get('scenario.wind_heading_rad'), effective_from_deg=got_from,
                        applied_ok=abs(float(wc.get('speed', -1)) - case['V']) < 1e-9 and abs(((got_from - case['frm'] + 180.) % 360.) - 180.) < 0.051)
        step('wind', wind)
        if case['mode'] == 'ADVANCED':
            step('advanced', lambda: configure_advanced(app, w, pump))
            try:
                w.advanced_dock.grab().save(str(out/f'advanced_dock_{tag}.png'))
            except Exception:
                pass

        def camera():
            w.tabs.setCurrentIndex(2); w.camera.setCurrentText('ANTENNA TRACKING'); pump(app, 1.)
            return dict(camera=w.camera.currentText())
        step('camera', camera)
        R['config_at_run'] = tgp.snapshot_config(w)
        text = w.project.model_dump_json()
        (out/f'config_{tag}.json').write_text(text, encoding='utf-8')
        R['config_file'] = str(out/f'config_{tag}.json'); R['config_sha256'] = tgp.sha(text)
        R['hud_before_run'] = hud_snapshot(w)
        w.raise_(); w.activateWindow(); pump(app, .2)
        frames, stop_frames = [], None
        try:
            frames, stop_frames = pa.frame_sampler(w, lambda: ())          # afterRendering timestamps (presentation pacing only)
        except Exception:
            R['frame_sampler_error'] = tb()[-400:]
        R['run_press'] = mga.press(app, w, 'Run', settle=.2)
        mga.wait_for(app, lambda: not getattr(w, '_starting_science', False), 60.)
        cfg = getattr(w, 'engineering_configuration', None)
        if cfg is not None:
            try:
                R['gui_configuration'] = dict(configuration_hash=cfg.configuration_hash, scientific_fingerprint=cfg.scientific_fingerprint)
            except Exception:
                R['gui_configuration'] = dict(error=tb()[-600:])
        R['completion'] = tgp.wait_completion(app, w, args['duration_s']*15. + 90., pump)
        try:
            if stop_frames is not None:
                stop_frames()
            R['frame_pacing'] = frame_pacing([f[0] for f in frames])
        except Exception:
            R['frame_pacing'] = dict(error=tb()[-400:])
        pump(app, 2.5)
        rows = w.controller.bus.all_rows()
        policy = dict(getattr(w.viewport, 'tracking_policy', {}) or {})
        R['gui_policy'] = policy
        md = w.controller.metadata or {}
        R['run_metadata'] = dict(model_mode=md.get('model_mode'), solver=md.get('solver'), run_id=md.get('run_id'),
                                 legacy_fingerprint=md.get('scientific_fingerprint'),
                                 advanced_fingerprint=((md.get('identities') or {}).get('advanced') or {}).get('fingerprint'),
                                 estimator_label=(md.get('advanced') or {}).get('estimator_label'),
                                 per_axis=(md.get('advanced') or {}).get('per_axis'))
        R['run_folder'] = str(w.controller.run_folder) if w.controller.run_folder else None
        R['metrics'] = tgp.metrics(rows, args['requirement'], policy)
        R['csv_columns'] = tgp.save_rows_csv(out/f'rows_{tag}.csv', rows)
        R['hud_after_run'] = hud_snapshot(w)
        R['screenshot_window'] = mga.shotw(w, out/f'window_{tag}.png')
        try:
            pa.shot(w, out/f'viewport_{tag}.png'); R['screenshot_viewport'] = str(out/f'viewport_{tag}.png')
        except Exception:
            R['screenshot_viewport'] = 'ERROR ' + tb()[-300:]
        R['analyse_last_run'] = analyse_last_run(app, w, pump, out, tag)
        R['screenshot_window_after_analyse'] = mga.shotw(w, out/f'window_after_analyse_{tag}.png')
        if case['mode'] == 'ADVANCED' and rows:
            try:
                R['analyse_against_actual_advanced_drive'] = recompute_against_actual_drive(rows, w.project, args['requirement'])
            except Exception:
                R['analyse_against_actual_advanced_drive'] = dict(error=tb())
        if case.get('lowres'):
            try:                                   # §53: is the 3D viewport still usable at 1366x768?
                w.showNormal(); w.resize(1366, 768); pump(app, 2.0)
                R['lowres_1366x768'] = dict(window=[w.width(), w.height()], viewport=[w.viewport.width(), w.viewport.height()],
                                            screenshot=mga.shotw(w, out/f'window_1366x768_{tag}.png'))
            except Exception:
                R['lowres_1366x768'] = dict(error=tb()[-600:])
        ctx.rows[tag] = rows
    except Exception:
        R['error'] = tb()
    finally:
        try:
            if w is not None:
                R['window_closed'] = mga.close_window(ctx, w)
        except Exception:
            R['close_error'] = tb()[-1200:]
        R['ui_log'] = ctx.ui_log[log0:][:80]; R['modal_log'] = ctx.guard.log[guard0:][:40]; R['exceptions'] = mga.EXCEPTIONS[exc0:][:20]
        write_report(out, report)


# ---------------------------------------------------------------- headless parity (same serialized project)
def headless_run(out, config_path, duration):
    import threshold_gui_probe as tgp
    from marine_sat_sim.application.project import Project
    from marine_sat_sim.advanced.runner import AdvancedSimulationController
    from marine_sat_sim.engineering.importer import import_project
    from marine_sat_sim.drive_design.apply import configure
    from marine_sat_sim.gui.advanced import advanced_spec_for_run
    text = Path(config_path).read_text(encoding='utf-8')
    project = Project.model_validate_json(text)
    advanced = advanced_spec_for_run(project)
    res = dict(config_sha256=tgp.sha(text), advanced_spec=advanced)
    config = configure(import_project(project), project)
    res.update(configuration_hash=config.configuration_hash, scientific_fingerprint=config.scientific_fingerprint)
    controller = AdvancedSimulationController(Path(out)/'headless_runs'); controller.set_speed(None)
    if advanced is None:
        controller.start_configuration(config)
    else:
        controller.start_configuration(config, advanced=advanced)
    timeout = duration*15. + 90.; t0 = time.monotonic()
    while controller.thread is not None and controller.thread.is_alive() and time.monotonic() - t0 < timeout:
        time.sleep(.2)
    if controller.thread is not None and controller.thread.is_alive():
        controller.stop(); controller.thread.join(20.); res['timed_out'] = True
    res.update(state=controller.state, wall_s=round(time.monotonic() - t0, 2), error=(controller.error or '')[-1200:] or None)
    md = controller.metadata or {}
    res['advanced_fingerprint'] = ((md.get('identities') or {}).get('advanced') or {}).get('fingerprint')
    res['policy'] = tgp.policy_for(project.display, md.get('configuration', {}))
    return res, controller.bus.all_rows(), project


# ---------------------------------------------------------------- main
def parse(argv):
    if len(argv) < 2:
        raise SystemExit(__doc__)
    out, project = Path(argv[0]).resolve(), Path(argv[1]).resolve()
    vals = dict(DEFAULTS)
    for a in argv[2:]:
        if '=' not in a:
            raise SystemExit(f'argument {a!r}: use key=value\n' + __doc__)
        k, v = a.split('=', 1); vals[k.strip()] = v.strip()
    seed = int(vals['seed']) if vals['seed'] else int.from_bytes(os.urandom(4), 'little')
    return out, project, dict(seed=seed, duration_s=float(vals['duration_s']), requirement=float(vals['requirement']),
                              speeds=[float(x) for x in vals['speeds'].split(',') if x.strip()], adv_speed=float(vals['adv_speed']),
                              skip_advanced=vals['skip_advanced'] not in ('0', '', 'false', 'False'))


def cases_for(args):
    rnd = random.Random(args['seed']); off = 0.
    while abs(off) < .5:
        off = rnd.uniform(-5., 5.)
    frm = round(225. + off, 2)
    cases = [dict(tag=f'H_225_{V:g}', mode='HISTORICAL', frm=225., V=V) for V in args['speeds']]
    cases += [dict(tag=f'H_rnd_{V:g}', mode='HISTORICAL', frm=frm, V=V) for V in args['speeds']]
    if cases:
        cases[-1]['lowres'] = True
    if not args['skip_advanced']:
        cases.append(dict(tag=f'A_225_{args["adv_speed"]:g}', mode='ADVANCED', frm=225., V=args['adv_speed']))
    return cases, frm


def main(argv):
    out, project_path, args = parse(argv)
    out.mkdir(parents=True, exist_ok=False)
    cases, frm = cases_for(args)
    report = dict(started=time.strftime('%Y-%m-%d %H:%M:%S'), out=str(out), project=str(project_path), args=args, random_direction_from_deg=frm,
                  python=sys.version.split()[0], platform=sys.platform, cases={}, parity={})
    write_report(out, report)
    budget = sum(args['duration_s']*30. + 400. for _ in cases) + 900.
    hang = open(out/'hang_traceback.txt', 'w'); faulthandler.enable(file=hang, all_threads=True)
    faulthandler.dump_traceback_later(budget, exit=True, file=hang); report['hang_budget_s'] = budget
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
            for case in cases:
                print(f"GUI {case['tag']} (FROM {case['frm']:g} deg, {case['V']:g} m/s, {case['mode']}) ...", flush=True)
                gui_case(ctx, out, project_path, case, args, report)
                m = report['cases'][case['tag']].get('metrics', {}); a = report['cases'][case['tag']].get('analyse_last_run', {})
                print(f"  rms {m.get('error_rms_deg')} locked {m.get('fraction_locked_panel_criterion')} | {a.get('headline')}", flush=True)
        # parity
        mga.CUR['phase'] = 'parity'
        import threshold_gui_probe as tgp
        for case in cases:
            tag = case['tag']; P = dict(); report['parity'][tag] = P; cfg = out/f'config_{tag}.json'
            try:
                if not cfg.is_file():
                    P['error'] = 'no saved GUI configuration'; continue
                print(f'headless {tag} ...', flush=True)
                res, rows, project = headless_run(out, cfg, args['duration_s'])
                P['headless'] = res
                g = report['cases'].get(tag, {}); gc = g.get('gui_configuration') or {}
                P['configuration_hash_equal'] = gc.get('configuration_hash') == res.get('configuration_hash') if gc else None
                P['advanced_fingerprint_equal'] = (g.get('run_metadata') or {}).get('advanced_fingerprint') == res.get('advanced_fingerprint')
                P['headless_metrics'] = tgp.metrics(rows, args['requirement'], res['policy'])
                P['rows'] = tgp.compare_rows(ctx.rows.get(tag) or [], rows)
            except Exception:
                P['error'] = tb()
            write_report(out, report)
        table = []
        for case in cases:
            tag = case['tag']; g = report['cases'].get(tag, {}); m = g.get('metrics', {}); P = report['parity'].get(tag, {})
            a = g.get('analyse_last_run', {}); act = g.get('analyse_against_actual_advanced_drive') or {}
            table.append(dict(case=tag, mode=case['mode'], from_deg=case['frm'], speed=case['V'], completed=(g.get('completion') or {}).get('state'),
                              rms=m.get('error_rms_deg'), p95=m.get('error_p95_deg'), max=m.get('error_max_deg'),
                              lock_fraction=m.get('fraction_locked_panel_criterion'), saturation=m.get('saturation_fraction_any_axis'),
                              first_saturation_t=m.get('first_saturation_t'),
                              analyse_headline=a.get('headline'), analyse_reason=(a.get('verdict') or {}).get('engineering_reason'),
                              analyse_evaluated_drive=(a.get('evaluated_drive') or {}).get('label'), analyse_ratio_warning=a.get('ratio_warning'),
                              actual_drive_headline=act.get('headline'),
                              hud_drive_status=(g.get('hud_after_run') or {}).get('drive_status'),
                              frame_p99_ms=((g.get('frame_pacing') or {}).get('interval_ms') or {}).get('p99'),
                              frames_over_50ms=(g.get('frame_pacing') or {}).get('frames_over_50ms'),
                              lowres_viewport=(g.get('lowres_1366x768') or {}).get('viewport'),
                              parity_identical=(P.get('rows') or {}).get('identical'), parity_max_abs=(P.get('rows') or {}).get('max_abs_diff')))
        report['summary'] = dict(table=table, ui_errors=len([e for e in ctx.ui_log if e.get('kind') == 'report_error']),
                                 python_exceptions=len(mga.EXCEPTIONS), modal_dialogs=len(ctx.guard.log),
                                 parity_all_identical=all(r['parity_identical'] for r in table) if table else None)
    except Exception:
        report['fatal'] = tb()
    finally:
        report['finished'] = time.strftime('%Y-%m-%d %H:%M:%S')
        report['threads_at_end'] = sorted(t.name for t in threading.enumerate())
        write_report(out, report)
        faulthandler.cancel_dump_traceback_later()
        try:
            hang.close()
        except Exception:
            pass
    print(json.dumps(report.get('summary', {}).get('table', report.get('fatal', '')), default=str, indent=1), flush=True)
    if any(t is not threading.main_thread() and not t.daemon and t.is_alive() for t in threading.enumerate()):
        os._exit(0)


if __name__ == '__main__':
    multiprocessing.freeze_support()
    main(sys.argv[1:])

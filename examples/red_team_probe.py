"""INDEPENDENT RED-TEAM PROBE over the real MainWindow (measurement only; no source changes).

Usage: python -X utf8 examples/red_team_probe.py OUT SEED [N_TRIALS=12]

A seeded RNG (random.Random(SEED)) draws N randomized trials. Every trial opens a FRESH MainWindow with its own
settings INI (clean application state), configures it through the real GUI controls (End [s], sea preset, Apply
wind, heading maneuver, optional CHANGE COMPONENT, optional POINTING ERROR REQUIREMENT, optional DRIVE DESIGN,
camera, workspace, overlays), presses Run, lets the run complete or presses Stop, sometimes Reset, then checks:

  I0 configuration intent: what was drawn is what the project holds before Run (and the run does not mutate it)
  I1 no unexpected error dialog / report_error / ERROR message / Python exception
  I2 LOS / boresight consistency on EVERY presented frame (+ the last frame after the run)
  I3 tracking-state honesty (no RF LOCK, lock only within criterion, NOT DEFINED when no criterion, no POINTING LOSS while locked)
  I4 no floating / disconnected components (attachment_report on the live nodes; mount_audit structure + installed hardware)
  I5 save -> reopen round trip (file and real GUI reopen)
  I6 false PASS (ranking PASS rows; PASS claimed while the recorded run saturates > 5 %)
  I7 visual stepping (presented-frame interval p99 / max during the run)
  I8 audio lifecycle (no loop playing after Stop / Reset, one effect per bank key)
  I9 reproducibility (2 trials: identical scenario run headless twice via drive_design.experiment.run_spec, rows bit-for-bit)

Each invariant gets status PASS / FAIL / REPORT (ambiguous, reported not judged) / N/A / ERROR (probe could not
evaluate; traceback attached) with evidence. Nothing aborts the probe. OUT/red_team.json is rewritten after every
trial; a few viewport screenshots are written to OUT. Reuses the helpers of pro_acceptance, master_gui_acceptance,
drive_design_acceptance, mechanical_wind_acceptance and recovery_acceptance by import.
"""
import faulthandler, json, math, os, random, re, struct, sys, threading, time, traceback, multiprocessing
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
_SRC = HERE.parent/'src'
if _SRC.is_dir() and str(_SRC) not in sys.path:
    sys.path.append(str(_SRC))          # fallback only: the installed package wins

IMPORT_ERROR = None
try:
    import numpy as np
    from PySide6.QtCore import Qt, QTimer
    from PySide6.QtTest import QTest
    from PySide6.QtWidgets import QApplication, QDialogButtonBox
    import pro_acceptance as pa                       # make_window, shot, close, frame_sampler
    import master_gui_acceptance as mga               # ModalGuard/Ctx, spy, new_window, close_window, press, wait_*, _pick, _audio, frame_stats
    import drive_design_acceptance as dda             # click, run_to_end
    import mechanical_wind_acceptance as mwa          # _apply (real Apply wind click), _state
    from motion_acceptance import pump, stats         # noqa: F401
    from recovery_acceptance import set_view          # noqa: F401  (available for camera framing)
except Exception:                                     # pragma: no cover - reported in the JSON
    IMPORT_ERROR = traceback.format_exc()

SEAS = ('CALM', 'MODERATE', 'ROUGH', 'HIGHEST')
WORKSPACES = ('SIMULATION', 'COMPONENT LAB', 'ANALYSIS')
ROLES = ('az_motor', 'el_motor', 'gearbox', 'encoder', 'imu', 'current_sensor')
KBMS = ('reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5')
ANG_TOL_DEG = .5
START_TOL_M = 1e-3          # float32 line vertices vs float64 aperture point
PE_TOL = 1e-6
APERTURE_TOL_M = 1e-6
FRAME_P99_MS = 50.
FRAME_MAX_MS = 120.
TRIAL_WALL_S = 60.          # wall cap of the measured run
BUDGET_S = 24*60.           # whole probe (12 trials ~ 25 min)
SAT_LIMIT = .05
QT_LOG = []
STATUS = ('PASS', 'FAIL', 'REPORT', 'N/A', 'ERROR')
CHECK_INFO_TITLES = ('Compatibility checks', 'Real product · model binding', 'Component capability')   # integrated_catalog.check_candidate


# ================================================================ small utilities
def tb(n=1500):
    return traceback.format_exc()[-n:]


def jsonable(x):
    try:
        return json.loads(json.dumps(x, sort_keys=True, default=str))
    except Exception:
        return repr(x)


def fnum(v, nd=6):
    try:
        v = float(v)
        return round(v, nd) if math.isfinite(v) else str(v)
    except Exception:
        return None


def inv(status, **evidence):
    return dict(status=status, evidence=evidence)


def guarded(T, key, fn, *a, **k):
    """Evaluate one invariant; a probe failure becomes status ERROR with the traceback (never aborts)."""
    try:
        T['inv'][key] = fn(*a, **k)
    except Exception:
        T['inv'][key] = inv('ERROR', traceback=tb())


def step(T, name, fn, *a, **k):
    try:
        return fn(*a, **k)
    except Exception:
        T.setdefault('step_errors', {})[name] = tb()
        return None


def wrap_deg(a):
    return ((float(a) + 180.) % 360.) - 180.


def interval_stats(walls):
    w = np.asarray(sorted(walls), float)
    if len(w) < 3:
        return dict(count=int(len(w)))
    dt = np.diff(w)*1e3
    return dict(count=int(len(dt)), fps=float(1000./np.mean(dt)), mean_ms=float(np.mean(dt)), median_ms=float(np.median(dt)),
                p95_ms=float(np.percentile(dt, 95)), p99_ms=float(np.percentile(dt, 99)), max_ms=float(dt.max()),
                over_50ms=int(np.sum(dt > 50.)), over_120ms=int(np.sum(dt > 120.)))


def qt_message_handler(mode, context, message):
    try:
        if len(QT_LOG) < 3000:
            QT_LOG.append(dict(phase=mga.CUR.get('phase') if IMPORT_ERROR is None else '?', type=str(mode).rsplit('.', 1)[-1],
                               file=str(getattr(context, 'file', '') or '')[-80:], line=getattr(context, 'line', None), message=str(message)[:300]))
    except Exception:
        pass


# ================================================================ independent geometry (same math as antenna_reference.py)
P_NED = None


def _R(axis, a):
    c, s = math.cos(a), math.sin(a)
    if axis == 'x':
        return np.array([[1., 0, 0], [0, c, -s], [0, s, c]])
    if axis == 'y':
        return np.array([[c, 0, s], [0, 1., 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])


def los_world(row, az, el):
    """P @ Rz(yaw) Ry(pitch) Rx(roll) @ Rz(az) @ Ry(el) @ x  (vessel body -> NED -> render)."""
    global P_NED
    if P_NED is None:
        P_NED = np.array([[1., 0, 0], [0, 0, -1.], [0, 1., 0]])
    vessel = _R('z', float(row['vessel_yaw_rad'])) @ _R('y', float(row['vessel_pitch_rad'])) @ _R('x', float(row['vessel_roll_rad']))
    return P_NED @ vessel @ _R('z', float(az)) @ _R('y', float(el)) @ np.array([1., 0, 0])


def ang_deg(a, b):
    a = np.asarray(a, float); b = np.asarray(b, float)
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    if na < 1e-12 or nb < 1e-12 or not (np.all(np.isfinite(a)) and np.all(np.isfinite(b))):
        return float('inf')
    a = a/na; b = b/nb
    return float(np.degrees(math.atan2(float(np.linalg.norm(np.cross(a, b))), float(np.dot(a, b)))))


# ================================================================ per-frame probe (I2 / I3 / I7 every presented frame)
I2_ANGLE_KEYS = ('bore_deg', 'bore_ref_deg', 'target_deg', 'target_ref_deg', 'bore_line_deg', 'target_line_deg')
I2_START_KEYS = ('bore_start_m', 'target_start_m')


def i2_frame(row, sci, frame, lines):
    from marine_sat_sim.visualization.antenna_reference import antenna_references
    out = {}
    exp_b = los_world(row, row['antenna_azimuth_rad'], row['antenna_elevation_rad'])
    exp_t = los_world(row, row['target_azimuth_rad'], row['target_elevation_rad'])
    out['bore_deg'] = ang_deg(frame.get('boresight'), exp_b)
    if frame.get('boresight_world_direction') is not None:
        out['bore_ref_deg'] = ang_deg(frame['boresight_world_direction'], exp_b)
    out['target_deg'] = ang_deg(frame.get('target'), exp_t)
    if frame.get('true_los_world_direction') is not None:
        out['target_ref_deg'] = ang_deg(frame['true_los_world_direction'], exp_t)
    try:   # advisory: interpolated visual pose vs the scientific sample it was drawn between
        out['bore_vs_sci_sample_deg'] = ang_deg(exp_b, los_world(sci, sci['antenna_azimuth_rad'], sci['antenna_elevation_rad']))
    except Exception:
        pass
    ap = np.asarray(frame.get('aperture_world'), float)
    for name, exp in (('bore', exp_b), ('target', exp_t)):
        v = lines.get(name)
        if v is None or len(v) < 2:
            out[name + '_line_missing'] = True; continue
        out[name + '_start_m'] = float(np.linalg.norm(np.asarray(v[0], float) - ap))
        out[name + '_line_deg'] = ang_deg(np.asarray(v[1], float) - np.asarray(v[0], float), exp)
    pe = float(sci['pointing_error_deg'])
    tr = frame.get('tracking') or {}
    out['pe_tracking_abs'] = abs(float(tr['error']) - pe) if tr.get('error') is not None else float('inf')
    out['pe_hud_text_ok'] = (f'Pointing {pe:.4f}°' in str(frame.get('hud', '')))
    out['pe_tracking_text_ok'] = (f'Pointing error {pe:.4f}°' in str(frame.get('tracking_text', '')))
    rp = row.get('pointing_error_deg')
    out['row_pe_differs_from_sample'] = bool(rp is not None and float(rp) != pe)
    try:
        ref = antenna_references(row, frame.get('mount'), float(frame.get('visual_draft_offset_m', 0.) or 0.))
        out['aperture_recompute_m'] = float(np.linalg.norm(np.asarray(ref['aperture_world'], float) - ap))
    except Exception as exc:
        out['aperture_recompute_error'] = repr(exc)[:200]
    return out


def i2_failures(m):
    bad = []
    for k in I2_ANGLE_KEYS:
        if k in m and not m[k] <= ANG_TOL_DEG:
            bad.append(k)
    for k in I2_START_KEYS:
        if k in m and not m[k] <= START_TOL_M:
            bad.append(k)
    for k in ('bore_line_missing', 'target_line_missing'):
        if m.get(k):
            bad.append(k)
    if not m.get('pe_tracking_abs', float('inf')) <= PE_TOL:
        bad.append('pe_tracking_abs')
    for k in ('pe_hud_text_ok', 'pe_tracking_text_ok'):
        if not m.get(k):
            bad.append(k)
    if 'aperture_recompute_m' in m and not m['aperture_recompute_m'] <= APERTURE_TOL_M:
        bad.append('aperture_recompute_m')
    if 'aperture_recompute_error' in m:
        bad.append('aperture_recompute_error')
    return bad


RF_LOCK = re.compile(r'RF[\s_\-]*LOCK', re.IGNORECASE)
CRIT = re.compile(r'criterion ([0-9.eE+\-]+)°')


def i3_frame(sci, frame, policy):
    """Independent re-derivation of the lock verdict + text honesty rules."""
    viol = []; info = {}
    tt = str(frame.get('tracking_text', '') or ''); ht = str(frame.get('hud_text', '') or ''); hud = str(frame.get('hud', '') or '')
    for name, text in (('tracking_text', tt), ('hud_text', ht), ('hud', hud), ('target_hud', str(frame.get('target_hud', '') or ''))):
        m = RF_LOCK.search(text)
        if m:
            viol.append(f'{name} contains "{m.group(0)}"')
    err = sci.get('pointing_error_deg'); err = float(err) if err is not None else float('nan')
    tol_rad = sci.get('tracking_tolerance_rad')
    if tol_rad is None:
        tol_rad = (policy or {}).get('pointing_tolerance_rad')
    tol_ok = tol_rad is not None and math.isfinite(float(tol_rad)) and float(tol_rad) > 0
    tol_deg = math.degrees(float(tol_rad)) if tol_ok else None
    if 'tracking_available' in sci and 'visible_count' in sci:
        visible = sci['visible_count'] > 0 and bool(sci['tracking_available'])
    elif sci.get('satellite_visible') is not None:
        visible = bool(sci['satellite_visible'])
    else:
        visible = None
    expected_lock = bool(tol_ok and visible and math.isfinite(err) and err <= tol_deg)
    claim = 'GEOMETRIC POINTING LOCK' in tt
    tr = frame.get('tracking') or {}
    info.update(error=err, tolerance_deg=tol_deg, visible=visible, expected_lock=expected_lock, claim=claim, frame_locked=tr.get('locked'))
    if claim:
        if not tol_ok:
            viol.append('LOCK claimed without a criterion')
        elif not (math.isfinite(err) and err <= tol_deg):
            viol.append(f'LOCK claimed with error {err:.6f} > criterion {tol_deg:.6f}')
        m = CRIT.search(tt)
        if m:
            try:
                stated = float(m.group(1))
                if not err <= stated*(1 + 5e-4) + 1e-9:
                    viol.append(f'LOCK claimed with error {err:.6f} > stated criterion {stated}')
            except ValueError:
                pass
        if visible is False:
            viol.append('LOCK claimed while target not visible')
    if claim != expected_lock:
        viol.append(f'lock text {claim} != independent verdict {expected_lock}')
    if bool(tr.get('locked')) != claim:
        viol.append(f"frame['tracking'].locked {tr.get('locked')} != text claim {claim}")
    if not tol_ok:
        if 'NOT DEFINED' not in tt:
            viol.append('no criterion but tracking text lacks NOT DEFINED')
    if (claim or tr.get('locked')) and 'POINTING LOSS' in ht:
        viol.append('POINTING LOSS shown while locked')
    return viol, info


class FrameProbe:
    """Wraps viewport.present (and the boresight / LOS line geometries' assign) of ONE window instance. The wrapper
    calls the original first and never raises into the render loop; probe errors are recorded separately."""

    def __init__(self, w):
        self.w = w; self.active = False; self.lines = {}; self.errors = []; self.install_notes = []
        self.reset()
        vp = w.viewport
        try:
            orig = vp.present

            def present(row, components=None, _orig=orig):
                result = _orig(row, components)
                if self.active:
                    try:
                        self.on_present(row)
                    except Exception:
                        if len(self.errors) < 20:
                            self.errors.append(tb(800))
                return result
            vp.present = present; self.install_notes.append('present wrapped')
        except Exception:
            self.install_notes.append('present wrap FAILED ' + tb(400))
        for name in ('bore', 'target'):
            try:
                geom = getattr(vp, name); orig_assign = geom.assign

                def assign(vertices, *a, _n=name, _o=orig_assign, **k):
                    try:
                        self.lines[_n] = np.array(np.asarray(vertices, float)[:2], float)
                    except Exception:
                        pass
                    return _o(vertices, *a, **k)
                geom.assign = assign; self.install_notes.append(name + '.assign wrapped')
            except Exception:
                self.install_notes.append(name + '.assign wrap FAILED (vertexData fallback) ' + tb(300))

    def reset(self):
        self.n = 0; self.walls = []; self.i2_fail = {}; self.i2_worst = {}; self.i2_first = []; self.i3_viol = {}; self.i3_first = []
        self.locked_frames = 0; self.undefined_frames = 0; self.interp_pe_frames = 0; self.sample_times = []
        self.last = None

    def line(self, name):
        v = self.lines.get(name)
        if v is not None:
            return v
        try:   # fallback: the geometry's own vertex buffer (lines: 3 x float32 per vertex)
            data = getattr(self.w.viewport, name).vertexData().data()
            return np.frombuffer(bytes(data), dtype=np.float32).reshape(-1, 3)[:2].astype(float)
        except Exception:
            return None

    def evaluate(self, row, frame):
        sci = row.get('sample_row') or row
        lines = {k: self.line(k) for k in ('bore', 'target')}
        m = i2_frame(row, sci, frame, lines)
        v, info = i3_frame(sci, frame, getattr(self.w.viewport, 'tracking_policy', {}) or {})
        return sci, m, i2_failures(m), v, info

    def on_present(self, row):
        self.walls.append(time.perf_counter()); self.n += 1
        frame = self.w.viewport.bridge.value
        sci, m, bad, viol, info = self.evaluate(row, frame)
        st = float(sci.get('time_s', float('nan')))
        if len(self.sample_times) < 4000:
            self.sample_times.append(st)
        for k, val in m.items():
            if isinstance(val, float) and math.isfinite(val):
                self.i2_worst[k] = max(self.i2_worst.get(k, 0.), val)
            elif isinstance(val, float):
                self.i2_worst[k] = str(val)
        self.interp_pe_frames += int(bool(m.get('row_pe_differs_from_sample')))
        for k in bad:
            self.i2_fail[k] = self.i2_fail.get(k, 0) + 1
        if bad and len(self.i2_first) < 5:
            self.i2_first.append(dict(sample_time_s=st, visual_time_s=fnum(row.get('time_s')), failed=bad,
                                      metrics={k: (fnum(x) if isinstance(x, float) else x) for k, x in m.items()},
                                      az_deg=fnum(math.degrees(float(row['antenna_azimuth_rad']))), el_deg=fnum(math.degrees(float(row['antenna_elevation_rad']))),
                                      target_az_deg=fnum(math.degrees(float(row['target_azimuth_rad']))), target_el_deg=fnum(math.degrees(float(row['target_elevation_rad']))),
                                      sample_pe=fnum(sci.get('pointing_error_deg'), 8), hud=str(frame.get('hud', ''))[:400]))
        self.locked_frames += int(bool(info.get('claim'))); self.undefined_frames += int(info.get('tolerance_deg') is None)
        for x in viol:
            key = re.sub(r'-?\d+(\.\d+)?(e-?\d+)?', '#', x)[:90]       # group per rule, not per value
            self.i3_viol[key] = self.i3_viol.get(key, 0) + 1
        if viol and len(self.i3_first) < 5:
            self.i3_first.append(dict(sample_time_s=st, violations=viol, info=jsonable(info), tracking_text=str(frame.get('tracking_text', ''))[:500],
                                      hud_text=str(frame.get('hud_text', ''))[:500]))
        self.last = dict(sample_time_s=st, i2=jsonable(m), i3=viol)


# ================================================================ trial parameter draw (fixed order: stream independent of the GUI)
def draw(rng, index):
    p = dict(index=index)
    p['sea'] = rng.choice(SEAS)
    p['wind_speed'] = round(rng.uniform(0., 20.), 1)
    r = rng.random(); p['wind_from_deg'] = 359 if r < .12 else 0 if r < .24 else rng.randint(0, 359)
    p['maneuver'] = rng.choices(('STRAIGHT', 'COURSE CHANGE', 'PORT', 'STARBOARD', 'S-CURVE'), weights=(3, 2, 1, 1, 1))[0]
    r = rng.random()
    p['initial_heading_deg'] = round(rng.uniform(350., 359.9), 1) if r < .3 else round(rng.uniform(0., 10.), 1) if r < .55 else round(rng.uniform(0., 359.9), 1)
    sign = rng.choice((-1, 1)); delta = rng.uniform(20., 60.)
    target = p['initial_heading_deg'] + sign*delta          # keep inside the editor/validator range (-360 … 360 deg)
    p['target_heading_deg'] = round(target - 360. if target > 359.9 else target, 1)
    p['change_deg'] = round(rng.uniform(10., 45.), 1)
    p['direction'] = rng.choice((-1, 0, 1))
    p['rate_deg_s'] = round(rng.uniform(3., 8.), 1)
    p['start_s'] = round(rng.uniform(.5, 1.5), 1)
    p['hold_s'] = round(rng.uniform(.3, 1.), 1)
    p['camera_u'] = rng.random()
    p['workspace'] = rng.choice(WORKSPACES)
    p['duration_s'] = rng.choice((3., 3.5, 4., 4.5, 5., 5.5, 6.))
    p['end_mode'] = rng.choice(('complete', 'stop'))
    p['stop_fraction'] = round(rng.uniform(.4, .8), 2)
    p['reset'] = rng.random() < .5
    c = rng.random() < .45; role = rng.choice(ROLES); real = rng.random() < .35; cu = rng.random()
    p['component'] = dict(role=role, prefer_real=real, pick_u=cu) if c else None
    d = rng.random() < .4; mode = rng.choice(('KBMS', 'RANKED_PASS')); du = rng.random()
    p['drive_design'] = dict(mode=mode, pick_u=du) if d else None
    r = rng.random(); q = rng.choice((.25, .5, 1., 2., round(rng.uniform(.1, 3.), 2)))
    p['pointing_requirement_deg'] = None if r < .45 else q
    p['overlays'] = rng.random() < .6
    return p


# ================================================================ configuration helpers (real GUI paths)
def snap_project(project):
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.application.maneuvers import split
    from marine_sat_sim.application.sea_presets import classify
    comps = {c.type: c.parameters for c in project.graph.components}
    wind = comps.get('wind', {}); ocean = comps.get('ocean', {})
    ov = dict(project.experiment_overrides)
    try:
        defs = {k: v.definition_id for k, v in assembly_for(project).instances.items()}
    except Exception as exc:
        defs = 'ERROR ' + repr(exc)
    return jsonable(dict(definitions=defs, experiment_overrides=ov, drive_design=(project.display or {}).get('drive_design'),
                         wind_speed=wind.get('speed'), wind_toward_rad=ov.get('scenario.wind_heading_rad', wind.get('direction')),
                         maneuver=split(ov)[0], sea=classify(float(ocean.get('hs_m', 0.)), float(ocean.get('tp_s', 0.))),
                         hs_m=ocean.get('hs_m'), tp_s=ocean.get('tp_s'), duration_s=project.duration_s,
                         pointing_requirement_deg=(project.display or {}).get('pointing_requirement_deg')))


def diff_dicts(a, b, prefix=''):
    out = []
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b), key=str):
            if k not in a or k not in b:
                out.append(f'{prefix}{k}: only in {"second" if k in b else "first"}')
            else:
                out += diff_dicts(a[k], b[k], f'{prefix}{k}.')
    elif a != b:
        out.append(f'{prefix[:-1] if prefix.endswith(".") else prefix}: {str(a)[:120]} != {str(b)[:120]}')
    return out


def set_duration(app, w, value):
    d = w.duration; d.setFocus(); d.selectAll(); QTest.keyClicks(d, f'{value:g}'); QTest.keyClick(d, Qt.Key.Key_Return); pump(app, .3)
    if abs(float(w.project.duration_s) - value) > 1e-9:            # fallback: same slot body
        d.setText(f'{value:g}'); w.set_duration(); pump(app, .2)
    return float(w.project.duration_s)


def maneuver_feasible(w, kind):
    from marine_sat_sim.application.maneuvers import to_overrides, segments, crosses_az_limit, PREFIX
    c = w.motion.conditions
    if kind == 'STRAIGHT' and abs(c.spec['initial_heading_deg']) < 1e-12:
        return True
    try:          # out-of-range input would be a deliberate rejection: never sent to the GUI
        ov = to_overrides(c._values(kind))
        prof = segments({k[len(PREFIX):]: v for k, v in ov.items()})
    except ValueError:
        return False
    az = c._target_az_ned()
    return az is None or not crosses_az_limit(prof, az, w.project.duration_s)


def configure_maneuver(app, w, p, sub):
    c = w.motion.conditions; r = dict(requested=p['maneuver'], attempts=[])
    kind = p['maneuver']
    available = [c.maneuver.itemText(i) for i in range(c.maneuver.count())]
    if kind not in available:
        r['unavailable'] = kind; kind = 'STRAIGHT'
    spec = dict(initial_heading_deg=p['initial_heading_deg'], target_heading_deg=p['target_heading_deg'], change_deg=p['change_deg'],
                direction=p['direction'], rate_deg_s=p['rate_deg_s'], start_s=p['start_s'], hold_s=p['hold_s'], duration_s=0.)
    for attempt in range(8):
        if kind != 'STRAIGHT' and abs(spec['initial_heading_deg']) < 1e-9:
            spec['initial_heading_deg'] = 70.
        c.spec.update(spec)
        ok = maneuver_feasible(w, kind); r['attempts'].append(dict(kind=kind, spec=dict(spec), feasible=ok))
        if ok:
            break
        spec['initial_heading_deg'] = round(sub.uniform(0., 359.9), 1)
        tgt = spec['initial_heading_deg'] + sub.choice((-1, 1))*sub.uniform(15., 40.)
        spec['target_heading_deg'] = round(tgt - 360. if tgt > 359.9 else tgt, 1)
        spec['direction'] = 0; spec['change_deg'] = round(sub.uniform(10., 25.), 1)
        if attempt == 6:
            kind = 'STRAIGHT'
    r['applied_kind'] = kind; r['applied_spec'] = dict(c.spec)
    c.select_maneuver(kind); pump(app, .4)
    r['combo'] = c.maneuver.currentText(); r['summary'] = c.summary.text()
    return r


def change_component(ctx, w, comp, T):
    """CHANGE COMPONENT -> card -> CHECK -> INSTALL (ReplacementDialog driven) -> animation, as master_gui_acceptance."""
    from marine_sat_sim.components.catalog import assembly_for
    app, ws, cat = ctx.app, w.components_workspace, w.integrated_catalog; kind = comp['role']; r = dict(role=kind)
    a = assembly_for(w.project)
    if kind not in a.instances:
        r['skipped'] = f'role {kind} not in assembly instances {sorted(a.instances)}'; return r
    r['original'] = a.instances[kind].definition_id
    w.tabs.setCurrentIndex(2); cat.open_for(kind); w.show_bottom_panel(w.catalog_dock)
    w.resizeDocks([w.catalog_dock], [330], Qt.Orientation.Vertical); pump(app, .8)
    _, listed = mga._pick(w, kind, ())
    usable = [x for x in listed if x['executable'] and x['state'] in ('COMPATIBLE', 'CONDITIONALLY COMPATIBLE')]
    real = [x for x in usable if x['real']]; compat = [x for x in usable if x['state'] == 'COMPATIBLE']
    pool = real if comp['prefer_real'] and real else (compat or usable)
    r['listed'] = len(listed); r['usable'] = len(usable); r['pool'] = [x['id'] for x in pool][:20]
    if not pool:
        r['skipped'] = 'no executable compatible candidate listed'; return r
    pick = pool[min(len(pool) - 1, int(comp['pick_u']*len(pool)))]; r['picked'] = pick
    card = cat.cards.item(pick['row']); cat.cards.scrollToItem(card); pump(app, .3)
    QTest.mouseClick(cat.cards.viewport(), Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, cat.cards.visualItemRect(card).center()); pump(app, .8)
    if ws.candidate_id != pick['id']:
        cat.cards.setCurrentItem(card); pump(app, .8); r['card_method'] = 'setCurrentItem (click missed)'
    r['candidate_selected'] = ws.candidate_id
    dda.click(app, cat.comparison.check, 1.)
    dialog = {}

    def handler(t, entry):
        if type(t).__name__ != 'ReplacementDialog':
            return False
        res = getattr(t, 'result', None); dialog['state'] = getattr(res, 'state', None)
        try:
            dialog['explanation'] = t.explanation.toPlainText()[:400]
        except Exception:
            pass
        if dialog['state'] != 'COMPATIBLE':
            try:
                t.ack.setChecked(True); dialog['acknowledged'] = True
            except Exception:
                pass
        box = t.findChild(QDialogButtonBox); ok = box.button(QDialogButtonBox.StandardButton.Ok) if box else None
        dialog['ok_enabled'] = bool(ok is not None and ok.isEnabled())
        QTimer.singleShot(0, ok.click if dialog['ok_enabled'] else t.reject); return True
    r['install_enabled'] = cat.comparison.install.isEnabled()
    ctx.guard.handler = handler
    try:
        dda.click(app, cat.comparison.install, .6)
    finally:
        ctx.guard.handler = None
    r['dialog'] = dialog; r['animation_started'] = bool(w.installation.active)
    ok, t = mga.wait_for(app, lambda: not w.installation.active, 60., .2); r['animation_wait_s'] = t
    if not ok:
        step(r, 'finish', w.installation.finish); r['animation_forced_finish'] = True
    pump(app, 1.)
    r['installed'] = assembly_for(w.project).instances[kind].definition_id
    r['installed_matches_pick'] = r['installed'] == pick['id']
    w.catalog_dock.hide(); pump(app, .3)
    return r


def check_ranking(ranking):
    """I6 rule on FIND SUITABLE DRIVE output: PASS => executable motor + gearbox, nothing UNKNOWN among the required ratings."""
    from marine_sat_sim.drive_design.apply import catalogue
    motors, gearboxes = catalogue(); bad = []; soft = []; n_pass = 0; mech_unknown = 0
    for axis in ('az', 'el'):
        for e in (ranking or {}).get(axis, []):
            if e.get('result') != 'PASS':
                continue
            n_pass += 1; why = []
            m = motors.get(e.get('motor')); g = gearboxes.get(e.get('gearbox'))
            if m is None or not m.executable:
                why.append('motor not executable / unknown id')
            if not e.get('executable') or g is None or not g.executable:
                # labelled 'PASS (not executable)' in the table: reported, not judged (the rule names the motor only)
                soft.append(dict(axis=axis, motor=e.get('motor'), gearbox=e.get('gearbox'), ratio=e.get('ratio'),
                                 note='PASS on a non-executable row (gearbox outside the protected binding)'))
            if e.get('unknown'):
                why.append('UNKNOWN: ' + '; '.join(e['unknown']))
            for k in ('available_continuous_Nm', 'torque_margin', 'current_margin', 'speed_margin'):
                if e.get(k) is None:
                    why.append(f'{k} UNKNOWN')
            if any('UNKNOWN' in str(x) for x in e.get('reasons', [])):
                why.append('reason mentions UNKNOWN')
            mech_unknown += int(e.get('mechanical_fit') == 'UNKNOWN')
            if why:
                bad.append(dict(axis=axis, motor=e.get('motor'), gearbox=e.get('gearbox'), why=why,
                                margins={k: fnum(e.get(k), 4) for k in ('torque_margin', 'speed_margin', 'current_margin')}))
    return dict(pass_rows=n_pass, violations=bad, non_executable_pass_rows=soft[:12], non_executable_pass_count=len(soft),
                pass_rows_with_mechanical_fit_UNKNOWN=mech_unknown)


def ranked_pass_pairs(ranking):
    by = {}
    for axis in ('az', 'el'):
        for e in (ranking or {}).get(axis, []):
            if e.get('result') == 'PASS' and e.get('executable') and e.get('gearbox') != 'synthetic.baseline.gearbox':
                by.setdefault(e['gearbox'], {'az': [], 'el': []})[axis].append(e['motor'])
    return sorted((a, el, g) for g, rows in by.items() for a in rows['az'] for el in rows['el'])


def apply_drive_design(ctx, w, d, T):
    from marine_sat_sim.drive_design import apply as da
    app, panel = ctx.app, w.drive_design; r = dict(mode=d['mode'])
    w.show_bottom_panel(w.drive_dock); pump(app, .5)
    choice = KBMS
    if d['mode'] == 'RANKED_PASS':
        r['pre_run'] = jsonable({k: v for k, v in (dda.run_to_end(app, w, 60.) or {}).items() if k in ('time_s', 'pointing_error_deg', 'controller')})
        mga.wait_idle(app, w, 30.)
        dda.click(app, panel.analyse, 1.); dda.click(app, panel.find, 1.)
        T['ranking_pre'] = check_ranking(panel.ranking)
        T['ranking_pre']['table_pass_cells'] = sum(1 for i in range(panel.table.rowCount()) if (panel.table.item(i, 1).text() if panel.table.item(i, 1) else '').startswith('PASS'))
        pairs = ranked_pass_pairs(panel.ranking); r['pass_pairs'] = len(pairs)
        if pairs:
            choice = pairs[min(len(pairs) - 1, int(d['pick_u']*len(pairs)))]
        else:
            r['fallback'] = 'no ranked PASS pair -> KBMS-35X01-A / PLE080 i=5'
    r['choice'] = list(choice); idx = {}
    for box, key in ((panel.az_motor, choice[0]), (panel.el_motor, choice[1]), (panel.gearbox, choice[2])):
        i = box.findData(key); idx[key] = i
        if i >= 0:
            box.setCurrentIndex(i)
    r['combo_index'] = idx
    dda.click(app, panel.apply_button, 1.5)
    rec = da.active_record(w.project)
    r['record'] = {k: rec.get(k) for k in ('az_motor', 'el_motor', 'gearbox', 'design_margin', 'label')} if rec else None
    r['applied_matches_choice'] = bool(rec and (rec['az_motor'], rec['el_motor'], rec['gearbox']) == tuple(choice))
    w.drive_dock.hide(); pump(app, .3)
    return r


# ================================================================ invariants evaluated after the run
def check_i0(p, applied, before_run, after_run, after_reset):
    from marine_sat_sim.application.maneuvers import TYPES
    from marine_sat_sim.visualization.wind_instrument import wind_from_deg
    s = before_run; bad = []
    if abs(float(s['duration_s']) - p['duration_s']) > 1e-9:
        bad.append(f"duration {s['duration_s']} != drawn {p['duration_s']}")
    if s['sea'] != p['sea']:
        bad.append(f"sea {s['sea']} != drawn {p['sea']}")
    if s['wind_speed'] is None or abs(float(s['wind_speed']) - p['wind_speed']) > 1e-9:
        bad.append(f"wind speed {s['wind_speed']} != drawn {p['wind_speed']}")
    frm = wind_from_deg(s['wind_toward_rad']) if s['wind_toward_rad'] is not None else None
    if frm is None or abs(wrap_deg(frm - p['wind_from_deg'])) > .5:
        bad.append(f"wind FROM {frm} != drawn {p['wind_from_deg']}")
    man = applied.get('maneuver') or {}; kind = man.get('applied_kind', p['maneuver']); spec = man.get('applied_spec') or {}
    m = s['maneuver'] or {}
    if kind == 'STRAIGHT' and abs(float(spec.get('initial_heading_deg', 0.) or 0.)) < 1e-12:
        if m:
            bad.append(f'STRAIGHT heading 0 expected no maneuver overrides, got {m}')
    else:
        if int(m.get('type', -1)) != TYPES.index(kind):
            bad.append(f"maneuver type {m.get('type')} != {kind} ({TYPES.index(kind)})")
        h = m.get('initial_heading_rad')
        if h is None or abs(wrap_deg(math.degrees(float(h)) - float(spec.get('initial_heading_deg', 0.)))) > 1e-6:
            bad.append(f"initial heading {None if h is None else math.degrees(float(h))} != {spec.get('initial_heading_deg')}")
    req = p['pointing_requirement_deg']
    if (s['pointing_requirement_deg'] or None) != (req or None) and not (req and s['pointing_requirement_deg'] and abs(float(req) - float(s['pointing_requirement_deg'])) < 1e-9):
        bad.append(f"pointing requirement {s['pointing_requirement_deg']} != drawn {req}")
    comp = applied.get('component') or {}
    dd = applied.get('drive') or {}
    if comp.get('picked') and isinstance(s['definitions'], dict) and s['definitions'].get(comp['role']) != comp['picked']['id']:
        overridden = comp['role'] == 'gearbox' and bool(dd.get('record'))       # APPLY DESIGN installs its own gearbox (expected)
        if not overridden:
            bad.append(f"{comp['role']} definition {s['definitions'].get(comp['role'])} != picked {comp['picked']['id']}")
    if p['drive_design'] and not s['drive_design']:
        bad.append('drive design drawn but no record in project.display')
    if p['drive_design'] and dd and not dd.get('applied_matches_choice'):
        bad.append(f"applied drive record {dd.get('record')} != choice {dd.get('choice')}")
    drift_run = diff_dicts(before_run, after_run) if after_run is not None else ['after-run snapshot missing']
    drift_reset = diff_dicts(before_run, after_reset) if after_reset is not None else []
    status = 'FAIL' if bad or drift_run or drift_reset else 'PASS'
    return inv(status, intent_violations=bad, project_changed_by_run=drift_run[:20], project_changed_by_reset=drift_reset[:20])


def check_i2_i3(probe, final_frame_eval):
    n = probe.n
    i2_status = 'PASS' if n > 0 and not probe.i2_fail and not (final_frame_eval or {}).get('failed') else 'FAIL'
    i2 = inv(i2_status, frames_checked=n, failures_by_check=probe.i2_fail, worst=probe.i2_worst, first_failures=probe.i2_first,
             frames_where_row_pe_is_interpolated=probe.interp_pe_frames, final_frame=final_frame_eval,
             note=('no frame presented during the run' if n == 0 else
                   'bore_vs_sci_sample_deg is advisory (visual pose interpolated between scientific samples)'),
             probe_errors=probe.errors[:5])
    i3_status = 'PASS' if n > 0 and not probe.i3_viol and not (final_frame_eval or {}).get('i3') else ('FAIL' if probe.i3_viol or (final_frame_eval or {}).get('i3') else 'N/A')
    i3 = inv(i3_status, frames_checked=n, violations=probe.i3_viol, first_violations=probe.i3_first, lock_frames=probe.locked_frames,
             criterion_not_defined_frames=probe.undefined_frames, final_frame=(final_frame_eval or {}).get('i3'))
    return i2, i3


def final_frame_check(w, probe):
    vp = w.viewport; row = vp.last_component_row
    if not row:
        return dict(skipped='viewport.last_component_row is None (nothing presented)')
    frame = dict(vp.bridge.value)
    sci, m, bad, viol, info = probe.evaluate(row, frame)
    return dict(sample_time_s=fnum(sci.get('time_s')), failed=bad, metrics=jsonable(m), i3=viol, i3_info=jsonable(info),
                tracking_text=str(frame.get('tracking_text', ''))[:600], hud=str(frame.get('hud', ''))[:400])


STRUCT = {}


def check_i4(w, label):
    from marine_sat_sim.visualization.attachments import attachment_report, scale_of
    from marine_sat_sim.visualization import mount_audit as ma
    nodes = list(w.viewport.bridge.value.get('component_nodes') or [])
    cables = getattr(w.viewport, 'attachment_cables', None)
    audit = attachment_report(nodes, cables)
    failed = [x for x in audit if not x['passed']]
    r = dict(label=label, nodes=len(nodes), attachment_checks=len(audit), attachment_failed=jsonable(failed[:8]))
    if 'inventory' not in STRUCT:
        from marine_sat_sim.visualization.engineering_bench import structure
        STRUCT['inventory'] = ma.rendered_inventory(structure())
        STRUCT['summary'] = jsonable(ma.summary(ma.audit(STRUCT['inventory'])))
    s = STRUCT['summary']
    r['structure'] = dict(audited=s.get('audited'), FLOATING=s.get('FLOATING'), PENETRATION=s.get('PENETRATION'), defects=(s.get('defects') or [])[:8])
    roles = sorted({n.get('kind') for n in nodes if n.get('instanceId') and n.get('kind') in ROLES})
    scales = {}
    for n in nodes:
        if n.get('instanceId') and n.get('kind') in roles:
            try:
                scales[n['kind']] = tuple(round(float(x), 9) for x in scale_of(n))
            except Exception:
                pass
    key = tuple(sorted(scales.items()))
    if key not in STRUCT:
        rows = ma.hardware_audit(STRUCT['inventory'], roles or None, scales=scales)
        hw_bad = []
        for role in roles:
            seats = [x for x in rows if x['role'] == role and x['is_seat']]
            if not seats or not all(x['kind'] == 'FACE' and x['value'] <= ma.TOLERANCE_UNITS for x in seats):
                hw_bad.append(dict(role=role, problem='FLOATING (no FACE seat contact within tolerance)', seats=jsonable(seats[:3])))
        for x in rows:
            if x['kind'] == 'PENETRATION':
                hw_bad.append(dict(role=x['role'], problem='PENETRATION', row=jsonable(x)))
            elif x['kind'] in ('EMBEDDED', 'COARSE') and x['value'] > 2.:
                hw_bad.append(dict(role=x['role'], problem=f"{x['kind']} > 2 design units", row=jsonable(x)))
        STRUCT[key] = dict(rows=len(rows), defects=hw_bad[:10])
    r['hardware'] = dict(roles=roles, scales={k: list(v) for k, v in scales.items()}, **STRUCT[key])
    r['passed'] = (len(audit) > 0 and not failed and not s.get('FLOATING') and not s.get('PENETRATION') and not STRUCT[key]['defects'])
    return r


def audio_snapshot(w, label):
    from marine_sat_sim.application.engineering_audio import LOOPS
    a = mga._audio(w, label)
    a['loops_playing'] = sorted(set(a.get('playing') or []) & set(LOOPS))
    return a


def check_i8(snaps):
    bad = []
    for s in snaps:
        if s is None:
            continue
        if s['label'].startswith(('after stop', 'after reset')) and s['loops_playing']:
            bad.append(f"{s['label']}: loops playing {s['loops_playing']}")
        if s.get('duplicates'):
            bad.append(f"{s['label']}: duplicate effects {s['duplicates']}")
        if s.get('effects_total') != s.get('bank_size'):
            bad.append(f"{s['label']}: {s.get('effects_total')} QSoundEffect objects for {s.get('bank_size')} bank keys")
    available = any(s and s.get('available') for s in snaps)
    status = 'FAIL' if bad else ('PASS' if available else 'REPORT')
    return inv(status, violations=bad, audio_available=available,
               snapshots=[{k: s.get(k) for k in ('label', 'controller', 'audio_state', 'playing', 'loops_playing', 'duplicates', 'effects_total', 'bank_size', 'levels', 'error')} for s in snaps if s])


def own_saturation(rows, settle_s):
    keys = ('az_current_limit_active', 'el_current_limit_active', 'az_voltage_saturated', 'el_voltage_saturated')
    use = [r for r in rows if float(r.get('time_s', 0.)) >= settle_s]
    if not use:
        return None
    return float(sum(1 for r in use if any(bool(r.get(k)) for k in keys))/len(use))


def check_i6(ctx, w, p, T):
    if not p['drive_design']:
        return inv('N/A', reason='no drive design applied in this trial')
    from marine_sat_sim.drive_design.demand import SETTLE_S
    app, panel = ctx.app, w.drive_design
    w.show_bottom_panel(w.drive_dock); pump(app, .4)
    rows = list(w.controller.bus.all_rows() or [])
    e0 = w.motion.feedback.errors
    dda.click(app, panel.analyse, 1.2)
    ev = panel.last_eval or {}
    evaluation = ev.get('evaluation') or {}; tracking = ev.get('tracking') or {}
    sat = tracking.get('saturation_fraction'); mine = own_saturation(rows, SETTLE_S)
    results = {a: (evaluation.get(a) or {}).get('result') for a in ('az', 'el')}
    report = []
    if any(r == 'PASS' for r in results.values()):
        if sat is not None and sat > SAT_LIMIT:
            report.append(f'evaluation PASS ({results}) while recorded saturation_fraction {sat:.3f} > {SAT_LIMIT}')
        if mine is not None and mine > SAT_LIMIT:
            report.append(f'evaluation PASS ({results}) while probe-computed saturation (current/voltage limit, t >= {SETTLE_S}s) {mine:.3f} > {SAT_LIMIT}')
    dda.click(app, panel.find, 1.2)
    post = check_ranking(panel.ranking)
    pre = T.get('ranking_pre')
    fails = post['violations'] + ((pre or {}).get('violations') or [])
    if post.get('non_executable_pass_count'):
        report.append(f"{post['non_executable_pass_count']} ranking rows read PASS on a non-executable drivetrain (see ranking_after_run.non_executable_pass_rows)")
    w.drive_dock.hide(); pump(app, .2)
    status = 'FAIL' if fails else ('REPORT' if report else 'PASS')
    return inv(status, evaluation_results=results, analysed_rows=len(rows), saturation_fraction_reported=fnum(sat, 4), saturation_fraction_probe=fnum(mine, 4),
               evaluated_drive=(ev.get('evaluated_drive') or {}).get('label'), ratio_source=ev.get('ratio_source'), ratio_warning=ev.get('ratio_warning'),
               why=str(ev.get('why', ''))[:600], ranking_after_run=post, ranking_before_apply=pre, ambiguous=report,
               ui_errors_during_analyse=w.motion.feedback.errors - e0)


def check_i7(probe, renders, run_window, loop_stats):
    walls = probe.walls
    if not walls:
        return inv('FAIL', reason='no frame presented during the run', render_frames=len(renders), loop_fps=loop_stats)
    t_first = walls[0]; t_end = run_window[1] if run_window[1] else walls[-1]
    steady = [x for x in walls if t_first + 1. <= x <= t_end]
    all_s = interval_stats(walls); st = interval_stats(steady)
    rs = interval_stats([r[0] for r in renders if t_first <= r[0] <= t_end])
    flags = []
    if st.get('count', 0) < 10:
        flags.append(f"only {st.get('count', 0)} steady presented-frame intervals")
    else:
        if st['p99_ms'] > FRAME_P99_MS:
            flags.append(f"presented-frame p99 {st['p99_ms']:.1f} ms > {FRAME_P99_MS:g} ms")
        if st['max_ms'] > FRAME_MAX_MS:
            flags.append(f"presented-frame max {st['max_ms']:.1f} ms > {FRAME_MAX_MS:g} ms")
    return inv('FAIL' if flags else 'PASS', flags=flags, presented_steady=st, presented_all=all_s, rendered_frames_afterRendering=rs,
               renderloop_fps_stats=loop_stats, first_present_after_run_click_s=fnum(t_first - run_window[0], 3))


def check_i5(ctx, w, T, out, i):
    from marine_sat_sim.application.project import save_project, load_project
    from marine_sat_sim.visualization.wind_instrument import wind_from_deg
    app = ctx.app; path = out/'projects'/f'trial_{i:02d}.msatproj'
    before = snap_project(w.project)
    save_project(w.project, path)
    loaded = load_project(path); after_file = snap_project(loaded)
    e0 = len(ctx.ui_log)
    w.install_project(load_project(path), path); pump(app, 1.5)
    after_gui = snap_project(w.project)
    c = w.motion.conditions
    ui = dict(wind_speed_box=c.wind_speed.value(), wind_from_box=c.wind_from.value(), maneuver_combo=c.maneuver.currentText(),
              sea_combo=c.sea.currentData(), duration_field=w.duration.text(), requirement_box=w.drive_design.requirement.value())
    d_file = diff_dicts(before, after_file); d_gui = diff_dicts(before, after_gui)
    ui_bad = []
    if before['wind_speed'] is not None and abs(ui['wind_speed_box'] - float(before['wind_speed'])) > .051:
        ui_bad.append(f"wind speed box {ui['wind_speed_box']} vs project {before['wind_speed']}")
    if before['wind_toward_rad'] is not None and abs(wrap_deg(ui['wind_from_box'] - wind_from_deg(before['wind_toward_rad']))) > .51:
        ui_bad.append(f"wind FROM box {ui['wind_from_box']} vs project {wind_from_deg(before['wind_toward_rad']):.2f}")
    status = 'FAIL' if d_file or d_gui else ('REPORT' if ui_bad else 'PASS')
    return inv(status, path=str(path), diff_file_roundtrip=d_file[:20], diff_gui_reopen=d_gui[:20], ui_after_reopen=ui, ui_mismatch=ui_bad,
               reopen_ui_errors=[e for e in ctx.ui_log[e0:] if e.get('kind') in ('report_error', 'ERROR')][:5], snapshot=before)


def rows_identical(a, b):
    def same(x, y):
        if isinstance(x, (float, np.floating)) and isinstance(y, (float, np.floating)):
            return struct.pack('<d', float(x)) == struct.pack('<d', float(y))
        if isinstance(x, np.ndarray) or isinstance(y, np.ndarray):
            return np.asarray(x).tobytes() == np.asarray(y).tobytes()
        return type(x) is type(y) and x == y
    if len(a) != len(b):
        return False, dict(reason=f'row count {len(a)} != {len(b)}')
    for i, (x, y) in enumerate(zip(a, b)):
        if set(x) != set(y):
            return False, dict(row=i, reason='key sets differ', only_a=sorted(set(x) - set(y))[:5], only_b=sorted(set(y) - set(x))[:5])
        for k in x:
            if not same(x[k], y[k]):
                return False, dict(row=i, key=k, a=repr(x[k])[:60], b=repr(y[k])[:60])
    return True, dict(rows=len(a), columns=len(a[0]) if a else 0)


def check_i9(ctx, project, duration, record):
    from marine_sat_sim.drive_design.experiment import spec_from_project, run_spec
    app = ctx.app; runs = []
    for k in range(2):
        box = {}
        spec = spec_from_project(project, duration)

        def job(spec=spec, box=box):
            try:
                t0 = time.perf_counter(); rows, _ = run_spec(spec, record); box['rows'] = rows; box['s'] = time.perf_counter() - t0
            except Exception:
                box['error'] = tb()
        th = threading.Thread(target=job, name=f'RedTeamHeadless{k}', daemon=True); th.start()
        done, _ = mga.wait_for(app, lambda th=th: not th.is_alive(), 300., .25)
        if not done:
            box['error'] = 'headless run did not finish within 300 s'
        runs.append(box)
    errors = [r.get('error') for r in runs if r.get('error')]
    if errors:
        return inv('ERROR', errors=errors, seconds=[fnum(r.get('s'), 2) for r in runs])
    ok, detail = rows_identical(runs[0]['rows'], runs[1]['rows'])
    return inv('PASS' if ok else 'FAIL', identical=ok, detail=detail, seconds=[fnum(r.get('s'), 2) for r in runs], duration_s=duration,
               drive_record=(record or {}).get('label'), spec_keys=sorted(k for k in spec_from_project(project, duration) if k != 'base_project'))


def check_i1(T, ctx, exc0, log0, guard0, qt0, fb_delta, probe_errors):
    ex = mga.EXCEPTIONS[exc0:]
    ui = ctx.ui_log[log0:]
    report_errors = [e for e in ui if e.get('kind') == 'report_error' and e.get('context') != 'Duration was not changed']
    errors = [e for e in ui if e.get('kind') == 'ERROR']
    warnings = [e for e in ui if e.get('kind') == 'WARNING']
    modal = ctx.guard.log[guard0:]
    def expected(m):   # the component flow's own dialogs: ReplacementDialog (driven) and the CHECK COMPATIBILITY information box
        if m.get('cls') == 'ReplacementDialog' and m.get('handled_by') == 'phase handler':
            return True
        return m.get('cls') == 'QMessageBox' and m.get('title') in CHECK_INFO_TITLES and ':component' in str(m.get('phase'))
    unexpected_modal = [m for m in modal if not expected(m)]
    qt = QT_LOG[qt0:]
    qml_err = [q for q in qt if q['type'] in ('QtCriticalMsg', 'QtFatalMsg') or re.search(r'TypeError|ReferenceError|Error:', q['message'])]
    bad = bool(ex or report_errors or errors or unexpected_modal)
    return inv('FAIL' if bad else 'PASS', python_exceptions=ex[:8], report_error=report_errors[:8], error_messages=errors[:8],
               unexpected_modal_dialogs=unexpected_modal[:8], handled_dialogs=[m for m in modal if m not in unexpected_modal][:4],
               feedback_error_count_delta=fb_delta, warnings=warnings[:8], qt_qml_errors_advisory=qml_err[:10], qt_messages=len(qt),
               probe_wrapper_errors=probe_errors[:3])


# ================================================================ one trial
def run_trial(ctx, out, i, p, i9):
    app = ctx.app; t_start = time.perf_counter()
    T = dict(index=i, params=p, inv={}, applied={}, timeline={})
    os.environ['MARINESAT_SETTINGS_PATH'] = str(out/'settings'/f'trial_{i:02d}.ini')
    mga.CUR['phase'] = f'trial{i:02d}'
    exc0, log0, guard0, qt0 = len(mga.EXCEPTIONS), len(ctx.ui_log), len(ctx.guard.log), len(QT_LOG)
    sub = random.Random(f"{p['seed']}-{i}-retry")
    w = None; probe = None; fb0 = 0; fb_delta = None
    try:
        w = mga.new_window(ctx); fb0 = w.motion.feedback.errors
        probe = FrameProbe(w); T['probe_install'] = probe.install_notes
        cameras = [w.camera.itemText(k) for k in range(w.camera.count())]
        p['camera'] = cameras[min(len(cameras) - 1, int(p['camera_u']*len(cameras)))]; T['cameras_available'] = cameras
        w.tabs.setCurrentIndex(2); pump(app, .5)
        # ---- configuration through the real controls
        T['applied']['duration'] = step(T, 'duration', set_duration, app, w, p['duration_s'])
        step(T, 'sea', w.motion.conditions.select_sea, p['sea']); pump(app, .4)
        rec = {}; step(T, 'wind', mwa._apply, app, w, p['wind_speed'], float(p['wind_from_deg']), rec, 'wind'); T['applied']['wind'] = jsonable(rec.get('wind'))
        T['applied']['maneuver'] = step(T, 'maneuver', configure_maneuver, app, w, p, sub)
        if p['component']:
            mga.CUR['phase'] = f'trial{i:02d}:component'
            T['applied']['component'] = step(T, 'component', change_component, ctx, w, p['component'], T)
            mga.CUR['phase'] = f'trial{i:02d}'
        if p['pointing_requirement_deg']:
            def req():
                w.show_bottom_panel(w.drive_dock); pump(app, .3)
                w.drive_design.requirement.setValue(float(p['pointing_requirement_deg'])); pump(app, .4)
                w.drive_dock.hide(); pump(app, .2)
                return (w.project.display or {}).get('pointing_requirement_deg')
            T['applied']['pointing_requirement'] = step(T, 'requirement', req)
        if p['drive_design']:
            T['applied']['drive'] = step(T, 'drive_design', apply_drive_design, ctx, w, p['drive_design'], T)
        w.tabs.setCurrentIndex(2); step(T, 'camera', w.camera.setCurrentText, p['camera']); pump(app, .6)
        step(T, 'workspace', w.workspaces.apply, p['workspace']); pump(app, .6)
        step(T, 'overlays', w.overlays.setChecked, bool(p['overlays'])); pump(app, .3)
        T['applied']['camera_now'] = w.camera.currentText(); T['applied']['workspace_now'] = getattr(w.workspaces, 'current', None)
        before_run = snap_project(w.project); T['config_snapshot'] = before_run
        i4_pre = step(T, 'i4_pre', check_i4, w, 'before run')
        T['timeline']['configured_s'] = round(time.perf_counter() - t_start, 2)
        # ---- measured run (no screenshots inside the window)
        renders, stop_sampler = pa.frame_sampler(w, lambda: ())
        probe.reset(); probe.active = True
        audio = []; loop_stats = None; stopped_by_probe = False; wall_cap = False; started = False; mid_done = False
        t_run = time.perf_counter(); T['run_method'] = mga.press(app, w, 'Run', .05)
        stop_at = p['duration_s']*p['stop_fraction'] if p['end_mode'] == 'stop' else None
        last_fps = 0.; t_end_run = None
        while True:
            pump(app, .02); now = time.perf_counter(); c = w.controller
            shown = w.motion.loop.last_t
            if not started and (c.state in c.ACTIVE or len(c.bus.rows) > 0):
                started = True
            if started and c.state == 'RUNNING' and now - last_fps > 1.:
                s = w.motion.loop.fps_stats(5.); loop_stats = s if s else loop_stats; last_fps = now
            if started and not mid_done and shown is not None and shown >= p['duration_s']*.5:
                audio.append(audio_snapshot(w, 'mid run')); mid_done = True
            if stop_at is not None and not stopped_by_probe and shown is not None and shown >= stop_at and c.state == 'RUNNING':
                t_end_run = now; mga.press(app, w, 'Stop', .05); stopped_by_probe = True
            if started and c.state not in c.ACTIVE and not (c.thread and c.thread.is_alive()) and not getattr(w, '_starting_science', False):
                break
            if not started and now - t_run > 45.:
                T['run_not_started'] = mga.ctl(w); break
            if now - t_run > TRIAL_WALL_S and not wall_cap:
                wall_cap = True; t_end_run = t_end_run or now
                if c.state in c.ACTIVE:
                    mga.press(app, w, 'Stop', .05)
            if now - t_run > TRIAL_WALL_S + 40.:
                break
        t_end_run = t_end_run or time.perf_counter()
        probe.active = False; stop_sampler()
        T['run'] = dict(started=started, stopped_by_probe=stopped_by_probe, wall_cap_hit=wall_cap, wall_s=round(time.perf_counter() - t_run, 2),
                        state_after=w.controller.state, rows=len(w.controller.bus.rows), shown_t=w.motion.loop.last_t, newest_t=w.motion.loop.newest,
                        resyncs=w.motion.loop.resyncs, heartbeat=w.motion.heartbeat.label.text()[:200], state_dict=jsonable(mwa._state(w)))
        mga.wait_idle(app, w, 30.); pump(app, 1.6)       # loops release within ~0.4 s once idle
        audio.append(audio_snapshot(w, 'after stop' if stopped_by_probe or wall_cap else 'after stop (run completed)'))
        T['timeline']['run_done_s'] = round(time.perf_counter() - t_start, 2)
        # ---- post-run invariants (I2/I3/I4 before anything replaces the frame)
        ffe = None
        try:
            ffe = final_frame_check(w, probe)
        except Exception:
            ffe = dict(error=tb())
        try:
            T['inv']['I2'], T['inv']['I3'] = check_i2_i3(probe, ffe)
        except Exception:
            T['inv']['I2'] = T['inv']['I3'] = inv('ERROR', traceback=tb())
        def i4():
            post = check_i4(w, 'after run')
            ok = bool(post['passed'] and (i4_pre or {}).get('passed', False))
            return inv('PASS' if ok else 'FAIL', before_run=i4_pre, after_run=post)
        guarded(T, 'I4', i4)
        guarded(T, 'I7', check_i7, probe, renders, (t_run, t_end_run), loop_stats)
        if i < 3 or T['inv'].get('I2', {}).get('status') == 'FAIL' or T['inv'].get('I4', {}).get('status') == 'FAIL':
            T['screenshots'] = []
            for name, fn in ((f'trial_{i:02d}_viewport.png', lambda pth: pa.shot(w, pth)), (f'trial_{i:02d}_window.png', lambda pth: pa.shot(w, pth, False))):
                try:
                    fn(out/name); T['screenshots'].append(name)
                except Exception as exc:
                    T['screenshots'].append(f'{name}: ERROR {exc!r}')
        guarded(T, 'I6', check_i6, ctx, w, p, T)
        after_run = snap_project(w.project)
        after_reset = None
        if p['reset']:
            T['reset_method'] = mga.press(app, w, 'Reset', .3)
            ok, _ = mga.wait_for(app, lambda: w.controller.state == 'READY', 10.); pump(app, 1.6)
            T['reset_ready'] = ok; audio.append(audio_snapshot(w, 'after reset'))
            after_reset = snap_project(w.project)
        guarded(T, 'I8', check_i8, audio)
        guarded(T, 'I0', check_i0, p, T['applied'], before_run, after_run, after_reset)
        project_for_i9 = w.project.model_copy(deep=True)
        guarded(T, 'I5', check_i5, ctx, w, T, out, i)
        if i9:
            guarded(T, 'I9', check_i9, ctx, project_for_i9, min(p['duration_s'], 4.), (project_for_i9.display or {}).get('drive_design'))
        else:
            T['inv']['I9'] = inv('N/A', reason='trial not selected for the headless reproducibility rerun')
        fb_delta = w.motion.feedback.errors - fb0
    except Exception:
        T['trial_error'] = tb(2500)
    finally:
        if w is not None:
            try:
                T['window_closed'] = mga.close_window(ctx, w)
            except Exception:
                T['close_error'] = tb()
        try:
            T['inv']['I1'] = check_i1(T, ctx, exc0, log0, guard0, qt0, fb_delta, (probe.errors if probe else []))
        except Exception:
            T['inv']['I1'] = inv('ERROR', traceback=tb())
        for key in ('I0', 'I1', 'I2', 'I3', 'I4', 'I5', 'I6', 'I7', 'I8', 'I9'):
            T['inv'].setdefault(key, inv('ERROR', reason='not evaluated (trial aborted before this check; see trial_error / step_errors)'))
        T['seconds'] = round(time.perf_counter() - t_start, 2)
        mga.CUR['phase'] = 'between trials'
    return T


# ================================================================ runner
def summarize(report):
    trials = report['trials']; counts = {}
    failures = []
    for T in trials:
        for key, v in sorted(T.get('inv', {}).items()):
            st = v.get('status', 'ERROR')
            bucket = counts.setdefault(key, {s: 0 for s in STATUS}); bucket[st] = bucket.get(st, 0) + 1
            if st in ('FAIL', 'REPORT', 'ERROR'):
                failures.append(dict(trial=T['index'], invariant=key, status=st, params=T.get('params'), applied=jsonable(T.get('applied')),
                                     evidence=jsonable(v.get('evidence'))))
    return dict(trials_run=len(trials), trials_requested=report['n_trials'], invariant_counts=counts,
                failures=failures, trial_errors=[dict(trial=T['index'], error=T.get('trial_error'), step_errors=T.get('step_errors'))
                                                 for T in trials if T.get('trial_error') or T.get('step_errors')],
                reproduce=('python -X utf8 examples/red_team_probe.py OUT {seed} {n}  (parameters are drawn in a fixed order before any '
                           'GUI interaction, so trial i is identical for any N > i with the same SEED; the I9 trial pick depends on N)'
                           ).format(seed=report['seed'], n=report['n_trials']))


def clean(x, depth=0):
    """Strict-JSON copy: non-finite floats become strings, numpy scalars become Python numbers."""
    if depth > 40:
        return str(x)
    if isinstance(x, dict):
        return {str(k): clean(v, depth + 1) for k, v in x.items()}
    if isinstance(x, (list, tuple, set)):
        return [clean(v, depth + 1) for v in x]
    if isinstance(x, bool) or x is None or isinstance(x, (str, int)):
        return x
    try:
        if isinstance(x, (float, np.floating)):
            return float(x) if math.isfinite(float(x)) else str(float(x))
        if isinstance(x, np.integer):
            return int(x)
        if isinstance(x, np.bool_):
            return bool(x)
    except Exception:
        pass
    return str(x)


def write(out, report):
    try:
        report['summary'] = summarize(report)
    except Exception:
        report['summary_error'] = tb()
    tmp = out/'red_team.json.tmp'
    try:
        text = json.dumps(clean(report), indent=2, default=str, allow_nan=False)
    except Exception:
        text = json.dumps(dict(write_error=tb(), partial=str(report)[:200000]), indent=2)
    tmp.write_text(text, encoding='utf-8')
    os.replace(tmp, out/'red_team.json')


def main(out, seed, n_trials):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=True)
    report = dict(probe='red_team_probe', started=time.strftime('%Y-%m-%d %H:%M:%S'), out=str(out), seed=seed, n_trials=n_trials,
                  python=sys.version.split()[0], trials=[], tolerances=dict(angle_deg=ANG_TOL_DEG, line_start_m=START_TOL_M, pointing_error=PE_TOL,
                  aperture_m=APERTURE_TOL_M, frame_p99_ms=FRAME_P99_MS, frame_max_ms=FRAME_MAX_MS, saturation=SAT_LIMIT, run_wall_cap_s=TRIAL_WALL_S))
    if IMPORT_ERROR is not None:
        report['import_error'] = IMPORT_ERROR; write(out, report); print('IMPORT ERROR — see red_team.json', flush=True); return
    (out/'settings').mkdir(exist_ok=True); (out/'projects').mkdir(exist_ok=True)
    os.environ['MARINESAT_SETTINGS_PATH'] = str(out/'settings'/'startup.ini')
    hang = open(out/'hang_traceback.txt', 'w'); faulthandler.dump_traceback_later(40*60, exit=True, file=hang)
    QApplication.setAttribute(Qt.ApplicationAttribute.AA_DontUseNativeDialogs, True)
    app = QApplication.instance() or QApplication([])
    try:
        from PySide6.QtCore import qInstallMessageHandler
        qInstallMessageHandler(qt_message_handler)
    except Exception:
        report['qt_handler_error'] = tb(400)
    sys.excepthook = mga._hook; threading.excepthook = mga._thread_hook
    ctx = mga.Ctx(out, app)            # ModalGuard + ui_log sink (Ctx.write is never called: it would write master_gui.json)
    rng = random.Random(seed)
    params = []
    for i in range(n_trials):
        p = draw(rng, i); p['seed'] = seed; params.append(p)
    i9_trials = sorted(rng.sample(range(n_trials), min(2, n_trials)))
    report['i9_trials'] = i9_trials; report['drawn_params'] = params
    t0 = time.perf_counter()
    try:
        try:
            from marine_sat_sim import __version__ as v
            report['package_version'] = v
        except Exception:
            pass
        for i, p in enumerate(params):
            elapsed = time.perf_counter() - t0
            if elapsed > BUDGET_S - 60.:
                report['trials'].append(dict(index=i, params=p, skipped=f'wall budget exhausted ({elapsed:.0f} s)', inv={})); continue
            T = run_trial(ctx, out, i, p, i in i9_trials)
            report['trials'].append(T); write(out, report)
            print(f"trial {i:02d}: " + ' '.join(f"{k}={v.get('status')}" for k, v in sorted(T['inv'].items())) + f" ({T.get('seconds')} s)", flush=True)
    except Exception:
        report['runner_error'] = tb(3000)
    finally:
        mga.CUR['phase'] = 'end'
        report['finished'] = time.strftime('%Y-%m-%d %H:%M:%S'); report['wall_s'] = round(time.perf_counter() - t0, 1)
        report['exceptions_late'] = [e for e in mga.EXCEPTIONS if e.get('phase') in ('end', 'between trials', 'startup')][:20]
        report['modal_log_total'] = len(ctx.guard.log); report['qt_messages_total'] = len(QT_LOG)
        report['qt_messages_tail'] = QT_LOG[-30:]
        report['threads_at_end'] = sorted(f'{t.name}{" (daemon)" if t.daemon else ""}' for t in threading.enumerate())
        write(out, report)
        try:
            from PySide6.QtCore import qInstallMessageHandler
            qInstallMessageHandler(None)
        except Exception:
            pass
        try:
            faulthandler.cancel_dump_traceback_later(); hang.close()
        except Exception:
            pass
    print(json.dumps({k: report.get('summary', {}).get(k) for k in ('trials_run', 'invariant_counts')}, default=str), flush=True)
    if any(t is not threading.main_thread() and not t.daemon and t.is_alive() for t in threading.enumerate()):
        os._exit(0)


if __name__ == '__main__':
    multiprocessing.freeze_support()
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    main(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 12)
